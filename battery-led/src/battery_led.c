/*
 * Battery indicator on the RGB underglow:
 * - blinks red three times when the battery is low (on wake and periodically while typing)
 * - breathes green while on USB and fully charged
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zmk/activity.h>
#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/rgb_underglow.h>
#include <zmk/workqueue.h>

#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
#include <zmk/usb.h>
#include <zmk/events/usb_conn_state_changed.h>
#endif

LOG_MODULE_REGISTER(battery_led, CONFIG_ZMK_LOG_LEVEL);

#define STRIP_NODE DT_CHOSEN(zmk_underglow)
#define NUM_PIXELS DT_PROP(STRIP_NODE, chain_length)

#define LOW CONFIG_ZMK_BATTERY_LED_LOW_THRESHOLD
#define FULL CONFIG_ZMK_BATTERY_LED_FULL_THRESHOLD
#define BRIGHTNESS CONFIG_ZMK_BATTERY_LED_BRIGHTNESS

#define BLINK_STEPS 6 /* on/off x3 */
#define BLINK_MS 250
#define BREATHE_MS 50
#define BREATHE_PERIOD 60 /* ticks per breath: 60 * 50 ms = 3 s */
#define POWER_UP_MS 50

/* Matches UNDERGLOW_EFFECT_BREATHE in zmk/app/src/rgb_underglow.c */
#define UNDERGLOW_EFFECT_BREATHE 1

#if DT_HAS_COMPAT_STATUS_OKAY(zmk_ext_power_generic)
static const struct gpio_dt_spec ext_power =
    GPIO_DT_SPEC_GET(DT_INST(0, zmk_ext_power_generic), control_gpios);
#define HAS_EXT_POWER 1
#endif

static const struct device *strip = DEVICE_DT_GET(STRIP_NODE);
static struct led_rgb pixels[NUM_PIXELS];

static uint8_t soc;
static bool usb;
static bool active = true;

static int blink_steps;
static int breathe_step;
static bool drawing;

static bool swapped;
static struct zmk_led_hsb saved_color;
static int saved_effect;

static void indicator_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(indicator_work, indicator_work_handler);

static void reminder_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(reminder_work, reminder_work_handler);

static bool underglow_on(void) {
    bool on = false;
    zmk_rgb_underglow_get_state(&on);
    return on;
}

static bool is_low(void) { return soc > 0 && soc <= LOW && !usb; }
static bool is_full(void) { return usb && soc >= FULL; }

static void kick(k_timeout_t delay) {
    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &indicator_work, delay);
}

static void power_up(void) {
#ifdef HAS_EXT_POWER
    if (!drawing) {
        gpio_pin_set_dt(&ext_power, 1);
        k_msleep(POWER_UP_MS);
    } else {
        /* The underglow may have cut power under us; keep it on. */
        gpio_pin_set_dt(&ext_power, 1);
    }
#endif
    drawing = true;
}

static void fill(uint8_t r, uint8_t g, uint8_t b) {
    for (int i = 0; i < NUM_PIXELS; i++) {
        pixels[i] = (struct led_rgb){.r = r, .g = g, .b = b};
    }
    led_strip_update_rgb(strip, pixels, NUM_PIXELS);
}

static void stop_drawing(void) {
    if (!drawing) {
        return;
    }
    drawing = false;
    if (underglow_on()) {
        return;
    }
    fill(0, 0, 0);
#ifdef HAS_EXT_POWER
    gpio_pin_set_dt(&ext_power, 0);
#endif
}

static void swap_in_green_breathe(void) {
    if (swapped) {
        return;
    }
    saved_color = zmk_rgb_underglow_calc_hue(0);
    saved_effect = zmk_rgb_underglow_calc_effect(0);
    zmk_rgb_underglow_set_hsb((struct zmk_led_hsb){.h = 120, .s = 100, .b = saved_color.b});
    zmk_rgb_underglow_select_effect(UNDERGLOW_EFFECT_BREATHE);
    swapped = true;
}

static void restore_underglow(void) {
    if (!swapped) {
        return;
    }
    zmk_rgb_underglow_set_hsb(saved_color);
    zmk_rgb_underglow_select_effect(saved_effect);
    swapped = false;
}

static void indicator_work_handler(struct k_work *work) {
    bool full = is_full();

    if (!full) {
        restore_underglow();
    }

    if (underglow_on()) {
        /* The underglow owns the strip; show "full" through its own breathe effect. */
        drawing = false;
        blink_steps = 0;
        if (full) {
            swap_in_green_breathe();
        }
        return;
    }

    if (blink_steps > 0) {
        power_up();
        if (blink_steps % 2 == 0) {
            fill(BRIGHTNESS, 0, 0);
        } else {
            fill(0, 0, 0);
        }
        blink_steps--;
        kick(K_MSEC(BLINK_MS));
        return;
    }

    if (full) {
        power_up();
        int half = BREATHE_PERIOD / 2;
        int level = breathe_step < half ? breathe_step : BREATHE_PERIOD - breathe_step;
        fill(0, BRIGHTNESS * level / half, 0);
        breathe_step = (breathe_step + 1) % BREATHE_PERIOD;
        kick(K_MSEC(BREATHE_MS));
        return;
    }

    stop_drawing();
}

static void start_blink(void) {
    if (!is_low() || !active) {
        return;
    }
    blink_steps = BLINK_STEPS;
    kick(K_NO_WAIT);
}

static void reminder_work_handler(struct k_work *work) {
    if (!is_low()) {
        return;
    }
    start_blink();
    k_work_reschedule(&reminder_work, K_MINUTES(CONFIG_ZMK_BATTERY_LED_REMINDER_MINUTES));
}

static int battery_led_listener(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *bat = as_zmk_battery_state_changed(eh);
    if (bat) {
        bool was_low = is_low();
        soc = bat->state_of_charge;
        if (!was_low && is_low()) {
            start_blink();
            k_work_reschedule(&reminder_work, K_MINUTES(CONFIG_ZMK_BATTERY_LED_REMINDER_MINUTES));
        }
        kick(K_NO_WAIT);
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_activity_state_changed *act = as_zmk_activity_state_changed(eh);
    if (act) {
        bool was_active = active;
        active = act->state == ZMK_ACTIVITY_ACTIVE;
        if (!was_active && active) {
            start_blink();
        }
        kick(K_NO_WAIT);
        return ZMK_EV_EVENT_BUBBLE;
    }

#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    if (as_zmk_usb_conn_state_changed(eh)) {
        bool was_low = is_low();
        usb = zmk_usb_is_powered();
        if (!was_low && is_low()) {
            start_blink();
            k_work_reschedule(&reminder_work, K_MINUTES(CONFIG_ZMK_BATTERY_LED_REMINDER_MINUTES));
        }
        kick(K_NO_WAIT);
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(battery_led, battery_led_listener);
ZMK_SUBSCRIPTION(battery_led, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(battery_led, zmk_activity_state_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(battery_led, zmk_usb_conn_state_changed);
#endif

static int battery_led_init(void) {
    if (!device_is_ready(strip)) {
        LOG_ERR("LED strip not ready");
        return -ENODEV;
    }
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    usb = zmk_usb_is_powered();
#endif
    soc = zmk_battery_state_of_charge();
    return 0;
}

SYS_INIT(battery_led_init, APPLICATION, 99);
