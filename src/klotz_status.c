// SPDX-License-Identifier: MIT
// KLOTZ, ZMK v0.2. Only the central knows the active layer and HID modifiers.
#define DT_DRV_COMPAT zmk_behavior_klotz_status

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/atomic.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>
#include <zmk/event_manager.h>

#define STATUS_NODE DT_DRV_INST(0)
#define BRIGHTNESS DT_PROP(STATUS_NODE, brightness_percent)
#define REFRESH_MS 5000
#define EXPIRE_MS 12000

BUILD_ASSERT(BRIGHTNESS > 0 && BRIGHTNESS <= 100);
BUILD_ASSERT(DT_PROP_LEN(STATUS_NODE, pwms) == 3);
static const struct pwm_dt_spec leds[3] = {
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 0),
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 1),
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 2),
};

// All PWM writes happen on the system work queue. Set zero duty on unused
// channels, including on the first update. Do not persist state to flash.
static void show_leds(uint8_t mask) {
    static uint8_t previous;
    static bool initialized;
    for (unsigned int i = 0; i < ARRAY_SIZE(leds); i++) {
        uint8_t bit = BIT(i);
        if (initialized && !((previous ^ mask) & bit)) {
            continue;
        }
        uint32_t pulse = (mask & bit) ? leds[i].period * BRIGHTNESS / 100U : 0;
        if (!device_is_ready(leds[i].dev) || pwm_set_pulse_dt(&leds[i], pulse) != 0) {
            return;
        }
        previous = (previous & ~bit) | (mask & bit);
    }
    initialized = true;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <dt-bindings/zmk/modifiers.h>
#include <zmk/keymap.h>
#include <zmk/hid.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/activity_state_changed.h>

static uint8_t layer_mask(uint8_t layer) {
    return (layer >= 1 && layer <= 3) ? BIT(layer - 1) : 0;
}

static uint8_t modifier_mask(uint8_t mods) {
    return ((mods & (MOD_LALT | MOD_RALT)) ? BIT(0) : 0) |
           ((mods & (MOD_LSFT | MOD_RSFT)) ? BIT(1) : 0) |
           ((mods & (MOD_LCTL | MOD_RCTL)) ? BIT(2) : 0);
}

static void sync_state(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(sync_work, sync_state);

static void sync_state(struct k_work *work) {
    static uint8_t sent;
    static int64_t refresh_at;
    bool active = zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE;
    show_leds(active ? layer_mask(zmk_keymap_highest_layer_active()) : 0);
    // Explicit includes &mt holds and &kt toggles, but excludes synthetic
    // Shift from punctuation. Both hands map to the same three indicators.
    uint8_t mask = active ? modifier_mask(zmk_hid_get_explicit_mods()) : 0;
    int64_t now = k_uptime_get();
    if (mask != sent || (mask && now >= refresh_at)) {
        const struct zmk_behavior_binding binding = {
            .behavior_dev = DEVICE_DT_NAME(STATUS_NODE), .param1 = mask,
        };
        struct zmk_behavior_binding_event ev = { .timestamp = now };
        // A single absolute state command. A release is a new mask, not a
        // key-up. The global behavior runs on the right and is a no-op here.
        zmk_behavior_invoke_binding(&binding, ev, true);
        sent = mask;
        refresh_at = now + REFRESH_MS;
    }
    if (mask) {
        // Resync after reconnection, never poll continuously on an idle board.
        k_work_schedule(&sync_work, K_MSEC(MAX(1, refresh_at - now)));
    }
}

static int status_event(const zmk_event_t *eh) {
    const struct zmk_keycode_state_changed *key = as_zmk_keycode_state_changed(eh);
    if (!key || is_mod(key->usage_page, key->keycode) || key->explicit_modifiers) {
        // Read the resulting HID state after the key event has been handled.
        k_work_reschedule(&sync_work, K_MSEC(5));
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(klotz_status, status_event);
ZMK_SUBSCRIPTION(klotz_status, zmk_keycode_state_changed);
ZMK_SUBSCRIPTION(klotz_status, zmk_layer_state_changed);
ZMK_SUBSCRIPTION(klotz_status, zmk_activity_state_changed);

#else
#include <zmk/events/split_peripheral_status_changed.h>

static atomic_t remote_mask;
static void draw_remote(struct k_work *work) {
    show_leds((uint8_t)atomic_get(&remote_mask));
}
static K_WORK_DEFINE(draw_work, draw_remote);

static void expire_remote(struct k_work *work) {
    atomic_set(&remote_mask, 0);
    show_leds(0);
}
static K_WORK_DELAYABLE_DEFINE(expire_work, expire_remote);

static void receive_mask(uint8_t mask) {
    atomic_set(&remote_mask, mask & 7);
    if (mask) {
        // Do not leave a LED on indefinitely after a missed release.
        k_work_reschedule(&expire_work, K_MSEC(EXPIRE_MS));
    } else {
        k_work_cancel_delayable(&expire_work);
    }
    k_work_submit(&draw_work);
}

static int link_event(const zmk_event_t *eh) {
    const struct zmk_split_peripheral_status_changed *e =
        as_zmk_split_peripheral_status_changed(eh);
    if (e && !e->connected) {
        receive_mask(0);
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(klotz_link, link_event);
ZMK_SUBSCRIPTION(klotz_link, zmk_split_peripheral_status_changed);
#endif

static int apply_snapshot(struct zmk_behavior_binding *binding,
                          struct zmk_behavior_binding_event event) {
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    receive_mask(binding->param1 & 7);
#endif
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api status_api = {
    .binding_pressed = apply_snapshot,
    .locality = BEHAVIOR_LOCALITY_GLOBAL,
};
// pwm0 initializes at POST_KERNEL. Register kled after it, before ZMK's
// normal APPLICATION hooks enumerate behaviors.
BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, APPLICATION, 0, &status_api);
