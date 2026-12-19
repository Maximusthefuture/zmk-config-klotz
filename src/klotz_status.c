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
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/battery_state_changed.h>

#define STATUS_NODE DT_DRV_INST(0)
#define BRIGHTNESS DT_PROP(STATUS_NODE, brightness_percent)
#define REFRESH_MS 5000
#define EXPIRE_MS 12000
#define LOW_PERCENT 15
#define RECOVER_PERCENT 18
#define WARN_PERIOD_MS 12000
#define WAVE_STEP_MS 160
#define WAVE_FRAME_MS 20

BUILD_ASSERT(BRIGHTNESS > 0 && BRIGHTNESS <= 100);
BUILD_ASSERT(DT_PROP_LEN(STATUS_NODE, pwms) == 3);
static const struct pwm_dt_spec leds[3] = {
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 0),
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 1),
    PWM_DT_SPEC_GET_BY_IDX(STATUS_NODE, 2),
};

// Only the system work queue writes PWM. The wave and warning never modify
// the underlying status or send their frames over Bluetooth.
static atomic_t low_battery;
static uint8_t base_mask;
static void render(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(render_work, render);

static void show_leds(uint8_t mask) {
    base_mask = mask;
    k_work_reschedule(&render_work, K_NO_WAIT);
}

static void render(struct k_work *work) {
    static const uint8_t path[] = {0, 1, 2, 1, 0};
    static int64_t boot_ms = -1, warning_ms = -1;
    static uint32_t previous[3] = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
    int64_t now = k_uptime_get();
    if (boot_ms < 0) {
        boot_ms = now;
    }
    int64_t elapsed = now - boot_ms;
    bool wave = elapsed < (ARRAY_SIZE(path) + 1) * WAVE_STEP_MS;
    int next_ms = 0;
    uint8_t mask = base_mask;
    if (wave) {
        next_ms = WAVE_FRAME_MS;
    } else if (atomic_get(&low_battery) && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
        if (warning_ms < 0) {
            warning_ms = now;
        }
        int phase = (now - warning_ms) % WARN_PERIOD_MS;
        // Two short flashes, or two dark gaps if the middle LED is already on.
        if (phase < 100 || (phase >= 240 && phase < 340)) {
            mask ^= BIT(1);
        }
        int edge = phase < 100 ? 100 : phase < 240 ? 240 : phase < 340 ? 340 : WARN_PERIOD_MS;
        next_ms = edge - phase;
    } else {
        warning_ms = -1;
    }
    for (unsigned int i = 0; i < ARRAY_SIZE(leds); i++) {
        uint32_t peak = leds[i].period * BRIGHTNESS / 100U;
        uint32_t pulse = (mask & BIT(i)) ? peak : 0;
        if (wave) {
            unsigned int step = (unsigned int)elapsed / WAVE_STEP_MS;
            unsigned int offset = (unsigned int)elapsed % WAVE_STEP_MS;
            pulse = 0;
            if (step > 0 && path[step - 1] == i) {
                pulse = peak * (WAVE_STEP_MS - offset) / WAVE_STEP_MS;
            }
            if (step < ARRAY_SIZE(path) && path[step] == i) {
                pulse = peak * offset / WAVE_STEP_MS;
            }
        }
        if (previous[i] == pulse) {
            continue;
        }
        if (device_is_ready(leds[i].dev) && pwm_set_pulse_dt(&leds[i], pulse) == 0) {
            previous[i] = pulse;
        }
    }
    if (next_ms) {
        k_work_schedule(&render_work, K_MSEC(next_ms));
    }
}

static int start_leds(const struct device *dev) {
    k_work_schedule(&render_work, K_MSEC(40));
    return 0;
}

static int local_event(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *bat = as_zmk_battery_state_changed(eh);
    if (bat) {
        // Zero before the first reading is not evidence of an empty battery.
        // Use only actual local events, never the other half's reported charge.
        if (bat->state_of_charge <= LOW_PERCENT) {
            atomic_set(&low_battery, 1);
        } else if (bat->state_of_charge >= RECOVER_PERCENT && bat->state_of_charge <= 100) {
            atomic_set(&low_battery, 0);
        }
    }
    k_work_reschedule(&render_work, K_NO_WAIT);
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(klotz_local, local_event);
ZMK_SUBSCRIPTION(klotz_local, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(klotz_local, zmk_activity_state_changed);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <dt-bindings/zmk/modifiers.h>
#include <zmk/ble.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/keymap.h>
#include <zmk/hid.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/layer_state_changed.h>

static uint8_t layer_mask(uint8_t layer) {
    return (layer >= 1 && layer <= 3) ? BIT(layer - 1) : 0;
}

static uint8_t profile_mask(int index) {
    // BT_SEL 0..3 on ADJ. Reserve the outside pair for an optional BT 4.
    static const uint8_t patterns[] = {BIT(0), BIT(1), BIT(2), 7, BIT(0) | BIT(2)};
    return (unsigned int)index < ARRAY_SIZE(patterns) ? patterns[index] : 0;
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
    uint8_t layer = active ? zmk_keymap_highest_layer_active() : 0;
    show_leds(layer_mask(layer));
    // Explicit includes &mt holds and &kt toggles, but excludes synthetic
    // Shift from punctuation. Both hands map to the same three indicators.
    uint8_t mask = active ? modifier_mask(zmk_hid_get_explicit_mods()) : 0;
    if (layer == 3) {
        mask = profile_mask(zmk_ble_active_profile_index());
    }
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
ZMK_SUBSCRIPTION(klotz_status, zmk_ble_active_profile_changed);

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
BEHAVIOR_DT_INST_DEFINE(0, start_leds, NULL, NULL, NULL, APPLICATION, 0, &status_api);
