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
// Bits 0..2 = lamps, 3..5 = latched modifiers, 6..7 = mode, 8..10 = view.
// Only absolute snapshots cross the split. Animations run on the local half.
enum { KL_LED_STATUS, KL_LED_ECO, KL_LED_OFF };
enum { KL_NORMAL, KL_BATTERY_VIEW, KL_BT_CONNECTED, KL_BT_WAITING, KL_BT_OPEN };
#define KL_PACK(m, l, mode, view) ((m) | ((l) << 3) | ((mode) << 6) | ((view) << 8))
#define KL_MODE_OF(v) (((v) >> 6) & 3)
#define KL_VIEW_OF(v) (((v) >> 8) & 7)
static atomic_t snapshot;
static atomic_t charge_pct = 101;
static atomic_t tick_until, lost_until;
static void render(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(render_work, render);
static void show_leds(uint32_t value) {
    atomic_set(&snapshot, value);
    k_work_reschedule(&render_work, K_NO_WAIT);
}
static int remaining(atomic_t *end, int64_t now, int limit) {
    uint32_t deadline = (uint32_t)atomic_get(end);
    if (!deadline) { return 0; }
    int32_t delta = (int32_t)(deadline - (uint32_t)now);
    return delta > 0 && delta <= limit ? delta : 0;
}
static int earlier(int a, int b) { return a && a < b ? a : b; }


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
    uint32_t value = atomic_get(&snapshot);
    uint8_t mode = KL_MODE_OF(value), view = KL_VIEW_OF(value);
    uint8_t mask = mode == KL_LED_STATUS ? value & 7 : 0;
    uint8_t breathe = 0;
    bool active = zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE;
    int lost = remaining(&lost_until, now, 780);
    int tick = remaining(&tick_until, now, 90);
    wave = wave && mode == KL_LED_STATUS;
    if (mode == KL_LED_OFF) {
        mask = 0;
    } else if (wave) {
        next_ms = WAVE_FRAME_MS;
    } else if (lost) {
        mask = (780 - lost) % 260 < 130 ? 5 : 0;
        next_ms = 130 - (780 - lost) % 130;
    } else if (view == KL_BATTERY_VIEW) {
        int pct = atomic_get(&charge_pct);
        mask = pct > 100 ? 5 : pct >= 67 ? 7 : pct >= 34 ? 3 : 1;
        if (pct <= LOW_PERCENT) {
            mask = (now / 240) % 2 ? 0 : 1;
            next_ms = 240 - now % 240;
        }
    } else if (view >= KL_BT_CONNECTED) {
        mask = value & 7;
        if (view == KL_BT_WAITING) {
            breathe = mask;
            next_ms = 50;
        } else if (view == KL_BT_OPEN) {
            if ((now / 180) % 2) { mask = 0; }
            next_ms = 180 - now % 180;
        }
    } else if (atomic_get(&low_battery) && active) {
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
    if (mode == KL_LED_STATUS && !wave && !lost && view == KL_NORMAL) {
        breathe = ((value >> 3) & mask & 7);
        if (breathe) { next_ms = earlier(next_ms, 50); }
        if (tick && !(atomic_get(&low_battery) && active)) {
            mask ^= 5;
            next_ms = earlier(next_ms, tick);
        }
    }
    for (unsigned int i = 0; i < ARRAY_SIZE(leds); i++) {
        uint32_t peak = leds[i].period * BRIGHTNESS / 100U;
        uint32_t pulse = (mask & BIT(i)) ? peak : 0;
        if (breathe & BIT(i)) {
            int phase = now % 1600;
            pulse = peak * (200 + (phase < 800 ? phase : 1600 - phase)) / 1000;
        }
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
        if (bat->state_of_charge <= 100) { atomic_set(&charge_pct, bat->state_of_charge); }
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

#include <zmk/sensors.h>
#include <zmk/events/sensor_event.h>
// Listen without consuming the event or changing any encoder binding.
static int dial_event(const zmk_event_t *eh) {
    const struct zmk_sensor_event *ev = as_zmk_sensor_event(eh);
    if (ev && (!IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL) || ev->sensor_index == 0)
        && KL_MODE_OF(atomic_get(&snapshot)) == KL_LED_STATUS) {
        atomic_set(&tick_until, (uint32_t)k_uptime_get() + 90U);
        k_work_reschedule(&render_work, K_NO_WAIT);
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(klotz_dial, dial_event);
ZMK_SUBSCRIPTION(klotz_dial, zmk_sensor_event);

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

static atomic_t led_mode, query, toggled;
static void sync_state(struct k_work *work) {
    static uint32_t sent;
    static int64_t refresh_at;
    bool active = zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE;
    uint8_t layer = active ? zmk_keymap_highest_layer_active() : 0;
    uint8_t mode = atomic_get(&led_mode);
    uint8_t request = atomic_get(&query);
    if (layer != 3 || mode == KL_LED_OFF) {
        request = 0;
        atomic_set(&query, 0);
    }
    uint8_t mods = zmk_hid_get_explicit_mods();
    uint8_t locked = atomic_get(&toggled) & mods;
    atomic_set(&toggled, locked);
    uint8_t left = layer_mask(layer), right = active ? modifier_mask(mods) : 0;
    uint8_t pulse = active ? modifier_mask(locked) : 0;
    uint8_t view = KL_NORMAL;
    if (layer == 3) {
        pulse = 0;
        right = profile_mask(zmk_ble_active_profile_index());
        if (request == 1) {
            view = KL_BATTERY_VIEW;
        } else if (request == 2) {
            view = zmk_ble_active_profile_is_connected() ? KL_BT_CONNECTED :
                   zmk_ble_active_profile_is_open() ? KL_BT_OPEN : KL_BT_WAITING;
            left = right;
        }
    }
    if (mode != KL_LED_STATUS && view == KL_NORMAL) {
        left = right = pulse = 0;
        if (mode == KL_LED_ECO && request == 3) {
            view = KL_BT_CONNECTED; // steady confirmation while D remains held
            left = right = 1;
        }
    }
    show_leds(KL_PACK(left, 0, mode, view));
    uint32_t mask = KL_PACK(right, pulse, mode, view);
    int64_t now = k_uptime_get();
    if (mask != sent || (now >= refresh_at && (mask || layer == 3))) {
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
    if (right || view) {
        // Resync after reconnection, never poll continuously on an idle board.
        k_work_schedule(&sync_work, K_MSEC(MAX(1, refresh_at - now)));
    }
}

static int status_event(const zmk_event_t *eh) {
    const struct zmk_keycode_state_changed *key = as_zmk_keycode_state_changed(eh);
    // Reassert quiet modes on subsequent typing after a peripheral restart.
    if (!key || atomic_get(&led_mode) != KL_LED_STATUS || is_mod(key->usage_page, key->keycode) || key->explicit_modifiers) {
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
    show_leds((uint32_t)atomic_get(&remote_mask));
}
static K_WORK_DEFINE(draw_work, draw_remote);

static void expire_remote(struct k_work *work) {
    uint32_t quiet = atomic_get(&remote_mask) & (3U << 6);
    atomic_set(&remote_mask, quiet);
    show_leds(quiet);
}
static K_WORK_DELAYABLE_DEFINE(expire_work, expire_remote);

static void receive_mask(uint32_t mask) {
    atomic_set(&remote_mask, mask);
    if ((mask & 7) || KL_VIEW_OF(mask)) {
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
    static bool was_connected;
    if (e && e->connected) {
        was_connected = true;
        atomic_set(&lost_until, 0);
        k_work_reschedule(&render_work, K_NO_WAIT);
    } else if (e && was_connected) {
        was_connected = false;
        atomic_set(&lost_until, (uint32_t)k_uptime_get() + 780U);
        receive_mask(atomic_get(&remote_mask) & (3U << 6));
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(klotz_link, link_event);
ZMK_SUBSCRIPTION(klotz_link, zmk_split_peripheral_status_changed);
#endif

static int apply_snapshot(struct zmk_behavior_binding *binding,
                          struct zmk_behavior_binding_event event) {
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    receive_mask(binding->param1);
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

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT zmk_behavior_klotz_command
static int command(struct zmk_behavior_binding *b,
                   struct zmk_behavior_binding_event event, bool pressed) {
    uint32_t cmd = b->param1;
    if (cmd == 5) {
        struct zmk_behavior_binding target = {
            .behavior_dev = DEVICE_DT_NAME(DT_PHANDLE(DT_DRV_INST(0), toggle)),
            .param1 = b->param2,
        };
        int result = zmk_behavior_invoke_binding(&target, event, pressed);
        if (pressed) {
            uint8_t bit = ((b->param2 & 0xff) == 0xe1) ? MOD_LSFT : MOD_LALT;
            atomic_set(&toggled, (atomic_get(&toggled) & ~bit) |
                                 (zmk_hid_get_explicit_mods() & bit));
            k_work_reschedule(&sync_work, K_MSEC(5));
        }
        return result;
    }
    if (cmd == 1 || cmd == 2) {
        if (pressed || atomic_get(&query) == cmd) { atomic_set(&query, pressed ? cmd : 0); }
    } else if (cmd == 3) {
        if (pressed) { atomic_set(&led_mode, (atomic_get(&led_mode) + 1) % 3); }
        atomic_set(&query, pressed ? 3 : 0);
    } else if (pressed && cmd == 4) {
        atomic_set(&led_mode, KL_LED_OFF);
    }
    k_work_reschedule(&sync_work, K_NO_WAIT);
    return ZMK_BEHAVIOR_OPAQUE;
}
static int cmd_down(struct zmk_behavior_binding *b, struct zmk_behavior_binding_event event) {
    return command(b, event, true);
}
static int cmd_up(struct zmk_behavior_binding *b, struct zmk_behavior_binding_event event) {
    return command(b, event, false);
}
static const struct behavior_driver_api command_api = {
    .binding_pressed = cmd_down,
    .binding_released = cmd_up,
    .locality = BEHAVIOR_LOCALITY_CENTRAL,
};
BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, APPLICATION, 0, &command_api);
#endif
