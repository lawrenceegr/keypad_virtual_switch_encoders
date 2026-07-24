/*
 * SPDX-License-Identifier: MIT
 *
 * Virtual kscan driver: bridges zmk_sensor_event rotation deltas into kscan
 * press/release callbacks on two matrix positions (CW = col 0, CCW = col 1),
 * letting ZMK Studio remap encoder rotation through the standard per-position
 * keymap RPC. Each detent emits one tap; rapid spinning queues additional taps
 * per direction so events are not collapsed by the HID layer.
 */

#define DT_DRV_COMPAT zmk_kscan_encoder

#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/drivers/kscan.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/sensor_event.h>
#include <zmk/sensors.h>

LOG_MODULE_REGISTER(zmk_kscan_encoder, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

enum kscan_encoder_dir {
    KSCAN_ENCODER_DIR_CW = 0,
    KSCAN_ENCODER_DIR_CCW = 1,
    KSCAN_ENCODER_DIR_COUNT,
};

struct kscan_encoder_dir_state {
    const struct device *dev;
    enum kscan_encoder_dir dir;
    uint16_t pending;
    bool pressed;
    struct k_work_delayable release_work;
};

struct kscan_encoder_data {
    kscan_callback_t callback;
    bool enabled;
    struct sensor_value remainder;
    struct kscan_encoder_dir_state dirs[KSCAN_ENCODER_DIR_COUNT];
};

struct kscan_encoder_config {
    uint8_t sensor_index;
    uint16_t triggers_per_rotation;
    uint16_t event_len_ms;
};

static void kscan_encoder_fire(const struct device *dev, enum kscan_encoder_dir dir, bool pressed) {
    struct kscan_encoder_data *data = dev->data;
    if (data->enabled && data->callback) {
        data->callback(dev, 0, (uint32_t)dir, pressed);
    }
}

static void kscan_encoder_release_handler(struct k_work *work) {
    struct k_work_delayable *dw = k_work_delayable_from_work(work);
    struct kscan_encoder_dir_state *st =
        CONTAINER_OF(dw, struct kscan_encoder_dir_state, release_work);
    const struct device *dev = st->dev;
    const struct kscan_encoder_config *cfg = dev->config;

    if (st->pressed) {
        st->pressed = false;
        kscan_encoder_fire(dev, st->dir, false);
    }

    if (st->pending > 0) {
        st->pending--;
        st->pressed = true;
        kscan_encoder_fire(dev, st->dir, true);
        k_work_reschedule(&st->release_work, K_MSEC(cfg->event_len_ms));
    }
}

static void kscan_encoder_enqueue_tap(const struct device *dev, enum kscan_encoder_dir dir) {
    struct kscan_encoder_data *data = dev->data;
    const struct kscan_encoder_config *cfg = dev->config;
    struct kscan_encoder_dir_state *st = &data->dirs[dir];

    if (!st->pressed) {
        st->pressed = true;
        kscan_encoder_fire(dev, dir, true);
        k_work_reschedule(&st->release_work, K_MSEC(cfg->event_len_ms));
    } else if (st->pending < UINT16_MAX) {
        st->pending++;
    }
}

static void kscan_encoder_process(const struct device *dev, const struct zmk_sensor_event *ev) {
    struct kscan_encoder_data *data = dev->data;
    const struct kscan_encoder_config *cfg = dev->config;

    if (ev->channel_data_size == 0) {
        return;
    }

    const struct sensor_value value = ev->channel_data[0].value;
    int triggers;

    /* Legacy EC11 path: ticks reported in val2 only when val1 == 0. Mirrors
     * the accumulator in behavior_sensor_rotate_common.c so we honor the
     * configured triggers-per-rotation rather than firing on raw degrees. */
    if (value.val1 == 0) {
        triggers = value.val2;
    } else {
        data->remainder.val1 += value.val1;
        data->remainder.val2 += value.val2;

        if (data->remainder.val2 >= 1000000 || data->remainder.val2 <= -1000000) {
            data->remainder.val1 += data->remainder.val2 / 1000000;
            data->remainder.val2 %= 1000000;
        }

        int trigger_degrees = 360 / cfg->triggers_per_rotation;
        if (trigger_degrees == 0) {
            return;
        }
        triggers = data->remainder.val1 / trigger_degrees;
        data->remainder.val1 %= trigger_degrees;
    }

    if (triggers == 0) {
        return;
    }

    enum kscan_encoder_dir dir =
        (triggers > 0) ? KSCAN_ENCODER_DIR_CW : KSCAN_ENCODER_DIR_CCW;
    int count = abs(triggers);

    LOG_DBG("sensor %d: val1=%d val2=%d -> %d %s tap(s)", cfg->sensor_index, value.val1,
            value.val2, count, dir == KSCAN_ENCODER_DIR_CW ? "CW" : "CCW");

    for (int i = 0; i < count; i++) {
        kscan_encoder_enqueue_tap(dev, dir);
    }
}

#define KSCAN_ENCODER_DEV_PTR(n) DEVICE_DT_INST_GET(n),

static const struct device *const kscan_encoder_instances[] = {
    DT_INST_FOREACH_STATUS_OKAY(KSCAN_ENCODER_DEV_PTR)
};

static int kscan_encoder_handle_sensor_event(const zmk_event_t *eh) {
    const struct zmk_sensor_event *ev = as_zmk_sensor_event(eh);
    if (!ev) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    for (size_t i = 0; i < ARRAY_SIZE(kscan_encoder_instances); i++) {
        const struct device *dev = kscan_encoder_instances[i];
        const struct kscan_encoder_config *cfg = dev->config;
        if (cfg->sensor_index == ev->sensor_index) {
            kscan_encoder_process(dev, ev);
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(kscan_encoder, kscan_encoder_handle_sensor_event);
ZMK_SUBSCRIPTION(kscan_encoder, zmk_sensor_event);

static int kscan_encoder_configure(const struct device *dev, kscan_callback_t callback) {
    struct kscan_encoder_data *data = dev->data;
    if (!callback) {
        return -EINVAL;
    }
    data->callback = callback;
    return 0;
}

static int kscan_encoder_enable_cb(const struct device *dev) {
    struct kscan_encoder_data *data = dev->data;
    data->enabled = true;
    return 0;
}

static int kscan_encoder_disable_cb(const struct device *dev) {
    struct kscan_encoder_data *data = dev->data;

    /* Flush any in-flight press so we don't leave a stuck key when our
     * consumer (typically composite kscan) drops us. */
    for (int d = 0; d < KSCAN_ENCODER_DIR_COUNT; d++) {
        struct kscan_encoder_dir_state *st = &data->dirs[d];
        k_work_cancel_delayable(&st->release_work);
        if (st->pressed && data->callback) {
            data->callback(dev, 0, (uint32_t)st->dir, false);
        }
        st->pressed = false;
        st->pending = 0;
    }

    data->enabled = false;
    return 0;
}

static int kscan_encoder_init(const struct device *dev) {
    struct kscan_encoder_data *data = dev->data;
    for (int d = 0; d < KSCAN_ENCODER_DIR_COUNT; d++) {
        data->dirs[d].dev = dev;
        data->dirs[d].dir = (enum kscan_encoder_dir)d;
        data->dirs[d].pressed = false;
        data->dirs[d].pending = 0;
        k_work_init_delayable(&data->dirs[d].release_work, kscan_encoder_release_handler);
    }
    return 0;
}

static const struct kscan_driver_api kscan_encoder_api = {
    .config = kscan_encoder_configure,
    .enable_callback = kscan_encoder_enable_cb,
    .disable_callback = kscan_encoder_disable_cb,
};

#define KSCAN_ENCODER_DEFINE(n)                                                                    \
    static struct kscan_encoder_data kscan_encoder_data_##n;                                       \
    static const struct kscan_encoder_config kscan_encoder_config_##n = {                          \
        .sensor_index = DT_INST_PROP(n, sensor_index),                                             \
        .triggers_per_rotation = DT_INST_PROP(n, triggers_per_rotation),                           \
        .event_len_ms = DT_INST_PROP(n, event_len_ms),                                             \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, kscan_encoder_init, NULL, &kscan_encoder_data_##n,                    \
                          &kscan_encoder_config_##n, POST_KERNEL,                                  \
                          CONFIG_ZMK_KSCAN_ENCODER_INIT_PRIORITY, &kscan_encoder_api);

DT_INST_FOREACH_STATUS_OKAY(KSCAN_ENCODER_DEFINE)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
