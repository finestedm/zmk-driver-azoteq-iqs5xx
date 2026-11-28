/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT azoteq_iqs5xx

#include <stdlib.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "iqs5xx.h"

LOG_MODULE_REGISTER(iqs5xx, CONFIG_INPUT_LOG_LEVEL);

/*
 * Number of I2C retry attempts and inter-attempt backoff.
 * Mirrors the Linux kernel iqs5xx driver's pattern (drivers/input/touchscreen/iqs5xx.c
 * IQS5XX_NUM_RETRIES = 10). Reason from the Linux comment: the IQS5xx chip's
 * comm-window protocol means the first I2C transaction outside an open window
 * can fail; the chip then clock-stretches/recovers and accepts the next attempt.
 * Without retry, isolated NACKs cause silent config failures (e.g. flip-x not
 * landing) on fast power cycles where the comm window timing is unfavorable.
 */
#define IQS5XX_I2C_RETRIES 10
#define IQS5XX_I2C_RETRY_BACKOFF_US 250
#define IQS5XX_RUNTIME_I2C_RETRIES 3
#define IQS5XX_RECOVERY_MAX_ATTEMPTS 8
#define IQS5XX_RECOVERY_BASE_DELAY_MS 5
#define IQS5XX_RECOVERY_MAX_DELAY_MS 640
#define IQS5XX_POINTER_BURST_SIZE 9
#define IQS5XX_ONE_FINGER_BURST_SIZE 13
#define IQS5XX_THREE_FINGER_BURST_SIZE 27
#define IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE INPUT_BTN_3
#define IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE INPUT_BTN_4
#define IQS5XX_THREE_FINGER_SWIPE_UP_CODE INPUT_BTN_5
#define IQS5XX_THREE_FINGER_SWIPE_DOWN_CODE INPUT_BTN_6

static int iqs5xx_i2c_write_with_retry(const struct device *dev,
                                       const uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    int ret;
    for (int i = 0; i < IQS5XX_I2C_RETRIES; i++) {
        ret = i2c_write_dt(&config->i2c, buf, len);
        if (ret == 0) {
            return 0;
        }
        k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
    }
    return ret;
}

static int iqs5xx_i2c_write_read_with_retry(const struct device *dev,
                                            const uint8_t *tx_buf, size_t tx_len,
                                            uint8_t *rx_buf, size_t rx_len) {
    const struct iqs5xx_config *config = dev->config;
    int ret;
    for (int i = 0; i < IQS5XX_I2C_RETRIES; i++) {
        ret = i2c_write_read_dt(&config->i2c, tx_buf, tx_len, rx_buf, rx_len);
        if (ret == 0) {
            return 0;
        }
        k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
    }
    return ret;
}

/* Setup-time reads can tolerate the longer retry window used by writes. */
static int iqs5xx_read_reg16(const struct device *dev, uint16_t reg, uint16_t *val) {
    uint8_t buf[2];
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret;

    ret = iqs5xx_i2c_write_read_with_retry(dev, reg_buf, sizeof(reg_buf), buf, sizeof(buf));
    if (ret < 0) {
        return ret;
    }

    *val = (buf[0] << 8) | buf[1];
    return 0;
}

static int iqs5xx_read_reg8(const struct device *dev, uint16_t reg, uint8_t *val) {
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return iqs5xx_i2c_write_read_with_retry(dev, reg_buf, sizeof(reg_buf), val, 1);
}

/*
 * Burst read N bytes starting at `reg`. The IQS5xx auto-increments the
 * register address within a comm window, so a single i2c_write_read_dt
 * pulls a contiguous block. Used in the work handler to read all per-event
 * status + relative-coordinate registers in one transaction instead of 6
 * separate reads — cuts I2C-on-the-wire time substantially and, more
 * importantly, eliminates per-transaction START/RESTART overhead. Less
 * time spent in the work handler = fewer coalesced/missed RDY events =
 * smoother tracking. The datasheet requires a repeated address phase after
 * a low-power NACK, so runtime reads use a small bounded retry budget rather
 * than waiting up to one full LP2 scan period for another RDY edge.
 */
static int iqs5xx_read_burst(const struct device *dev, uint16_t reg, uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret = -EIO;

    for (int i = 0; i < IQS5XX_RUNTIME_I2C_RETRIES; i++) {
        ret = i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, len);
        if (ret == 0) {
            return 0;
        }
        if (i + 1 < IQS5XX_RUNTIME_I2C_RETRIES) {
            k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
        }
    }

    return ret;
}

/*
 * Writes DO use retry. Setup_device writes happen once at init and the
 * comm-window-timing-NACK they may hit benefits from a few retries to
 * survive a transient closed window. The wasted time on failure is
 * absorbed in the one-time init path, not the runtime hot loop.
 */
static int iqs5xx_write_reg16(const struct device *dev, uint16_t reg, uint16_t val) {
    uint8_t buf[4] = {reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};

    return iqs5xx_i2c_write_with_retry(dev, buf, sizeof(buf));
}

static int iqs5xx_write_reg8(const struct device *dev, uint16_t reg, uint8_t val) {
    uint8_t buf[3] = {reg >> 8, reg & 0xFF, val};

    return iqs5xx_i2c_write_with_retry(dev, buf, sizeof(buf));
}

static int iqs5xx_end_comm_window(const struct device *dev) {
    /* End-comm window deliberately NACKs by chip-protocol design — don't
     * retry, just send once. Driver callers ignore the return value. */
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {IQS5XX_END_COMM_WINDOW >> 8, IQS5XX_END_COMM_WINDOW & 0xFF, 0x00};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static bool iqs5xx_drag_active(const struct iqs5xx_data *data) {
    return data->active_hold || data->tap_drag_active;
}

static void iqs5xx_set_button(struct iqs5xx_data *data, uint16_t code, bool pressed) {
    uint8_t bit = BIT(code - INPUT_BTN_0);
    bool currently_pressed = (data->buttons_pressed & bit) != 0;

    if (pressed == currently_pressed) {
        return;
    }

    input_report_key(data->dev, code, pressed ? 1 : 0, true, K_FOREVER);
    if (pressed) {
        data->buttons_pressed |= bit;
    } else {
        data->buttons_pressed &= ~bit;
    }
}

static void iqs5xx_reset_low_speed_remainders(struct iqs5xx_data *data) {
    data->low_speed_x_remainder = 0;
    data->low_speed_y_remainder = 0;
}

static int16_t iqs5xx_scale_pointer_axis(int16_t delta, uint16_t gain_percent,
                                         int16_t *remainder) {
    int32_t numerator = (int32_t)delta * gain_percent + *remainder;
    int32_t scaled = numerator / 100;

    if (scaled > 32767) {
        *remainder = 0;
        return 32767;
    }
    if (scaled < -32768) {
        *remainder = 0;
        return -32768;
    }

    *remainder = numerator % 100;
    return (int16_t)scaled;
}

static void iqs5xx_apply_low_speed_gain(struct iqs5xx_data *data, int16_t *rel_x,
                                        int16_t *rel_y) {
    const struct iqs5xx_config *config = data->dev->config;
    uint16_t abs_x = *rel_x < 0 ? (uint16_t)(-(int32_t)*rel_x) : (uint16_t)*rel_x;
    uint16_t abs_y = *rel_y < 0 ? (uint16_t)(-(int32_t)*rel_y) : (uint16_t)*rel_y;
    uint16_t speed = MAX(abs_x, abs_y);

    if (config->low_speed_gain_percent <= 100 || config->low_speed_threshold == 0 ||
        speed == 0 || speed > config->low_speed_threshold) {
        iqs5xx_reset_low_speed_remainders(data);
        return;
    }

    uint16_t gain_percent = config->low_speed_gain_percent;
    if (config->low_speed_threshold > 1) {
        gain_percent = 100 +
                       ((uint32_t)(config->low_speed_gain_percent - 100) *
                        (config->low_speed_threshold - speed)) /
                           (config->low_speed_threshold - 1);
    }

    if (gain_percent <= 100) {
        iqs5xx_reset_low_speed_remainders(data);
        return;
    }

    *rel_x = iqs5xx_scale_pointer_axis(*rel_x, gain_percent,
                                       &data->low_speed_x_remainder);
    *rel_y = iqs5xx_scale_pointer_axis(*rel_y, gain_percent,
                                       &data->low_speed_y_remainder);
}

static int iqs5xx_configure_low_power(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    int ret;

    if (!config->low_power) {
        return 0;
    }

    ret = iqs5xx_write_reg16(dev, IQS5XX_REPORT_RATE_LP1,
                             config->low_power_lp1_report_rate_ms);
    if (ret < 0) {
        LOG_ERR("Failed to set LP1 report rate: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg16(dev, IQS5XX_REPORT_RATE_LP2,
                             config->low_power_lp2_report_rate_ms);
    if (ret < 0) {
        LOG_ERR("Failed to set LP2 report rate: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_TIMEOUT_IDLE,
                            config->low_power_idle_timeout_s);
    if (ret < 0) {
        LOG_ERR("Failed to set idle-to-LP1 timeout: %d", ret);
        return ret;
    }

    /* The controller stores this timeout in 20-second units. Zero in the
     * devicetree means that LP2 is disabled; register value 255 means never. */
    uint16_t lp1_timeout_units = config->low_power_lp1_timeout_s == 0
                                     ? 255
                                     : MIN(DIV_ROUND_UP(config->low_power_lp1_timeout_s, 20), 254);
    ret = iqs5xx_write_reg8(dev, IQS5XX_TIMEOUT_LP1, (uint8_t)lp1_timeout_units);
    if (ret < 0) {
        LOG_ERR("Failed to set LP1-to-LP2 timeout: %d", ret);
        return ret;
    }

    return 0;
}

static void iqs5xx_cancel_edge_motion(struct iqs5xx_data *data) {
    data->edge_motion_pending = false;
    data->edge_motion_dir_x = 0;
    data->edge_motion_dir_y = 0;
    k_work_cancel_delayable(&data->edge_motion_work);
}

static void iqs5xx_edge_motion_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, edge_motion_work);
    const struct iqs5xx_config *config = data->dev->config;

    if (!data->edge_motion_pending || !iqs5xx_drag_active(data) || data->finger_count != 1 ||
        (data->edge_motion_dir_x == 0 && data->edge_motion_dir_y == 0)) {
        iqs5xx_cancel_edge_motion(data);
        return;
    }

    int64_t ramp_elapsed = k_uptime_get() - data->edge_motion_started_at -
                           config->edge_motion_delay_ms;
    if (ramp_elapsed < 0) {
        ramp_elapsed = 0;
    }

    uint16_t step = config->edge_motion_min_step;
    if (config->edge_motion_ramp_ms > 0 &&
        config->edge_motion_max_step > config->edge_motion_min_step) {
        if (ramp_elapsed >= config->edge_motion_ramp_ms) {
            step = config->edge_motion_max_step;
        } else {
            step += ((uint32_t)(config->edge_motion_max_step -
                                config->edge_motion_min_step) *
                     ramp_elapsed) /
                    config->edge_motion_ramp_ms;
        }
    }

    int16_t rel_x = data->edge_motion_dir_x * step;
    int16_t rel_y = data->edge_motion_dir_y * step;
    if (rel_x != 0 && rel_y != 0) {
        input_report_rel(data->dev, INPUT_REL_X, rel_x, false, K_FOREVER);
        input_report_rel(data->dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
    } else if (rel_x != 0) {
        input_report_rel(data->dev, INPUT_REL_X, rel_x, true, K_FOREVER);
    } else {
        input_report_rel(data->dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
    }

    uint16_t interval_ms = MAX(config->edge_motion_interval_ms, 1);
    k_work_schedule(&data->edge_motion_work, K_MSEC(interval_ms));
}

static bool iqs5xx_in_low_edge(uint16_t position, uint16_t resolution, uint16_t margin) {
    return resolution > 0 && position <= margin;
}

static bool iqs5xx_in_high_edge(uint16_t position, uint16_t resolution, uint16_t margin) {
    return resolution > 0 && position >= resolution - margin;
}

static void iqs5xx_update_edge_motion(struct iqs5xx_data *data, int16_t rel_x, int16_t rel_y,
                                      uint16_t abs_x, uint16_t abs_y) {
    const struct iqs5xx_config *config = data->dev->config;

    if (!config->edge_motion || !iqs5xx_drag_active(data) || data->finger_count != 1 ||
        data->x_resolution == 0 || data->y_resolution == 0) {
        iqs5xx_cancel_edge_motion(data);
        return;
    }

    uint8_t margin_percent = MIN(config->edge_motion_margin_percent, 49);
    uint16_t margin_x = MAX(((uint32_t)data->x_resolution * margin_percent) / 100, 1);
    uint16_t margin_y = MAX(((uint32_t)data->y_resolution * margin_percent) / 100, 1);
    int8_t dir_x = data->edge_motion_dir_x;
    int8_t dir_y = data->edge_motion_dir_y;

    if (rel_x < 0) {
        dir_x = iqs5xx_in_low_edge(abs_x, data->x_resolution, margin_x) ? -1 : 0;
    } else if (rel_x > 0) {
        dir_x = iqs5xx_in_high_edge(abs_x, data->x_resolution, margin_x) ? 1 : 0;
    } else if ((dir_x < 0 && !iqs5xx_in_low_edge(abs_x, data->x_resolution, margin_x)) ||
               (dir_x > 0 && !iqs5xx_in_high_edge(abs_x, data->x_resolution, margin_x))) {
        dir_x = 0;
    }

    if (rel_y < 0) {
        dir_y = iqs5xx_in_low_edge(abs_y, data->y_resolution, margin_y) ? -1 : 0;
    } else if (rel_y > 0) {
        dir_y = iqs5xx_in_high_edge(abs_y, data->y_resolution, margin_y) ? 1 : 0;
    } else if ((dir_y < 0 && !iqs5xx_in_low_edge(abs_y, data->y_resolution, margin_y)) ||
               (dir_y > 0 && !iqs5xx_in_high_edge(abs_y, data->y_resolution, margin_y))) {
        dir_y = 0;
    }

    if (dir_x == 0 && dir_y == 0) {
        iqs5xx_cancel_edge_motion(data);
        return;
    }

    data->edge_motion_dir_x = dir_x;
    data->edge_motion_dir_y = dir_y;
    if (!data->edge_motion_pending) {
        data->edge_motion_pending = true;
        data->edge_motion_started_at = k_uptime_get();
        k_work_schedule(&data->edge_motion_work, K_MSEC(config->edge_motion_delay_ms));
    }
}

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    // TODO: This loop should only deactivate one button.
    // Log a warning when that is not the case.
    for (int i = 0; i < 3; i++) {
        if (i == 0 && iqs5xx_drag_active(data)) {
            continue;
        }
        LOG_INF("Releasing synthetic button");
        iqs5xx_set_button(data, INPUT_BTN_0 + i, false);
    }
}

static void iqs5xx_release_all_buttons(struct iqs5xx_data *data) {
    k_work_cancel_delayable(&data->button_release_work);
    iqs5xx_cancel_edge_motion(data);

    for (int i = 0; i < 3; i++) {
        bool pressed = (data->buttons_pressed & BIT(i)) != 0 ||
                       (i == 0 && iqs5xx_drag_active(data));
        if (pressed) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
        }
    }

    data->buttons_pressed = 0;
    data->active_hold = false;
    data->tap_drag_armed = false;
    data->tap_drag_active = false;
}

static void iqs5xx_reset_runtime_state(struct iqs5xx_data *data) {
    iqs5xx_release_all_buttons(data);
    data->finger_count = 0;
    data->three_finger_session_active = false;
    data->three_finger_swipe_triggered = false;
    data->scroll_x_acc = 0;
    data->scroll_y_acc = 0;
    iqs5xx_reset_low_speed_remainders(data);
}

static void iqs5xx_schedule_recovery(struct iqs5xx_data *data) {
    if (data->recovery_attempts >= IQS5XX_RECOVERY_MAX_ATTEMPTS) {
        LOG_ERR("IQS5xx recovery exhausted after %u attempts", data->recovery_attempts);
        return;
    }

    uint32_t delay_ms = IQS5XX_RECOVERY_BASE_DELAY_MS << data->recovery_attempts;
    delay_ms = MIN(delay_ms, IQS5XX_RECOVERY_MAX_DELAY_MS);
    data->recovery_attempts++;
    k_work_reschedule(&data->recovery_work, K_MSEC(delay_ms));
}

static void iqs5xx_recovery_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, recovery_work);

    /* A forced read is permitted while RDY is low. The bounded burst-read
     * retry handles the first low-power NACK required by the chip protocol. */
    k_work_submit(&data->work);
}

static uint16_t iqs5xx_three_finger_centroid(const uint16_t positions[3]) {
    return ((uint32_t)positions[0] + positions[1] + positions[2]) / 3;
}

static bool iqs5xx_handle_three_finger_swipe(struct iqs5xx_data *data, uint8_t num_fingers,
                                             const uint16_t finger_x[3],
                                             const uint16_t finger_y[3]) {
    const struct iqs5xx_config *config = data->dev->config;

    if (!config->three_finger_swipe) {
        return false;
    }

    if (data->three_finger_session_active) {
        if (num_fingers == 0) {
            data->three_finger_session_active = false;
            data->three_finger_swipe_triggered = false;
            return true;
        }
        if (num_fingers != 3) {
            return true;
        }
    } else {
        if (num_fingers != 3 || data->x_resolution == 0 || data->y_resolution == 0) {
            return false;
        }

        data->three_finger_session_active = true;
        data->three_finger_swipe_triggered = false;
        data->three_finger_start_x = iqs5xx_three_finger_centroid(finger_x);
        data->three_finger_start_y = iqs5xx_three_finger_centroid(finger_y);
        return true;
    }

    if (data->three_finger_swipe_triggered) {
        return true;
    }

    int32_t delta_x = (int32_t)iqs5xx_three_finger_centroid(finger_x) -
                      data->three_finger_start_x;
    int32_t delta_y = (int32_t)iqs5xx_three_finger_centroid(finger_y) -
                      data->three_finger_start_y;
    if (config->three_finger_swipe_invert_x) {
        delta_x = -delta_x;
    }
    if (config->three_finger_swipe_invert_y) {
        delta_y = -delta_y;
    }

    uint32_t abs_delta_x = delta_x < 0 ? (uint32_t)-delta_x : (uint32_t)delta_x;
    uint32_t abs_delta_y = delta_y < 0 ? (uint32_t)-delta_y : (uint32_t)delta_y;
    uint8_t threshold_percent = config->three_finger_swipe_threshold_percent;
    if (threshold_percent < 1) {
        threshold_percent = 1;
    } else if (threshold_percent > 50) {
        threshold_percent = 50;
    }

    uint16_t threshold_x = ((uint32_t)data->x_resolution * threshold_percent) / 100;
    uint16_t threshold_y = ((uint32_t)data->y_resolution * threshold_percent) / 100;
    if (threshold_x == 0) {
        threshold_x = 1;
    }
    if (threshold_y == 0) {
        threshold_y = 1;
    }

    /* Select one clearly dominant axis. Diagonal or short movement stays in
     * the same contact session without emitting an ambiguous gesture. */
    bool horizontal = abs_delta_x >= threshold_x && abs_delta_x * 2 >= abs_delta_y * 3;
    bool vertical = abs_delta_y >= threshold_y && abs_delta_y * 2 >= abs_delta_x * 3;
    if (!horizontal && !vertical) {
        return true;
    }

    uint16_t code;
    if (horizontal) {
        code = delta_x < 0 ? IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE
                           : IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE;
    } else {
        code = delta_y < 0 ? IQS5XX_THREE_FINGER_SWIPE_UP_CODE
                           : IQS5XX_THREE_FINGER_SWIPE_DOWN_CODE;
    }
    input_report_key(data->dev, code, 1, true, K_FOREVER);
    input_report_key(data->dev, code, 0, true, K_FOREVER);
    data->three_finger_swipe_triggered = true;
    return true;
}

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t sys_info_0, sys_info_1, gesture_events_0, gesture_events_1;
    uint8_t num_fingers;
    int16_t rel_x, rel_y;
    uint16_t finger_x[3] = {0};
    uint16_t finger_y[3] = {0};
    int ret;
    bool recovery_needed = false;

    /*
     * The normal path preserves AllieCat's 9-byte burst through REL_Y.
     * Three-finger swipe extends the same transaction to 27 bytes through
     * finger 3 Y. Chip auto-increments the register pointer. The prefix is:
     *
     *   buf[0] 0x000D GESTURE_EVENTS_0
     *   buf[1] 0x000E GESTURE_EVENTS_1
     *   buf[2] 0x000F SYSTEM_INFO_0
     *   buf[3] 0x0010 SYSTEM_INFO_1
     *   buf[4] 0x0011 NUM_FINGERS
     *   buf[5] 0x0012 REL_X high byte
     *   buf[6] 0x0013 REL_X low byte
     *   buf[7] 0x0014 REL_Y high byte
     *   buf[8] 0x0015 REL_Y low byte
     *
     * Replaces 6 separate i2c_write_read_dt calls. Saves ~5 START/RESTART
     * overheads per RDY cycle and shortens time-in-work-handler — the
     * direct cause of coalesced/missed RDY events that show up as jittery
     * tracking and "straight line" gaps where multiple samples were lost.
     *
     * SHOW_RESET is checked AFTER the burst so we still get a clean ack
     * path on chip-reset signaling — buf contents are nonsense in that
     * state but we just discard them and ack.
     */
    uint8_t buf[IQS5XX_THREE_FINGER_BURST_SIZE];
    size_t burst_size = config->three_finger_swipe
                            ? IQS5XX_THREE_FINGER_BURST_SIZE
                            : (config->edge_motion ? IQS5XX_ONE_FINGER_BURST_SIZE
                                                   : IQS5XX_POINTER_BURST_SIZE);
    ret = iqs5xx_read_burst(dev, IQS5XX_GESTURE_EVENTS_0, buf, burst_size);
    if (ret < 0) {
        LOG_WRN("Failed burst read after low-power retries: %d", ret);
        iqs5xx_reset_runtime_state(data);
        data->awaiting_neutral = true;
        recovery_needed = true;
        goto end_comm;
    }
    data->recovery_attempts = 0;
    k_work_cancel_delayable(&data->recovery_work);
    gesture_events_0 = buf[0];
    gesture_events_1 = buf[1];
    sys_info_0 = buf[2];
    sys_info_1 = buf[3];
    num_fingers = buf[4];
    rel_x = (int16_t)((buf[5] << 8) | buf[6]);
    rel_y = (int16_t)((buf[7] << 8) | buf[8]);
    if (config->three_finger_swipe || config->edge_motion) {
        /* Each finger occupies seven bytes: X, Y, strength, and area. */
        finger_x[0] = (uint16_t)((buf[9] << 8) | buf[10]);
        finger_y[0] = (uint16_t)((buf[11] << 8) | buf[12]);
    }
    if (config->three_finger_swipe) {
        finger_x[1] = (uint16_t)((buf[16] << 8) | buf[17]);
        finger_y[1] = (uint16_t)((buf[18] << 8) | buf[19]);
        finger_x[2] = (uint16_t)((buf[23] << 8) | buf[24]);
        finger_y[2] = (uint16_t)((buf[25] << 8) | buf[26]);
    }

    if (sys_info_0 & IQS5XX_SHOW_RESET) {
        LOG_INF("Device reset detected, sending ACK_RESET");
        iqs5xx_reset_runtime_state(data);
        data->awaiting_neutral = true;
        iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        recovery_needed = true;
        goto end_comm;
    }

    uint8_t previous_finger_count = data->finger_count;
    data->finger_count = num_fingers;
    if (data->awaiting_neutral) {
        /* Never inherit a latched contact or gesture from the controller
         * across an nRF deep-sleep reboot. Arm input only after a clean
         * zero-contact frame has been observed. */
        iqs5xx_reset_runtime_state(data);
        if (num_fingers == 0) {
            data->awaiting_neutral = false;
        }
        goto end_comm;
    }

    if (num_fingers != 1) {
        iqs5xx_cancel_edge_motion(data);
    }

    bool finger_down = previous_finger_count == 0 && num_fingers == 1;
    bool finger_up = previous_finger_count > 0 && num_fingers == 0;

    /*
     * RR_MISSED is the chip's own "I had a sample ready but the host
     * didn't read in time" indicator. Log when it fires so we can see if
     * tracking jank correlates with chip-side drops vs MCU-side stalls.
     * Should be rare in steady state; non-rare = report rate too high
     * for the I2C+work-queue path or BLE backpressure.
     */
    if (sys_info_1 & IQS5XX_RR_MISSED) {
        LOG_WRN("Chip reports RR_MISSED — sample dropped");
    }

    if (iqs5xx_handle_three_finger_swipe(data, num_fingers, finger_x, finger_y)) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        iqs5xx_release_all_buttons(data);
        goto end_comm;
    }

    bool tp_movement = (sys_info_1 & IQS5XX_TP_MOVEMENT) != 0;
    bool scroll = (gesture_events_1 & IQS5XX_SCROLL) != 0;
    bool ended_tap_drag = false;
    int64_t now = k_uptime_get();

    if (data->tap_drag_armed && now > data->tap_drag_deadline) {
        data->tap_drag_armed = false;
    }

    if (data->tap_drag_active && (finger_up || num_fingers != 1 || scroll)) {
        data->tap_drag_active = false;
        ended_tap_drag = true;
        iqs5xx_cancel_edge_motion(data);
        if (!data->active_hold) {
            iqs5xx_set_button(data, LEFT_BUTTON_CODE, false);
        }
    }

    if (config->tap_drag && finger_down && data->tap_drag_armed &&
        now <= data->tap_drag_deadline) {
        data->tap_drag_armed = false;
        k_work_cancel_delayable(&data->button_release_work);

        /* Complete the first tap's up transition before holding the second
         * contact as a drag. */
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, false);
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, true);
        data->tap_drag_active = true;
    }

    if (!scroll) {
        // Clear accumulators if we're not actively scrolling.
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
    }

    bool hold_became_active = (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) &&
                              !data->active_hold && !data->tap_drag_active;
    bool hold_released = !(gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && data->active_hold;

    /* rel_x/rel_y already pulled in the burst read above. */

    // Handle movement and gestures.
    //
    // Each one of these branches needs to send the last report it makes as
    // sync to ensure that the input subsystem processes things in order.
    if (hold_became_active) {
        LOG_INF("Hold became active");
        data->tap_drag_armed = false;
        k_work_cancel_delayable(&data->button_release_work);
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, true);
        data->active_hold = true;
    } else if (hold_released) {
        LOG_INF("Hold became inactive");
        data->active_hold = false;
        iqs5xx_cancel_edge_motion(data);
        if (!data->tap_drag_active) {
            iqs5xx_set_button(data, LEFT_BUTTON_CODE, false);
        }
    }

    if ((gesture_events_0 & IQS5XX_SINGLE_TAP) && !ended_tap_drag &&
        !iqs5xx_drag_active(data)) {
        k_work_cancel_delayable(&data->button_release_work);
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, true);
        k_work_schedule(&data->button_release_work, K_MSEC(100));

        if (config->tap_drag) {
            data->tap_drag_armed = true;
            data->tap_drag_deadline = now + config->tap_drag_timeout_ms;
        }
    } else if (gesture_events_1 & IQS5XX_TWO_FINGER_TAP) {
        data->tap_drag_armed = false;
        k_work_cancel_delayable(&data->button_release_work);
        iqs5xx_set_button(data, RIGHT_BUTTON_CODE, true);
        k_work_schedule(&data->button_release_work, K_MSEC(100));
    }

    if (scroll) {
        iqs5xx_reset_low_speed_remainders(data);
        // TODO: Expose this divisor.
        int16_t scroll_div = 32;

        // Only one scrolling direction is valid at a time.
        // End the communication right after reporting the movement.
        if (rel_x != 0) {
            // By default the x axis is already "natural".
            if (!config->natural_scroll_x) {
                rel_x *= -1;
            }
            data->scroll_x_acc += rel_x;
            if (abs(data->scroll_x_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_HWHEEL, data->scroll_x_acc / scroll_div, true,
                                K_FOREVER);
                data->scroll_x_acc %= scroll_div;
            }
            goto update_edge_motion;
        }
        if (rel_y != 0) {
            if (config->natural_scroll_y) {
                rel_y *= -1;
            }
            data->scroll_y_acc += rel_y;
            if (abs(data->scroll_y_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_WHEEL, data->scroll_y_acc / scroll_div, true,
                                 K_FOREVER);
                data->scroll_y_acc %= scroll_div;
            }

            goto update_edge_motion;
        }
    } else if (tp_movement) {
        iqs5xx_apply_low_speed_gain(data, &rel_x, &rel_y);
        if (rel_x != 0 || rel_y != 0) {
            input_report_rel(dev, INPUT_REL_X, rel_x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
        }
    }

update_edge_motion:
    iqs5xx_update_edge_motion(data, rel_x, rel_y, finger_x[0], finger_y[0]);

end_comm:
    // End communication window.
    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        /* Some controllers report the protocol's final NACK through the I2C
         * API. Only recover when RDY is still asserted after the command. */
        k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
        int rdy = gpio_pin_get_dt(&config->rdy_gpio);
        if (rdy > 0) {
            LOG_WRN("RDY remained asserted after end-communication: %d", ret);
            recovery_needed = true;
        }
    }

    if (recovery_needed) {
        iqs5xx_schedule_recovery(data);
    }
}

static void iqs5xx_rdy_handler(const struct device *port, struct gpio_callback *cb,
                               gpio_port_pins_t pins) {
    struct iqs5xx_data *data = CONTAINER_OF(cb, struct iqs5xx_data, rdy_cb);

    k_work_submit(&data->work);
}

static int iqs5xx_setup_device(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    // ACK any pending reset signal first.
    //
    // After the NRST drive in iqs5xx_init (or any chip-side reset event),
    // the chip raises SHOW_RESET (bit 7 of SYS_INFO_0) and continues
    // firing RDY interrupts until the host acknowledges the reset by
    // writing ACK_RESET (bit 7 of SYSTEM_CONTROL_0 / register 0x0431).
    // Without this ack, the chip floods RDY events at high rate, the
    // work queue saturates, and BLE split forwarding starves — whole
    // keyboard appears to lock up. stelmakhdigital's TPS43 driver does
    // this handshake; AYM1607 had the ack write only inside the work
    // handler AFTER several register reads, so any read NACK skipped
    // it. We do it unconditionally first thing here. If chip wasn't
    // actually reset, the write is harmless (datasheet says ACK_RESET
    // bit is self-clearing).
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
    if (ret < 0) {
        LOG_ERR("Failed to ACK_RESET at setup: %d", ret);
        return ret;
    }
    k_msleep(10);

    // Clear SETUP_COMPLETE before any other config writes.
    //
    // The IQS5xx series treats register writes as advisory once SETUP_COMPLETE
    // is set: the chip continues using whatever configuration was active when
    // the bit was set, ignoring subsequent writes. On a fast power-cycle (e.g.
    // brief USB unplug/replug, MCU reset without full chip POR) the chip can
    // wake with SETUP_COMPLETE retained from the previous session. Without
    // clearing it first, any config writes done here — including XY_CONFIG_0
    // (flip-x/flip-y/switch-xy) — silently no-op on the chip. Result: cursor
    // axes can come up wrong despite firmware being correct, and only a long
    // (10s+) full power cycle restores expected behavior.
    //
    // Writing 0 to SYSTEM_CONFIG_0 first guarantees the chip is in
    // configuration mode regardless of prior state. ~10ms settle gives the
    // chip time to acknowledge the mode change before subsequent writes.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, 0);
    if (ret < 0) {
        LOG_ERR("Failed to clear SETUP_COMPLETE: %d", ret);
        return ret;
    }
    k_msleep(10);

    // Enable event mode and trackpad events.
    uint8_t event_config = IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT | IQS5XX_GESTURE_EVENT;
    if (config->low_power) {
        /* Proximity wakes the controller from LP1/LP2 before a full touch or
         * movement report is available. Keep it as an event source so RDY
         * also wakes the host-side work path promptly. */
        event_config |= IQS5XX_PROX_EVENT;
    }
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1, event_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure event mode: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_BOTTOM_BETA, config->bottom_beta);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom beta: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_STATIONARY_THRESH, config->stationary_threshold);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom stationary threshold: %d", ret);
        return ret;
    }

    /* Active-mode report rate. Skipped when 0 to preserve chip default. */
    if (config->report_rate_active_ms > 0) {
        ret = iqs5xx_write_reg16(dev, IQS5XX_REPORT_RATE_ACTIVE, config->report_rate_active_ms);
        if (ret < 0) {
            LOG_ERR("Failed to set active report rate: %d", ret);
            return ret;
        }
    }

    ret = iqs5xx_configure_low_power(dev);
    if (ret < 0) {
        return ret;
    }

    // TODO: Expose these through dts bindings.
    // Set filter settings with:
    // - IIR filter enabled
    // - MAV filter enabled
    // - IIR select disabled (dynamic IIR)
    // - ALP count filter enabled
    ret = iqs5xx_write_reg8(dev, IQS5XX_FILTER_SETTINGS,
                            IQS5XX_IIR_FILTER | IQS5XX_MAV_FILTER | IQS5XX_ALP_COUNT_FILTER);
    if (ret < 0) {
        LOG_ERR("Failed to configure filter settings: %d", ret);
        return ret;
    }

    uint8_t single_finger_gestures = 0;
    single_finger_gestures |= config->one_finger_tap ? IQS5XX_SINGLE_TAP : 0;
    single_finger_gestures |= config->press_and_hold ? IQS5XX_PRESS_AND_HOLD : 0;
    // Configure single finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SINGLE_FINGER_GESTURES_CONF, single_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure single finger gestures: %d", ret);
        return ret;
    }

    // Configure the hold time for the press and hold gesture.
    ret = iqs5xx_write_reg16(dev, IQS5XX_HOLD_TIME, config->press_and_hold_time);
    if (ret < 0) {
        LOG_ERR("Failed to configure the hold time: %d", ret);
        return ret;
    }

    uint8_t two_finger_gestures = 0;
    two_finger_gestures |= config->two_finger_tap ? IQS5XX_TWO_FINGER_TAP : 0;
    two_finger_gestures |= config->scroll ? IQS5XX_SCROLL : 0;
    // Configure multi finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_MULTI_FINGER_GESTURES_CONF, two_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure multi finger gestures: %d", ret);
        return ret;
    }

    if (config->three_finger_swipe || config->edge_motion) {
        ret = iqs5xx_read_reg16(dev, IQS5XX_X_RESOLUTION, &data->x_resolution);
        if (ret < 0) {
            LOG_ERR("Failed to read X resolution for coordinate features: %d", ret);
            return ret;
        }

        ret = iqs5xx_read_reg16(dev, IQS5XX_Y_RESOLUTION, &data->y_resolution);
        if (ret < 0) {
            LOG_ERR("Failed to read Y resolution for coordinate features: %d", ret);
            return ret;
        }
    }

    if (config->three_finger_swipe) {
        ret = iqs5xx_write_reg8(dev, IQS5XX_MAX_MULTITOUCHES, 3);
        if (ret < 0) {
            LOG_ERR("Failed to enable three simultaneous touches: %d", ret);
            return ret;
        }
    }

    // Configure axes.
    uint8_t xy_config = 0;
    xy_config |= config->flip_x ? IQS5XX_FLIP_X : 0;
    xy_config |= config->flip_y ? IQS5XX_FLIP_Y : 0;
    xy_config |= config->switch_xy ? IQS5XX_SWITCH_XY_AXIS : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_XY_CONFIG_0, xy_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure axes: %d", ret);
        return ret;
    }

    // Configure system settings.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, IQS5XX_SETUP_COMPLETE | IQS5XX_WDT);
    if (ret < 0) {
        LOG_ERR("Failed to configure system: %d", ret);
        return ret;
    }

    // End communication window.
    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        LOG_ERR("Failed to end comm window during initialization: %d", ret);
        return ret;
    }

    return 0;
}

static int iqs5xx_init(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    if (!i2c_is_ready_dt(&config->i2c)) {
        LOG_ERR("I2C device not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, iqs5xx_work_handler);
    k_work_init_delayable(&data->recovery_work, iqs5xx_recovery_work_handler);
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);
    k_work_init_delayable(&data->edge_motion_work, iqs5xx_edge_motion_work_handler);
    data->awaiting_neutral = true;
    data->recovery_attempts = 0;

    // Configure reset GPIO if available.
    if (config->reset_gpio.port) {
        if (!gpio_is_ready_dt(&config->reset_gpio)) {
            LOG_ERR("Reset GPIO not ready");
            return -ENODEV;
        }

        ret = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_ACTIVE);
        if (ret < 0) {
            LOG_ERR("Failed to configure reset GPIO: %d", ret);
            return ret;
        }

        // Reset the device.
        // Hold NRST asserted for 10ms (datasheet specifies >=150us; 10ms is
        // generous and matches stelmakhdigital's TPS43 driver).
        // Then release and wait 250ms for the chip's internal ATI calibration
        // to complete. The IQS572 datasheet specifies ATI takes ~150ms in
        // worst case; the previous 10ms wait was below this and caused
        // setup_device writes to fire during the chip's ATI window where
        // they could be NACKed silently. With the I2C retry helpers above,
        // shorter waits would also work, but a generous wait avoids
        // burning retry attempts during the deterministic ATI period.
        gpio_pin_set_dt(&config->reset_gpio, 1);
        k_msleep(10);
        gpio_pin_set_dt(&config->reset_gpio, 0);
        k_msleep(250);
    }

    // Configure RDY GPIO.
    if (!gpio_is_ready_dt(&config->rdy_gpio)) {
        LOG_ERR("RDY GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->rdy_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY GPIO: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->rdy_cb, iqs5xx_rdy_handler, BIT(config->rdy_gpio.pin));
    ret = gpio_add_callback(config->rdy_gpio.port, &data->rdy_cb);
    if (ret < 0) {
        LOG_ERR("Failed to add RDY callback: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&config->rdy_gpio, GPIO_INT_EDGE_RISING);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY interrupt: %d", ret);
        return ret;
    }

    // Wait for device to be ready.
    k_msleep(100);

    // Setup device configuration.
    ret = iqs5xx_setup_device(dev);
    if (ret < 0) {
        LOG_ERR("Failed to setup device: %d", ret);
        return ret;
    }

    data->initialized = true;
    iqs5xx_schedule_recovery(data);
    LOG_INF("IQS5xx trackpad initialized");

    return 0;
}

// Replace CONFIG_INPUT_INIT_PRIORITY with the azoteq specific value.
#define IQS5XX_INIT(n)                                                                             \
    static struct iqs5xx_data iqs5xx_data_##n;                                                     \
    static const struct iqs5xx_config iqs5xx_config_##n = {                                        \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
        .rdy_gpio = GPIO_DT_SPEC_INST_GET(n, rdy_gpios),                                           \
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                               \
        .one_finger_tap = DT_INST_PROP(n, one_finger_tap),                                         \
        .press_and_hold = DT_INST_PROP(n, press_and_hold),                                         \
        .tap_drag = DT_INST_PROP(n, tap_drag),                                                     \
        .two_finger_tap = DT_INST_PROP(n, two_finger_tap),                                         \
        .three_finger_swipe = DT_INST_PROP(n, three_finger_swipe),                                 \
        .three_finger_swipe_invert_x = DT_INST_PROP(n, three_finger_swipe_invert_x),               \
        .three_finger_swipe_invert_y = DT_INST_PROP(n, three_finger_swipe_invert_y),               \
        .three_finger_swipe_threshold_percent =                                                    \
            DT_INST_PROP_OR(n, three_finger_swipe_threshold_percent, 18),                          \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .tap_drag_timeout_ms = DT_INST_PROP_OR(n, tap_drag_timeout_ms, 300),                       \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
        .report_rate_active_ms = DT_INST_PROP_OR(n, report_rate_active_ms, 10),                    \
        .low_speed_gain_percent = DT_INST_PROP_OR(n, low_speed_gain_percent, 100),                 \
        .low_speed_threshold = DT_INST_PROP_OR(n, low_speed_threshold, 6),                         \
        .low_power = DT_INST_PROP(n, low_power),                                                   \
        .low_power_idle_timeout_s = DT_INST_PROP_OR(n, low_power_idle_timeout_s, 30),             \
        .low_power_lp1_timeout_s = DT_INST_PROP_OR(n, low_power_lp1_timeout_s, 180),              \
        .low_power_lp1_report_rate_ms =                                                           \
            DT_INST_PROP_OR(n, low_power_lp1_report_rate_ms, 80),                                 \
        .low_power_lp2_report_rate_ms =                                                           \
            DT_INST_PROP_OR(n, low_power_lp2_report_rate_ms, 320),                                \
        .edge_motion = DT_INST_PROP(n, edge_motion),                                               \
        .edge_motion_margin_percent = DT_INST_PROP_OR(n, edge_motion_margin_percent, 6),           \
        .edge_motion_delay_ms = DT_INST_PROP_OR(n, edge_motion_delay_ms, 120),                     \
        .edge_motion_interval_ms = DT_INST_PROP_OR(n, edge_motion_interval_ms, 16),                \
        .edge_motion_ramp_ms = DT_INST_PROP_OR(n, edge_motion_ramp_ms, 800),                       \
        .edge_motion_min_step = DT_INST_PROP_OR(n, edge_motion_min_step, 1),                       \
        .edge_motion_max_step = DT_INST_PROP_OR(n, edge_motion_max_step, 8),                       \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
