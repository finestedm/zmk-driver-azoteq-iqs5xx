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
#include <zephyr/sys/util.h>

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
#define IQS5XX_POINTER_BURST_SIZE 13
#define IQS5XX_THREE_FINGER_BURST_SIZE 27
#define IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE INPUT_BTN_3
#define IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE INPUT_BTN_4
#define IQS5XX_ZOOM_OUT_CODE INPUT_BTN_5
#define IQS5XX_ZOOM_IN_CODE INPUT_BTN_6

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

/*
 * Reads do NOT use retry. Runtime work-handler reads are expected to
 * occasionally NACK at end-of-comm-window — the driver handles this by
 * jumping to end_comm and waiting for the next RDY interrupt. Retrying
 * here would burn ~2.5ms per failed read, saturating the work queue
 * during chip transient states (e.g. post-fast-power-cycle ATI) and
 * causing the cursor to stop responding entirely. Single-shot reads
 * preserve the driver's intended fail-fast behavior.
 */
static int iqs5xx_read_reg16(const struct device *dev, uint16_t reg, uint16_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[2];
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret;

    ret = i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, sizeof(buf));
    if (ret < 0) {
        return ret;
    }

    *val = (buf[0] << 8) | buf[1];
    return 0;
}

static int iqs5xx_read_reg16_with_retry(const struct device *dev, uint16_t reg, uint16_t *val) {
    uint8_t buf[2];
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret = iqs5xx_i2c_write_read_with_retry(dev, reg_buf, sizeof(reg_buf), buf, sizeof(buf));

    if (ret < 0) {
        return ret;
    }

    *val = (buf[0] << 8) | buf[1];
    return 0;
}

static int iqs5xx_read_reg8(const struct device *dev, uint16_t reg, uint8_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), val, 1);
}

/*
 * Burst read N bytes starting at `reg`. The IQS5xx auto-increments the
 * register address within a comm window, so a single i2c_write_read_dt
 * pulls a contiguous block. Used in the work handler to read all per-event
 * status + relative-coordinate registers in one transaction instead of 6
 * separate reads — cuts I2C-on-the-wire time substantially and, more
 * importantly, eliminates per-transaction START/RESTART overhead. Less
 * time spent in the work handler = fewer coalesced/missed RDY events =
 * smoother tracking. Single-shot, no retry — same fail-fast philosophy
 * as the per-register reads.
 */
static int iqs5xx_read_burst(const struct device *dev, uint16_t reg, uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, len);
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
    uint16_t speed = abs_x > abs_y ? abs_x : abs_y;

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
            step += ((uint32_t)(config->edge_motion_max_step - config->edge_motion_min_step) *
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
    } else if (rel_y != 0) {
        input_report_rel(data->dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
    }

    uint16_t interval_ms = config->edge_motion_interval_ms > 0
                               ? config->edge_motion_interval_ms
                               : 1;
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

    uint8_t margin_percent = config->edge_motion_margin_percent;
    if (margin_percent > 49) {
        margin_percent = 49;
    }

    uint16_t margin_x = ((uint32_t)data->x_resolution * margin_percent) / 100;
    uint16_t margin_y = ((uint32_t)data->y_resolution * margin_percent) / 100;
    if (margin_x == 0) {
        margin_x = 1;
    }
    if (margin_y == 0) {
        margin_y = 1;
    }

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

static uint16_t iqs5xx_three_finger_centroid(const uint16_t positions[3]) {
    return ((uint32_t)positions[0] + positions[1] + positions[2]) / 3;
}

static void iqs5xx_emit_key_pulse(const struct device *dev, uint16_t code) {
    input_report_key(dev, code, 1, true, K_FOREVER);
    input_report_key(dev, code, 0, true, K_FOREVER);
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

    uint32_t abs_delta_x = delta_x < 0 ? (uint32_t)-delta_x : (uint32_t)delta_x;
    uint32_t abs_delta_y = delta_y < 0 ? (uint32_t)-delta_y : (uint32_t)delta_y;
    uint8_t threshold_percent = config->three_finger_swipe_threshold_percent;
    if (threshold_percent < 1) {
        threshold_percent = 1;
    } else if (threshold_percent > 50) {
        threshold_percent = 50;
    }

    uint16_t threshold = ((uint32_t)data->x_resolution * threshold_percent) / 100;
    if (threshold == 0) {
        threshold = 1;
    }

    /* Require a clearly horizontal motion to avoid firing on finger placement
     * or a mostly vertical three-finger gesture. */
    if (abs_delta_x < threshold || abs_delta_x * 2 < abs_delta_y * 3) {
        return true;
    }

    uint16_t code = delta_x < 0 ? IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE
                                : IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE;
    iqs5xx_emit_key_pulse(data->dev, code);
    data->three_finger_swipe_triggered = true;
    return true;
}

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    for (int i = 0; i < 3; i++) {
        if (i == 0 && iqs5xx_drag_active(data)) {
            continue;
        }
        iqs5xx_set_button(data, INPUT_BTN_0 + i, false);
    }
}

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
static bool iqs5xx_diagnostic_log_count(uint32_t count) {
    return count == 1 || (count & (count - 1)) == 0;
}

static void iqs5xx_record_read_error(struct iqs5xx_data *data, int error) {
    data->read_error_count++;
    data->consecutive_read_errors++;
    data->last_read_error = error;

    if (iqs5xx_diagnostic_log_count(data->consecutive_read_errors)) {
        LOG_ERR("diag: I2C event read failed err=%d streak=%u total=%u", error,
                (unsigned int)data->consecutive_read_errors,
                (unsigned int)data->read_error_count);
    }
}

static void iqs5xx_record_read_success(struct iqs5xx_data *data) {
    if (data->consecutive_read_errors > 0) {
        LOG_INF("diag: I2C recovered after %u consecutive failures (last err=%d)",
                (unsigned int)data->consecutive_read_errors, data->last_read_error);
    }

    data->consecutive_read_errors = 0;
    data->read_success_count++;
    data->last_good_read_ms = k_uptime_get_32();
}

static void iqs5xx_record_controller_state(struct iqs5xx_data *data, uint8_t sys_info_0,
                                             uint8_t sys_info_1, uint8_t num_fingers,
                                             int16_t rel_x, int16_t rel_y, uint16_t abs_x,
                                             uint16_t abs_y, uint16_t touch_strength,
                                             uint8_t touch_area, bool has_touch_details) {
    uint8_t changed_0 = sys_info_0 ^ data->last_sys_info_0;
    uint8_t changed_1 = sys_info_1 ^ data->last_sys_info_1;

    if ((changed_0 & IQS5XX_REATI_OCCURRED) && (sys_info_0 & IQS5XX_REATI_OCCURRED)) {
        data->reati_count++;
        LOG_WRN("diag: controller reports Re-ATI");
    }
    if ((changed_0 & (IQS5XX_ATI_ERROR | IQS5XX_ALP_ATI_ERROR)) &&
        (sys_info_0 & (IQS5XX_ATI_ERROR | IQS5XX_ALP_ATI_ERROR))) {
        data->ati_error_count++;
        LOG_ERR("diag: controller reports ATI error status0=0x%02x",
                (unsigned int)sys_info_0);
    }
    if (sys_info_1 & IQS5XX_RR_MISSED) {
        data->rr_missed_count++;
    }
    if (sys_info_1 & IQS5XX_TOO_MANY_FINGERS) {
        data->too_many_fingers_count++;
        if (changed_1 & IQS5XX_TOO_MANY_FINGERS) {
            LOG_WRN("diag: controller reports TOO_MANY_FINGERS");
        }
    }
    if (sys_info_1 & IQS5XX_PALM_DETECT) {
        data->palm_detect_count++;
        if (changed_1 & IQS5XX_PALM_DETECT) {
            LOG_WRN("diag: controller reports PALM_DETECT");
        }
    }
    if (num_fingers > 5) {
        LOG_ERR("diag: invalid finger count %u", (unsigned int)num_fingers);
    }

    data->last_num_fingers = num_fingers;
    data->last_sys_info_0 = sys_info_0;
    data->last_sys_info_1 = sys_info_1;
    data->last_rel_x = rel_x;
    data->last_rel_y = rel_y;

    if (num_fingers > 0 && !(sys_info_1 & (IQS5XX_TOO_MANY_FINGERS | IQS5XX_PALM_DETECT))) {
        data->last_abs_x = abs_x;
        data->last_abs_y = abs_y;
        if (has_touch_details) {
            data->last_touch_strength = touch_strength;
            data->last_touch_area = touch_area;
        }
        data->min_abs_x = MIN(data->min_abs_x, abs_x);
        data->max_abs_x = MAX(data->max_abs_x, abs_x);
        data->min_abs_y = MIN(data->min_abs_y, abs_y);
        data->max_abs_y = MAX(data->max_abs_y, abs_y);
    }
}

static void iqs5xx_diagnostic_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, diagnostic_work);
    const struct iqs5xx_config *config = data->dev->config;
    uint32_t now = k_uptime_get_32();
    uint32_t event_age = data->last_good_read_ms == 0 ? now : now - data->last_good_read_ms;
    uint16_t min_x = data->min_abs_x == UINT16_MAX ? 0 : data->min_abs_x;
    uint16_t min_y = data->min_abs_y == UINT16_MAX ? 0 : data->min_abs_y;
    int rdy = gpio_pin_get_dt(&config->rdy_gpio);

    LOG_INF("diag link: up=%ums rdy=%d irq=%u work=%u coalesced=%u submit_err=%u",
            (unsigned int)now, rdy,
            (uint32_t)atomic_get(&data->rdy_irq_count), data->work_count,
            (uint32_t)atomic_get(&data->work_coalesced_count),
            (uint32_t)atomic_get(&data->work_submit_error_count));
    LOG_INF("diag i2c: ok=%u err=%u streak=%u last_err=%d age=%ums",
            (unsigned int)data->read_success_count, (unsigned int)data->read_error_count,
            (unsigned int)data->consecutive_read_errors, data->last_read_error,
            (unsigned int)event_age);
    LOG_INF("diag sensor: fingers=%u s0=0x%02x s1=0x%02x rel=(%d,%d)",
            (unsigned int)data->last_num_fingers, (unsigned int)data->last_sys_info_0,
            (unsigned int)data->last_sys_info_1,
            data->last_rel_x, data->last_rel_y);
    LOG_INF("diag touch: abs=(%u,%u) strength=%u area=%u range=[%u..%u,%u..%u]",
            (unsigned int)data->last_abs_x, (unsigned int)data->last_abs_y,
            (unsigned int)data->last_touch_strength, (unsigned int)data->last_touch_area,
            (unsigned int)min_x, (unsigned int)data->max_abs_x, (unsigned int)min_y,
            (unsigned int)data->max_abs_y);
    LOG_INF("diag flags: reset=%u reati=%u ati_err=%u rr_missed=%u too_many=%u palm=%u "
            "zoom_in=%u zoom_out=%u",
            (unsigned int)data->reset_count, (unsigned int)data->reati_count,
            (unsigned int)data->ati_error_count, (unsigned int)data->rr_missed_count,
            (unsigned int)data->too_many_fingers_count,
            (unsigned int)data->palm_detect_count, (unsigned int)data->zoom_in_count,
            (unsigned int)data->zoom_out_count);

    k_work_schedule(&data->diagnostic_work,
                    K_MSEC(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS));
}
#endif

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t sys_info_0, sys_info_1, gesture_events_0, gesture_events_1;
    uint8_t num_fingers;
    int16_t rel_x, rel_y;
    uint16_t abs_x, abs_y;
    uint16_t touch_strength = 0;
    uint8_t touch_area = 0;
    uint16_t finger_x[3] = {0};
    uint16_t finger_y[3] = {0};
    int ret;

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    data->work_count++;
#endif

    /*
     * Single burst read of all per-event status plus relative and absolute
     * coordinates. The normal path reads 13 bytes through finger 1 Y. When
     * three-finger swipe is enabled, 27 bytes are read through finger 3 Y.
     * Chip auto-increments the register pointer within a comm window. The
     * common prefix is:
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
     *   buf[9] 0x0016 ABS_X high byte
     *   buf[10] 0x0017 ABS_X low byte
     *   buf[11] 0x0018 ABS_Y high byte
     *   buf[12] 0x0019 ABS_Y low byte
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
    size_t burst_size = config->three_finger_swipe ? IQS5XX_THREE_FINGER_BURST_SIZE
                                                   : IQS5XX_POINTER_BURST_SIZE;
    ret = iqs5xx_read_burst(dev, IQS5XX_GESTURE_EVENTS_0, buf, burst_size);
    if (ret < 0) {
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
        iqs5xx_record_read_error(data, ret);
#else
        LOG_ERR("Failed burst read of event registers: %d", ret);
#endif
        goto end_comm;
    }
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    iqs5xx_record_read_success(data);
#endif
    gesture_events_0 = buf[0];
    gesture_events_1 = buf[1];
    sys_info_0 = buf[2];
    sys_info_1 = buf[3];
    num_fingers = buf[4];
    rel_x = (int16_t)((buf[5] << 8) | buf[6]);
    rel_y = (int16_t)((buf[7] << 8) | buf[8]);
    abs_x = (uint16_t)((buf[9] << 8) | buf[10]);
    abs_y = (uint16_t)((buf[11] << 8) | buf[12]);
    if (burst_size >= 16) {
        touch_strength = (uint16_t)((buf[13] << 8) | buf[14]);
        touch_area = buf[15];
    }
    finger_x[0] = abs_x;
    finger_y[0] = abs_y;
    if (config->three_finger_swipe) {
        /* Each finger occupies seven bytes: X, Y, strength, and area. */
        finger_x[1] = (uint16_t)((buf[16] << 8) | buf[17]);
        finger_y[1] = (uint16_t)((buf[18] << 8) | buf[19]);
        finger_x[2] = (uint16_t)((buf[23] << 8) | buf[24]);
        finger_y[2] = (uint16_t)((buf[25] << 8) | buf[26]);
    }

    if (sys_info_0 & IQS5XX_SHOW_RESET) {
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
        data->reset_count++;
        data->last_sys_info_0 = sys_info_0;
        data->last_sys_info_1 = sys_info_1;
#endif
        LOG_INF("Device reset detected, sending ACK_RESET");
        data->tap_drag_armed = false;
        data->tap_drag_active = false;
        data->active_hold = false;
        data->finger_count = 0;
        data->three_finger_session_active = false;
        data->three_finger_swipe_triggered = false;
        iqs5xx_reset_low_speed_remainders(data);
        iqs5xx_cancel_edge_motion(data);
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, false);
        iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        goto end_comm;
    }

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    iqs5xx_record_controller_state(data, sys_info_0, sys_info_1, num_fingers, rel_x, rel_y,
                                    abs_x, abs_y, touch_strength, touch_area, burst_size >= 16);
#endif

    /*
     * RR_MISSED is the chip's own "I had a sample ready but the host
     * didn't read in time" indicator. Log when it fires so we can see if
     * tracking jank correlates with chip-side drops vs MCU-side stalls.
     * Should be rare in steady state; non-rare = report rate too high
     * for the I2C+work-queue path or BLE backpressure.
     */
    if (sys_info_1 & IQS5XX_RR_MISSED) {
#if !defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
        LOG_WRN("Chip reports RR_MISSED — sample dropped");
#endif
    }

    bool tp_movement = (sys_info_1 & IQS5XX_TP_MOVEMENT) != 0;
    bool scroll = (gesture_events_1 & IQS5XX_SCROLL) != 0;
    bool zoom = config->pinch_zoom && (gesture_events_1 & IQS5XX_ZOOM);
    uint8_t previous_finger_count = data->finger_count;
    bool finger_down = previous_finger_count == 0 && num_fingers == 1;
    bool finger_up = previous_finger_count > 0 && num_fingers == 0;
    bool ended_tap_drag = false;
    int64_t now = k_uptime_get();

    data->finger_count = num_fingers;

    if (iqs5xx_handle_three_finger_swipe(data, num_fingers, finger_x, finger_y)) {
        data->tap_drag_armed = false;
        data->tap_drag_active = false;
        data->active_hold = false;
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        iqs5xx_reset_low_speed_remainders(data);
        iqs5xx_cancel_edge_motion(data);
        k_work_cancel_delayable(&data->button_release_work);
        for (int i = 0; i < 3; i++) {
            iqs5xx_set_button(data, INPUT_BTN_0 + i, false);
        }
        goto end_comm;
    }

    if (data->tap_drag_armed && now > data->tap_drag_deadline) {
        data->tap_drag_armed = false;
    }

    if (data->tap_drag_active && (finger_up || num_fingers != 1 || scroll || zoom)) {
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

    if (!scroll || zoom) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
    }

    bool hold_became_active = !zoom && (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) &&
                              !data->active_hold && !data->tap_drag_active;
    bool hold_released = !(gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && data->active_hold;

    if (hold_became_active) {
        data->tap_drag_armed = false;
        k_work_cancel_delayable(&data->button_release_work);
        iqs5xx_set_button(data, LEFT_BUTTON_CODE, true);
        data->active_hold = true;
    } else if (hold_released) {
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
    } else if (!zoom && (gesture_events_1 & IQS5XX_TWO_FINGER_TAP)) {
        data->tap_drag_armed = false;
        k_work_cancel_delayable(&data->button_release_work);
        iqs5xx_set_button(data, RIGHT_BUTTON_CODE, true);
        k_work_schedule(&data->button_release_work, K_MSEC(100));
    }

    if (zoom) {
        iqs5xx_reset_low_speed_remainders(data);
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;

        if (rel_x != 0) {
            bool zoom_in = rel_x > 0;
            if (config->pinch_zoom_invert) {
                zoom_in = !zoom_in;
            }
            iqs5xx_emit_key_pulse(dev, zoom_in ? IQS5XX_ZOOM_IN_CODE : IQS5XX_ZOOM_OUT_CODE);
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
            if (zoom_in) {
                data->zoom_in_count++;
            } else {
                data->zoom_out_count++;
            }
#endif
        }
    } else if (scroll) {
        iqs5xx_reset_low_speed_remainders(data);
        int16_t scroll_div = 32;

        if (rel_x != 0) {
            if (!config->natural_scroll_x) {
                rel_x *= -1;
            }
            data->scroll_x_acc += rel_x;
            if (abs(data->scroll_x_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_HWHEEL, data->scroll_x_acc / scroll_div, true,
                                K_FOREVER);
                data->scroll_x_acc %= scroll_div;
            }
        } else if (rel_y != 0) {
            if (config->natural_scroll_y) {
                rel_y *= -1;
            }
            data->scroll_y_acc += rel_y;
            if (abs(data->scroll_y_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_WHEEL, data->scroll_y_acc / scroll_div, true,
                                 K_FOREVER);
                data->scroll_y_acc %= scroll_div;
            }
        }
    } else if (tp_movement) {
        iqs5xx_apply_low_speed_gain(data, &rel_x, &rel_y);
        if (rel_x != 0 || rel_y != 0) {
            input_report_rel(dev, INPUT_REL_X, rel_x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
        }
    }

    iqs5xx_update_edge_motion(data, rel_x, rel_y, abs_x, abs_y);

end_comm:
    // End communication window.
    iqs5xx_end_comm_window(dev);
}

static void iqs5xx_rdy_handler(const struct device *port, struct gpio_callback *cb,
                               gpio_port_pins_t pins) {
    struct iqs5xx_data *data = CONTAINER_OF(cb, struct iqs5xx_data, rdy_cb);

    int ret = k_work_submit(&data->work);
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    atomic_inc(&data->rdy_irq_count);
    if (ret == 0) {
        atomic_inc(&data->work_coalesced_count);
    } else if (ret < 0) {
        atomic_inc(&data->work_submit_error_count);
    }
#else
    (void)ret;
#endif
}

static int iqs5xx_setup_device(const struct device *dev, bool reset_performed) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    /* A reset raises SHOW_RESET until the host acknowledges it. Complete the
     * handshake before any other setup traffic and before enabling the RDY
     * interrupt. */
    if (reset_performed) {
        ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        if (ret < 0) {
            LOG_ERR("Failed to ACK_RESET at setup: %d", ret);
            return ret;
        }
        k_msleep(10);
    }

    /* On a confirmed fresh reset, clear SETUP_COMPLETE before applying the
     * configuration. Setting it again below starts auto-start/ATI. On a warm
     * fallback, leave the current setup state alone. */
    if (reset_performed) {
        ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, 0);
        if (ret < 0) {
            LOG_ERR("Failed to clear SETUP_COMPLETE: %d", ret);
            return ret;
        }
        k_msleep(10);
    } else {
        LOG_WRN("No sensor reset completed; preserving the current setup state");
    }

    // Enable event mode and trackpad events.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1,
                            IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT | IQS5XX_GESTURE_EVENT);
    if (ret < 0) {
        LOG_ERR("Failed to configure event mode: %d", ret);
        return ret;
    }

    if (config->override_filter_settings) {
        ret = iqs5xx_write_reg8(dev, IQS5XX_BOTTOM_BETA, config->bottom_beta);
        if (ret < 0) {
            LOG_ERR("Failed to set bottom beta: %d", ret);
            return ret;
        }

        ret = iqs5xx_write_reg8(dev, IQS5XX_STATIONARY_THRESH,
                                config->stationary_threshold);
        if (ret < 0) {
            LOG_ERR("Failed to set stationary threshold: %d", ret);
            return ret;
        }

        ret = iqs5xx_write_reg8(dev, IQS5XX_FILTER_SETTINGS,
                                IQS5XX_IIR_FILTER | IQS5XX_MAV_FILTER |
                                    IQS5XX_ALP_COUNT_FILTER);
        if (ret < 0) {
            LOG_ERR("Failed to configure filter settings: %d", ret);
            return ret;
        }
    }

    /* Active-mode report rate. Skipped when 0 to preserve chip default. */
    if (config->report_rate_active_ms > 0) {
        ret = iqs5xx_write_reg16(dev, IQS5XX_REPORT_RATE_ACTIVE, config->report_rate_active_ms);
        if (ret < 0) {
            LOG_ERR("Failed to set active report rate: %d", ret);
            return ret;
        }
    }

    if (config->edge_motion || config->three_finger_swipe) {
        data->x_resolution = config->edge_motion_x_resolution;
        data->y_resolution = config->edge_motion_y_resolution;

        if (data->x_resolution == 0) {
            ret = iqs5xx_read_reg16_with_retry(dev, IQS5XX_X_RESOLUTION,
                                               &data->x_resolution);
            if (ret < 0) {
                LOG_WRN("Unable to read X resolution; coordinate features disabled: %d", ret);
                data->x_resolution = 0;
            }
        }
        if (data->y_resolution == 0) {
            ret = iqs5xx_read_reg16_with_retry(dev, IQS5XX_Y_RESOLUTION,
                                               &data->y_resolution);
            if (ret < 0) {
                LOG_WRN("Unable to read Y resolution; coordinate features disabled: %d", ret);
                data->y_resolution = 0;
            }
        }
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
    two_finger_gestures |= config->pinch_zoom ? IQS5XX_ZOOM : 0;
    // Configure multi finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_MULTI_FINGER_GESTURES_CONF, two_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure multi finger gestures: %d", ret);
        return ret;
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

    uint8_t system_config = IQS5XX_SETUP_COMPLETE | IQS5XX_WDT;
    if (!config->disable_reati) {
        system_config |= IQS5XX_REATI | IQS5XX_ALP_REATI;
    }
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, system_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure system: %d", ret);
        return ret;
    }

    /* Ending the communication window may deliberately NACK depending on the
     * controller, so its return value is not a setup failure. */
    (void)iqs5xx_end_comm_window(dev);

    if (reset_performed) {
        /* SETUP_COMPLETE starts the sensor's auto-start/ATI procedure. Keep
         * input interrupts disabled until calibration has settled. */
        k_msleep(250);
    }

    return 0;
}

static int iqs5xx_wait_for_rdy(const struct device *dev, uint16_t timeout_ms) {
    const struct iqs5xx_config *config = dev->config;
    int64_t deadline = k_uptime_get() + timeout_ms;

    do {
        int ready = gpio_pin_get_dt(&config->rdy_gpio);
        if (ready < 0) {
            return ready;
        }
        if (ready > 0) {
            return 0;
        }
        k_msleep(1);
    } while (k_uptime_get() < deadline);

    return -ETIMEDOUT;
}

static int iqs5xx_software_reset(const struct device *dev) {
    int ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_1, IQS5XX_RESET);
    if (ret < 0) {
        return ret;
    }

    (void)iqs5xx_end_comm_window(dev);
    k_msleep(250);
    return 0;
}

static int iqs5xx_init(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    bool reset_performed = false;
    int ret;

    if (!i2c_is_ready_dt(&config->i2c)) {
        LOG_ERR("I2C device not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, iqs5xx_work_handler);
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);
    k_work_init_delayable(&data->edge_motion_work, iqs5xx_edge_motion_work_handler);
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    k_work_init_delayable(&data->diagnostic_work, iqs5xx_diagnostic_work_handler);
    data->min_abs_x = UINT16_MAX;
    data->min_abs_y = UINT16_MAX;
    LOG_INF("diag enabled: i2c=%s addr=0x%02x rdy=%s pin=%u interval=%ums",
            config->i2c.bus->name, (unsigned int)config->i2c.addr,
            config->rdy_gpio.port->name, (unsigned int)config->rdy_gpio.pin,
            (unsigned int)CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS);
#endif

    /* Configure RDY before reset or setup so the communication window can be
     * observed without enabling interrupts yet. */
    if (!gpio_is_ready_dt(&config->rdy_gpio)) {
        LOG_ERR("RDY GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->rdy_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY GPIO: %d", ret);
        return ret;
    }

    /* Prefer a physical reset when wired. Otherwise issue the IQS5xx software
     * reset while RDY indicates an open communication window. */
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
        reset_performed = true;
    } else if (!config->skip_software_reset) {
        ret = iqs5xx_wait_for_rdy(dev, 750);
        if (ret == 0) {
            ret = iqs5xx_software_reset(dev);
        }
        if (ret == 0) {
            ret = iqs5xx_wait_for_rdy(dev, 1000);
        }

        if (ret == 0) {
            reset_performed = true;
            LOG_INF("IQS5xx software reset completed");
        } else {
            LOG_WRN("Software reset unavailable (%d); trying warm-start setup", ret);
        }
    }

    ret = iqs5xx_setup_device(dev, reset_performed);
    if (ret < 0 && reset_performed) {
        LOG_ERR("Failed to setup device after reset: %d", ret);
        return ret;
    } else if (ret < 0) {
        /* A running sensor may close its communication window before warm
         * setup completes. Preserve its NVD configuration and let RDY-driven
         * runtime reads take over instead of disabling the input device. */
        LOG_WRN("Warm-start setup incomplete (%d); using current sensor configuration", ret);
    }

    /* Install the callback only after synchronous setup is finished. */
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

    data->initialized = true;
    LOG_INF("IQS5xx trackpad initialized");
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    k_work_schedule(&data->diagnostic_work,
                    K_MSEC(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS));
#endif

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
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .pinch_zoom = DT_INST_PROP(n, pinch_zoom),                                                 \
        .pinch_zoom_invert = DT_INST_PROP(n, pinch_zoom_invert),                                   \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .tap_drag_timeout_ms = DT_INST_PROP_OR(n, tap_drag_timeout_ms, 300),                       \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
        .override_filter_settings = DT_INST_PROP(n, override_filter_settings),                     \
        .report_rate_active_ms = DT_INST_PROP_OR(n, report_rate_active_ms, 10),                    \
        .low_speed_gain_percent = DT_INST_PROP_OR(n, low_speed_gain_percent, 100),                 \
        .low_speed_threshold = DT_INST_PROP_OR(n, low_speed_threshold, 6),                         \
        .three_finger_swipe = DT_INST_PROP(n, three_finger_swipe),                                 \
        .three_finger_swipe_invert_x = DT_INST_PROP(n, three_finger_swipe_invert_x),               \
        .three_finger_swipe_threshold_percent =                                                    \
            DT_INST_PROP_OR(n, three_finger_swipe_threshold_percent, 18),                          \
        .skip_software_reset = DT_INST_PROP(n, skip_software_reset),                               \
        .disable_reati = DT_INST_PROP(n, disable_reati),                                           \
        .edge_motion = DT_INST_PROP(n, edge_motion),                                               \
        .edge_motion_margin_percent = DT_INST_PROP_OR(n, edge_motion_margin_percent, 6),           \
        .edge_motion_delay_ms = DT_INST_PROP_OR(n, edge_motion_delay_ms, 120),                     \
        .edge_motion_interval_ms = DT_INST_PROP_OR(n, edge_motion_interval_ms, 16),                \
        .edge_motion_ramp_ms = DT_INST_PROP_OR(n, edge_motion_ramp_ms, 800),                       \
        .edge_motion_min_step = DT_INST_PROP_OR(n, edge_motion_min_step, 1),                       \
        .edge_motion_max_step = DT_INST_PROP_OR(n, edge_motion_max_step, 8),                       \
        .edge_motion_x_resolution = DT_INST_PROP_OR(n, edge_motion_x_resolution, 0),               \
        .edge_motion_y_resolution = DT_INST_PROP_OR(n, edge_motion_y_resolution, 0),               \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
