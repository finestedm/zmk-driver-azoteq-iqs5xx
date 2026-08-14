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

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
#define IQS5XX_DIAGNOSTIC_COORDINATE_INTERVAL_MS 250
#define IQS5XX_DIAGNOSTIC_COORDINATE_SIZE 7
#endif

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

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    // TODO: This loop should only deactivate one button.
    // Log a warning when that is not the case.
    for (int i = 0; i < 3; i++) {
        LOG_INF("Releasing synthetic button");
        if (data->buttons_pressed & BIT(i)) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
            // Turn off the bit.
            // NOTE: This is a potential race.
            data->buttons_pressed &= ~BIT(i);
        }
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
                data->consecutive_read_errors, data->read_error_count);
    }
}

static void iqs5xx_record_read_success(struct iqs5xx_data *data) {
    if (data->consecutive_read_errors > 0) {
        LOG_INF("diag: I2C recovered after %u consecutive failures (last err=%d)",
                data->consecutive_read_errors, data->last_read_error);
    }

    data->consecutive_read_errors = 0;
    data->read_success_count++;
    data->last_good_read_ms = k_uptime_get_32();
}

static void iqs5xx_sample_absolute_position(struct iqs5xx_data *data, uint8_t num_fingers,
                                             uint8_t sys_info_1) {
    const struct device *dev = data->dev;
    uint32_t now = k_uptime_get_32();

    if (num_fingers == 0 || (sys_info_1 & (IQS5XX_TOO_MANY_FINGERS | IQS5XX_PALM_DETECT)) ||
        now - data->last_coordinate_sample_ms < IQS5XX_DIAGNOSTIC_COORDINATE_INTERVAL_MS) {
        return;
    }

    data->last_coordinate_sample_ms = now;
    uint8_t buf[IQS5XX_DIAGNOSTIC_COORDINATE_SIZE];
    int ret = iqs5xx_read_burst(dev, IQS5XX_ABS_X, buf, sizeof(buf));
    if (ret < 0) {
        data->coordinate_read_error_count++;
        if (iqs5xx_diagnostic_log_count(data->coordinate_read_error_count)) {
            LOG_WRN("diag: I2C coordinate read failed err=%d total=%u", ret,
                    data->coordinate_read_error_count);
        }
        return;
    }

    data->coordinate_read_count++;
    data->last_abs_x = (uint16_t)((buf[0] << 8) | buf[1]);
    data->last_abs_y = (uint16_t)((buf[2] << 8) | buf[3]);
    data->last_touch_strength = (uint16_t)((buf[4] << 8) | buf[5]);
    data->last_touch_area = buf[6];

    if (data->last_abs_x < data->min_abs_x) {
        data->min_abs_x = data->last_abs_x;
    }
    if (data->last_abs_x > data->max_abs_x) {
        data->max_abs_x = data->last_abs_x;
    }
    if (data->last_abs_y < data->min_abs_y) {
        data->min_abs_y = data->last_abs_y;
    }
    if (data->last_abs_y > data->max_abs_y) {
        data->max_abs_y = data->last_abs_y;
    }
}

static void iqs5xx_record_controller_state(struct iqs5xx_data *data, uint8_t sys_info_0,
                                            uint8_t sys_info_1, uint8_t num_fingers,
                                            int16_t rel_x, int16_t rel_y) {
    uint8_t changed_0 = sys_info_0 ^ data->last_sys_info_0;
    uint8_t changed_1 = sys_info_1 ^ data->last_sys_info_1;

    if (num_fingers != data->last_num_fingers) {
        LOG_INF("diag: fingers %u -> %u status0=0x%02x status1=0x%02x",
                (unsigned int)data->last_num_fingers, (unsigned int)num_fingers,
                (unsigned int)sys_info_0, (unsigned int)sys_info_1);
    }
    if (num_fingers > 5) {
        LOG_ERR("diag: invalid finger count %u", (unsigned int)num_fingers);
    }

    if (sys_info_0 & IQS5XX_REATI_OCCURRED) {
        data->reati_count++;
        if (changed_0 & IQS5XX_REATI_OCCURRED) {
            LOG_WRN("diag: controller reports Re-ATI");
        }
    }
    if (sys_info_0 & (IQS5XX_ATI_ERROR | IQS5XX_ALP_ATI_ERROR)) {
        data->ati_error_count++;
        if (changed_0 & (IQS5XX_ATI_ERROR | IQS5XX_ALP_ATI_ERROR)) {
            LOG_ERR("diag: controller reports ATI error status0=0x%02x",
                    (unsigned int)sys_info_0);
        }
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

    data->last_num_fingers = num_fingers;
    data->last_sys_info_0 = sys_info_0;
    data->last_sys_info_1 = sys_info_1;
    data->last_rel_x = rel_x;
    data->last_rel_y = rel_y;
}

static void iqs5xx_diagnostic_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, diagnostic_work);
    const struct iqs5xx_config *config = data->dev->config;
    uint32_t now = k_uptime_get_32();
    uint32_t event_age = data->last_good_read_ms == 0 ? now : now - data->last_good_read_ms;
    int rdy = gpio_pin_get_dt(&config->rdy_gpio);

    LOG_INF("diag link: up=%ums rdy=%d irq=%u work=%u coalesced=%u submit_err=%u", now, rdy,
            (uint32_t)atomic_get(&data->rdy_irq_count), data->work_count,
            (uint32_t)atomic_get(&data->work_coalesced_count),
            (uint32_t)atomic_get(&data->work_submit_error_count));
    LOG_INF("diag i2c: ok=%u err=%u streak=%u last_err=%d coord_ok=%u coord_err=%u age=%ums",
            data->read_success_count, data->read_error_count, data->consecutive_read_errors,
            data->last_read_error, data->coordinate_read_count,
            data->coordinate_read_error_count, event_age);
    LOG_INF("diag sensor: fingers=%u s0=0x%02x s1=0x%02x rel=(%d,%d)",
            (unsigned int)data->last_num_fingers, (unsigned int)data->last_sys_info_0,
            (unsigned int)data->last_sys_info_1, data->last_rel_x, data->last_rel_y);
    LOG_INF("diag touch: abs=(%u,%u) strength=%u area=%u range=[%u..%u,%u..%u]",
            (unsigned int)data->last_abs_x, (unsigned int)data->last_abs_y,
            (unsigned int)data->last_touch_strength, (unsigned int)data->last_touch_area,
            (unsigned int)data->min_abs_x, (unsigned int)data->max_abs_x,
            (unsigned int)data->min_abs_y, (unsigned int)data->max_abs_y);
    LOG_INF("diag flags: reset=%u reati=%u ati_err=%u rr_missed=%u too_many=%u palm=%u",
            data->reset_count, data->reati_count, data->ati_error_count,
            data->rr_missed_count, data->too_many_fingers_count, data->palm_detect_count);

    k_work_schedule(&data->diagnostic_work,
                    K_MSEC(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS));
}
#endif

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t sys_info_0, sys_info_1, gesture_events_0, gesture_events_1;
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    uint8_t num_fingers;
#endif
    int16_t rel_x, rel_y;
    int ret;

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    data->work_count++;
#endif

    /*
     * Single burst read of all per-event status + relative-coordinate
     * registers (0x000D..0x0015, 9 bytes). Chip auto-increments the
     * register pointer within a comm window. Order on the wire:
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
    uint8_t buf[9];
    ret = iqs5xx_read_burst(dev, IQS5XX_GESTURE_EVENTS_0, buf, sizeof(buf));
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
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    num_fingers = buf[4];
#endif
    rel_x = (int16_t)((buf[5] << 8) | buf[6]);
    rel_y = (int16_t)((buf[7] << 8) | buf[8]);

    if (sys_info_0 & IQS5XX_SHOW_RESET) {
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
        data->reset_count++;
        data->last_sys_info_0 = sys_info_0;
        data->last_sys_info_1 = sys_info_1;
#endif
        LOG_INF("Device reset detected, sending ACK_RESET");
        iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        goto end_comm;
    }

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    iqs5xx_record_controller_state(data, sys_info_0, sys_info_1, num_fingers, rel_x, rel_y);
    iqs5xx_sample_absolute_position(data, num_fingers, sys_info_1);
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
    if (!scroll) {
        // Clear accumulators if we're not actively scrolling.
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
    }

    uint16_t button_code;
    bool button_pressed = false;
    if (gesture_events_0 & IQS5XX_SINGLE_TAP) {
        button_pressed = true;
        button_code = INPUT_BTN_0;
    } else if (gesture_events_1 & IQS5XX_TWO_FINGER_TAP) {
        button_pressed = true;
        button_code = INPUT_BTN_1;
    }

    bool hold_became_active = (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && !data->active_hold;
    bool hold_released = !(gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && data->active_hold;

    /* rel_x/rel_y already pulled in the burst read above. */

    // Handle movement and gestures.
    //
    // Each one of these branches needs to send the last report it makes as
    // sync to ensure that the input subsystem processes things in order.
    if (hold_became_active) {
        LOG_INF("Hold became active");
        input_report_key(dev, LEFT_BUTTON_CODE, 1, true, K_FOREVER);
        data->active_hold = true;
    } else if (hold_released) {
        LOG_INF("Hold became inactive");
        input_report_key(dev, LEFT_BUTTON_CODE, 0, true, K_FOREVER);
        data->active_hold = false;
    } else if (button_pressed) {
        // Cancel any pending release.
        k_work_cancel_delayable(&data->button_release_work);

        // Press the button immediately.
        input_report_key(dev, button_code, 1, true, K_FOREVER);
        data->buttons_pressed |= BIT(button_code - INPUT_BTN_0);

        // Schedule release after 100ms.
        k_work_schedule(&data->button_release_work, K_MSEC(100));
    } else if (scroll) {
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
            goto end_comm;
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

            goto end_comm;
        }
    } else if (tp_movement) {
        if (rel_x != 0 || rel_y != 0) {
            input_report_rel(dev, INPUT_REL_X, rel_x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
        }
    }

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

static int iqs5xx_setup_device(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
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
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1,
                            IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT | IQS5XX_GESTURE_EVENT);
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
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);
#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    k_work_init_delayable(&data->diagnostic_work, iqs5xx_diagnostic_work_handler);
    data->min_abs_x = UINT16_MAX;
    data->min_abs_y = UINT16_MAX;
    LOG_INF("diag enabled: i2c=%s addr=0x%02x rdy=%s pin=%u interval=%ums",
            config->i2c.bus->name, (unsigned int)config->i2c.addr,
            config->rdy_gpio.port->name, (unsigned int)config->rdy_gpio.pin,
            (unsigned int)CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTIC_INTERVAL_MS);
#endif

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
        .two_finger_tap = DT_INST_PROP(n, two_finger_tap),                                         \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
        .report_rate_active_ms = DT_INST_PROP_OR(n, report_rate_active_ms, 10),                    \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
