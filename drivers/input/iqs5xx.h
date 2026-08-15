#include <zephyr/device.h>
#include <zephyr/sys/atomic.h>

#define IQS5XX_NUM_FINGERS 0x0011
#define IQS5XX_REL_X 0x0012          // 2 bytes.
#define IQS5XX_REL_Y 0x0014          // 2 bytes.
#define IQS5XX_ABS_X 0x0016          // 2 bytes.
#define IQS5XX_ABS_Y 0x0018          // 2 bytes.
#define IQS5XX_TOUCH_STRENGTH 0x001A // 2 bytes.
#define IQS5XX_TOUCH_AREA 0x001C

#define IQS5XX_BOTTOM_BETA 0x0637
#define IQS5XX_STATIONARY_THRESH 0x0672

/* Active mode report rate (uint16, ms). Chip default 10 = 100Hz. Lowering
 * to 5-7 ms gives 140-200Hz for smoother tracking under fast motion. */
#define IQS5XX_REPORT_RATE_ACTIVE 0x057A

#define IQS5XX_X_RESOLUTION 0x066E
#define IQS5XX_Y_RESOLUTION 0x0670

#define IQS5XX_END_COMM_WINDOW 0xEEEE

#define IQS5XX_SYSTEM_CONTROL_0 0x0431
// System Control 0 bits.
#define IQS5XX_ACK_RESET BIT(7)
#define IQS5XX_AUTO_ATI BIT(5)
#define IQS5XX_ALP_RESEED BIT(4)
#define IQS5XX_RESEED BIT(3)

#define IQS5XX_SYSTEM_CONTROL_1 0x0432
#define IQS5XX_RESET BIT(1)

#define IQS5XX_SYSTEM_CONFIG_0 0x058E
// System Config 0 bits.
#define IQS5XX_MANUAL_CONTROL BIT(7)
#define IQS5XX_SETUP_COMPLETE BIT(6)
#define IQS5XX_WDT BIT(5)
#define IQS5XX_SW_INPUT_EVENT BIT(4)
#define IQS5XX_ALP_REATI BIT(3)
#define IQS5XX_REATI BIT(2)
#define IQS5XX_SW_INPUT_SELECT BIT(1)
#define IQS5XX_SW_INPUT BIT(0)

#define IQS5XX_SYSTEM_CONFIG_1 0x058F
// System Config 1 bits.
#define IQS5XX_EVENT_MODE BIT(0)
#define IQS5XX_GESTURE_EVENT BIT(1)
#define IQS5XX_TP_EVENT BIT(2)
#define IQS5XX_REATI_EVENT BIT(3)
#define IQS5XX_ALP_PROX_EVENT BIT(4)
#define IQS5XX_SNAP_EVENT BIT(5)
#define IQS5XX_TOUCH_EVENT BIT(6)
#define IQS5XX_PROX_EVENT BIT(7)

// Filter settings register.
#define IQS5XX_FILTER_SETTINGS 0x0632
// Filter settings bits.
#define IQS5XX_IIR_FILTER BIT(0)
#define IQS5XX_MAV_FILTER BIT(1)
#define IQS5XX_IIR_SELECT BIT(2)
#define IQS5XX_ALP_COUNT_FILTER BIT(3)

#define IQS5XX_SYSTEM_INFO_0 0x000F
// System Info 0 bits.
#define IQS5XX_SHOW_RESET BIT(7)
#define IQS5XX_ALP_REATI_OCCURRED BIT(6)
#define IQS5XX_ALP_ATI_ERROR BIT(5)
#define IQS5XX_REATI_OCCURRED BIT(4)
#define IQS5XX_ATI_ERROR BIT(3)

#define IQS5XX_SYSTEM_INFO_1 0x0010
// System Info 1 bits.
#define IQS5XX_SWITCH_STATE BIT(5)
#define IQS5XX_SNAP_TOGGLE BIT(4)
#define IQS5XX_RR_MISSED BIT(3)
#define IQS5XX_TOO_MANY_FINGERS BIT(2)
#define IQS5XX_PALM_DETECT BIT(1)
#define IQS5XX_TP_MOVEMENT BIT(0)

// These 2 registers have the same bit map.
// The first one configures the gestures,
// the second one reports gesture events at runtime.
#define IQS5XX_SINGLE_FINGER_GESTURES_CONF 0x06B7
#define IQS5XX_GESTURE_EVENTS_0 0x000D
// Single finger gesture identifiers.
#define IQS5XX_SINGLE_TAP BIT(0)
#define IQS5XX_PRESS_AND_HOLD BIT(1)
#define IQS5XX_SWIPE_LEFT BIT(2)
#define IQS5XX_SWIPE_RIGHT BIT(3)
#define IQS5XX_SWIPE_UP BIT(4)
#define IQS5XX_SWIPE_DOWN BIT(5)

// Time in ms, 2 registers wide.
// Hold time + tap time is used as
// a threshold for the press and
// hold gesture.
#define IQS5XX_HOLD_TIME 0x06BD
// TODO: Make hold time configurable with KConfig.

// Mouse button helpers.
#define LEFT_BUTTON_BIT BIT(0)
#define RIGHT_BUTTON_BIT BIT(1)
#define MIDDLE_BUTTON_BIT BIT(2)
#define LEFT_BUTTON_CODE INPUT_BTN_0
#define RIGHT_BUTTON_CODE INPUT_BTN_0 + 1
#define MIDDLE_BUTTON_CODE INPUT_BTN_0 + 2

// These 2 registers have the same bit map.
// The first one configures the gestures,
// the second one reports gesture events at runtime.
#define IQS5XX_MULTI_FINGER_GESTURES_CONF 0x06B8
#define IQS5XX_GESTURE_EVENTS_1 0x000E
// Multi finger gesture identifiers.
#define IQS5XX_TWO_FINGER_TAP BIT(0)
#define IQS5XX_SCROLL BIT(1)
#define IQS5XX_ZOOM BIT(2)

// Axes configuration.
#define IQS5XX_XY_CONFIG_0 0x0669
#define IQS5XX_MAX_MULTITOUCHES 0x066A
#define IQS5XX_FLIP_X BIT(0)
#define IQS5XX_FLIP_Y BIT(1)
#define IQS5XX_SWITCH_XY_AXIS BIT(2)
#define IQS5XX_PALM_REJECT BIT(3)

struct iqs5xx_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec rdy_gpio;
    struct gpio_dt_spec reset_gpio;

    // Gesture configuration.
    bool one_finger_tap;
    bool press_and_hold;
    bool tap_drag;
    bool two_finger_tap;
    uint16_t press_and_hold_time;
    uint16_t tap_drag_timeout_ms;

    // Scrolling configuration.
    bool scroll;
    bool pinch_zoom;
    bool pinch_zoom_invert;
    bool natural_scroll_x;
    bool natural_scroll_y;

    // Axes configuration.
    bool switch_xy;
    bool flip_x;
    bool flip_y;

    // Sensitivity. configuration.
    uint8_t bottom_beta;
    uint8_t stationary_threshold;
    bool override_filter_settings;

    // Active-mode report rate in ms; 0 = leave chip at default.
    uint16_t report_rate_active_ms;

    // Adaptive gain for small relative pointer deltas.
    uint16_t low_speed_gain_percent;
    uint16_t low_speed_threshold;

    // Driver-recognized three-finger horizontal swipe.
    bool three_finger_swipe;
    bool three_finger_swipe_invert_x;
    uint8_t three_finger_swipe_threshold_percent;

    // Startup and calibration behavior.
    bool skip_software_reset;
    bool disable_reati;

    // Drag-only edge continuation.
    bool edge_motion;
    uint8_t edge_motion_margin_percent;
    uint16_t edge_motion_delay_ms;
    uint16_t edge_motion_interval_ms;
    uint16_t edge_motion_ramp_ms;
    uint8_t edge_motion_min_step;
    uint8_t edge_motion_max_step;
    uint16_t edge_motion_x_resolution;
    uint16_t edge_motion_y_resolution;
};

struct iqs5xx_data {
    const struct device *dev;
    struct gpio_callback rdy_cb;
    struct k_work work;
    struct k_work_delayable button_release_work;
    struct k_work_delayable edge_motion_work;
    // TODO: Pack flags into a bitfield to save space.
    bool initialized;
    // Flag to indicate if the button was pressed in a previous cycle.
    uint8_t buttons_pressed;
    bool active_hold;
    bool tap_drag_armed;
    bool tap_drag_active;
    int64_t tap_drag_deadline;
    uint8_t finger_count;

    bool edge_motion_pending;
    int8_t edge_motion_dir_x;
    int8_t edge_motion_dir_y;
    int64_t edge_motion_started_at;
    uint16_t x_resolution;
    uint16_t y_resolution;
    int16_t low_speed_x_remainder;
    int16_t low_speed_y_remainder;
    bool three_finger_session_active;
    bool three_finger_swipe_triggered;
    uint16_t three_finger_start_x;
    uint16_t three_finger_start_y;
    // Scroll accumulators.
    int16_t scroll_x_acc;
    int16_t scroll_y_acc;

#if defined(CONFIG_INPUT_AZOTEQ_IQS5XX_DIAGNOSTICS)
    struct k_work_delayable diagnostic_work;
    atomic_t rdy_irq_count;
    atomic_t work_coalesced_count;
    atomic_t work_submit_error_count;
    uint32_t work_count;
    uint32_t read_success_count;
    uint32_t read_error_count;
    uint32_t consecutive_read_errors;
    uint32_t reset_count;
    uint32_t reati_count;
    uint32_t ati_error_count;
    uint32_t rr_missed_count;
    uint32_t too_many_fingers_count;
    uint32_t palm_detect_count;
    uint32_t zoom_in_count;
    uint32_t zoom_out_count;
    uint32_t last_good_read_ms;
    int last_read_error;
    uint8_t last_num_fingers;
    uint8_t last_sys_info_0;
    uint8_t last_sys_info_1;
    int16_t last_rel_x;
    int16_t last_rel_y;
    uint16_t last_abs_x;
    uint16_t last_abs_y;
    uint16_t last_touch_strength;
    uint8_t last_touch_area;
    uint16_t min_abs_x;
    uint16_t max_abs_x;
    uint16_t min_abs_y;
    uint16_t max_abs_y;
#endif
};
