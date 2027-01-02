#ifndef WB_FIXTURE_H
#define WB_FIXTURE_H

#include "controller.h"

/* These indices, scales and validation bands belong to the virtual profile.
 * They are neither physical calibration nor operating limits. */
enum {
    WB_TICK_MS = 5,
    WB_SWEEP_PHASES = 4,
    WB_SWEEP_MS = WB_TICK_MS * WB_SWEEP_PHASES,
    WB_AXES_PER_ARM = 7,
    WB_POSITION_AXES = 2 * WB_AXES_PER_ARM,
    WB_WHEELS = 3,
    WB_LIFT_AXIS = WB_POSITION_AXES + WB_WHEELS,
    WB_QUIET_SAMPLES_MAX = 6,
    WB_ARM_LOAD_TRIP_RAW = 950,
    WB_CURRENT_LIMIT_RAW = 320,

    WB_JOINT_LIMIT_URAD = 1500000,
    WB_JAW_MAX = 1000000, /* millionths of opening, direct fixture uses urad */
    WB_WHEEL_LIMIT_RAW = 400,
    WB_LIFT_MAX_UM = 600000,
    WB_TURN_URAD = 6283185,
    WB_CENTER_COUNTS = G474_RAW_UNITS_PER_TURN / 2,
    /* ParaFlex rack pair, 86.2361 rad/m pinion and 1.7 mm preload. */
    WB_JAW_PRELOAD = 68000,
    WB_JAW_SCALE_NUM = 862361,
    WB_JAW_SCALE_DEN = 400000
};
_Static_assert(WB_LIFT_AXIS + 1 == G474_AXIS_COUNT && G474_RAW_UNITS_PER_TURN == 4096,
               "unexpected virtual actuator layout");

static inline bool wb_jaw(unsigned axis) {
    return axis == WB_AXES_PER_ARM - 1 || axis == WB_POSITION_AXES - 1;
}

static inline bool wb_wheel(unsigned axis) {
    return axis >= WB_POSITION_AXES && axis < WB_LIFT_AXIS;
}

static inline int64_t wb_distance(int32_t a, int32_t b) {
    return a >= b ? (int64_t)a - b : (int64_t)b - a;
}

static inline int32_t wb_position_limit(unsigned axis) {
    return wb_jaw(axis) ? WB_JAW_MAX : WB_JOINT_LIMIT_URAD;
}

static inline bool wb_in_range(unsigned axis, int32_t value) {
    if (axis == WB_LIFT_AXIS) return value >= 0 && value <= WB_LIFT_MAX_UM;
    if (wb_wheel(axis)) return value >= -WB_WHEEL_LIMIT_RAW && value <= WB_WHEEL_LIMIT_RAW;
    return value >= (wb_jaw(axis) ? 0 : -WB_JOINT_LIMIT_URAD) && value <= wb_position_limit(axis);
}

#endif
