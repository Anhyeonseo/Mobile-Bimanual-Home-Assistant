#ifndef WB_PARITY_LIFT_H
#define WB_PARITY_LIFT_H

#if !defined(WB_PARITY) || !WB_PARITY
#error "This adapter is for the parity SIL build only"
#endif

#include "actuator_core/lift_controller.h"

typedef struct {
    actuator_lift_t core;
    actuator_lift_hold_monitor_t monitor;
    uint32_t drive_ms, progress_ms;
    int64_t progress_counts;
    int8_t progress_direction;
    bool drive_valid, torque, zero_goal, cancelled;
} wb_parity_lift;

struct wb_controller;
bool wb_lift_init(wb_parity_lift *l);
/* Independent simulated torque and drive-goal readback, not the requested speed. */
void wb_lift_drive(struct wb_controller *c, uint32_t torque, int32_t applied_goal);
bool wb_lift_sample(wb_parity_lift *l, const uint8_t raw[15], uint32_t now);
bool wb_lift_step(wb_parity_lift *l, int32_t target_um, bool active, uint32_t now);
int32_t wb_lift_speed(const wb_parity_lift *l);
void wb_lift_written(wb_parity_lift *l, uint32_t now);
void wb_lift_stop(wb_parity_lift *l);
bool wb_lift_held(const wb_parity_lift *l);
#endif
