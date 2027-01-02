#ifndef WB_SUPERVISION_H
#define WB_SUPERVISION_H

#include "fixture.h"
#include "actuator_core/wire_bytes.h"

/* Internal boundary between the common state machine and virtual register
 * safeguards. Only the parity build has per-tick receipts and lift state. */
#define WB_PRIVATE __attribute__((visibility("hidden")))
WB_PRIVATE void wb_stop(wb_controller *c, enum wb_result reason);

enum wb_failure_source {
    WB_FAILURE_CONFIGURATION = 1,
    WB_FAILURE_DELIVERY = 2,
    WB_FAILURE_READ = 3,
    WB_FAILURE_TRACKING = 4,
    WB_FAILURE_LIFT = 5
};

#ifdef WB_PARITY
WB_PRIVATE bool wb_register_safe(wb_controller *c, unsigned axis, const uint8_t *raw);
WB_PRIVATE bool wb_hold_in_tolerance(const wb_controller *c, const int32_t *values);
WB_PRIVATE void wb_rest_read(wb_controller *c, unsigned axis, bool moving);
WB_PRIVATE void wb_rest_observe(wb_controller *c, const int32_t *values, bool new_tick);
WB_PRIVATE bool wb_wheel_error_pair(wb_controller *c, unsigned axis, int32_t speed);
WB_PRIVATE enum wb_result wb_target_guard(const wb_controller *c, unsigned axis,
                                        int32_t target, int32_t previous, uint32_t dt_ms);

static inline int32_t wb_lift_height_um(const wb_controller *c, const uint8_t *raw) {
    (void)raw;
    return c->lift.core.height_um;
}

static inline bool wb_delivery_current(const wb_controller *c) {
    return c->delivered && c->delivery_ms == c->now;
}

static inline bool wb_ready_to_arm(const wb_controller *c) {
    return !c->poll.enabled ||
        (wb_delivery_current(c) && wb_lift_held(&c->lift) && c->poll.sweep >= 2);
}

static inline bool wb_hold_confirmed(const wb_controller *c) {
    /* Six complete sweeps span 100 ms. Revoke immediately on lost evidence. */
    return !c->poll.enabled || (c->quiet_samples >= WB_QUIET_SAMPLES_MAX &&
        c->hold_written && wb_delivery_current(c) && wb_lift_held(&c->lift));
}

#else
/* Baseline and damped experiments have no delivery sideband. The common
 * range, freshness, tracking and STOP checks still run in every build. */
static inline int32_t wb_lift_height_um(const wb_controller *c, const uint8_t *raw) {
    enum { LIFT_UM_PER_COUNT = 200 };
    (void)c;
    return actuator_read_u16_le(raw) * LIFT_UM_PER_COUNT;
}

static inline bool wb_register_safe(wb_controller *c, unsigned axis, const uint8_t *raw) {
    return axis != WB_LIFT_AXIS || wb_in_range(axis, wb_lift_height_um(c, raw));
}

static inline void wb_record_failure(wb_controller *c, uint8_t source, unsigned axis,
                                     const wb_reading *r) {
    (void)c; (void)source; (void)axis; (void)r;
}

static inline bool wb_delivery_current(const wb_controller *c) { (void)c; return true; }
static inline bool wb_ready_to_arm(const wb_controller *c) { (void)c; return true; }
static inline bool wb_hold_confirmed(const wb_controller *c) { (void)c; return true; }
static inline bool wb_hold_in_tolerance(const wb_controller *c, const int32_t *values) {
    (void)c; (void)values;
    return true;
}

static inline enum wb_result wb_target_guard(const wb_controller *c, unsigned axis,
                                              int32_t target, int32_t previous, uint32_t dt_ms) {
    (void)c; (void)axis; (void)target; (void)previous; (void)dt_ms;
    return WB_OK;
}
#endif

#endif
