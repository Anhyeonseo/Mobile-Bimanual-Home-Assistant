/* The actual legacy lift controller owns encoder unwrapping, tracking,
 * slowdown, current/freshness limits, hold and fault transitions. The SIL
 * supplies a known start fixture and adapts a streamed target to it. */
#include "parity_lift.h"
#include "controller.h"
#include "actuator_core/wire_bytes.h"
#include <string.h>

/* SIL-only reserve of just over nine encoder counts. Leave the commissioned
 * 2 mm outer envelope intact, including when checking a new movement. */
#ifndef WB_FIXTURE_HEIGHT_UM
#define WB_FIXTURE_HEIGHT_UM 200000
#endif
_Static_assert(WB_FIXTURE_HEIGHT_UM >= 0 && WB_FIXTURE_HEIGHT_UM <= 600000,
               "invalid pre-referenced SIL fixture height");
enum { INITIAL_HEIGHT_UM = WB_FIXTURE_HEIGHT_UM, HOLD_DWELL_MS = 100, CURRENT_UA = 6500,
       ARRIVAL_MARGIN_UM = 200 };
/* All values are checked against the commissioned profile by the parity tests.
 * Do not reuse this adapter on a real boot without homing and drive readback. */
static const actuator_lift_config_t config = {
    .um_per_turn = 87287, .maximum_height_um = 654588, .tolerance_um = 2000,
    .maximum_speed_raw = 100, .homing_speed_raw = 20, .stopped_speed_raw = 10,
    .slowdown_distance_um = 10000, .home_current_ma = 1040, .maximum_current_ma = 2080,
    .feedback_timeout_ms = 250, .homing_timeout_ms = 1000, .contact_dwell_ms = 100,
    .maximum_encoder_step_raw = 256, .encoder_up_direction = -1, .reference_top_um = 654588
};

bool wb_lift_init(wb_parity_lift *l) {
    memset(l, 0, sizeof *l);
    if (!actuator_lift_init(&l->core, &config) || ARRIVAL_MARGIN_UM >= config.tolerance_um)
        return false;
    l->core.arrival_margin_um = ARRIVAL_MARGIN_UM;
    return true;
}

void wb_lift_drive(struct wb_controller *c, uint32_t torque, int32_t applied_goal) {
    wb_parity_lift *l = &c->lift;
    l->drive_valid = torque <= 1u && applied_goal >= -32767 && applied_goal <= 32767;
    l->drive_ms = c->now;
    l->torque = torque == 1;
    l->zero_goal = applied_goal == 0;
}

bool wb_lift_sample(wb_parity_lift *l, const uint8_t raw[15], uint32_t now) {
    actuator_lift_t *a = &l->core;
    const uint16_t speed = actuator_read_u16_le(raw+2);
    const uint32_t current = actuator_read_u16_le(raw+13) & 0x7fffu;
    /* Servo direction is -1. Torque/goal readback must be independent of
     * the packet just written, especially while the actuator is delayed. */
    const bool healthy = l->drive_valid && l->torque && now-l->drive_ms < config.feedback_timeout_ms;
    actuator_lift_feedback_t f = {
        .observed_ms = now, .position_raw = actuator_read_u16_le(raw),
        .velocity_raw = (speed & 0x8000u) ? (int32_t)(speed & 0x7fffu) : -(int32_t)speed,
        .current_ma = (int32_t)((current*CURRENT_UA + 999u)/1000u), .healthy = healthy
    };
    if (!healthy || f.current_ma > config.maximum_current_ma) {
        actuator_lift_inhibit(a, healthy ? LIFT_OVER_CURRENT : LIFT_BAD_FEEDBACK);
        return false;
    }
    const bool drive = l->zero_goal;
    const uint16_t hold_counts = (uint16_t)(config.tolerance_um * 4096 / config.um_per_turn);
    f.hold_verified = actuator_lift_hold_observe_report(&l->monitor, &f, drive, raw[10],
        a->state == LIFT_HOLDING, now, config.feedback_timeout_ms, HOLD_DWELL_MS, 2, hold_counts);
    const bool initial = !a->have_sample;
    if (initial && (!drive || f.velocity_raw || raw[10])) {
        actuator_lift_inhibit(a, LIFT_BAD_FEEDBACK);
        return false;
    }
    if (!actuator_lift_observe(a, &f, now) || a->state == LIFT_FAULT) return false;
    /* A column that drifts while the zero-speed proof is still pending may
     * never satisfy the quiet dwell. Check the frozen endpoint now, too. */
    if (a->state == LIFT_HOLD_PENDING &&
        (a->height_um - a->target_um > config.tolerance_um ||
         a->target_um - a->height_um > config.tolerance_um)) {
        actuator_lift_inhibit(a, LIFT_BAD_FEEDBACK);
        return false;
    }
    if (initial) {
        /* Only the fixture knows the initial mid-stroke datum. No homing,
         * torque command or travel to a hard stop occurs in this build. */
        a->reference_height_um = a->height_um = a->target_um = INITIAL_HEIGHT_UM;
        a->home_raw = a->accumulated_raw;
        a->homed = true;
        a->state = LIFT_HOLD_PENDING;
        /* The initial applied zero was just independently observed. */
        actuator_lift_zero_sent(a, now);
    }
    return true;
}

/* Additional simulation interlock, not a measured legacy threshold. At the
 * smallest sustained approach command (18 counts/s), the model normally
 * advances nine counts in 500 ms. Require one new count in the commanded
 * direction. Backward motion or repeated toggling cannot renew the timer. */
static bool progressing(wb_parity_lift *l, uint32_t now) {
    actuator_lift_t *a = &l->core;
    const int speed = a->command_raw;
    const int direction = (speed > 0) - (speed < 0);
    if (!direction || direction != l->progress_direction ||
        (a->accumulated_raw - l->progress_counts) * direction >= 1) {
        l->progress_direction = (int8_t)direction;
        l->progress_counts = a->accumulated_raw;
        l->progress_ms = now;
    } else if (now-l->progress_ms >= 500) {
        actuator_lift_inhibit(a, LIFT_TIMEOUT);
        return false;
    }
    return true;
}

bool wb_lift_step(wb_parity_lift *l, int32_t target_um, bool active, uint32_t now) {
    actuator_lift_t *a = &l->core;
    actuator_lift_poll(a, now);
    if (!a->homed || a->state == LIFT_FAULT) return false;
    if (!active || l->cancelled) {
        l->progress_direction = 0;
        return true;
    }
    if (target_um < 0 || target_um > config.maximum_height_um) return false;
    if (a->state == LIFT_MOVING) {
        /* A live trajectory may replace the endpoint. The command and
         * tolerance rules remain those in actuator_lift_poll(). */
        a->target_um = target_um;
        actuator_lift_poll(a, now);
    } else if (a->state == LIFT_HOLDING) {
        int32_t e = target_um - a->height_um;
        /* Do not continuously re-enter HOLD_PENDING on repeated setpoints.
         * Never issue a new movement until the previous hold is proven. */
        if ((e < -config.tolerance_um || e > config.tolerance_um) &&
            !a->feedback.hold_report_remaining_ms) {
            if (!actuator_lift_move(a, target_um, now)) return false;
            memset(&l->monitor, 0, sizeof l->monitor);
        }
    }
    return a->state != LIFT_FAULT && progressing(l, now);
}

int32_t wb_lift_speed(const wb_parity_lift *l) {
    return l->cancelled ? 0 : -l->core.command_raw;
}

void wb_lift_written(wb_parity_lift *l, uint32_t now) {
    if (!wb_lift_speed(l)) actuator_lift_zero_sent(&l->core, now);
}

void wb_lift_stop(wb_parity_lift *l) {
    actuator_lift_t *a = &l->core;
    l->cancelled = true;
    /* Pre-STOP drive evidence must not validate a post-STOP encoder dwell. */
    l->drive_valid = false;
    memset(&l->monitor, 0, sizeof l->monitor);
    if (!a->homed || a->state == LIFT_FAULT) return;
    actuator_lift_cancel(a);
    /* A STOP needs its own completed zero and fresh hold evidence, even
     * when the lift happened to be stationary before STOP. */
    a->target_um = a->height_um;
    a->state = LIFT_HOLD_PENDING;
    a->zero_sent = false;
    a->feedback.hold_verified = false;
}

bool wb_lift_held(const wb_parity_lift *l) {
    const actuator_lift_t *a = &l->core;
    return a->homed && a->state == LIFT_HOLDING && a->zero_sent && !a->command_raw &&
        a->feedback.healthy && a->feedback.hold_verified && !a->feedback.hold_report_remaining_ms &&
        l->drive_valid && l->torque && l->zero_goal;
}
