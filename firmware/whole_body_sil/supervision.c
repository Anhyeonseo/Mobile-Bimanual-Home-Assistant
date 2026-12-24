/* Register-mode parity checks and offline evidence. No changes to TLM1. */
#include "supervision.h"
#include <string.h>

enum {
    RECEIPT_HEADER_BYTES = 8,
    ARM_OVERLOAD_SAMPLES = 6,
    ARM_HOLD_URAD = 49088,
    JAW_HOLD_MILLIONTHS = 22770,
    WHEEL_MAX_RAW = 200,
    WHEEL_STEP_RAW = 8,
    WHEEL_STEP_MS = 20,
    ELBOW_ROLL_LIMIT_URAD = 1350000,
    WRIST_PITCH_LIMIT_URAD = 1450000
};

/* Fixed 24-byte recorder layout. Latch the first cause before stopping. */
void wb_record_failure(wb_controller *c, uint8_t source, unsigned axis, const wb_reading *r) {
    uint8_t *p = c->first_failure;
    if (p[0]) return;
    p[0] = source;
    p[1] = (uint8_t)axis;
    actuator_write_u32_le(p + 2, c->now);
    if (r) {
        p[6] = r->code;
        p[7] = r->packet_error;
        memcpy(p + 8, r->raw, sizeof r->raw);
    }
    p[23] = (uint8_t)c->lift.core.fault;
}

size_t wb_first_failure(const wb_controller *c, uint8_t *out) {
    if (!c->first_failure[0]) return 0;
    memcpy(out, c->first_failure, sizeof c->first_failure);
    return sizeof c->first_failure;
}

/* Bits 0..2 are fixture diagnostics. Bit 3 requests a separate RX transaction.
 * Bits 8..21 retain the affected arm axes even after torque is removed. */
uint32_t wb_evidence(const wb_controller *c) {
    return (uint32_t)wb_lift_held(&c->lift) | ((uint32_t)c->delivered << 1) |
           ((uint32_t)c->hold_written << 2) |
           ((uint32_t)(c->poll.retry_count != 0 && c->poll.pending && !c->poll.issued) << 3) |
           (c->overload_mask << 8);
}

static void delivery_failed(wb_controller *c, uint32_t unhealthy) {
    unsigned axis = 0;
    while (axis < G474_AXIS_COUNT && !(unhealthy & (1u << axis))) ++axis;
    wb_record_failure(c, unhealthy ? WB_FAILURE_CONFIGURATION : WB_FAILURE_DELIVERY,
                      unhealthy ? axis : UINT8_MAX, NULL);
    c->hold_written = false;
    c->quiet_samples = 0;
    wb_stop(c, WB_FEEDBACK);
}

/* Consumption of a receipt is distinct from successful transport. A virtual
 * UART completion is not an STS acknowledgement. Motion still needs reads. */
bool wb_delivery(wb_controller *c, const uint8_t *p, size_t n) {
    if (!c->poll.enabled || !c->poll.issued || !c->poll.pending ||
        !p || n < RECEIPT_HEADER_BYTES || actuator_read_u32_le(p) != c->now ||
        c->delivery_ms == c->now) return false;

    uint32_t unhealthy = actuator_read_u32_le(p + 4) ^ WB_ALL;
    c->delivery_ms = c->now;
    c->delivered = !unhealthy && n == (size_t)RECEIPT_HEADER_BYTES + c->expected_size &&
        !memcmp(p + RECEIPT_HEADER_BYTES, c->expected, c->expected_size);
    if (!c->delivered) {
        delivery_failed(c, unhealthy);
    } else if (c->expected_size) {
        wb_lift_written(&c->lift, c->now);
        if (c->state != WB_ACTIVE && c->poll.hold_captured && c->expected_size == WB_MOTOR_BYTES)
            c->hold_written = true;
    }
    return true;
}

bool wb_hold_in_tolerance(const wb_controller *c, const int32_t *values) {
    if (!c->poll.enabled) return true;
    if (!c->hold_written || !wb_delivery_current(c)) return false;
    /* 32 encoder counts in joint and ParaFlex opening coordinates. */
    for (unsigned i = 0; i < WB_POSITION_AXES; ++i) {
        int32_t limit = wb_jaw(i) ? JAW_HOLD_MILLIONTHS : ARM_HOLD_URAD;
        if (wb_distance(values[i], c->output[i]) > limit) return false;
    }
    return true;
}

bool wb_register_safe(wb_controller *c, unsigned axis, const uint8_t *raw) {
    unsigned current = actuator_read_u16_le(raw + 13) & 0x7fff;
    if (axis >= WB_POSITION_AXES) {
        if (current > WB_CURRENT_LIMIT_RAW) return false;
        /* The legacy lift controller unwraps the entire 12-bit range. */
        if (axis == WB_LIFT_AXIS) return wb_lift_sample(&c->lift, raw, c->now);
        return true;
    }

    /* Preserve the single-arm watchdog's ~96 ms dwell at one 20 ms read per
     * axis. An arm sample at the current limit counts towards dwell, while
     * wheels and lift trip immediately only above that limit. */
    unsigned load = actuator_read_u16_le(raw + 4) & 0x3ff;
    if (load < WB_ARM_LOAD_TRIP_RAW && current < WB_CURRENT_LIMIT_RAW) c->overload[axis] = 0;
    else if (c->overload[axis] < ARM_OVERLOAD_SAMPLES) ++c->overload[axis];
    if (c->overload[axis] < ARM_OVERLOAD_SAMPLES) return true;
    c->overload_mask |= 1u << axis;
    return false;
}

enum wb_result wb_target_guard(const wb_controller *c, unsigned axis,
                               int32_t target, int32_t previous, uint32_t dt_ms) {
    if (!c->poll.enabled) return WB_OK;
    if (wb_wheel(axis)) {
        if (target > WHEEL_MAX_RAW || target < -WHEEL_MAX_RAW) return WB_RANGE;
        if (wb_distance(target, previous) * WHEEL_STEP_MS > (int64_t)WHEEL_STEP_RAW * dt_ms)
            return WB_RATE;
    } else if (axis < WB_POSITION_AXES && !wb_jaw(axis)) {
        unsigned joint = axis % WB_AXES_PER_ARM;
        int32_t limit = joint == 3 ? ELBOW_ROLL_LIMIT_URAD :
                        joint == 4 ? WRIST_PITCH_LIMIT_URAD : WB_JOINT_LIMIT_URAD;
        if (target > limit || target < -limit) return WB_RANGE;
    }
    return WB_OK;
}
