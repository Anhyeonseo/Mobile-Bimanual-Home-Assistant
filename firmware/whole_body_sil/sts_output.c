/* Build STS3215 SYNC_WRITE frames in memory only. */
#include "supervision.h"
#include "actuator_core/sts3215_packet.h"
#include <string.h>

enum {
    POSITION_REGISTER = 42,
    SPEED_REGISTER = 46,
    DRIVE_GROUP = 2, /* follows the left and right arm groups */
    DRIVE_AXES = WB_WHEELS + 1,
    JAW_MAX_COUNTS = 1501,
    DIRECT_LIFT_CORRECTION_MS = 10,
    LIFT_MAX_SPEED_RAW = 100
};

/* Offline A/B only. With delayed servo actuation the damped fixture does
 * not try to close the entire height error in one 20 ms sweep. */
#ifdef WB_DAMPED_LIFT
enum { LIFT_CORRECTION_MS = 65 };
#else
enum { LIFT_CORRECTION_MS = 20 };
#endif

static uint16_t position_word(const wb_controller *c, unsigned axis) {
    int32_t value = c->output[axis];
    bool pinion = c->poll.enabled && wb_jaw(axis);
    /* Direct feedback retains the original normalized gripper angle. */
    if (pinion)
        value = (int32_t)(((int64_t)value + WB_JAW_PRELOAD) * WB_JAW_SCALE_NUM / WB_JAW_SCALE_DEN);

    int64_t scaled = (int64_t)value * G474_RAW_UNITS_PER_TURN;
    int32_t half = (WB_TURN_URAD + 1) / 2;
    int32_t offset = (int32_t)((scaled + (scaled >= 0 ? half : -half)) / WB_TURN_URAD);
    /* Rounding outwards at a legal endpoint would cause a feedback fault.
     * Select the nearest count inside the range. */
    int32_t limit = pinion ? JAW_MAX_COUNTS :
        (int32_t)((int64_t)wb_position_limit(axis) * G474_RAW_UNITS_PER_TURN / WB_TURN_URAD);
    if (offset > limit) offset = limit;
    if (offset < -limit) offset = -limit;
    return (uint16_t)(WB_CENTER_COUNTS + offset);
}

static int32_t lift_speed(const wb_controller *c, bool fresh) {
    if (c->state != WB_ACTIVE || !fresh) return 0;
#ifdef WB_PARITY
    if (c->poll.enabled) return wb_lift_speed(&c->lift);
#endif
    int32_t correction_ms = c->poll.enabled ? LIFT_CORRECTION_MS : DIRECT_LIFT_CORRECTION_MS;
    int32_t speed = (c->output[WB_LIFT_AXIS] - c->measured[WB_LIFT_AXIS]) / correction_ms;
    if (speed > LIFT_MAX_SPEED_RAW) return LIFT_MAX_SPEED_RAW;
    if (speed < -LIFT_MAX_SPEED_RAW) return -LIFT_MAX_SPEED_RAW;
    return speed;
}

static uint16_t speed_word(int32_t speed) {
    return (uint16_t)(speed < 0 ? 0x8000 | -speed : speed);
}

static size_t build_group(const wb_controller *c, unsigned group, bool fresh, uint8_t *packet) {
    uint8_t ids[WB_AXES_PER_ARM];
    uint16_t words[WB_AXES_PER_ARM];
    bool drive = group == DRIVE_GROUP;
    unsigned count = drive ? DRIVE_AXES : WB_AXES_PER_ARM;
    for (unsigned j = 0; j < count; ++j) {
        unsigned axis = group * WB_AXES_PER_ARM + j;
        ids[j] = g474_axes[axis].motor_id;
        if (drive)
            words[j] = speed_word(axis == WB_LIFT_AXIS ? lift_speed(c, fresh) : c->output[axis]);
        else
            words[j] = position_word(c, axis);
    }
    size_t size = 0;
    uint8_t address = drive ? SPEED_REGISTER : POSITION_REGISTER;
    if (actuator_sts3215_build_sync_write_words(address, ids, words, (uint8_t)count, packet, &size)
        != ACTUATOR_STS3215_PACKET_OK) return 0;
    return size;
}

size_t wb_packets(wb_controller *c, uint8_t *wire) {
#ifdef WB_PARITY
    c->expected_size = 0;
#endif
    if (c->state == WB_LOCKED || c->state == WB_READY || c->session == 0) return 0;

    uint32_t max_age_ms = c->poll.enabled ? WB_SWEEP_MS : WB_TICK_MS;
    bool fresh = c->mask == WB_ALL && c->now - c->feedback_ms <= max_age_ms;
#ifdef WB_PARITY
    /* A lift fault changes which outputs may be sent in this same tick. */
    if (c->poll.enabled && !wb_lift_step(&c->lift, c->output[WB_LIFT_AXIS],
                                         c->state == WB_ACTIVE && fresh, c->now)) {
        wb_record_failure(c, WB_FAILURE_LIFT, WB_LIFT_AXIS, &c->poll.published[WB_LIFT_AXIS]);
        wb_stop(c, WB_FEEDBACK);
    }
#endif
    bool hold = fresh && (!c->poll.enabled || c->poll.hold_captured);
    unsigned first = c->state != WB_ACTIVE && !hold ? DRIVE_GROUP : 0;
    size_t total = 0;
    for (unsigned group = first; group <= DRIVE_GROUP; ++group) {
        /* Builder clears its max-size buffer even for the four drive words. */
        uint8_t packet[ACTUATOR_STS3215_SYNC_WRITE_POSITION_PACKET_SIZE];
        size_t size = build_group(c, group, fresh, packet);
        if (!size || total + size > WB_MOTOR_BYTES) {
            wb_stop(c, WB_PACKET);
            return 0;
        }
        memcpy(wire + total, packet, size);
        total += size;
    }
#ifdef WB_PARITY
    memcpy(c->expected, wire, total);
    c->expected_size = (uint8_t)total;
#endif
    return total;
}
