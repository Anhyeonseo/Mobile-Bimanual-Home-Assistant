/* Quantized encoder checks for the no-I/O, two-bus controller. */
#include "supervision.h"
#include <string.h>

enum {
    REST_DWELL_MS = 400,
    REST_SAMPLES = 1 + REST_DWELL_MS / WB_SWEEP_MS,
    WHEEL_PULSE_RAW = 50
};
_Static_assert(REST_DWELL_MS % WB_SWEEP_MS == 0 && REST_SAMPLES < UINT8_MAX,
               "whole consecutive sweeps must span the dwell");
_Static_assert(WB_WHEELS == 3 && WB_LIFT_AXIS == G474_AXIS_COUNT - 1, "rest axis layout");

static int delta(uint16_t value, uint16_t origin) {
    int difference = (int)value - origin;
    if (difference > WB_CENTER_COUNTS) difference -= G474_RAW_UNITS_PER_TURN;
    if (difference < -WB_CENTER_COUNTS) difference += G474_RAW_UNITS_PER_TURN;
    return difference;
}

/* A single encoder count in 20 ms can appear as +50 then -50. Only
 * discount an isolated opposite pair at a zero goal with no net travel.
 * Keep the original strike set so a third consecutive error still trips. */
bool wb_wheel_error_pair(wb_controller *c, unsigned axis, int32_t speed) {
    unsigned j = axis - WB_POSITION_AXES;
    uint8_t bit = (uint8_t)(1u << j);
    wb_wheel_history *h = &c->wheel_history;
    bool eligible = (h->eligible & bit) != 0;
    h->eligible &= (uint8_t)~bit;
    const wb_reading *prior = &c->poll.published[axis];
    const wb_reading *current = &c->poll.staging[axis];
    if (c->poll.reference[axis] || (speed != WHEEL_PULSE_RAW && speed != -WHEEL_PULSE_RAW) ||
        prior->code != WB_GOOD || current->tick_ms - prior->tick_ms != WB_SWEEP_MS)
        return false;
    uint16_t position = actuator_read_u16_le(current->raw);
    if (c->drive_errors & bit)
        return eligible && speed == -c->measured[axis] && position == h->baseline[j];
    h->baseline[j] = actuator_read_u16_le(prior->raw);
    int d = delta(position, h->baseline[j]);
    if (d >= -1 && d <= 1 && d * speed >= 0) h->eligible |= bit;
    return false;
}

/* Invalidate a previously published proof on the very first contrary read,
 * even when the rest of this sweep has not arrived yet. */
void wb_rest_read(wb_controller *c, unsigned axis, bool moving) {
    uint16_t position = actuator_read_u16_le(c->poll.staging[axis].raw);
    if (moving) c->quiet_samples = 0;
    if (position == actuator_read_u16_le(c->poll.published[axis].raw)) return;
    const wb_rest_window *w = &c->rest;
    if (axis != WB_LIFT_AXIS && w->samples >= REST_SAMPLES && w->edge[axis]) {
        int d = delta(position, w->anchor[axis]);
        if (!d || d == w->edge[axis]) return;
    }
    c->quiet_samples = 0;
}

static void begin(wb_controller *c, bool extended) {
    wb_rest_window *w = &c->rest;
    memset(w, 0, sizeof *w);
    w->extended = extended;
    for (unsigned i = 0; i < WB_LIFT_AXIS; ++i)
        w->anchor[i] = actuator_read_u16_le(c->poll.published[i].raw);
    w->samples = 1;
    c->quiet_samples = extended ? 0 : 1;
}

void wb_rest_observe(wb_controller *c, const int32_t *values, bool new_tick) {
    wb_rest_window *w = &c->rest;
    if (!new_tick || c->now - c->feedback_ms != WB_SWEEP_MS ||
        (int32_t)(c->poll.started_ms - c->stopped_at) < 0 || c->poll.moving ||
        values[WB_LIFT_AXIS] != c->measured[WB_LIFT_AXIS] ||
        !wb_hold_in_tolerance(c, values)) {
        memset(w, 0, sizeof *w);
        c->quiet_samples = 0;
        return;
    }
    if (!w->samples) {
        begin(c, false);
        return;
    }

    /* A fixed one-count bracket per axis, never a comparison with just the
     * previous sample. Dwell for 400 ms from the newest observed edge.
     * Every excursion outside the bracket starts a new long window. */
    for (unsigned i = 0; i < WB_LIFT_AXIS; ++i) {
        uint16_t position = actuator_read_u16_le(c->poll.published[i].raw);
        int d = delta(position, w->anchor[i]);
        if (d < -1 || d > 1 || (d && w->edge[i] && d != w->edge[i])) {
            begin(c, true);
            return;
        }
        if (d && !w->edge[i]) {
            w->extended = true;
            w->samples = 0;
            w->edge[i] = (int8_t)d;
        }
    }
    if (w->samples < REST_SAMPLES) ++w->samples;
    if (w->extended)
        c->quiet_samples = w->samples >= REST_SAMPLES ? WB_QUIET_SAMPLES_MAX : 0;
    else if (c->quiet_samples < WB_QUIET_SAMPLES_MAX)
        ++c->quiet_samples;
}
