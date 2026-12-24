#include "supervision.h"
#include <string.h>

#if ACTUATOR_PROTOCOL_VERSION != 3 || !defined(ACTUATOR_SIL_SEVEN_AXIS)
#error "Build this offline target separately from the v2 board."
#endif
_Static_assert(G474_AXIS_COUNT == 18 && !G474_CALIBRATED && !G474_MOTION_ENABLED,
               "uncalibrated virtual profile only");
enum {
    MIN_LEAD_MS = 20, MAX_LEAD_MS = 400, MAX_SILENCE_MS = 100, MAX_AGE_MS = 60,
    WHEEL_TRACKING_RAW = 30, ARM_TRACKING_UNITS = 120000, LIFT_TRACKING_UM = 30000,
    DIRECT_WHEEL_ERROR_TICKS = 4, QUIET_SAMPLES_MIN = 2,
    ARM_URAD_PER_MS = 1500, JAW_UNITS_PER_MS = 2200,
    WHEEL_RAW_PER_MS = 10, LIFT_UM_PER_MS = 80,
    IDENTITY_BYTES = 16, BATCH_HEADER_BYTES = 32, SAMPLE_BYTES = 4 + G474_AXIS_COUNT * 4,
    STATUS_HEADER_BYTES = 32, STOP_OFFSET = STATUS_HEADER_BYTES + G474_AXIS_COUNT * 4,
    STATUS_BYTES = STOP_OFFSET + 4
};
_Static_assert(BATCH_HEADER_BYTES + WB_MAX_BATCH * SAMPLE_BYTES <= ACTUATOR_PROTOCOL_MAX_PAYLOAD,
               "batch does not fit");
_Static_assert(STATUS_BYTES == 108, "unexpected v3 status length");

size_t wb_size(void) { return sizeof(wb_controller); }

void wb_stop(wb_controller *c, enum wb_result reason) {
    if (c->state == WB_FAULT ||
        (c->state == WB_STOPPED && (reason==WB_OK || !c->poll.enabled))) return;
#ifdef WB_PARITY
    if (c->poll.enabled) wb_lift_stop(&c->lift);
    memset(&c->rest, 0, sizeof c->rest);
    c->hold_written=false;
#endif
    c->poll.hold_captured=false;
    c->quiet_samples=0;
    c->state = reason == WB_OK ? WB_STOPPED : WB_FAULT;
    c->fault = reason;
    c->stopped_at = c->now;
    c->count = 0;
    /* Cancel every queued target, including any unfinished gripper motion.
     * Suppress position writes until there is a fresh full snapshot. */
    memcpy(c->output, c->measured, WB_POSITION_AXES * sizeof(int32_t));
    memset(c->output + WB_POSITION_AXES, 0, WB_WHEELS * sizeof(int32_t));
    c->output[WB_LIFT_AXIS] = c->measured[WB_LIFT_AXIS];
}

void wb_init(wb_controller *c, uint32_t boot, const uint8_t *slots, size_t count) {
    memset(c, 0, sizeof(*c));
#ifdef WB_PARITY
    if (!wb_lift_init(&c->lift)) { wb_stop(c,WB_PROFILE); return; }
#endif
    c->boot = boot;
    actuator_stream_parser_init(&c->parser);
    if (!boot || !slots || count != G474_AXIS_COUNT) {
        wb_stop(c, WB_INVENTORY);
        return;
    }
    uint32_t seen = 0;
    for (size_t i = 0; i < count; ++i, slots += 5) {
        for (unsigned j = 0; j < G474_AXIS_COUNT; ++j) {
            if (slots[0] == g474_axes[j].bus && slots[1] == g474_axes[j].motor_id &&
                slots[2] == g474_axes[j].mode && actuator_read_u16_le(slots+3) == G474_MODEL_RAW)
                seen |= 1u << j;
        }
    }
    if (seen != WB_ALL) wb_stop(c, WB_INVENTORY);
    /* LOCKED until a complete, plausible feedback sweep. */
}

void wb_feedback(wb_controller *c, const int32_t *v, uint32_t mask) {
    if (!c->poll.enabled) wb_commit(c,v,mask);
}

/* Register replies are checked against the command at their launch phase.
 * Two consecutive wheel errors here correspond to a 20 ms interval. */
void wb_guard_read(wb_controller *c, unsigned i, int32_t value, bool moving) {
#ifdef WB_PARITY
    if (c->state == WB_STOPPED || c->state == WB_FAULT) {
        wb_rest_read(c, i, moving);
        return;
    }
#endif
    if (moving || value != c->measured[i]) c->quiet_samples = 0;
    if (c->state != WB_ACTIVE) return;
    int64_t error = wb_distance(value, c->poll.reference[i]);
    if (wb_wheel(i)) {
        uint8_t bit = (uint8_t)(1u << (i - WB_POSITION_AXES));
        if (error <= WHEEL_TRACKING_RAW) {
            c->drive_errors &= (uint8_t)~bit;
            return;
        }
#ifdef WB_PARITY
        if (wb_wheel_error_pair(c, i, value)) return;
#endif
        if (!(c->drive_errors & bit)) {
            c->drive_errors |= bit;
            return;
        }
    } else if (error <= (i == WB_LIFT_AXIS ? LIFT_TRACKING_UM : ARM_TRACKING_UNITS)) {
        return;
    }
    wb_record_failure(c, WB_FAILURE_TRACKING, i, &c->poll.staging[i]);
    wb_stop(c, WB_TRACKING);
}

static void observe_stop(wb_controller *c, const int32_t *values, bool new_tick) {
#ifdef WB_PARITY
    if (c->poll.enabled) {
        wb_rest_observe(c, values, new_tick);
    } else
#endif
    if (c->session && c->now != c->stopped_at) {
        bool quiet = c->now - c->feedback_ms <= MAX_AGE_MS;
        for (unsigned i = 0; i < G474_AXIS_COUNT; ++i) {
            if (values[i] != c->measured[i] || (wb_wheel(i) && values[i] != 0)) quiet = false;
        }
        if (!quiet || !wb_hold_in_tolerance(c, values)) c->quiet_samples = 0;
        else if (new_tick && c->quiet_samples < WB_QUIET_SAMPLES_MAX) ++c->quiet_samples;
    }
    /* Never drive back to a pre-STOP sample. Once captured, keep a fixed
     * target rather than chasing deflection on every register update. */
    if (!c->poll.enabled || (!c->poll.hold_captured &&
            (int32_t)(c->poll.started_ms - c->stopped_at) >= 0)) {
        memcpy(c->output, values, WB_POSITION_AXES * sizeof(int32_t));
        c->poll.hold_captured = true;
    }
}

static void guard_direct_feedback(wb_controller *c, const int32_t *values, bool new_tick) {
    for (unsigned i = 0; i < WB_POSITION_AXES; ++i)
        if (wb_distance(values[i], c->output[i]) > ARM_TRACKING_UNITS) wb_stop(c, WB_TRACKING);
    bool wheel_error = false;
    for (unsigned i = WB_POSITION_AXES; i < WB_LIFT_AXIS; ++i)
        if (wb_distance(values[i], c->output[i]) > WHEEL_TRACKING_RAW) wheel_error = true;
    if (new_tick) c->drive_errors = wheel_error ? (uint8_t)(c->drive_errors + 1) : 0;
    if (c->drive_errors >= DIRECT_WHEEL_ERROR_TICKS) wb_stop(c, WB_TRACKING);
    if (wb_distance(values[WB_LIFT_AXIS], c->output[WB_LIFT_AXIS]) > LIFT_TRACKING_UM)
        wb_stop(c, WB_TRACKING);
}

void wb_commit(wb_controller *c, const int32_t *v, uint32_t mask) {
    bool new_tick = c->now != c->feedback_ms;
    c->mask = mask;
    if (!v || mask != WB_ALL) {
        c->mask = 0;
        c->quiet_samples = 0;
        wb_stop(c, WB_FEEDBACK);
        return;
    }
    for (unsigned i=0; i<G474_AXIS_COUNT; ++i) {
        if (!wb_in_range(i,v[i])) {
            c->mask = 0;
            c->quiet_samples = 0;
            wb_stop(c, WB_FEEDBACK);
            return;
        }
    }
    if (c->state == WB_STOPPED || c->state == WB_FAULT) observe_stop(c, v, new_tick);
    memcpy(c->measured, v, sizeof(c->measured));
    c->feedback_ms = c->now;
    if (c->state == WB_LOCKED) {
        memcpy(c->output, v, sizeof(c->output));
        memset(c->output + WB_POSITION_AXES, 0, WB_WHEELS * sizeof(int32_t));
        c->state = WB_READY;
    }
    if (c->state == WB_ACTIVE && !c->poll.enabled) guard_direct_feedback(c, v, new_tick);
}

void wb_tick(wb_controller *c) {
    c->now += WB_TICK_MS;
    if (c->poll.enabled) wb_bus_tick(c);
    if (c->state != WB_ACTIVE) return;
    if (c->now - c->feedback_ms > MAX_AGE_MS) {
        wb_stop(c, WB_FEEDBACK);
        return;
    }
    if (c->now - c->last_rx >= MAX_SILENCE_MS || (int32_t)(c->expires-c->now) <= 0) {
        wb_stop(c, WB_WATCHDOG);
        return;
    }
    if (!c->count) return;
    const wb_sample *next = &c->queue[0];
    uint32_t elapsed = c->now - c->anchor.at, span = next->at - c->anchor.at;
    if (elapsed > span || !span) {
        wb_stop(c, WB_TIME);
        return;
    }
    for (unsigned i=0; i<G474_AXIS_COUNT; ++i) {
        const int32_t start = c->anchor.value[i];
        c->output[i] = start + (int32_t)(((int64_t)next->value[i]-start)*elapsed/span);
    }
    if (next->at == c->now) {
        c->last_apply = c->now;
        c->anchor = *next;
        --c->count;
        memmove(c->queue,c->queue+1,c->count*sizeof(wb_sample));
    }
}

static enum wb_result append(wb_controller *c, const uint8_t *p, unsigned n) {
    if (n < BATCH_HEADER_BYTES) return WB_FORMAT;
    uint32_t deadline = actuator_read_u32_le(p+16);
    uint32_t count = actuator_read_u32_le(p+20);
    if (count == 0 || count > WB_MAX_BATCH || n != BATCH_HEADER_BYTES + SAMPLE_BYTES * count ||
        actuator_read_u32_le(p+24) || actuator_read_u32_le(p+28)) return WB_FORMAT;
    if (c->count + count > WB_CAPACITY) return WB_QUEUE;
    if (deadline - c->now > MAX_LEAD_MS || deadline - c->now <= MIN_LEAD_MS) return WB_TIME;
    /* Stage in unused slots. No visible change on a bad final sample. */
    wb_sample start = c->anchor;
    if (c->count) start = c->queue[c->count-1];
    else start.at = c->now;
    p += BATCH_HEADER_BYTES;
    for (unsigned j=0; j<count; ++j, p += SAMPLE_BYTES) {
        wb_sample *s = &c->queue[c->count+j];
        s->at = actuator_read_u32_le(p);
        uint32_t lead = s->at - c->now, dt = s->at - start.at;
        if (lead < MIN_LEAD_MS || lead%WB_TICK_MS || lead >= deadline - c->now ||
            !dt || dt >= MAX_SILENCE_MS || dt%WB_TICK_MS) return WB_TIME;
        for (unsigned i=0; i<G474_AXIS_COUNT; ++i) {
            int32_t x = actuator_read_i32_le(p + 4 + 4*i);
            if (!wb_in_range(i, x)) return WB_RANGE;
            enum wb_result guard = wb_target_guard(c, i, x, start.value[i], dt);
            if (guard != WB_OK) return guard;
            int rate = i == WB_LIFT_AXIS ? LIFT_UM_PER_MS : wb_wheel(i) ? WHEEL_RAW_PER_MS :
                       wb_jaw(i) ? JAW_UNITS_PER_MS : ARM_URAD_PER_MS;
            if (wb_distance(x, start.value[i]) > (int64_t)rate * dt) return WB_RATE;
            s->value[i] = x;
        }
        start = *s;
    }
    if (!c->count) c->anchor.at = c->now;
    c->count += (uint8_t)count;
    c->expires = deadline;
    c->last_rx = c->now;
    return WB_OK;
}

static bool extended(const actuator_frame_t *f) {
    return f->message_type == ACTUATOR_MSG_GET_STATE && f->payload_length == 4 &&
           !memcmp(f->payload, "TLM1", 4);
}

static enum wb_result handle(wb_controller *c, const actuator_frame_t *f) {
    const uint8_t *p = f->payload;
    if (f->flags) return WB_FORMAT;
    if (extended(f)) return c->poll.enabled ? WB_OK : WB_WRONG_STATE;
    if (f->message_type == ACTUATOR_MSG_HELLO_REQUEST || f->message_type == ACTUATOR_MSG_GET_STATE)
        return f->payload_length ? WB_FORMAT : WB_OK;
    if (f->message_type == ACTUATOR_MSG_SAFE_STOP) {
        if (f->payload_length) return WB_FORMAT;
        wb_stop(c, WB_OK);
        return WB_OK;
    }
#ifdef WB_PARITY
    if (c->poll.retrying) return WB_FEEDBACK;
#endif
    if (f->payload_length < IDENTITY_BYTES) return WB_FORMAT;
    uint32_t session = actuator_read_u32_le(p+4), epoch = actuator_read_u32_le(p+8);
    if (actuator_read_u32_le(p+12) != G474_PROFILE_CRC32) return WB_PROFILE;
    if (actuator_read_u32_le(p) != c->boot || !session || !epoch) return WB_IDENTITY;
    if (f->sequence <= c->last_seq) return WB_ORDER;
    if (c->now - f->sender_time_ms > MAX_SILENCE_MS) return WB_TIME;
    if (f->message_type == ACTUATOR_MSG_ARM_REQUEST) {
        if (f->payload_length != IDENTITY_BYTES) return WB_FORMAT;
        if (c->state != WB_READY) return WB_WRONG_STATE;
        if (c->mask != WB_ALL || c->now-c->feedback_ms > MAX_AGE_MS) return WB_FEEDBACK;
        if (c->poll.enabled && (c->poll.moving || c->poll.staging_moving ||
            c->poll.pending || c->now - c->feedback_ms > WB_SWEEP_MS)) return WB_FEEDBACK;
        for (unsigned i = WB_POSITION_AXES; i < WB_LIFT_AXIS; ++i)
            if (c->measured[i]) return WB_FEEDBACK;
        if (!wb_ready_to_arm(c)) return WB_FEEDBACK;
        c->session = session;
        c->epoch = epoch;
        c->last_rx = c->now;
        c->expires = c->now + MAX_SILENCE_MS;
        c->state = WB_ACTIVE;
        c->anchor.at = c->now;
        memcpy(c->anchor.value,c->measured,sizeof(c->measured));
        memcpy(c->output,c->measured,sizeof(c->measured));
    } else {
        if (f->message_type != ACTUATOR_MSG_SETPOINT_BATCH &&
            f->message_type != ACTUATOR_MSG_HEARTBEAT) return WB_FORMAT;
        if (c->state != WB_ACTIVE) return WB_WRONG_STATE;
        if (session != c->session || epoch != c->epoch) return WB_IDENTITY;
        if (f->message_type == ACTUATOR_MSG_HEARTBEAT) {
            if (f->payload_length != IDENTITY_BYTES) return WB_FORMAT;
            c->last_rx = c->now; /* Does not extend the command deadline. */
        } else {
            enum wb_result result = append(c,p,f->payload_length);
            if (result != WB_OK) return result;
        }
    }
    c->last_seq = f->sequence;
    return WB_OK;
}

/* Confirmation requires a later complete measurement of a stationary drive.
 * It is never a physical e-stop acknowledgement. */
static bool stop_confirmed(const wb_controller *c) {
    uint32_t max_age_ms = c->poll.enabled ? WB_SWEEP_MS : MAX_AGE_MS;
    return c->quiet_samples >= QUIET_SAMPLES_MIN && c->mask == WB_ALL &&
           c->now - c->feedback_ms <= max_age_ms && wb_hold_confirmed(c);
}

static void encode_status(const wb_controller *c, actuator_frame_t *f, enum wb_result result) {
    bool snapshot = extended(f) && result == WB_OK;
    uint8_t *p = f->payload;
    f->message_type = ACTUATOR_MSG_STATE_FEEDBACK;
    f->sender_time_ms = c->now;
    f->flags = 0;
    f->payload_length = snapshot ? WB_SNAPSHOT_BYTES : STATUS_BYTES;
    p[0] = (uint8_t)result;
    p[1] = (uint8_t)c->state;
    p[2] = (uint8_t)c->fault;
    p[3] = c->count;
    actuator_write_u32_le(p + 4, G474_PROFILE_CRC32);
    actuator_write_u32_le(p + 8, c->boot);
    actuator_write_u32_le(p + 12, c->session);
    actuator_write_u32_le(p + 16, c->epoch);
    actuator_write_u32_le(p + 20, c->last_apply);
    actuator_write_u32_le(p + 24, c->mask);
    actuator_write_u32_le(p + 28, c->now - c->feedback_ms);
    for (unsigned j = 0; j < G474_AXIS_COUNT; ++j)
        actuator_write_u32_le(p + STATUS_HEADER_BYTES + j * 4, (uint32_t)c->measured[j]);
    actuator_write_u32_le(p + STOP_OFFSET, stop_confirmed(c));
    if (snapshot) wb_bus_encode(c, p + STATUS_BYTES);
}

size_t wb_exchange(wb_controller *c, const uint8_t *bytes, size_t n, uint8_t *reply) {
    /* The test peer is request/response. Consume every byte, including a
     * coalesced STOP and partial next frame. Return the last complete reply. */
    size_t reply_size=0;
    actuator_frame_t f;
    for (size_t i=0; i<n; ++i) {
        if (actuator_stream_parser_push(&c->parser,bytes[i],&f) != ACTUATOR_PROTOCOL_OK) continue;
        enum wb_result result = handle(c,&f);
        encode_status(c, &f, result);
        size_t len = 0;
        if (actuator_frame_encode(&f,reply,ACTUATOR_PROTOCOL_MAX_ENCODED_SIZE,&len)
                == ACTUATOR_PROTOCOL_OK) reply_size=len;
        else wb_stop(c, WB_PACKET);
    }
    return reply_size;
}
