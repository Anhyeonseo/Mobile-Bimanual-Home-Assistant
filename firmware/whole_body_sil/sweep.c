/* HAL-free paired-bus polling. The caller owns the UARTs, RX isolation and
 * the tick timer. A parity re-read uses reserved slots in the same tick. */
#include "supervision.h"
#include "actuator_core/sts3215_packet.h"
#include "actuator_core/sts3215_response.h"
#include <string.h>

_Static_assert(WB_SNAPSHOT_BYTES == 498 && WB_SNAPSHOT_BYTES <= ACTUATOR_PROTOCOL_MAX_PAYLOAD,
               "unexpected TLM1 size");
enum {
    NONE = 255, BUSES = 2, SLOTS = 4,
    START_US = 600, SLOT_US = 1000, END_US = 900,
    WIRE_US = 290, ERROR_WIRE_US = 140,
    STATUS_REGISTER = 56, STATUS_WIDTH = 15,
    ERROR_BYTES = 6, RESPONSE_BYTES = ERROR_BYTES + STATUS_WIDTH,
    MAX_LOAD_RAW = 1000, MIN_DECIVOLTS = 90, MAX_DECIVOLTS = 135,
    MAX_CELSIUS = 70, MAX_CURRENT_RAW = 511,
    HALF_JAW_COUNT = 357,
    TOKEN_BYTES = 4, SLOT_HEADER_BYTES = 5, EXCEPTION_WINDOW_MS = 250
};
_Static_assert(BUSES * SLOTS == WB_MAX_READS, "unexpected bus plan size");
/* Axis indices (not servo IDs). The last tick clusters the four channels
 * needed on each arm. Slots at matching offsets run on independent UARTs. */
static const uint8_t axes[WB_SWEEP_PHASES][BUSES][SLOTS] = {
    {{14,15,16,NONE}, {7,NONE,NONE,NONE}},
    {{0,3,NONE,NONE}, {10,NONE,NONE,NONE}},
    {{5,17,NONE,NONE}, {12,NONE,NONE,NONE}},
    {{6,1,2,4}, {13,8,9,11}}
};

bool wb_bus_enable(wb_controller *c) {
    if (c->poll.enabled || c->state!=WB_LOCKED || c->now) return false;
    c->poll.enabled=true;
    for (unsigned i=0;i<G474_AXIS_COUNT;i++) c->poll.published[i].code=WB_MISSING;
    return true;
}

static void invalidate(wb_controller *c) {
    c->poll.invalid=true;
#ifdef WB_PARITY
    if (!c->poll.retrying) c->poll.retry_count=0;
#endif
    wb_commit(c,NULL,0); /* latched fault, discard pending motion */
}

void wb_bus_tick(wb_controller *c) {
    wb_sweep *s=&c->poll;
    if (s->pending) {
        /* A missing completion can't be overwritten by a later DMA block. */
#ifdef WB_PARITY
        if (s->retrying) {
            unsigned axis=axes[s->phase][s->retry_bus][s->retry_slot];
            wb_record_failure(c,WB_FAILURE_READ,axis,&s->staging[axis]);
        }
#endif
        invalidate(c);
        s->phase=0;
    }
#ifdef WB_PARITY
    s->retrying=false;
    s->retry_count=0;
    if (c->fault == WB_RECHECK && c->now - s->last_exception_ms > 2 * WB_SWEEP_MS)
        invalidate(c);
#endif
    if (s->phase==0) {
        s->started_ms=c->now - WB_TICK_MS;
        s->invalid=false;
        s->staging_moving=false;
        memset(s->staging,0,sizeof s->staging);
        for (unsigned i=0;i<G474_AXIS_COUNT;i++) s->staging[i].code=WB_MISSING;
    }
    s->pending=true;
    s->issued=false;
}

/* Map the optional second transaction onto unused physical slots. There
 * must be a full idle slot between the lost reply and the new request. */
static unsigned scheduled(const wb_sweep *s, unsigned bus, unsigned slot, unsigned *launch) {
#ifdef WB_PARITY
    if (s->retrying) {
        if (bus != s->retry_bus || slot >= s->retry_count) return NONE;
        *launch = SLOTS - s->retry_count + slot;
        slot += s->retry_slot;
    } else
#endif
        *launch = slot;
    return axes[s->phase][bus][slot];
}

size_t wb_bus_plan(wb_controller *c, uint8_t *out) {
    wb_sweep *s=&c->poll;
    if (!out || !s->pending || s->issued) return 0;
    size_t n = TOKEN_BYTES;
    actuator_write_u32_le(out,c->now);
    for (unsigned bus=0;bus < BUSES;bus++) {
        for (unsigned j=0;j < SLOTS;j++) {
            unsigned launch;
            unsigned i=scheduled(s,bus,j,&launch);
            if (i==NONE) break;
            if (g474_axes[i].bus!=bus ||
                actuator_sts3215_build_read(g474_axes[i].motor_id, STATUS_REGISTER, STATUS_WIDTH, out+n+4)
                    !=ACTUATOR_STS3215_PACKET_OK) {
                invalidate(c);
                return 0;
            }
            out[n]=bus;
            out[n+1]=launch;
            actuator_write_u16_le(out+n+2,START_US+SLOT_US*launch);
            s->reference[i]=c->output[i];
            n+=12;
        }
    }
    s->issued=true;
    return n;
}

static int32_t speed(const uint8_t *raw) {
    uint16_t u=actuator_read_u16_le(raw+2);
    return (u&0x8000) ? -(int32_t)(u&0x7fff) : u;
}

/* Fixture-only transformation. Physical encoders require individual zero,
 * direction, lift homing/unwrap and travel calibration before use. */
static int32_t reading(const wb_controller *c, unsigned axis, const uint8_t *raw) {
    if (axis == WB_LIFT_AXIS) return wb_lift_height_um(c, raw);
    if (wb_wheel(axis)) return speed(raw);
    int32_t offset = (int32_t)actuator_read_u16_le(raw) - WB_CENTER_COUNTS;
    int32_t angle = (int32_t)(((int64_t)offset * WB_TURN_URAD +
        (offset < 0 ? -WB_CENTER_COUNTS : WB_CENTER_COUNTS)) / G474_RAW_UNITS_PER_TURN);
    if (!wb_jaw(axis)) return angle;
    int32_t width = (int32_t)((int64_t)angle * WB_JAW_SCALE_DEN / WB_JAW_SCALE_NUM) - WB_JAW_PRELOAD;
    /* At either end allow at most one half-count of pinion quantization. */
    if (width < 0 && width >= -HALF_JAW_COUNT) return 0;
    if (width > WB_JAW_MAX && width <= WB_JAW_MAX + HALF_JAW_COUNT) return WB_JAW_MAX;
    return width;
}

static uint8_t parse(wb_controller *c, wb_reading *r, unsigned i, const uint8_t *p,
                     unsigned n, unsigned elapsed) {
    if (!n) return WB_TIMEOUT;
#ifndef WB_PARITY
    if (elapsed>END_US) return WB_LATE;
#endif
    if ((n != RESPONSE_BYTES && n != ERROR_BYTES) ||
        elapsed < (unsigned)(n == RESPONSE_BYTES ? WIRE_US : ERROR_WIRE_US)) return WB_CORRUPT;
    actuator_sts_response_t reply;
    actuator_sts_response_init(&reply,g474_axes[i].motor_id, STATUS_WIDTH);
    actuator_sts_response_result_t result=ACTUATOR_STS_RESPONSE_NEED_MORE;
    for (unsigned j=0;j<n;j++) {
        result=actuator_sts_response_push(&reply,p[j]);
        if (result!=ACTUATOR_STS_RESPONSE_NEED_MORE && j+1!=n) return WB_CORRUPT;
    }
    if (result==ACTUATOR_STS_RESPONSE_STATUS_ERROR) {
        r->packet_error=reply.servo_status;
        return WB_DEVICE;
    }
    if (result!=ACTUATOR_STS_RESPONSE_FRAME_READY || n != RESPONSE_BYTES || reply.discarded_bytes)
        return WB_CORRUPT;
    memcpy(r->raw,actuator_sts_response_data(&reply), sizeof r->raw);
    const uint8_t *a=r->raw;
    if (a[9]) return WB_DEVICE;
    /* Bench validation bands, not identified operating limits. */
    if (actuator_read_u16_le(a) >= G474_RAW_UNITS_PER_TURN || (a[5] & 0xf8) ||
        (actuator_read_u16_le(a + 4) & 0x3ff) > MAX_LOAD_RAW ||
        a[6] < MIN_DECIVOLTS || a[6] > MAX_DECIVOLTS || a[7] > MAX_CELSIUS ||
        a[10] > 1 || (actuator_read_u16_le(a + 13) & 0x7fff) > MAX_CURRENT_RAW) return WB_FIELD;
    /* Only the selected lift profile can interpret the encoder's wrap. */
    if (i != WB_LIFT_AXIS && !wb_in_range(i, reading(c, i, a))) return WB_FIELD;
#ifdef WB_PARITY
    /* Never advance the lift, overload dwell or tracking state twice in
     * one tick. A late but intact hazardous reading cannot be retried away. */
    if (elapsed>END_US) {
        if ((actuator_read_u16_le(a+13)&0x7fff)>=WB_CURRENT_LIMIT_RAW ||
            (actuator_read_u16_le(a+4)&0x3ff)>=WB_ARM_LOAD_TRIP_RAW) return WB_FIELD;
        return WB_LATE;
    }
#endif
    return wb_register_safe(c, i, a) ? WB_GOOD : WB_FIELD;
}

static void publish(wb_controller *c) {
    wb_sweep *s=&c->poll;
    int32_t values[G474_AXIS_COUNT];
    s->moving=s->staging_moving;
    s->mask=0;
    if (++s->sweep==0) ++s->sweep;
    memcpy(s->published,s->staging,sizeof s->published);
    for (unsigned i=0;i<G474_AXIS_COUNT;i++) {
        const wb_reading *r=s->published+i;
        if (r->code!=WB_GOOD) continue;
        s->mask|=1u<<i;
        values[i]=reading(c,i,r->raw);
    }
    if (s->mask!=WB_ALL || s->invalid) {
#ifdef WB_PARITY
        /* Diagnostic data from a cancelled sweep cannot authorize motion.
         * A second read error already took the fail-closed path below. */
        if (c->state==WB_STOPPED && c->fault==WB_RECHECK) return;
#endif
        invalidate(c);
        return;
    }
#ifdef WB_PARITY
    if (c->state==WB_STOPPED && c->fault==WB_RECHECK &&
        (int32_t)(s->started_ms-c->stopped_at)>=0)
        c->fault=WB_OK;  /* Still latched. Normal STOP evidence is required. */
#endif
    wb_commit(c,values,WB_ALL);
    /* Partial pre-stop sweeps and nonzero drive/arm speed never confirm rest. */
    if (s->moving || (int32_t)(s->started_ms-c->stopped_at)<0) c->quiet_samples=0;
}

#ifdef WB_PARITY
/* Admit only a missing reply, a late validated frame or a checksum failure
 * in an otherwise addressed full frame. Never publish the original. */
static bool isolated_transport(const wb_reading *r, unsigned i, const uint8_t *p,
                               unsigned n, unsigned elapsed) {
    if (r->code==WB_TIMEOUT) return !n && elapsed==END_US;
    if (r->code==WB_LATE) return elapsed<=SLOT_US;
    if (r->code!=WB_CORRUPT || n!=RESPONSE_BYTES || elapsed<WIRE_US || elapsed>END_US ||
        p[0]!=255 || p[1]!=255 || p[2]!=g474_axes[i].motor_id ||
        p[3]!=STATUS_WIDTH+2 || p[4] || p[5+9]) return false;
    uint8_t sum=0;
    for (unsigned k=2;k<n;k++) sum+=p[k];
    return sum!=255;
}

static bool recover_read(wb_controller *c, unsigned bus, unsigned slot) {
    wb_sweep *s=&c->poll;
    if (c->state!=WB_ACTIVE || s->invalid || s->retry_count ||
        (s->exception_seen && c->now-s->last_exception_ms<EXCEPTION_WINDOW_MS))
        return false;
    s->last_exception_ms=c->now;
    s->exception_seen=true;
    unsigned used=slot+1;
    while (used<SLOTS && axes[s->phase][bus][used]!=NONE) ++used;
    if (used+2<=SLOTS) {
        /* Reissue the affected tail only. No stale response or position
         * is substituted, and no additional output tick can pass. */
        s->retry_bus=bus;
        s->retry_slot=slot;
        s->retry_count=used-slot;
    } else {
        wb_stop(c,WB_OK);
        c->fault=WB_RECHECK;
        c->mask=0;
        s->invalid=true;
    }
    return true;
}
#endif

/* Consume one UART in slot order. A bad servo reply quarantines the rest
 * of that UART. Malformed completion metadata rejects the entire block. */
static bool complete_bus(wb_controller *c, unsigned bus, const uint8_t *rx, size_t n, size_t *offset) {
    wb_sweep *s = &c->poll;
    bool skip = false;
    for (unsigned slot = 0; slot < SLOTS; ++slot) {
        unsigned launch;
        unsigned axis = scheduled(s,bus,slot,&launch);
        if (axis == NONE) break;
        size_t k = *offset;
        if (k + SLOT_HEADER_BYTES > n || rx[k] != bus || rx[k + 1] != launch) return false;
        unsigned elapsed = actuator_read_u16_le(rx + k + 2), len = rx[k + 4];
        if (k + SLOT_HEADER_BYTES + len > n) return false;
#ifdef WB_PARITY
        if (skip && s->retry_count && !s->retrying && (len || elapsed)) return false;
#endif
        wb_reading *r = &s->staging[axis];
        r->tick_ms = c->now;
        r->offset_us = WB_TICK_MS * 1000 - (START_US + launch * SLOT_US);
        r->code = skip ? WB_SKIPPED :
            parse(c, r, axis, rx + k + SLOT_HEADER_BYTES, len, elapsed);
        if (r->code == WB_GOOD) {
            bool moving = r->raw[10] != 0 || speed(r->raw) != 0;
            s->staging_moving |= moving;
            wb_guard_read(c, axis, reading(c, axis, r->raw), moving);
        } else if (!skip) {
#ifdef WB_PARITY
            if (!isolated_transport(r,axis,rx+k+SLOT_HEADER_BYTES,len,elapsed) ||
                !recover_read(c,bus,slot))
#endif
            {
                wb_record_failure(c, WB_FAILURE_READ, axis, r);
                invalidate(c);
            }
            skip = true;
        }
        *offset += SLOT_HEADER_BYTES + len;
    }
    return true;
}

bool wb_bus_complete(wb_controller *c, const uint8_t *rx, size_t n) {
    wb_sweep *s = &c->poll;
    if (!s->issued || !s->pending || !rx || n < TOKEN_BYTES || actuator_read_u32_le(rx) != c->now)
        return false;
    if (!wb_delivery_current(c)) invalidate(c);
    size_t offset = TOKEN_BYTES;
    for (unsigned bus = 0; bus < BUSES; ++bus)
        if (!complete_bus(c, bus, rx, n, &offset)) goto malformed;
    if (offset != n) goto malformed;
#ifdef WB_PARITY
    if (s->retry_count && !s->retrying && c->state==WB_ACTIVE) {
        s->retrying=true;
        s->issued=false;
        return true;
    }
    s->retrying=false;
    s->retry_count=0;
#endif
    s->pending = false;
    s->phase = (s->phase + 1) % WB_SWEEP_PHASES;
    if (!s->phase) publish(c);
    return true;
malformed:
    s->pending = false;
    s->phase = 0;
#ifdef WB_PARITY
    s->retrying = false;
#endif
    invalidate(c);
    return false;
}

void wb_bus_encode(const wb_controller *c, uint8_t *out) {
    const wb_sweep *s=&c->poll;
    memcpy(out,"TLM1",4);
    actuator_write_u32_le(out+4,s->sweep);
    actuator_write_u32_le(out+8,s->mask);
    for (unsigned i=0;i<G474_AXIS_COUNT;i++) {
        const wb_reading *r=s->published+i;
        uint8_t *a=out+12+i*21;
        a[0]=g474_axes[i].bus;
        a[1]=g474_axes[i].motor_id;
        a[2]=r->code;
        a[3]=r->packet_error;
        uint32_t dt=c->now-r->tick_ms;
        uint32_t age=dt>65 ? UINT16_MAX : dt*1000+r->offset_us;
        if (age>UINT16_MAX || r->code==WB_MISSING || r->code==WB_SKIPPED) age=UINT16_MAX;
        actuator_write_u16_le(a+4,(uint16_t)age);
        memcpy(a+6, r->raw, sizeof r->raw);
    }
}
