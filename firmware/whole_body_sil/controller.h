#ifndef WHOLE_BODY_SIL_CONTROLLER_H
#define WHOLE_BODY_SIL_CONTROLLER_H
/* No HAL or physical IO. The same parser and controller are built for PC and Cortex-M4. */
#include "actuator_core/protocol.h"
#include "sweep.h"
#include "actuator_core/generated_g474_orin.h"

#ifdef WB_PARITY
#include "parity_lift.h"
#include "parity_rest.h"
#endif

#define WB_MAX_BATCH 6u
#define WB_CAPACITY 16u
#define WB_ALL ((1u << G474_AXIS_COUNT) - 1u)
#define WB_MOTOR_BYTES 78u /* 2 x 7 position + (3 wheels and lift) speed */

enum wb_state { WB_LOCKED, WB_READY, WB_ACTIVE, WB_STOPPED, WB_FAULT };
enum wb_result {
    WB_OK, WB_INVENTORY, WB_PROFILE, WB_IDENTITY, WB_ORDER, WB_WRONG_STATE,
    WB_FORMAT, WB_TIME, WB_RANGE, WB_RATE, WB_QUEUE, WB_WATCHDOG,
    WB_FEEDBACK, WB_TRACKING, WB_PACKET, WB_RECHECK
};
typedef struct {
    uint32_t at;
    int32_t value[G474_AXIS_COUNT]; /* 14 microradians, 3 signed wheel raw, lift um */
} wb_sample;
typedef struct wb_controller {
#ifdef WB_PARITY
    wb_parity_lift lift;
    wb_rest_window rest;
    wb_wheel_history wheel_history;
    uint32_t delivery_ms, overload_mask;
    uint8_t first_failure[24];
    uint8_t expected[WB_MOTOR_BYTES], expected_size, overload[14];
    bool delivered, hold_written;
#endif
    wb_sweep poll;
    actuator_stream_parser_t parser;
    uint32_t boot, session, epoch, last_seq, last_rx, last_apply, expires;
    uint32_t now, feedback_ms, mask, stopped_at;
    enum wb_state state;
    enum wb_result fault;
    uint8_t count, quiet_samples, drive_errors;
    wb_sample queue[WB_CAPACITY], anchor;
    int32_t measured[G474_AXIS_COUNT], output[G474_AXIS_COUNT];
} wb_controller;

#ifdef WB_PARITY
/* HAL-free sideband. LE32 tick, power/mode/torque mask, completed bytes. */
bool wb_delivery(wb_controller *c, const uint8_t *receipt, size_t n);
uint32_t wb_evidence(const wb_controller *c);
size_t wb_first_failure(const wb_controller *c, uint8_t *out);
void wb_record_failure(wb_controller *c, uint8_t source, unsigned axis, const wb_reading *r);
#endif
size_t wb_size(void);
/* Inventory records: bus, id, mode, model LE16. Physical scan order is irrelevant. */
void wb_init(wb_controller *c, uint32_t boot, const uint8_t *slots, size_t count);
void wb_feedback(wb_controller *c, const int32_t *values, uint32_t present_mask);
/* Internal commit after a complete, validated register sweep. */
void wb_guard_read(wb_controller *c, unsigned axis, int32_t value, bool moving);
void wb_commit(wb_controller *c, const int32_t *values, uint32_t mask);
void wb_tick(wb_controller *c); /* advance the independent 5 ms controller clock */
size_t wb_exchange(wb_controller *c, const uint8_t *bytes, size_t n, uint8_t *reply);
size_t wb_packets(wb_controller *c, uint8_t *wire);
#endif
