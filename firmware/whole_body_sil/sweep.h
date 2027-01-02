#ifndef WB_SWEEP_H
#define WB_SWEEP_H
#include "actuator_core/generated_g474_orin.h"
#include <stdbool.h>
#include <stddef.h>

#define WB_SNAPSHOT_BYTES (120u + 21u * G474_AXIS_COUNT)
#define WB_MAX_READS 8u
#define WB_PLAN_BYTES (4u + WB_MAX_READS * 12u)
enum wb_read_result {
    WB_GOOD, WB_MISSING, WB_TIMEOUT, WB_CORRUPT, WB_DEVICE, WB_FIELD, WB_LATE, WB_SKIPPED
};
typedef struct {
    uint32_t tick_ms;
    uint16_t offset_us;
    uint8_t code, packet_error, raw[15];
} wb_reading;
typedef struct {
#ifdef WB_PARITY
    /* A retry cannot outlive its tick. A verification stop cannot resume motion. */
    uint32_t last_exception_ms;
    uint8_t retry_bus, retry_slot, retry_count;
    bool exception_seen, retrying;
#endif
    bool enabled, pending, issued, invalid, hold_captured, moving, staging_moving;
    uint8_t phase;
    uint32_t sweep, mask, started_ms;
    int32_t reference[G474_AXIS_COUNT];
    wb_reading staging[G474_AXIS_COUNT], published[G474_AXIS_COUNT];
} wb_sweep;

struct wb_controller;
bool wb_bus_enable(struct wb_controller *c);
/* A plan starts with the tick token, then (bus, slot, launch_us LE16, READ[8]).
 * Completion input: token, then (bus, slot, elapsed_us LE16, len, bytes[len])
 * per slot in plan order. These two buffers are local to the MCU, not UART frames. */
size_t wb_bus_plan(struct wb_controller *c, uint8_t *out);
bool wb_bus_complete(struct wb_controller *c, const uint8_t *rx, size_t n);
void wb_bus_tick(struct wb_controller *c);
void wb_bus_encode(const struct wb_controller *c, uint8_t *out);
#endif
