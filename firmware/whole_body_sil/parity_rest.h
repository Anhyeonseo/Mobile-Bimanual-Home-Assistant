#ifndef WB_PARITY_REST_H
#define WB_PARITY_REST_H

#include <stdbool.h>
#include <stdint.h>
#include "actuator_core/generated_g474_orin.h"

/* Encoder history is local to one STOP. The lift has its own hold proof. */
typedef struct {
    uint16_t anchor[G474_AXIS_COUNT - 1];
    int8_t edge[G474_AXIS_COUNT - 1];
    uint8_t samples;
    bool extended;
} wb_rest_window;

typedef struct {
    uint16_t baseline[3];
    uint8_t eligible;
} wb_wheel_history;

#endif
