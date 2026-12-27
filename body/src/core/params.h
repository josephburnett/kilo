// params: the board's parameters, compiled in.
//
// Ids, values and bounds come from protocol/model.toml [[params]] through
// the generated header (KILO_PARAM_*), so the board and the mind share one
// table. PARAM_GET answers from it: a board built from another spec shows.
#ifndef KILO_CORE_PARAMS_H
#define KILO_CORE_PARAMS_H
#include <stdint.h>
#include "../proto/kilo_protocol.h"

#define PARAM(name) ((int16_t)KILO_PARAM_##name##_DEFAULT)

// A time param in ticks, for the reflexes.
#define PARAM_TICKS(name) ((uint16_t)(PARAM(name) / KILO_TICK_MS))

// {min, max, value} of a param (id < KILO_PARAM_COUNT).
void param_info(uint8_t id, int16_t out[3]);

#endif
