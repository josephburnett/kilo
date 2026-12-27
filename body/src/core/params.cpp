#include "params.h"
#include "pgm.h"

static const int16_t PARAM_TABLE[KILO_PARAM_COUNT][3] PROGMEM = KILO_PARAM_TABLE_INIT;

void param_info(uint8_t id, int16_t out[3]) {
  for (uint8_t i = 0; i < 3; i++) out[i] = PGM_I16(&PARAM_TABLE[id][i]);
}
