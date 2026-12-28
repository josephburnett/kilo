#include "times.h"
#include "link.h"
#include "pgm.h"

static StepTime steps[BOARD_STAGES];
static uint16_t lap_us;

void times_tick(void) {
  for (uint8_t i = 0; i < BOARD_STAGES; i++) {
    StepTime& s = steps[i];
    s.sum_us += s.now_us;
    if (s.now_us > s.max_us) s.max_us = s.now_us;
    s.now_us = 0;
    s.runs++;
  }
  lap_us = link_hal_us();
}

KILO_NOINLINE void times_lap(uint8_t stage) {
  uint16_t t = link_hal_us();
  steps[stage].now_us = (uint16_t)(steps[stage].now_us + (uint16_t)(t - lap_us));
  lap_us = t;
}

void times_take(uint8_t stage, kilo_board_times_t* m) {
  StepTime& s = steps[stage];
  m->stage = stage;
  m->runs = s.runs;
  m->max_us = s.max_us;
  m->sum_us = s.sum_us;
  s.runs = 0;
  s.max_us = 0;
  s.sum_us = 0;
}
