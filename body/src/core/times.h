// times: what each step of the board's tick costs ([board_stages] in protocol/streams.toml), for BOARD_TIMES. The steps
// follow one another, so one reading of the clock ends a step and begins the next: a lap. The caller marks each at its
// end; a step that comes in two pieces has both added up into its tick's one time.
#ifndef KILO_CORE_TIMES_H
#define KILO_CORE_TIMES_H
#include <stdint.h>
#include "../proto/kilo_protocol.h"

#define BOARD_STAGES (KILO_BOARD_STAGE_LINK_OUT + 1)  // (the last step of the tick)

struct StepTime {
  uint32_t sum_us;
  uint16_t now_us, max_us;  // this tick's so far; the longest
  uint8_t runs;             // the ticks in sum_us
};
// The tick begins (the steps' times of the last one are complete).
void times_tick(void);
// The step under way is over.
void times_lap(uint8_t stage);
// What a step has cost since it was last taken, the tick under way left out; it starts over.
void times_take(uint8_t stage, kilo_board_times_t* m);

#endif
