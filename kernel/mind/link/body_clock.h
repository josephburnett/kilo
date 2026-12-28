// body_clock: the board's clock by the mind's. Every reading of the board carries the tick it was taken in; the mind
// knows only when it read it from the line, some of a loop pass after it came. Both the tick to send a pose for
// (the walker, the player, the self-measurement) and when a reading was taken come from the one of the stage board_clock
// (cross/checks.h).
#ifndef KILO_MIND_LINK_BODY_CLOCK_H
#define KILO_MIND_LINK_BODY_CLOCK_H
#include <stdint.h>
#include "link/consts.h"
#include "proto/kilo_model.h"

namespace kilo {

constexpr int kClockWindow = kSpec.loops.feed.clock_window_frames;  // (it sizes the clock's memory)

// The body's tick, estimated from TELEMETRY arrival times (the body's
// clock): body time = local time + the largest (tick x 20 ms - arrival)
// of the window, the least delayed frame; restarted from the newest frames
// when clock_reset_frames in a row are more than clock_behind_ticks below that maximum
// (the body's tick fell back after a stall of its loop).
class BodyClock {
 public:
  void reset();
  // One TELEMETRY: its u16 tick and arrival (us). Returns the tick unwrapped. n: any table with [loops.feed]'s numbers.
  template <class Feed>
  int64_t add(uint16_t raw_tick, uint64_t rx_us, const Feed& n) {
    return add(raw_tick, rx_us, n.clock_behind_ticks, n.clock_reset_frames);
  }
  // The body's tick (fractional) at local time t_us; false before any TELEMETRY.
  bool now(uint64_t t_us, double* tick) const;
  int64_t tick() const { return tick_; }
  uint32_t resets() const { return resets_; }
  // How much later than the least delayed frame of the window one came (us, at rx_us with tick()'s number).
  int64_t late_us(uint64_t rx_us) const { return (int64_t)rx_us + max_ - tick_ * (int64_t)kTickUs; }

 private:
  int64_t add(uint16_t raw_tick, uint64_t rx_us, int behind_ticks, int reset_frames);
  int64_t offs_[kClockWindow] = {};  // tick x 20 ms - arrival, us; a ring
  int head_ = 0, n_ = 0;
  bool has_raw_ = false;
  uint16_t raw_ = 0;
  int64_t max_ = 0;
  int below_ = 0;
  int64_t tick_ = 0;
  uint32_t resets_ = 0;
};

}  // namespace kilo

#endif
