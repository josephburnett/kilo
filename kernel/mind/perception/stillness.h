// stillness: how still Kilo is, and for how long he has been: one percept, worked out here from every
// TELEMETRY's gyro rates and attitude, part of what the stage state_estimate makes (Kilo::now.sensed.still,
// state/sensed.h). Whoever asks reads it with a bound and a duration of its own from the model; nothing else looks at the rates to decide it.
//
// The bounds (Still), each with a reason of its own:
//   Rest    every rate under the board's own still ([fall] still_dps): he has come to rest. The state
//           estimate (intent/estimate.h) and the get-up's wait before the throw;
//   Roll    the roll's rate alone under it: the throw no longer rolls him;
//   Floor   every rate under [loops.still] floor_dps and the attitude within floor_drift_deg of where this
//           stillness began: as still as on a floor, no hand holding him. The get-up by himself;
//   Level   pitch and roll rates under level_dps: the yaw rate then is the gyro's own offset, so the yaw is
//           not asked (engine/heading.h GyroBias);
//   Held    pitch and roll rates under held_dps: a pose held, not a move. The laptop asks, over a recording.
// moved() is how far the attitude went over a window of the reader's own: the self-measurement's start, a
// pick-up, the quiet before a tap. calm() is that under the one bound calm_deg over nearly all of the window:
// what an attitude is learned from, and what ends a pick-up (perception/percepts.h).
#ifndef KILO_MIND_PERCEPTION_STILLNESS_H
#define KILO_MIND_PERCEPTION_STILLNESS_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace perception {

enum class Still : uint8_t { Rest, Roll, Floor, Level, Held, kCount };

// How far the attitude moved over a window, peak to peak: the larger of pitch's and roll's.
struct Moved {
  int32_t a16 = 0;
  uint32_t readings = 0;  // in the window
  uint64_t span_us = 0;   // from its first reading to its last
};

class Stillness {
 public:
  // The model's numbers: [loops.still] and [fall] still_dps.
  explicit Stillness(const ModelNumbers& n) : n_(n.loops.still), rest_a16_(n.fall.still_dps * 16) {}
  // Every TELEMETRY (at_us: when it was taken), before anything that reads it. settled: its attitude is to be believed
  // (state/reading.h); while it is not, nothing is said that needs one: not Floor, not moved(), not calm().
  void on_telemetry(uint64_t at_us, const kilo_telemetry_t& t, bool settled = true);

  // The last reading was still by this bound.
  bool still(Still s) const { return run_[(int)s].readings != 0; }
  // Readings in a row, up to the last.
  uint32_t readings(Still s) const { return run_[(int)s].readings; }
  // How long, up to now_us (0: not still).
  uint64_t for_us(Still s, uint64_t now_us) const {
    const Run& r = run_[(int)s];
    return r.readings != 0 && now_us > r.since_us ? now_us - r.since_us : 0;
  }
  // The largest of the last reading's three rates (a16/s).
  int32_t rate_a16() const { return rate_a16_; }
  const ModelNumbers::Loops::Still& numbers() const { return n_; }
  // The attitude's movement over the window_us up to at_us (at most 2.5 s back from the last reading).
  Moved moved(uint64_t at_us, uint64_t window_us) const;
  // It moved less than calm_deg over them, with readings for calm_span of them.
  bool calm(uint64_t at_us, uint64_t window_us) const;

 private:
  struct Run {
    uint64_t since_us = 0;
    uint32_t readings = 0;
  };
  struct Seen {
    uint64_t at_us;
    int16_t pitch, roll;
  };
  static constexpr int kSeen = 128;  // 2.5 s of them at 50 a second
  void step(Still s, bool still, uint64_t at_us);

  ModelNumbers::Loops::Still n_;
  int32_t rest_a16_;
  Run run_[(int)Still::kCount];
  int32_t rate_a16_ = 0;
  int16_t floor_pitch_ = 0, floor_roll_ = 0;  // the attitude where the Floor stillness began
  Seen seen_[kSeen] = {};
  int seen_head_ = 0, seen_n_ = 0;
};

}  // namespace perception
}  // namespace kilo

#endif
