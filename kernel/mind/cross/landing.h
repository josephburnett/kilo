// landing: that he came down hard: from his feet, still turning fast as the floor stopped him. Two sources have to say it.
// The gyro: his body turned end over end or sideways faster than any move he stands through turns him. The accelerometer:
// within a moment of that it felt a knock no turn in the air gives. The board tells a fall only by an attitude past its
// limits, and one onto his face ends nearly level.
//
// What strikes the floor while he is down already (a fall's own rocking, a get-up's throw onto his feet) is no landing
// of this kind: he was not on his feet. The numbers: [loops.landing].
//
// Run on every IMU_RAW. For the recording: HARD_LANDING, a moment after it began. Nothing he does goes by it; the run card, the plays'
// outcomes and so the limits do (kernel/host/core/falls.h).
#ifndef KILO_MIND_CROSS_LANDING_H
#define KILO_MIND_CROSS_LANDING_H
#include <stdint.h>
#include "cross/samples.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {
struct Body;
struct Sensed;
}
namespace cross {

struct Landing {
  bool due = false;  // `record` is to be recorded: one is whole
  kilo_rec_hard_landing_t record = {};

 private:
  friend void landing(const state::Body&, const Samples&, const state::Sensed&, Landing*);
  int64_t seen_us_ = 0;  // the samples up to here are gone over
  int64_t from_us_ = 0;  // the one under way began (0: none)
};
void landing(const state::Body& body, const Samples& imu_raw, const state::Sensed& sensed, Landing* out);

}  // namespace cross
}  // namespace kilo

#endif
