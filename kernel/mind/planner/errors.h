// errors: the model's error over a walk, for the laptop (kernel/host/core/replay.cpp): measured minus predicted attitude
// at every tick gives
// - a steady offset (the mean): a mass or the IMU placed differently from the model;
// - a lag (the shift that best lines the predicted roll up with the
//   measured one, by cross-correlation): + = the servos are slower than the
//   model's servo lag;
// - a spike (the largest error once the offset is out): a bump, a slip.
// Reported only; no model parameter is adjusted from them yet.
#ifndef KILO_MIND_PLANNER_ERRORS_H
#define KILO_MIND_PLANNER_ERRORS_H
#include <stdint.h>
#include "planner/fmath.h"
#include "planner/model.h"
#include "link/consts.h"

namespace kilo {
namespace planner {

constexpr real kTickMs = (real)KILO_TICK_MS;

// (spec [loops.walk])
constexpr int kErrMinSamples = kSpec.loops.walk.error_min_samples;
constexpr int kErrMaxLagTicks = kSpec.loops.walk.error_lag_max_ticks;
constexpr real kErrMinSwingDeg = (real)kSpec.loops.walk.error_swing_min_deg;

struct ErrorSample {
  int64_t tick;  // unwrapped
  real mp, mr;   // measured pitch, roll
  real rp, rr;   // predicted (reference)
  real cp, cr;   // the body's correction
};

struct ErrorEstimate {
  uint32_t samples;
  real offset_pitch_deg, offset_roll_deg;  // rounded to 0.01
  bool has_lag;                            // false: the prediction hardly moves
  real lag_ms, lag_quality;
  real spike_deg;
  real corr_pitch_deg, corr_roll_deg;
};

// Samples oldest first: a whole recorded walk.
struct ErrorSamples {
  const ErrorSample* ring;
  int size, head, n;
  const ErrorSample& at(int i) const { return ring[(head + i) % size]; }
};
// False with fewer than kErrMinSamples samples.
bool estimate(const ErrorSamples& s, ErrorEstimate* out);
// The shift (ticks, lo to hi) that best lines the predicted roll up with the measured one, + the body later, and
// its correlation. False while the prediction hardly moves.
bool best_lag(const ErrorSamples& s, int lo, int hi, int* ticks, real* quality);

}  // namespace planner
}  // namespace kilo

#endif
