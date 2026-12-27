// errors: the model's error, from what the body reports every tick while it
// walks (the laptop asks it over a recording: kernel/host/core/replay.cpp):
// measured minus predicted attitude gives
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
constexpr real kErrOffsetS = (real)KILO_LOOP_WALK_ERROR_OFFSET_S;
constexpr int kErrWindowTicks = KILO_LOOP_WALK_ERROR_WINDOW_TICKS;
constexpr int kErrMinSamples = KILO_LOOP_WALK_ERROR_MIN_SAMPLES;
constexpr int kErrMaxLagTicks = KILO_LOOP_WALK_ERROR_LAG_MAX_TICKS;
constexpr real kErrMinSwingDeg = (real)KILO_LOOP_WALK_ERROR_SWING_MIN_DEG;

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

// Samples oldest first: a whole recorded walk, or the tracker's ring.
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

class ErrorTracker {
 public:
  explicit ErrorTracker(real offset_s = kErrOffsetS) : alpha_(kTickMs / (real)1000.0 / offset_s) {}
  void reset();

  // One TELEMETRY in mode STREAM (tick unwrapped; angles in TELEMETRY's 1/16 deg)
  // and the prediction for its tick (null: the reference the body reports,
  // 0 while its balance is off). Returns its error less the offset.
  Attitude add(int64_t tick, int16_t pitch, int16_t roll, int16_t ref_pitch, int16_t ref_roll, int16_t corr_pitch,
               int16_t corr_roll, const Attitude* ref);
  // False with fewer than kErrMinSamples samples.
  bool estimate(ErrorEstimate* out) const { return planner::estimate({ring_, kErrWindowTicks, head_, count_}, out); }

  Attitude offset() const { return offset_; }
  uint32_t count() const { return count_; }

 private:
  ErrorSample ring_[kErrWindowTicks] = {};
  int head_ = 0;  // oldest
  int count_ = 0;
  uint32_t n_ = 0;
  real alpha_;
  Attitude offset_ = {0, 0};
};

}  // namespace planner
}  // namespace kilo

#endif
