// walk_error: the model's error over a walk: measured minus predicted attitude at every tick gives
// - a steady offset (the mean): a mass or the IMU placed differently from the model;
// - a lag (the shift that makes the predicted roll most like the measured one: learn/lag.h, as for any two sources): + = the
//   servos are slower than the model's servo lag;
// - a spike (the largest error once the offset is out): a bump, a slip.
// Reported only (kilo.logs.walkrec). Its numbers are [loops.walk] error_*'s.
#ifndef KILO_MIND_LEARN_WALK_ERROR_H
#define KILO_MIND_LEARN_WALK_ERROR_H
#include "learn/lag.h"

namespace kilo {
namespace learn {

struct WalkReading {
  int64_t tick;           // unwrapped, rising
  double pitch, roll;     // measured
  double ref_pitch, ref_roll;  // predicted
  double corr_pitch, corr_roll;  // the body's correction
};
struct WalkError {
  int samples = 0;
  double offset_pitch = 0, offset_roll = 0;  // deg
  double lag_ms = NAN, corr = NAN;           // NAN: the prediction hardly moves, or the likest lag is the last looked at
  double spike = 0;
  double corr_pitch = 0, corr_roll = 0;
};
// A whole recorded walk. False: too few readings.
bool walk_error(const planner::BodyModel& m, const std::vector<WalkReading>& walk, WalkError* out);
// How many ticks, from lo to hi, the measured roll comes after the predicted one.
Likest walk_lag(const planner::BodyModel& m, const std::vector<WalkReading>& walk, int lo, int hi);

}  // namespace learn
}  // namespace kilo

#endif
