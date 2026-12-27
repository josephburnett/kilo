// ultrasonic: something near, approaching or gone, as events, from the one range (perception/range.h Range, which
// filters the sensor and holds the zones) and the one judgement of what comes at him (perception/approach.h).
//
// Events: near and clear when the range's near and clear begin (the first zone after the start is silent
// unless it is near), approaching at most once per approach_cooldown_s. Its numbers: spec [loops.range].
#ifndef KILO_MIND_PERCEPTION_ULTRASONIC_H
#define KILO_MIND_PERCEPTION_ULTRASONIC_H
#include <stdint.h>
#include "perception/events.h"
#include "perception/approach.h"
#include "perception/range.h"

namespace kilo {
namespace perception {

class UltrasonicDetector {
 public:
  // The range and the approach after each TELEMETRY it was fed (t in seconds).
  void feed(double t, const Range& r, const Approach& a, PerceptEvents& out);

  bool near() const { return near_; }
  bool clear() const { return clear_; }
  bool approaching() const { return approaching_; }

 private:
  bool known_ = false;  // something has been seen, or nothing for long enough to say so
  bool near_ = false, clear_ = false;
  bool approaching_ = false;
  bool has_last_approach_ = false;
  double last_approach_ev_ = 0;
};

}  // namespace perception
}  // namespace kilo

#endif
