// ultrasonic: something near, approaching or gone, from the one range (perception/range.h Range, which
// filters the sensor and holds the zones). kilo/perception/ultrasonic.py is its reference.
//
// 1. range rate (mm/s, negative = closer) by least squares over the ranges of the last speed_window_s (at
//    least speed_min_points of them); a jump over jump_mm restarts the window, so that something crossing
//    the beam is no approach;
// 2. approaching: closing faster than approach_mm_s for approach_readings ranges within approach_max_mm,
//    released after as many slower than approach_release_mm_s, or when there is no range.
//
// Events: near and clear when the range's near and clear begin (the first zone after the start is silent
// unless it is near), approaching at most once per approach_cooldown_s. Its numbers: spec [loops.range].
#ifndef KILO_MIND_PERCEPTION_ULTRASONIC_H
#define KILO_MIND_PERCEPTION_ULTRASONIC_H
#include <stdint.h>
#include "perception/events.h"
#include "perception/range.h"

namespace kilo {
namespace perception {

class UltrasonicDetector {
 public:
  // The range after each TELEMETRY it was fed (t in seconds).
  void feed(double t, const Range& r, PerceptEvents& out);

  bool near() const { return near_; }
  bool clear() const { return clear_; }
  bool approaching() const { return approaching_; }

 private:
  struct Pt {
    double t, v;
  };
  static constexpr int kHist = 64;  // 5 s of the board's readings: the window is shorter
  void approach_step(const ModelNumbers::Loops::Range& n, double t, double f, PerceptEvents& out);
  void hist_pop_front();
  const Pt& hist(int i) const { return hist_[(hist_head_ + i) % kHist]; }

  Pt hist_[kHist];
  int hist_head_ = 0, hist_n_ = 0;
  bool has_rate_ = false;
  double rate_ = 0;
  bool known_ = false;  // something has been seen, or nothing for long enough to say so
  bool near_ = false, clear_ = false;
  bool approaching_ = false;
  int neg_n_ = 0;
  int rel_n_ = 0;
  bool has_last_approach_ = false;
  double last_approach_ev_ = 0;
};

}  // namespace perception
}  // namespace kilo

#endif
