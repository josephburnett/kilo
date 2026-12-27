// approach: whether what is ahead comes at him: how fast the range closes, less what his own motion explains (the
// residual), or that his own motion hides it. Part of what the stage state_estimate makes (Kilo::now.sensed.approach).
// Its numbers: spec [loops.range].
//
// 1. How fast the range closes: the median of the steps between the ranges of the last speed_window_s, at least
//    speed_min_points of them: one step, however long, is another thing in the beam and moves it little.
// 2. What he explains of it: his walk ahead by the feet's push in the same time (state/pose.h Sent::at). The push
//    slips, so it is the most he can have moved: something slower than that slip is missed, not taken for a rush.
//    Backing off explains nothing.
// 3. The beam's own turn: his yaw (the gyro's, summed) with the head's pan, and his pitch with the head's tilt.
//    When either went over more than own_sweep_deg in that time, the ranges are of different things and nothing is
//    judged (OWN_MOTION): so it is through much of every walk, turn and trick.
// 4. APPROACHING: a residual closing faster than approach_mm_s for approach_readings ranges within approach_max_mm,
//    until as many slower than approach_release_mm_s, his own motion, or no range.
#ifndef KILO_MIND_PERCEPTION_APPROACH_H
#define KILO_MIND_PERCEPTION_APPROACH_H
#include <stdint.h>
#include "perception/range.h"

namespace kilo {
namespace perception {

class Approach {
 public:
  explicit Approach(const ModelNumbers& n) : n_(n.loops.range) {}
  // One TELEMETRY, after the range was fed it. t in seconds; yaw_dps: the gyro's; pan_deg: where the head is
  // commanded; down_deg: the beam below level; ahead_mm: how far his feet have pushed him since the start.
  void feed(double t, const Range& r, double yaw_dps, double pan_deg, double down_deg, double ahead_mm);

  uint8_t state() const { return state_; }  // enum approach_state
  bool approaching() const { return state_ == KILO_APPROACH_STATE_APPROACHING; }
  // Of the last range judged or not: how fast it closes, what of that is his own, and what is left; the beam's turn.
  double closing_mm_s() const { return closing_; }
  double own_mm_s() const { return own_; }
  double left_mm_s() const { return closing_ - own_; }
  double sweep_deg() const { return sweep_; }

 private:
  struct Pt {
    double t, turn, down, ahead, mm;  // mm < 0: no new range at that reading
  };
  static constexpr int kHist = 64;  // 2.5 s of TELEMETRY: the window is shorter
  const Pt& pt(int i) const { return hist_[(head_ + i) % kHist]; }

  ModelNumbers::Loops::Range n_;
  Pt hist_[kHist];
  int head_ = 0, count_ = 0;
  double turn_ = 0;
  uint8_t state_ = KILO_APPROACH_STATE_NO_RANGE;
  double closing_ = 0, own_ = 0, sweep_ = 0;
  int fast_ = 0, slow_ = 0;
};

}  // namespace perception
}  // namespace kilo

#endif
