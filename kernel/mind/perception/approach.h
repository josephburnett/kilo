// approach: whether what is ahead comes at him: how fast the range closes, less what his own motion explains (the
// residual), or that his own motion hides it. Part of what the stage state_estimate makes (Kilo::now.sensed.approach).
// Its numbers: spec [loops.range].
//
// 1. How fast the range closes: the median of the steps between the ranges of the last speed_window(): speed_steps of
//    the sensor's own, at least speed_min_points ranges of them: one step, however long, is another thing in the beam and moves it little.
// 2. What he explains of it: his walk ahead by the feet's push in the same time (state/pose.h Sent::at). The push
//    slips, so it is the most he can have moved: something slower than that slip is missed, not taken for a rush.
//    Backing off explains nothing.
// 3. The beam's own turn: his yaw (the gyro's, summed) with the head's pan, and his pitch with the head's tilt.
//    When either went over more than own_sweep_deg in that time, the ranges are of different things and nothing is
//    judged (OWN_MOTION): so it is through much of every walk, turn and trick.
// 4. APPROACHING: a residual closing faster than approach_mm_s for approach_readings ranges within approach_max_mm,
//    until as many slower than approach_release_mm_s, his own motion, or no range. approach_mm_s is chosen; the same
//    by the bound that was measured (approach_hourly_mm_s) is worked out beside it, for the record (hourly()).
#ifndef KILO_MIND_PERCEPTION_APPROACH_H
#define KILO_MIND_PERCEPTION_APPROACH_H
#include <stdint.h>
#include "perception/range.h"

namespace kilo {
namespace perception {

// The time those steps take, s, and half a step: the clock's jitter then never decides whether the last of them is in.
inline double speed_window_s(const ModelNumbers& n) { return (n.loops.range.speed_steps + 0.5) * n.params.us_period_ticks * KILO_TICK_MS / 1000; }

class Approach {
 public:
  explicit Approach(const ModelNumbers& n) : n_(n.loops.range), window_s_(speed_window_s(n)) {}
  // One TELEMETRY, after the range was fed it. t in seconds; yaw_dps: the gyro's; pan_deg: where the head is
  // commanded; down_deg: the beam below level; ahead_mm: how far his feet have pushed him since the start.
  void feed(double t, const Range& r, double yaw_dps, double pan_deg, double down_deg, double ahead_mm);

  uint8_t state() const { return state_; }  // enum approach_state
  bool approaching() const { return state_ == KILO_APPROACH_STATE_APPROACHING; }
  bool hourly() const { return hourly_.on; }  // by the measured bound
  // Of the last range judged or not: how fast it closes, what of that is his own, and what is left; the beam's turn.
  double closing_mm_s() const { return closing_; }
  double own_mm_s() const { return own_; }
  double left_mm_s() const { return closing_ - own_; }
  double sweep_deg() const { return sweep_; }
  // How far the beam turned or tilted over the whole of that time, whatever it read (a range or none): his head's own
  // move and his body's turn. For whoever asks whether a look of his own has just turned the beam (guard/guard.h looked_at).
  double beam_deg() const { return beam_; }

 private:
  struct Pt {
    double t, turn, down, ahead, mm;  // mm < 0: no new range at that reading
  };
  static constexpr int kHist = 64;  // 2.5 s of TELEMETRY: the window is shorter
  const Pt& pt(int i) const { return hist_[(head_ + i) % kHist]; }

  // Something comes faster than a bound: on after so many ranges in a row past it, off after as many under the release.
  struct Rush {
    bool on = false;
    int in_row = 0;  // toward the other
    void see(bool counts, int readings) {
      in_row = counts ? in_row + 1 : 0;
      if (in_row >= readings) on = !on, in_row = 0;
    }
  } rush_, hourly_;

  ModelNumbers::Loops::Range n_;
  double window_s_;
  Pt hist_[kHist];
  int head_ = 0, count_ = 0;
  double turn_ = 0;
  uint8_t state_ = KILO_APPROACH_STATE_NO_RANGE;
  double closing_ = 0, own_ = 0, sweep_ = 0, beam_ = 0;
};

}  // namespace perception
}  // namespace kilo

#endif
