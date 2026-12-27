#include "perception/ultrasonic.h"
#include "util/dmath.h"

namespace kilo {
namespace perception {

const char* percept_name(Percept p) {
  switch (p) {
    case Percept::Near: return "near";
    case Percept::Approaching: return "approaching";
    case Percept::Clear: return "clear";
    case Percept::Tilted: return "tilted";
    case Percept::Level: return "level";
    case Percept::PickedUp: return "picked_up";
    case Percept::PutDown: return "put_down";
    case Percept::Tap: return "tap";
    case Percept::Pet: return "pet";
    case Percept::Startle: return "startle";
    default: return "?";
  }
}

const char* tilt_direction_name(TiltDirection d) {
  switch (d) {
    case TiltDirection::NoseDown: return "nose_down";
    case TiltDirection::NoseUp: return "nose_up";
    case TiltDirection::RightUp: return "right_up";
    case TiltDirection::LeftUp: return "left_up";
    default: return "";
  }
}

void UltrasonicDetector::hist_pop_front() {
  hist_head_ = (hist_head_ + 1) % kHist;
  hist_n_--;
}

void UltrasonicDetector::feed(double t, const Range& r, PerceptEvents& out) {
  const ModelNumbers::Loops::Range& n = r.numbers();
  const bool near = r.near(), clear = r.clear();
  if (near && !near_) {
    PerceptEvent& e = out.add(t, Percept::Near);
    e.has_a = true;
    e.a = r.mm();
  }
  if (clear && !clear_ && known_) {
    PerceptEvent& e = out.add(t, Percept::Clear);
    e.has_a = r.has();
    e.a = r.mm();
    e.no_echo = !r.has();
  }
  near_ = near;
  clear_ = clear;
  known_ = known_ || r.has() || clear;
  if (!r.has()) {
    hist_head_ = hist_n_ = 0;
    has_rate_ = false;
    approaching_ = false;
    neg_n_ = rel_n_ = 0;
    return;
  }
  if (!r.renewed()) return;
  const double f = r.mm();
  if (hist_n_ > 0 && d_fabs(f - hist(hist_n_ - 1).v) > n.jump_mm) hist_head_ = hist_n_ = 0;
  if (hist_n_ == kHist) hist_pop_front();
  hist_[(hist_head_ + hist_n_++) % kHist] = {t, f};
  while (hist_n_ > 0 && t - hist(0).t > n.speed_window_s) hist_pop_front();
  has_rate_ = hist_n_ >= n.speed_min_points;
  if (has_rate_) {  // _slope(): least squares, Python's sums
    PySum st, sv;
    for (int i = 0; i < hist_n_; i++) {
      st.add(hist(i).t);
      sv.add(hist(i).v);
    }
    double tm = st.value() / hist_n_, vm = sv.value() / hist_n_;
    PySum sxx, sxy;
    for (int i = 0; i < hist_n_; i++) {
      double dt = hist(i).t - tm;
      sxx.add(dt * dt);
    }
    double xx = sxx.value();
    if (xx <= 0) {
      rate_ = 0.0;
    } else {
      for (int i = 0; i < hist_n_; i++) sxy.add((hist(i).t - tm) * (hist(i).v - vm));
      rate_ = sxy.value() / xx;
    }
  }
  approach_step(n, t, f, out);
}

void UltrasonicDetector::approach_step(const ModelNumbers::Loops::Range& n, double t, double f, PerceptEvents& out) {
  if (has_rate_ && rate_ < n.approach_mm_s && f <= n.approach_max_mm) neg_n_++;
  else neg_n_ = 0;
  if (!approaching_) {
    if (neg_n_ >= n.approach_readings) {
      approaching_ = true;
      rel_n_ = 0;
      if (!has_last_approach_ || t - last_approach_ev_ >= n.approach_cooldown_s) {
        has_last_approach_ = true;
        last_approach_ev_ = t;
        PerceptEvent& e = out.add(t, Percept::Approaching);
        e.has_a = e.has_b = true;
        e.a = f;
        e.b = -rate_;
      }
    }
    return;
  }
  if (!has_rate_ || rate_ > n.approach_release_mm_s) {
    if (++rel_n_ >= n.approach_readings) approaching_ = false;
  } else {
    rel_n_ = 0;
  }
}

}  // namespace perception
}  // namespace kilo
