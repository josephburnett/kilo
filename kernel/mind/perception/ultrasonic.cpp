#include "perception/ultrasonic.h"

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

void UltrasonicDetector::feed(double t, const Range& r, const Approach& a, PerceptEvents& out) {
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
  if (a.approaching() && !approaching_ &&
      (!has_last_approach_ || t - last_approach_ev_ >= r.numbers().approach_cooldown_s)) {
    has_last_approach_ = true;
    last_approach_ev_ = t;
    PerceptEvent& e = out.add(t, Percept::Approaching);
    e.has_a = e.has_b = true;
    e.a = r.mm();
    e.b = a.left_mm_s();
  }
  approaching_ = a.approaching();
}

}  // namespace perception
}  // namespace kilo
