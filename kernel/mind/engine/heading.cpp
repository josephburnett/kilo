#include "engine/heading.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::kPi;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;

void GyroBias::add(real yaw, real pitch_rate, real roll_rate) {
  if (m_fabs(pitch_rate) >= kStillDps || m_fabs(roll_rate) >= kStillDps) return;
  if (n_ == 0) {
    bias_ = yaw;
  } else {
    real d = yaw - bias_;
    if (known() && m_fabs(d) > 3 * kBiasClip) return;  // he is turning: not the offset
    bias_ += clamp(d, -kBiasClip, kBiasClip) * kBiasStep;
  }
  n_++;
}

void HeadingHold::start(real learned) {
  heading_ = target_ = ef_ = 0;
  learned_ = trim_ = clamp(learned, -kTrimMax, kTrimMax);
  gain_ = 0;
  holding_ = bound_ = false;
  held_s_ = settled_s_ = settled_deg_ = 0;
}

void HeadingHold::add(real yaw_dps, real dt_s) {
  heading_ += yaw_dps * dt_s;
  if (!holding_ || gain_ <= 0) return;
  held_s_ += dt_s;
  if (held_s_ > kSettleS) {
    settled_s_ += dt_s;
    settled_deg_ += yaw_dps * dt_s;
  }
  real e = heading_ - target_;
  if (e > kErrMaxDeg) {  // pushed further off than the hold answers: the held heading follows
    target_ = heading_ - kErrMaxDeg;
    e = kErrMaxDeg;
  } else if (e < -kErrMaxDeg) {
    target_ = heading_ + kErrMaxDeg;
    e = -kErrMaxDeg;
  }
  ef_ += (e - ef_) * m_min((real)1.0, dt_s / filter_s_);
  real ki = wn_ * wn_ / gain_;  // steer per degree-second
  learned_ = clamp(learned_ - ki * ef_ * dt_s, -kTrimMax, kTrimMax);
}

void HeadingHold::apply(Solver& s, real track_mm, real turn_frac) {
  Timing tm = s.timing();
  Direction d = s.direction();
  bool straight = (d == Direction::Forward || d == Direction::Back) && s.steer() == 0 && !s.stopping() &&
                  !s.changing() && tm.speed_mm_s >= kHoldMinSpeed && track_mm > 0 && turn_frac > 0;
  real cycle_s = tm.period_ms / (real)1000.0;
  gain_ = straight ? turn_frac * 2 * tm.speed_mm_s / track_mm * ((real)180.0 / kPi) : 0;
  filter_s_ = m_max((real)0.2, cycle_s / 2);
  wn_ = cycle_s > 0 ? m_min(kHoldWn, (real)1.0 / cycle_s) : kHoldWn;
  if (!straight) {  // the heading he has is the one he holds when the walk is straight again
    holding_ = false;
    target_ = heading_;
    ef_ = 0;
    trim_ = learned_;
  } else {
    if (!holding_) {
      target_ = heading_;
      ef_ = 0;
    }
    holding_ = true;
    real kp = 2 * kHoldZeta * wn_ / gain_;  // steer per degree
    trim_ = clamp(learned_ - kp * ef_, -kTrimMax, kTrimMax);
  }
  if (m_fabs(trim_) >= kTrimMax - (real)1e-4) bound_ = true;
  s.set_trim(trim_);
}

bool HeadingHold::settled_rate(real* dps) const {
  if (settled_s_ < 1) return false;
  *dps = settled_deg_ / settled_s_;
  return true;
}

}  // namespace engine
}  // namespace kilo
