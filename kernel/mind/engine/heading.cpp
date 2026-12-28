#include "engine/heading.h"
#include "engine/sway.h"
#include "state/kilo.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::kPi;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;

void GyroBias::add(real yaw, bool still) {
  if (!still) {
    run_n_ = 0;  // a run of still readings is broken
    return;
  }
  auto run_add = [&](real v) {
    if (run_n_ == 0) run_sum_ = 0, run_lo_ = run_hi_ = v;
    run_sum_ += v;
    run_lo_ = m_min(run_lo_, v);
    run_hi_ = m_max(run_hi_, v);
    run_n_++;
  };
  if (!known()) {  // the seed: the mean of kBiasKnown still readings in a row
    run_add(yaw);
    if (run_n_ >= kBiasKnown) {
      bias_ = run_sum_ / (real)run_n_;
      n_ = run_n_;
      run_n_ = 0;
    }
    return;
  }
  real d = yaw - bias_;
  if (m_fabs(d) > kBiasTurn) {  // a turn, or a bad offset: a consistent run of them replaces it
    run_add(yaw);
    if (run_hi_ - run_lo_ > kBiasAgree) run_n_ = 0;  // they disagree: he turns
    else if (run_n_ >= kBiasReseed) {
      bias_ = run_sum_ / (real)run_n_;
      reseeds_++;
      run_n_ = 0;
    }
    return;
  }
  run_n_ = 0;
  bias_ += clamp(d, -kBiasClip, kBiasClip) * kBiasStep;
  n_++;
}

real wheels_dps(const planner::BodyModel& m, real v) {
  return m.track_mm > 0 ? 2 * v / m.track_mm * ((real)180.0 / kPi) : 0;
}

real straight_gain_dps(const planner::BodyModel& m, const Gait& g, real v) {
  return model_wheel_share(m, gait_index(g), Motion::Straight) * wheels_dps(m, v);
}

real model_wheel_share(const planner::BodyModel& m, int gait, Motion mo) {
  return mo == Motion::Turn ? m.turn_frac[gait] : m.steer_frac[gait];
}

real model_own_dps(const planner::BodyModel& m, int gait, Motion mo) {
  if (gait < 0 || gait >= kGaits) return 0;
  return mo == Motion::Turn ? m.turn_yaw_dps[gait] : m.yaw_dps[gait];
}

real trim_for(real own_dps, real gain_dps) {
  return gain_dps > 0 ? clamp(-own_dps / gain_dps, -kTrimMax, kTrimMax) : 0;
}

HoldPlan hold_plan(const Solver& s) {
  HoldPlan p;
  const planner::BodyModel& m = s.model();
  Timing tm = s.timing();
  Direction d = s.direction();
  p.motion = motion_of(d);
  p.cycle_s = tm.period_ms / (real)1000.0;
  const bool moving = !s.stopping() && !s.changing() && tm.speed_mm_s >= kHoldMinSpeed;
  if (d == Direction::Forward || d == Direction::Back) {
    p.gain_dps = straight_gain_dps(m, s.gait(), tm.speed_mm_s);
    p.hold = moving && s.steer() == 0 && p.gain_dps > 0;
  } else if (p.motion == Motion::Turn) {
    real frac = model_wheel_share(m, gait_index(s.gait()), Motion::Turn);
    real full = frac * wheels_dps(m, kTurnFrac * tm.speed_mm_s);
    p.gain_dps = full;
    p.hold = moving && full > 0;
    // as far as the strides have come to the turn's: the sides' difference now against the one asked (the
    // trim scales both alike); the other way while a turn reverses
    const real* now = s.strides();
    const real* to = s.stride_targets();
    real want = to[1] - to[0];
    real ramp = m_fabs(want) > (real)1e-3 ? clamp((now[1] - now[0]) / want, -1, 1) : 0;
    p.rate_dps = (d == Direction::Left ? full : -full) * ramp;
  }
  return p;
}

HeadingHold::HeadingHold(const planner::BodyModel& model) {
  for (int g = 0; g < kGaits; g++)
    for (int mo = 0; mo < 2; mo++) own_[g][mo] = model_own_dps(model, g, (Motion)mo);
}

void HeadingHold::start() {
  if (key_ >= 0) own_[key_ / 2][key_ % 2] = learned_;
  key_ = -1;
  read_ = has_tick_ = false;
  expected_ = off_ = 0;
  heading_ = target_ = ef_ = 0;
  learned_ = trim_ = rate_ = gain_ = 0;
  motion_ = Motion::Straight;
  holding_ = bound_ = false;
  held_s_ = settled_s_ = settled_deg_ = settled_plan_deg_ = 0;
}

void HeadingHold::add(real yaw_dps, real dt_s) {
  heading_ += yaw_dps * dt_s;
  if (!holding_ || gain_ <= 0) return;
  target_ += rate_ * dt_s;  // the held heading moves at the plan's rate (0 walking straight)
  held_s_ += dt_s;
  if (held_s_ > kSettleS) {
    settled_s_ += dt_s;
    settled_deg_ += yaw_dps * dt_s;
    settled_plan_deg_ += rate_ * dt_s;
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
  // the own turn: turning more to the left than held, more of it to steer off; at the trim's bound not
  // further that way (the trim could not follow it)
  real dl = wn_ * wn_ * ef_ * dt_s;
  bool pinned = m_fabs(trim_) >= kTrimMax - (real)1e-4 && -dl * trim_ > 0;
  if (!pinned) learned_ = clamp(learned_ + dl, -kOwnMaxDps, kOwnMaxDps);
}

void HeadingHold::apply(const Solver& s) {
  HoldPlan p = hold_plan(s);
  // the own turn of the gait the solver walks now and of its motion (a gait change under way keeps the old one until
  // the new gait starts: through home, no hold meanwhile)
  const int key = gait_index(s.gait()) * 2 + (int)p.motion;
  if (key != key_) {
    if (key_ >= 0) own_[key_ / 2][key_ % 2] = learned_;
    key_ = key;
    learned_ = clamp(own_[key / 2][key % 2], -kOwnMaxDps, kOwnMaxDps);
    holding_ = false;
    target_ = heading_;
    ef_ = 0;
    held_s_ = settled_s_ = settled_deg_ = settled_plan_deg_ = 0;
  }
  motion_ = p.motion;
  gain_ = p.gain_dps;
  filter_s_ = m_max(kErrFilterMinS, p.cycle_s * kErrFilterCycles);
  wn_ = p.cycle_s > 0 ? m_min(kHoldWn, kHoldWnPerCycle / p.cycle_s) : kHoldWn;
  if (!p.hold) {  // the heading he has is the one he holds when the walk is straight again
    holding_ = false;
    target_ = heading_;
    ef_ = 0;
    rate_ = 0;
    if (gain_ > 0) trim_ = trim_for(learned_, gain_);  // the own turn stays steered off (a steer asked)
  } else {
    if (!holding_) {
      target_ = heading_;
      ef_ = 0;
    }
    holding_ = true;
    rate_ = p.rate_dps;
    real kp = 2 * kHoldZeta * wn_;  // deg/s of turn per degree off
    trim_ = clamp(-(learned_ + kp * ef_) / gain_, -kTrimMax, kTrimMax);
  }
  if (m_fabs(trim_) >= kTrimMax - (real)1e-4) bound_ = true;
}

bool HeadingHold::settled_rate(real* dps, real* plan_dps) const {
  if (settled_s_ < kSettledMinS) return false;
  *dps = settled_deg_ / settled_s_;
  if (plan_dps != nullptr) *plan_dps = settled_plan_deg_ / settled_s_;
  return true;
}

void gyro_offset(const state::Body&, const state::Reading& reading, const state::Sensed& still, const GyroBias& before,
                 GyroBias* out) {
  *out = before;
  out->add(from_a16((real)reading.t.rate_yaw), still.still.still(perception::Still::Level) && reading.t.mode == KILO_MODE_IDLE);
}

void walk_hold(const state::Body&, const state::Reading& reading, const GyroBias& offset, const Solver& plan, const Sway& sway,
               const HeadingHold& before, HeadingHold* out) {
  *out = before;
  out->read_ = false;
  out->tick_ = reading.t.tick;
  if (reading.count != 0 && reading.t.mode == KILO_MODE_STREAM) {
    const uint16_t since = (uint16_t)(reading.t.tick - before.counted_);  // ticks since the last one counted
    const bool first = !before.has_tick_, later = first || (since != 0 && since < 0x8000);
    if (later) {
      const real yaw = from_a16((real)reading.t.rate_yaw) - offset.bias();
      const int64_t ticks = first ? 1 : since > kLostTicksMax ? kLostTicksMax : since;  // (readings lost)
      out->read_ = true;
      out->expected_ = sway.turn_dps + before.learned_;
      out->off_ = yaw - out->expected_;
      out->add(yaw, (real)ticks * kTickS);
    }
    out->counted_ = reading.t.tick;
    out->has_tick_ = true;
  }
  out->apply(plan);
}

}  // namespace engine
}  // namespace kilo
