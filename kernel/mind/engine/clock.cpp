#include "engine/clock.h"

namespace kilo {
namespace engine {

using planner::m_fabs;

constexpr real kNow = 1e-4f;  // a share of a cycle: a lift this near the phase is at it

static real frac(real x) {
  int32_t i = planner::floor_i(x);
  return x - (real)i;
}

void StepClock::start(const real offsets[kLegs], real cycle_ticks, real phase) {
  set_cycle(cycle_ticks);
  phase_ = frac(phase);
  for (int i = 0; i < kLegs; i++) lift_at_[i] = target_[i] = offsets[i];
}

uint8_t StepClock::advance(bool wait) {
  if (wait) return 0;
  real d = (real)1.0 / cycle_;
  uint8_t out = 0;
  for (int i = 0; i < kLegs; i++) {
    real u = frac(lift_at_[i] - phase_);  // how far ahead the lift is
    // a lift exactly at the phase now was passed on the tick that reached it
    if (u > kNow && u <= d + kNow) out |= (uint8_t)(1u << i);
    else if (u > (real)1.0 - kNow && d >= (real)1.0) out |= (uint8_t)(1u << i);
  }
  phase_ = frac(phase_ + d);
  return out;
}

real StepClock::ahead(int leg) const {
  const real u = frac(lift_at_[leg] - phase_);
  return (u > kNow ? u : u + 1) * cycle_;  // (at the phase now: passed, a cycle away)
}

void StepClock::skip_to(int leg, real ticks) { phase_ = frac(lift_at_[leg] - ticks / cycle_); }

void StepClock::slew_offsets(uint8_t swinging, real most) {
  real d = (real)1.0 / cycle_;
  for (int i = 0; i < kLegs; i++) {
    real diff = target_[i] - lift_at_[i];
    if (diff > (real)0.5) diff -= 1;
    if (diff < (real)-0.5) diff += 1;
    if (m_fabs(diff) < (real)1e-6) continue;
    if (swinging & (1u << i)) continue;
    // not about to lift: the lift point stays more than two ticks ahead after the move
    real step = diff > most ? most : diff < -most ? -most : diff;
    real ahead = frac(lift_at_[i] + step - phase_);
    if (ahead < 3 * d || frac(lift_at_[i] - phase_) < 3 * d) continue;
    lift_at_[i] = frac(lift_at_[i] + step);
  }
}

}  // namespace engine
}  // namespace kilo
