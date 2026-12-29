// three_feet: standing with one foot off the floor, what the moves that lift one are made of (engine/paw.h, engine/pee.h):
// STAND's feet with the body shifted and rolled over them, the least lean that puts his weight over the three that stay down,
// and the keyframes of it.
#ifndef KILO_MIND_ENGINE_THREE_FEET_H
#define KILO_MIND_ENGINE_THREE_FEET_H
#include "engine/posture.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

struct Feet {
  real x[planner::kLegs], z[planner::kLegs];
};
// Where STAND puts them; *h: their mean depth under the shoulders.
Feet stand_feet(const BodyModel& m, real* h);
// The four feet with the body shifted dx over them and rolled (deg); foot `up` at (px, pz) from its shoulder, -1: none.
Feet leaned(const BodyModel& m, const Feet& base, real h, real dx, real roll, int up = -1, real px = 0, real pz = 0);
// Every leg but `but` reaches its foot.
bool reached(const BodyModel& m, const Feet& p, int but = -1);
// A keyframe of it, eased; false: a leg does not reach its foot. by_angles: a leg whose angles the caller gives (its foot is
// above the shoulder's reach).
bool feet_frame(tricks::Keyframe* f, const BodyModel& m, const Feet& p, int pan, int tilt, int tail, int dur, int hold, int by_angles = -1);

// The weight onto the three feet that stay down as foot `up` leaves the floor: the least shift and roll (roll costing
// roll_cost) that keeps the centre of mass margin_mm inside them in both of two poses of the move (at(k, dx, roll), k 0 and 1).
// Where no lean within the limits, and the legs' reach, does it, the furthest toward it.
struct OverThree {
  real dx = 0, roll = 0;
  real margin = 0;  // the least there is, mm
};
template <class Limits, class At>
OverThree lean_off(const BodyModel& m, const Limits& w, const Feet& base, real h, int up, At at) {
  constexpr real kStep = (real)0.5;  // mm, deg: how far the slope is felt
  const uint8_t support = (uint8_t)(kFeet & ~(1u << up));
  OverThree l;
  for (int it = 0; it < 60; it++) {
    real worst = (real)1e9, g0 = 0, g1 = 0;
    for (int k = 0; k < 2; k++) {
      auto inside = [&](real dx, real roll) {
        const Feet p = at(k, dx, roll);
        return planner::stability(m, p.x, p.z, support, 0, roll);
      };
      const real now = inside(l.dx, l.roll);
      if (now >= worst) continue;
      worst = now;
      g0 = (inside(l.dx + kStep, l.roll) - now) / kStep;
      g1 = (inside(l.dx, l.roll + kStep) - now) / kStep;
    }
    l.margin = worst;
    if (worst >= w.margin_mm - (real)0.05) break;
    const real nn = g0 * g0 + g1 * g1 / w.roll_cost;
    if (nn < (real)1e-9) break;
    real by = (w.margin_mm + (real)0.1 - worst) / nn;
    OverThree next = l;
    for (int half = 0; half < 8; half++, by /= 2) {
      next.dx = planner::clamp(l.dx + g0 * by, -w.lean_max_mm, w.lean_max_mm);
      next.roll = planner::clamp(l.roll + g1 * by / w.roll_cost, -w.lean_roll_max_deg, w.lean_roll_max_deg);
      if (reached(m, leaned(m, base, h, next.dx, next.roll))) break;
      next = l;
    }
    if (next.dx == l.dx && next.roll == l.roll) break;  // as far as it goes
    l = next;
  }
  return l;
}

}  // namespace engine
}  // namespace kilo

#endif
