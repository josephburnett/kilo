#include "engine/three_feet.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::kLegs;

Feet stand_feet(const BodyModel& m, real* h) {
  Joints stand;
  posture_joints(KILO_POSTURE_STAND, &stand);
  Feet base;
  *h = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    leg_foot(m, leg, stand.a[shoulder(leg)], stand.a[knee(leg)], &base.x[leg], &base.z[leg]);
    *h += base.z[leg] / kLegs;
  }
  return base;
}

Feet leaned(const BodyModel& m, const Feet& base, real h, real dx, real roll, int up, real px, real pz) {
  Feet p;
  for (int leg = 0; leg < kLegs; leg++) p.x[leg] = base.x[leg] - dx;
  planner::leg_lengths(m, p.x, h, 0, roll, p.z);
  if (up >= 0) p.x[up] = px, p.z[up] = pz;
  return p;
}

bool reached(const BodyModel& m, const Feet& p, int but) {
  int sh, kn;
  for (int leg = 0; leg < kLegs; leg++)
    if (leg != but && !leg_degrees(m, leg, p.x[leg], p.z[leg], &sh, &kn)) return false;
  return true;
}

bool feet_frame(tricks::Keyframe* f, const BodyModel& m, const Feet& p, int pan, int tilt, int tail, int dur, int hold, int by_angles) {
  *f = {};
  f->dur = (uint8_t)clamp((real)dur, 1, 255);
  f->hold = (uint8_t)clamp((real)hold, 0, 255);
  f->flags = tricks::kCosine;
  f->ang[0] = (int8_t)pan;
  f->ang[1] = (int8_t)tilt;
  f->ang[2] = (int8_t)tail;
  for (int leg = 0; leg < kLegs; leg++) {
    if (leg == by_angles) continue;
    int sh, kn;
    leg_degrees(m, leg, p.x[leg], p.z[leg], &sh, &kn);
    f->ang[3 + leg] = (int8_t)clamp((real)sh, -127, 127);
    f->ang[7 + leg] = (int8_t)clamp((real)kn, -127, 127);
  }
  return reached(m, p, by_angles);
}

}  // namespace engine
}  // namespace kilo
