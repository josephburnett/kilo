#include "engine/pee.h"
#include "tricks/library.h"

namespace kilo {
namespace engine {

using planner::BodyModel;
using planner::clamp;
using planner::degrees;
using planner::leg_lengths;
using planner::radians;
using planner::round_i;
using planner::stability;

namespace {

// STAND (the posture's joints, as body/src/core/posture.cpp holds them: shoulders 30, -30, knees 30, -30)
constexpr int kStandShoulder[kLegs] = {30, 30, -30, -30};
constexpr int kStandKnee[kLegs] = {30, 30, -30, -30};
constexpr int kLeanDxMax = 25;     // mm
constexpr real kLeanRollMax = 10;  // degrees
constexpr real kRollCost = 4;      // a degree of roll costs as this many mm of shift (squared)
constexpr int kPostureTicks = 25;  // a posture change no quicker than the body's own
constexpr uint8_t kSupport = (1u << LF) | (1u << RF) | (1u << LB);  // the right hind leg up

real sigma(int leg) { return planner::kFront[leg] ? (real)1.0 : (real)-1.0; }

void angles(const BodyModel& m, int leg, real x, real z, int* sh, int* kn) {
  real t1, t2;
  m.ik(leg, x, z, &t1, &t2);
  *sh = round_i(-degrees(t1));
  *kn = round_i(-(degrees(t2) - sigma(leg) * 90));
}

struct Feet {
  real x[kLegs], z[kLegs];
};

// The four feet with the body shifted dx over them and rolled; the right hind at (px, pz) when lifted.
Feet feet(const BodyModel& m, const Feet& base, real h, real dx, real roll, bool lifted, real px, real pz) {
  Feet p;
  for (int leg = 0; leg < kLegs; leg++) p.x[leg] = base.x[leg] - dx;
  leg_lengths(m, p.x, h, 0, roll, p.z);
  if (lifted) {
    p.x[RB] = px;
    p.z[RB] = pz;
  }
  return p;
}

real margin_of(const BodyModel& m, const Feet& p, real roll) { return stability(m, p.x, p.z, kSupport, 0, roll); }

void set_head(tricks::Keyframe* f, int pan, int tilt, int tail) {
  f->ang[0] = (int8_t)pan;
  f->ang[1] = (int8_t)tilt;
  f->ang[2] = (int8_t)tail;
}

void frame(tricks::Keyframe* f, const BodyModel& m, const Feet& p, int pan, int tilt, int tail, int dur, int hold,
           bool* ok, bool lifted = false) {
  *f = {};
  f->dur = (uint8_t)(dur < 1 ? 1 : dur > 255 ? 255 : dur);
  f->hold = (uint8_t)(hold < 0 ? 0 : hold > 255 ? 255 : hold);
  f->flags = tricks::kCosine;
  set_head(f, pan, tilt, tail);
  for (int leg = 0; leg < kLegs; leg++) {
    int sh, kn;
    if (lifted && leg == RB) {  // the raised leg by its angles (its foot is above the shoulder's reach band)
      f->ang[3 + leg] = (int8_t)kPeeShoulder;
      f->ang[7 + leg] = (int8_t)kPeeKnee;
      continue;
    }
    if (!m.reachable(p.x[leg], p.z[leg])) *ok = false;
    angles(m, leg, p.x[leg], p.z[leg], &sh, &kn);
    if (sh < -127 || sh > 127 || kn < -127 || kn > 127) *ok = false;
    f->ang[3 + leg] = (int8_t)clamp((real)sh, -127, 127);
    f->ang[7 + leg] = (int8_t)clamp((real)kn, -127, 127);
  }
}

// A posture's own frame (the library's: STAND, SIT), every joint.
bool posture_frame(tricks::Keyframe* f, const char* name, int dur) {
  const tricks::Trick* t = tricks::find_trick(name);
  if (t == nullptr) return false;
  *f = t->frames[0];
  f->dur = (uint8_t)(dur < 1 ? 1 : dur > 255 ? 255 : dur);
  f->hold = 0;
  f->flags = tricks::kCosine;
  for (int k = 0; k < (int)KILO_JOINT_COUNT; k++)
    if (f->ang[k] == tricks::kAngleUnchanged) f->ang[k] = 0;
  return true;
}

}  // namespace

bool Pee::build(const BodyModel& m, const PeeGoal& g) {
  why_ = nullptr;
  real tempo = clamp(g.tempo, kPeeTempoMin, kPeeTempoMax);
  int twitches = g.twitches < 1 ? 1 : g.twitches > kPeeTwitchesMax ? kPeeTwitchesMax : g.twitches;
  bool sitting = g.from == KILO_POSTURE_SIT;
  if (!sitting && g.from != KILO_POSTURE_STAND) {
    why_ = "from STAND or SIT only";
    return false;
  }
  auto T = [&](int n) { return round_i((real)n / tempo) > 1 ? round_i((real)n / tempo) : 1; };
  auto P = [&](int n) { return T(n) > kPostureTicks ? T(n) : kPostureTicks; };

  // STAND's feet
  Feet base;
  real h = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    real t1 = radians((real)-kStandShoulder[leg]);
    real t2 = radians(sigma(leg) * 90 - (real)kStandKnee[leg]);
    m.fk(t1, t2, &base.x[leg], &base.z[leg]);
    h += base.z[leg] / kLegs;
  }
  // the lifted foot, in the right hind leg's frame (where the original's raised pose puts it)
  real px, pz;
  m.fk(radians((real)-kPeeShoulder), radians(sigma(RB) * 90 - (real)kPeeKnee), &px, &pz);
  // the weight onto the three feet: the least shift and roll (roll costing kRollCost) that keeps the
  // centre of mass kPeeMarginMm inside them with the leg up, and with it just off the floor
  real dx = 0, roll = 0;
  for (int it = 0; it < 60; it++) {
    real worst = 1e9, g0 = 0, g1 = 0;
    for (int s = 0; s < 2; s++) {
      auto at = [&](real d, real r) {
        Feet p = feet(m, base, h, d, r, true, px, pz);
        if (s == 1) {  // just off the floor where it stood
          Feet q = feet(m, base, h, d, r, false, 0, 0);
          p.x[RB] = q.x[RB];
          p.z[RB] = q.z[RB] - kPeeOffMm;
        }
        return margin_of(m, p, r);
      };
      real m0 = at(dx, roll);
      if (m0 < worst) {
        worst = m0;
        g0 = (at(dx + (real)0.5, roll) - m0) / (real)0.5;
        g1 = (at(dx, roll + (real)0.5) - m0) / (real)0.5;
      }
    }
    margin_ = worst;
    if (worst >= kPeeMarginMm - (real)0.05) break;
    real nn = g0 * g0 + g1 * g1 / kRollCost;
    if (nn < (real)1e-9) break;
    real l = (kPeeMarginMm + (real)0.1 - worst) / nn;
    dx = clamp(dx + g0 * l, -kLeanDxMax, kLeanDxMax);
    roll = clamp(roll + g1 * l / kRollCost, -kLeanRollMax, kLeanRollMax);
  }
  dx_ = dx;
  roll_ = roll;
  if (margin_ < kPeeMarginMm - (real)0.5) {
    why_ = "no lean within the limits keeps the weight inside the three feet";
    return false;
  }
  bool ok = true;
  Feet lean = feet(m, base, h, dx, roll, false, 0, 0);
  Feet up = feet(m, base, h, dx, roll, true, px, pz);
  Feet off = lean;
  off.z[RB] -= kPeeOffMm;
  int n = 0;
  if (sitting && !posture_frame(&frames_[n++], "stand", P(25))) ok = false;
  // the lean held until the servos have it (their dead time and 1.5 time constants, and two ticks),
  // whatever the tempo, before the foot leaves the floor
  int settle = m.settle_ticks() + 2;
  frame(&frames_[n++], m, lean, 0, 0, 0, T(25), T(4) > settle ? T(4) : settle, &ok);
  frame(&frames_[n++], m, off, kPeePan / 2, 0, kPeeTail / 2, T(20), 0, &ok);
  frame(&frames_[n++], m, up, kPeePan, -10, kPeeTail, T(20), T(15), &ok, true);
  int loop_start = n;
  frame(&frames_[n++], m, up, kPeePan, -10, kPeeTail + kPeeTwitch, T(6), 0, &ok, true);
  frame(&frames_[n++], m, up, kPeePan, -10, kPeeTail - kPeeTwitch, T(6), 0, &ok, true);
  int loop_end = n - 1;
  frame(&frames_[n++], m, off, kPeePan / 2, 0, kPeeTail / 2, T(15), 0, &ok);
  frame(&frames_[n++], m, lean, 0, 0, 0, T(12), 0, &ok);
  frame(&frames_[n++], m, base, 0, 0, 0, P(20), 0, &ok);
  if (sitting && !posture_frame(&frames_[n++], "sit", P(25))) ok = false;
  if (!ok) {
    why_ = "a pose outside the leg's reach";
    return false;
  }
  trick_ = {};
  trick_.name = sitting ? "pee_sit" : "pee_stand";
  trick_.legacy = "";
  trick_.n_frames = (uint8_t)n;
  trick_.loop_start = (uint8_t)loop_start;
  trick_.loop_end = (uint8_t)loop_end;
  trick_.repeats = (uint8_t)twitches;
  trick_.joint_mask = 0;
  for (int k = 0; k < (int)KILO_JOINT_COUNT; k++)
    trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.flags = 0;  // the board's balance where the model has him on four feet (the player), not on three
  trick_.end_posture = sitting ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
  trick_.exp_roll = (int8_t)round_i(roll);
  trick_.exp_pitch = 0;
  trick_.frames = frames_;
  trick_.stop_ticks = kPostureTicks;
  trick_.roll_max_a16 = 25 * 16;  // a backstop: the player's watch follows the model's roll all along
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    why_ = p;
    return false;
  }
  return true;
}

}  // namespace engine
}  // namespace kilo
