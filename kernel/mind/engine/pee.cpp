#include "engine/pee.h"
#include "engine/three_feet.h"

namespace kilo {
namespace engine {

using planner::BodyModel;
using planner::clamp;
using planner::RB;
using planner::round_i;

bool Pee::build(const BodyModel& m, const PeeGoal& g) {
  why_ = NotMade();
  const auto& w = m.pee;
  real tempo = clamp(g.tempo, w.tempo_min, w.tempo_max);
  int twitches = g.twitches < 1 ? 1 : g.twitches > w.twitches_max ? w.twitches_max : g.twitches;
  bool sitting = g.from.in(KILO_POSTURE_SIT);
  if (!stands_or_sits(g.from)) {
    why_ = NotMade(KILO_NOT_MADE_FROM);
    return false;
  }
  auto T = [&](int n) { return round_i((real)n / tempo) > 1 ? round_i((real)n / tempo) : 1; };
  auto P = [&](int n) { return T(n) > m.posture_ticks ? T(n) : m.posture_ticks; };

  real h = 0;
  const Feet base = stand_feet(m, &h);
  // the lifted foot, in the right hind leg's frame (where the original's raised pose puts it)
  real px, pz;
  leg_foot(m, RB, (real)w.shoulder_deg, (real)w.knee_deg, &px, &pz);
  // the weight onto the three feet with the leg up, and with it just off the floor where it stood
  auto off_floor = [&](real dx, real roll) {
    Feet p = leaned(m, base, h, dx, roll);
    p.z[RB] -= w.off_mm;
    return p;
  };
  lean_ = lean_off(m, w, base, h, RB, [&](int k, real dx, real roll) { return k == 0 ? leaned(m, base, h, dx, roll, RB, px, pz) : off_floor(dx, roll); });
  bool ok = true;
  const Feet lean = leaned(m, base, h, lean_.dx, lean_.roll), up = leaned(m, base, h, lean_.dx, lean_.roll, RB, px, pz);
  const Feet off = off_floor(lean_.dx, lean_.roll);
  int n = 0;
  auto frame = [&](const Feet& p, int pan, int tilt, int tail, int dur, int hold, int by_angles = -1) {
    tricks::Keyframe* f = &frames_[n++];
    if (!feet_frame(f, m, p, pan, tilt, tail, dur, hold, by_angles)) ok = false;
    if (by_angles >= 0) f->ang[3 + by_angles] = (int8_t)w.shoulder_deg, f->ang[7 + by_angles] = (int8_t)w.knee_deg;
  };
  if (sitting && !posture_frame(KILO_POSTURE_STAND, P(25), &frames_[n++])) ok = false;
  // the lean held until the servos have it before the foot leaves the floor, and before the weight goes back onto it
  const int settle = m.carry_ticks();
  frame(lean, 0, 0, 0, T(25), T(4) > settle ? T(4) : settle);
  frame(off, w.pan_deg / 2, 0, w.tail_deg / 2, T(20), 0);
  frame(up, w.pan_deg, -10, w.tail_deg, T(20), T(15), RB);
  int loop_start = n;
  frame(up, w.pan_deg, -10, w.tail_deg + w.twitch_deg, T(6), 0, RB);
  frame(up, w.pan_deg, -10, w.tail_deg - w.twitch_deg, T(6), 0, RB);
  int loop_end = n - 1;
  frame(off, w.pan_deg / 2, 0, w.tail_deg / 2, T(15), 0);
  frame(lean, 0, 0, 0, T(12), settle);
  frame(base, 0, 0, 0, P(20), 0);
  if (sitting && !posture_frame(KILO_POSTURE_SIT, P(25), &frames_[n++])) ok = false;
  if (!ok) {
    why_ = NotMade(KILO_NOT_MADE_REACH);
    return false;
  }
  trick_ = {};
  trick_.name = sitting ? "pee_sit" : "pee_stand";
  trick_.design = tricks::move_design("pee");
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
  trick_.exp_roll = (int8_t)round_i(lean_.roll);
  trick_.exp_pitch = 0;
  trick_.frames = frames_;
  trick_.stop_ticks = m.posture_ticks;
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    why_ = NotMade(KILO_NOT_MADE_BAD_TRICK, p);
    return false;
  }
  return true;
}

}  // namespace engine
}  // namespace kilo
