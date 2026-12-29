#include "engine/paw.h"
#include "engine/three_feet.h"

namespace kilo {
namespace engine {

using planner::BodyModel;
using planner::clamp;
using planner::LF;
using planner::round_i;

bool PawWash::build(const BodyModel& m, const PawGoal& g) {
  why_ = NotMade();
  if (!stands_or_sits(g.from)) {
    why_ = NotMade(KILO_NOT_MADE_FROM);
    return false;
  }
  const auto& w = m.wash_face;
  real tempo = clamp(g.tempo, w.tempo_min, w.tempo_max);
  int strokes = g.strokes < 1 ? 1 : g.strokes > w.strokes_max ? w.strokes_max : g.strokes;
  auto T = [&](int n) { return round_i((real)n / tempo) > 1 ? round_i((real)n / tempo) : 1; };

  real h = 0;
  const Feet base = stand_feet(m, &h);
  // the weight onto the three feet with the paw up, and at the bottom of a stroke
  auto paw_at = [&](real dx, real roll, real z) { return leaned(m, base, h, dx, roll, LF, w.paw_x_mm, z); };
  lean_ = lean_off(m, w, base, h, LF, [&](int k, real dx, real roll) { return paw_at(dx, roll, w.paw_z_mm + (k ? w.stroke_mm : 0)); });
  bool ok = true;
  const Feet lean = leaned(m, base, h, lean_.dx, lean_.roll), up = paw_at(lean_.dx, lean_.roll, w.paw_z_mm);
  const Feet top = paw_at(lean_.dx, lean_.roll, w.paw_z_mm + w.stroke_mm);
  Feet off = lean;  // the paw just off the floor where it stood: the weight leaves it slowly
  off.z[LF] -= w.off_mm;
  // the frames: the lean (held), the paw off the floor, up (held), a stroke down and up (the
  // loop), the paw down, STAND
  // the lean held until the servos have it before the paw leaves the floor
  const int settle = m.carry_ticks();
  const bool sitting = g.from.in(KILO_POSTURE_SIT);
  int n = 0;
  auto frame = [&](const Feet& p, int pan, int tilt, int tail, int dur, int hold) {
    if (!feet_frame(&frames_[n++], m, p, pan, tilt, tail, dur, hold)) ok = false;
  };
  if (sitting && !posture_frame(KILO_POSTURE_STAND, T(25) > m.posture_ticks ? T(25) : m.posture_ticks, &frames_[n++]))
    ok = false;
  const int o = n;  // the frames from STAND on
  frame(lean, 0, 0, 0, T(20), T(4) > settle ? T(4) : settle);
  frame(off, 0, 0, 0, T(16), 0);
  frame(up, 0, w.head_tilt_deg, 0, T(15), 20);
  frame(top, 0, w.head_tilt_deg + w.nod_deg, 0, T(8), 0);
  frame(up, 0, w.head_tilt_deg, 0, T(8), 0);
  frame(lean, 0, 0, 0, T(15), 0);
  frame(base, 0, 0, 0, T(20) > m.posture_ticks ? T(20) : m.posture_ticks, 0);
  if (sitting && !posture_frame(KILO_POSTURE_SIT, T(25) > m.posture_ticks ? T(25) : m.posture_ticks, &frames_[n++]))
    ok = false;
  if (!ok) {
    why_ = NotMade(KILO_NOT_MADE_REACH);
    return false;
  }
  trick_ = {};
  trick_.name = sitting ? "paw_wash_sit" : "paw_wash";
  trick_.design = tricks::move_design("wash_face");
  trick_.legacy = "";
  trick_.n_frames = (uint8_t)n;
  trick_.loop_start = (uint8_t)(o + 3);
  trick_.loop_end = (uint8_t)(o + 4);
  trick_.repeats = (uint8_t)strokes;
  trick_.joint_mask = 0;
  for (int k = 0; k < (int)KILO_JOINT_COUNT; k++) trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.flags = 0;  // no balance: the board's joint-space correction stays off on three feet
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
