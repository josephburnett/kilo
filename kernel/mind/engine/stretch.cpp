#include "engine/stretch.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::degrees;
using planner::kFront;
using planner::kLegs;
using planner::m_max;
using planner::m_min;
using planner::radians;
using planner::round_i;

namespace {

constexpr int kRB = planner::RB, kLB = planner::LB;
constexpr real kDownRate = (real)105 / kStretchDownTicks;  // the original's pace down (the front shoulders' 105 deg)
constexpr real kBackRate = (real)105 / kStretchBackTicks;  // ...and back up
constexpr real kStretchRollMaxDeg = 15;  // the player stops it past this roll (he stands on four feet)

real sigma(int leg) { return kFront[leg] ? (real)1.0 : (real)-1.0; }

// A leg's foot (x forward of its shoulder, z below it, mm) from its two joint angles (OpenCat degrees).
void foot_of(const BodyModel& m, int leg, real sh, real kn, real* x, real* z) {
  m.fk(radians(-sh), radians(sigma(leg) * 90 - kn), x, z);
}

// ...and back (paw.cpp's angles()); false outside the leg's reach.
bool angles_of(const BodyModel& m, int leg, real x, real z, int* sh, int* kn) {
  real t1, t2;
  bool ok = m.reachable(x, z);
  m.ik(leg, x, z, &t1, &t2);
  *sh = round_i(-degrees(t1));
  *kn = round_i(-(degrees(t2) - sigma(leg) * 90));
  return ok;
}

Joints joints_of(const tricks::Keyframe& f) {
  Joints j;
  for (int k = 0; k < kJoints; k++) j.a[k] = (real)f.ang[k];
  return j;
}

}  // namespace

int shake_frames(const BodyModel& m, const tricks::Keyframe& pose, const Shake& s, real tempo,
                 tricks::Keyframe* out) {
  int half = round_i((real)s.half_ticks / m_max(tempo, (real)0.1));
  if (half < 4) half = 4;  // no quicker than the servos can follow at all
  int edge = (half + 1) / 2;
  tricks::Keyframe side[2];
  for (int i = 0; i < 2; i++) {
    real dir = i == 0 ? (real)1 : (real)-1;  // the hind feet forward (the rear back over them), the tail one way
    side[i] = pose;
    for (int h = 0; h < 2; h++) {
      int leg = h == 0 ? kRB : kLB;
      real x, z;
      foot_of(m, leg, pose.ang[shoulder(leg)], pose.ang[knee(leg)], &x, &z);
      int sh, kn;
      if (!angles_of(m, leg, x + dir * s.amp_mm, z, &sh, &kn)) return 0;
      side[i].ang[shoulder(leg)] = (int8_t)sh;
      side[i].ang[knee(leg)] = (int8_t)kn;
    }
    side[i].ang[kTailJ] = (int8_t)clamp((real)(pose.ang[kTailJ] + round_i(dir * s.tail_deg)), -120, 120);
    side[i].hold = 0;
    side[i].flags = tricks::kCosine;
  }
  int n = 0;
  out[n] = side[0];
  out[n++].dur = (uint8_t)edge;
  for (int i = 1; i < 2 * s.cycles; i++) {
    out[n] = side[i % 2];
    out[n++].dur = (uint8_t)half;
  }
  out[n] = pose;
  out[n].hold = 0;
  out[n].flags = tricks::kCosine;
  out[n++].dur = (uint8_t)edge;
  return n;
}

StretchGoal Stretch::clamped(const StretchGoal& g) {
  StretchGoal c = g;
  c.tempo = clamp(g.tempo, kStretchTempoMin, kStretchTempoMax);
  c.depth = clamp(g.depth, kStretchDepthMin, 1);
  c.shake.cycles = c.shake.cycles < 1 ? 1 : c.shake.cycles > 4 ? 4 : c.shake.cycles;
  c.shake.amp_mm = clamp(c.shake.amp_mm, 0, 6);
  c.shake.tail_deg = clamp(c.shake.tail_deg, 0, 30);
  return c;
}

bool Stretch::same_goal(const StretchGoal& a, const StretchGoal& b) {
  return a.from == b.from && a.tempo == b.tempo && a.depth == b.depth && a.shake.amp_mm == b.shake.amp_mm &&
         a.shake.half_ticks == b.shake.half_ticks && a.shake.cycles == b.shake.cycles &&
         a.shake.tail_deg == b.shake.tail_deg;
}

// What was made last for goal g's posture (STAND, SIT), if it was for g (clamped).
Stretch::Made* Stretch::made_for(const StretchGoal& g) {
  if (g.from != KILO_POSTURE_STAND && g.from != KILO_POSTURE_SIT) return nullptr;
  Made& k = made_[g.from == KILO_POSTURE_SIT ? 1 : 0];
  return k.valid && same_goal(k.g, g) ? &k : nullptr;
}

// What was made for g_: its trick (t, its frames frames_[0..n_-1]) or why there is none.
void Stretch::remember(const char* why, const tricks::Trick* t, real margin, real pitch) {
  if (g_.from != KILO_POSTURE_STAND && g_.from != KILO_POSTURE_SIT) return;
  Made& k = made_[g_.from == KILO_POSTURE_SIT ? 1 : 0];
  k.g = g_;
  k.why = why;
  if (t != nullptr) {
    for (int i = 0; i < n_; i++) k.frames[i] = frames_[i];
    k.trick = *t;
    k.margin = margin;
    k.pitch = pitch;
    k.shake_from = shake_at_;
  }
  k.valid = true;
}

PlanState Stretch::fail(const char* why) {
  why_ = why;
  remember(why, nullptr, 0, 0);
  return state_ = PlanState::Failed;
}

PlanState Stretch::ask(const BodyModel& m, const StretchGoal& goal) {
  StretchGoal c = clamped(goal);
  if (state_ == PlanState::Planning && same_goal(c, g_)) return state_;  // being made: it goes on
  why_ = nullptr;
  g_ = c;
  if (const Made* k = made_for(g_)) {
    // trick() is only ever set here, never while it may be playing: making one writes frames_
    if (k->why != nullptr) {
      why_ = k->why;
      return state_ = PlanState::Failed;
    }
    for (int i = 0; i < k->trick.n_frames; i++) out_[i] = k->frames[i];
    trick_ = k->trick;
    trick_.frames = out_;
    margin_ = k->margin;
    pitch_ = k->pitch;
    shake_from_ = k->shake_from;
    return state_ = PlanState::Ready;
  }
  Joints stand;
  if ((g_.from != KILO_POSTURE_STAND && g_.from != KILO_POSTURE_SIT) || !posture_joints(g_.from, &base_) ||
      !posture_joints(KILO_POSTURE_STAND, &stand))
    return fail("the stretch starts from STAND or SIT");
  // the stretch: from STAND's feet, the front ones `depth` of the way to straight out in front, the hind
  // ones drawn forward at standing depth; the head up, the tail low
  pose_ = stand;
  for (int leg = 0; leg < kLegs; leg++) {
    real x, z;
    foot_of(m, leg, stand.a[shoulder(leg)], stand.a[knee(leg)], &x, &z);
    real tx = kFront[leg] ? kFrontReachMm : kHindDxMm, tz = kFront[leg] ? kFrontDropMm : z;
    int a, k;
    if (!angles_of(m, leg, x + (tx - x) * g_.depth, z + (tz - z) * g_.depth, &a, &k))
      return fail("the stretch is outside a leg's reach");
    pose_.a[shoulder(leg)] = (real)a;
    pose_.a[knee(leg)] = (real)k;
  }
  pose_.a[kPan] = kStretchPan;
  pose_.a[kTilt] = kStretchTilt;
  pose_.a[kTailJ] = kStretchTail;
  // down there, held, the shake, back: the ways from the posture planner (from SIT: up first), at the
  // original's pace
  n_ = 0;
  pg_ = PostureGoal();
  pg_.posture = g_.from;
  pg_.tempo = clamp(g_.tempo, kPostureTempoMin, kPostureTempoMax);
  pg_.rate = kDownRate * g_.tempo / pg_.tempo;  // (the posture planner's tempo range is narrower: the rest in the pace)
  step_ = Step::Down;
  posture_.ask_to(m, base_, pose_, pg_);
  return state_ = PlanState::Planning;
}

PlanState Stretch::plan(const BodyModel& m, uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  for (;;) {
    if (step_ == Step::Check) {
      if (!trace_.step(m, b)) return state_;
      return finish();
    }
    PlanState ps = posture_.plan(m, b.remaining());
    if (ps == PlanState::Planning) return state_;
    if (ps != PlanState::Ready) return fail(posture_.why());
    const tricks::Trick& t = posture_.trick();
    if (step_ == Step::Down) {
      for (int i = 0; i < t.n_frames; i++) frames_[n_++] = t.frames[i];
      tricks::Keyframe held = frames_[n_ - 1];
      int half = round_i((real)g_.shake.half_ticks / g_.tempo);
      if (half < 4) half = 4;  // (as shake_frames times it)
      int shake_ticks = (2 * g_.shake.cycles - 1) * half + 2 * ((half + 1) / 2);
      int still = round_i((real)kStretchHoldTicks / g_.tempo) - shake_ticks;
      frames_[n_ - 1].hold = (uint8_t)clamp((real)still, 10, 255);
      shake_at_ = n_;
      int ns = shake_frames(m, held, g_.shake, g_.tempo, frames_ + n_);
      if (ns == 0) return fail("the shake is outside a hind leg's reach");
      n_ += ns;
      pg_.rate = kBackRate * g_.tempo / pg_.tempo;
      step_ = Step::Back;
      posture_.ask_to(m, pose_, base_, pg_);
      continue;
    }
    if (n_ + t.n_frames > tricks::kMaxFrames) return fail("too many frames");
    for (int i = 0; i < t.n_frames; i++) {
      frames_[n_] = t.frames[i];
      // back no quicker than the body's own posture change
      if (frames_[n_].dur < kStretchBackTicks) frames_[n_].dur = (uint8_t)kStretchBackTicks;
      n_++;
    }
    // the whole of it in the rest finder: on his feet (and knees, haunches, tail) with room
    for (int i = 0; i < n_; i++) check_[i] = joints_of(frames_[i]);
    trace_.begin(base_, check_, n_, kStretchMarginMm, kFeet | kKnees | kHaunches | kTail);
    trace_.mark(shake_at_ - 1);
    step_ = Step::Check;
  }
}

PlanState Stretch::finish() {
  real margin = trace_.margin();
  real pitch = -trace_.marked().pitch;
  if (trace_.lost() || margin < kStretchMarginMm)
    return fail("the stretch comes too close to the edge of his feet, or puts something else on the floor");
  tricks::Trick t = {};
  t.name = g_.from == KILO_POSTURE_SIT ? "stretch_sit" : "stretch_stand";
  t.design = tricks::move_design("stretch");
  t.legacy = "";
  t.n_frames = (uint8_t)n_;
  t.loop_start = 0;
  t.loop_end = 0;
  t.repeats = 0;
  t.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) t.joint_mask = (uint16_t)(t.joint_mask | (1u << tricks::kCanonical[k]));
  t.flags = 0;
  t.end_posture = g_.from;
  t.exp_roll = 0;
  t.exp_pitch = 0;
  t.frames = frames_;
  t.stop_ticks = (uint8_t)kStretchBackTicks;
  t.guards = nullptr;
  t.n_guards = 0;
  t.roll_max_a16 = (int16_t)round_i(kStretchRollMaxDeg * 16);
  const char* p = tricks::trick_problem(t);
  if (p != nullptr) return fail(p);
  remember(nullptr, &t, margin, pitch);
  return state_ = PlanState::Ready;
}

bool Stretch::warm(const BodyModel& m, const StretchGoal& g, uint32_t steps) {
  Budget b(steps);
  if (state_ == PlanState::Planning && plan(m, b.remaining()) == PlanState::Planning) return false;
  const uint8_t kFrom[2] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT};
  for (uint8_t from : kFrom) {
    StretchGoal w = g;
    w.from = from;
    if (made_for(clamped(w)) != nullptr) continue;
    if (!b.left()) return false;
    if (ask(m, w) == PlanState::Planning && plan(m, b.remaining()) == PlanState::Planning) return false;
  }
  return true;
}

bool Stretch::build(const BodyModel& m, const StretchGoal& g) {
  if (ask(m, g) == PlanState::Planning) plan(m, kAllSteps);
  return ask(m, g) == PlanState::Ready;
}

}  // namespace engine
}  // namespace kilo
