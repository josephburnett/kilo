// The engine's step clock and solver (engine/clock.h, engine/solve.h) on
// their own, tick by tick, no body: every gait walks with its lifts in
// order and its weight target kept, stays inside POSE's ranges and the
// body's slew; speed, steer, direction and cadence change without a stop;
// the planned stop and the quick stop end on four feet at home; a gait
// change goes through home; the clock waits for the gate and for the weight;
// a catch lands the foot; a copy of a solver solves the same ticks (the
// walker's quick stop relies on it); the paw wash and the get-up are made; the heading hold
// bends the strides against a turn, within its bounds. How well the
// walks rock and predict is the judge's (mind/tests/enginejudge.py), not
// this file's.
#include <cmath>
#include <cstdio>
#include <cstring>
#include "engine/heading.h"
#include "engine/paw.h"
#include "engine/pop.h"
#include "engine/rear.h"
#include "engine/work.h"
#include "engine/solve.h"
#include "tests/check.h"

using namespace kilo;
using namespace kilo::engine;

namespace {

Solver g_s;  // static storage: a solver is a few KB

int bits(unsigned v) {
  int n = 0;
  for (; v; v >>= 1) n += v & 1;
  return n;
}

// The fastest joint (deg) between two ticks' feet.
double joint_step(const TickPlan& a, const TickPlan& b, const planner::BodyModel& m) {
  double worst = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    real a1, a2, b1, b2;
    m.ik(leg, (real)a.xq[leg] / 4, (real)a.zq[leg] / 4, &a1, &a2);
    m.ik(leg, (real)b.xq[leg] / 4, (real)b.zq[leg] / 4, &b1, &b2);
    worst = std::fmax(worst, std::fmax(std::fabs(a1 - b1), std::fabs(a2 - b2)) * 180.0 / M_PI);
  }
  return worst;
}

struct Walked {
  int ticks = 0;
  int lifts[kLegs] = {};  // lift-offs per leg
  int order[16] = {};     // the first lift-offs, in order
  int n_order = 0;
  int most_up = 0;
  double min_margin = 1e9;  // on ticks with one foot up, after the warm-up
  double fastest = 0;
  bool in_range = true;
  double dist = 0;          // how far the feet on the ground carried the body (mm)
};

Walked walk(Solver& s, int ticks, int warm = 100) {
  Walked w;
  TickPlan prev = {};
  bool has_prev = false;
  for (int t = 0; t < ticks && !s.done(); t++) {
    TickPlan p = s.next();
    w.ticks++;
    for (int leg = 0; leg < kLegs; leg++) {
      if (p.xq[leg] < -480 || p.xq[leg] > 480 || p.zq[leg] < 60 || p.zq[leg] > 440) w.in_range = false;
      if (has_prev && (p.lifting & (1u << leg)) && !(prev.lifting & (1u << leg))) {
        w.lifts[leg]++;
        if (w.n_order < 16) w.order[w.n_order++] = leg;
      }
    }
    w.most_up = bits(p.lifting) > w.most_up ? bits(p.lifting) : w.most_up;
    if (t >= warm && bits(p.lifting) == 1) w.min_margin = std::fmin(w.min_margin, (double)p.margin);
    if (has_prev) {
      w.fastest = std::fmax(w.fastest, joint_step(prev, p, s.model()));
      double d = 0;
      int n = 0;
      for (int leg = 0; leg < kLegs; leg++)
        if (prev.support & p.support & (1u << leg)) {
          d += (prev.xq[leg] - p.xq[leg]) / 4.0;
          n++;
        }
      if (n) w.dist += d / n;
    }
    prev = p;
    has_prev = true;
  }
  return w;
}

void test_clock_lifts_each_leg_once_a_cycle() {
  StepClock c;
  const real off[kLegs] = {(real)0.25, (real)0.75, (real)0.5, 0};
  c.start(off, 48, (real)-0.01);
  int lifts[kLegs] = {};
  int first_lb = -1;
  for (int t = 0; t < 480; t++) {
    uint8_t m = c.advance();
    for (int leg = 0; leg < kLegs; leg++)
      if (m & (1u << leg)) lifts[leg]++;
    if ((m & 8) && first_lb < 0) first_lb = t;
    CHECKF(bits(m) <= 1, "tick %d lifts %x", t, m);
  }
  for (int leg = 0; leg < kLegs; leg++) CHECKF(lifts[leg] == 10, "leg %d lifted %d times in 10 cycles", leg, lifts[leg]);
  CHECKF(first_lb == 0, "LB first at %d", first_lb);
  CHECK(c.advance(true) == 0);  // waiting: nothing lifts, the phase stands
}

void test_every_gait_walks_inside_its_limits() {
  for (const Gait& g : kGaitTable) {
    Solver& s = g_s;
    s.start(g, Direction::Forward, -1, 1000);
    Walked w = walk(s, 900);
    Timing tm = s.timing();
    for (int leg = 0; leg < kLegs; leg++)
      CHECKF(w.lifts[leg] >= 900 / (int)(tm.cycle_ticks + 8) - 1, "%s: leg %d lifted %d times", g.name, leg,
             w.lifts[leg]);
    CHECKF(w.in_range, "%s: a foot outside POSE's range", g.name);
    CHECKF(w.fastest <= 10.0, "%s: a joint turned %.1f deg in a tick (the body's slew: 10)", g.name, w.fastest);
    CHECKF(w.most_up == g.group_size, "%s: %d feet up at once", g.name, w.most_up);
    if (g.margin_mm >= 0)
      CHECKF(w.min_margin >= g.margin_mm - 1.5, "%s: the weight %.2f mm inside three feet (target %.1f)", g.name,
             w.min_margin, (double)g.margin_mm);
    double v = w.dist / ((w.ticks - 1) * 0.02);
    CHECKF(v > 0.6 * tm.speed_mm_s && v < 1.2 * tm.speed_mm_s, "%s: %.1f mm/s for %.1f", g.name, v,
           (double)tm.speed_mm_s);
  }
  // the walk's lateral sequence: LB, LF, RB, RF
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, -1, 0);
  Walked w = walk(s, 200);
  const int want[4] = {LB, LF, RB, RF};
  for (int i = 0; i < 8 && i < w.n_order; i++) CHECKF(w.order[i] == want[i % 4], "lift %d: leg %d", i, w.order[i]);
}

void test_speed_cadence_and_steer_change_without_a_stop() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, 40, 0);
  walk(s, 200);
  real stride0 = s.strides()[0];
  s.set_speed(66);
  Walked w = walk(s, 300, 0);
  CHECK(!s.stopping() && !s.done());
  CHECKF(s.strides()[0] > stride0 + 10, "the stride %.1f -> %.1f", (double)stride0, (double)s.strides()[0]);
  CHECKF(w.min_margin >= 2.0, "margin %.2f while speeding up", w.min_margin);
  real cycle0 = s.timing().cycle_ticks;
  s.set_cadence((real)1.3);
  CHECKF(s.timing().cycle_ticks < cycle0 - 5, "cadence 1.3: cycle %.1f from %.1f", (double)s.timing().cycle_ticks,
         (double)cycle0);
  w = walk(s, 300, 100);
  CHECKF(w.min_margin >= 2.0 && w.fastest <= 10.0, "cadence 1.3: margin %.2f, fastest %.1f", w.min_margin, w.fastest);
  s.set_cadence(0);
  s.set_steer((real)0.5);
  walk(s, 200);
  CHECKF(s.strides()[0] < s.strides()[1] - 5, "steer left: strides %.1f %.1f", (double)s.strides()[0],
         (double)s.strides()[1]);
  s.set_direction(Direction::Back);
  walk(s, 200);
  CHECK(s.strides()[0] < 0 && s.strides()[1] < 0);
  s.set_direction(Direction::Left);
  walk(s, 200);
  CHECK(s.strides()[0] < 0 && s.strides()[1] > 0);
}

// `kept`: the legs the quick stop caught in the air (they stay where they landed).
void check_home(const Solver& s, const char* what, real tol, unsigned kept = 0) {
  const TickPlan& p = s.last();
  CHECKF(s.done(), "%s: not done", what);
  CHECKF(p.support == 0xF, "%s: support %x at the end", what, p.support);
  for (int leg = 0; leg < kLegs; leg++)
    if (!(kept & (1u << leg))) CHECKF(std::fabs(p.xq[leg] / 4.0) <= tol, "%s: leg %d ends at %.2f mm", what, leg, p.xq[leg] / 4.0);
  CHECKF(std::fabs(p.lean_dx) < 0.01 && std::fabs(p.lean_roll) < 0.01, "%s: lean %.2f %.2f", what, (double)p.lean_dx,
         (double)p.lean_roll);
}

void test_the_planned_stop_ends_at_home() {
  for (const Gait& g : kGaitTable) {
    Solver& s = g_s;
    s.start(g, Direction::Forward, -1, 0);
    walk(s, 400);
    s.stop();
    walk(s, 1500);
    check_home(s, g.name, kRecentredMm + (real)0.5);
  }
}

void test_the_quick_stop() {
  for (const Gait& g : kGaitTable) {
    Solver& s = g_s;
    s.start(g, Direction::Forward, -1, 0);
    walk(s, 300);
    while (s.last().lifting == 0) s.next();  // a foot in the air
    unsigned kept = s.last().lifting;
    s.halt();
    CHECK(s.halting() && s.stopping());
    int t = 0;
    for (; t < kHaltHoldTicks && !s.done(); t++) {
      const TickPlan& p = s.next();
      if (t >= 3) CHECKF(p.lifting == 0, "%s: feet up %x %d ticks after the halt", g.name, p.lifting, t);
    }
    walk(s, 1500);
    check_home(s, g.name, kHaltSquareMm + (real)0.5, kept);
  }
}

void test_a_gait_change_goes_through_home() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, -1, 0);
  walk(s, 300);
  s.set_gait(*find_gait("trot"));
  CHECK(s.changing());
  int t = 0;
  for (; t < 1500 && s.changing(); t++) s.next();
  CHECKF(!s.changing() && s.trot(), "still changing after %d ticks", t);
  Walked w = walk(s, 300);
  CHECK(w.most_up == 2 && !s.done());
  s.set_gait(*find_gait("crawl"));
  s.set_gait(*find_gait("trot"));  // the walking gait cancels the change
  CHECK(!s.changing());
}

void test_the_clock_waits_for_the_gate_and_lands_a_caught_foot() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, -1, 0);
  walk(s, 200);
  while (s.last().lifting != 0) s.next();  // four feet down
  s.observe(8, 0);                          // off the plan: no lift
  uint32_t holds = s.stats().holds;
  for (int t = 0; t < 30; t++) {
    const TickPlan& p = s.next();
    if (s.stats().holds - holds < (uint32_t)s.config().hold_max)
      CHECKF(p.lifting == 0, "tick %d: lifted %x while off the plan", t, p.lifting);
  }
  CHECKF(s.stats().holds - holds == (uint32_t)s.config().hold_max, "holds %u", (unsigned)(s.stats().holds - holds));
  s.observe(0, 0);
  while (s.last().lifting == 0) s.next();
  int leg = 0;
  while (!(s.last().lifting & (1u << leg))) leg++;
  // tip toward the swinging leg: + roll for a left leg, + pitch for a front one
  s.observe(planner::kFront[leg] ? 10 : -10, 0);
  uint32_t catches = s.stats().catches;
  int t = 0;
  for (; t < 5 && (s.last().lifting & (1u << leg)); t++) s.next();
  CHECKF(s.stats().catches == catches + 1 && !(s.last().lifting & (1u << leg)), "caught %u, down after %d ticks",
         (unsigned)(s.stats().catches - catches), t);
  s.observe(0, 0);
}

void test_a_copy_solves_the_same_ticks() {
  Solver& s = g_s;
  s.start(*find_gait("crawl"), Direction::Forward, -1, 0);
  walk(s, 150);
  static Solver copy;
  copy = s;
  for (int t = 0; t < 200; t++) {
    TickPlan a = s.next();
    TickPlan b = copy.next();
    CHECKF(std::memcmp(a.xq, b.xq, sizeof a.xq) == 0 && std::memcmp(a.zq, b.zq, sizeof a.zq) == 0 &&
               a.tick == b.tick,
           "tick %d differs", t);
  }
}

// The paw wash (engine/paw.h): made from the model at any tempo, STAND to STAND, the weight on
// three feet, a guard on the still hold. Its statics, its head clearance and its play on the
// dynamics are checked on the laptop (mind/tests/test_engine_tricks.py).
void test_the_paw_wash() {
  static PawWash w;
  planner::BodyModel m;
  PawGoal g;
  CHECKF(w.build(m, g), "%s", w.why() ? w.why() : "");
  const tricks::Trick& t = w.trick();
  CHECK(tricks::trick_problem(t) == nullptr);
  CHECK(t.n_frames == 7 && t.loop_start == 3 && t.loop_end == 4 && t.repeats == 3);
  CHECK(t.end_posture == KILO_POSTURE_STAND && t.flags == 0 && t.n_guards == 1 && t.guards[0].frame == 2);
  const int8_t stand[KILO_JOINT_COUNT] = {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30};
  CHECK(std::memcmp(t.frames[6].ang, stand, sizeof stand) == 0);
  CHECKF(w.margin() >= kPawMarginMm - (real)0.06 && w.lean_dx() < 0 && w.lean_roll() < 0, "margin %.2f lean %.2f %.2f",
         (double)w.margin(), (double)w.lean_dx(), (double)w.lean_roll());
  // the left paw up (its shoulder forward of the lean's), the other legs as in the lean
  CHECK(t.frames[2].ang[3] < t.frames[0].ang[3] && std::memcmp(&t.frames[2].ang[4], &t.frames[0].ang[4], 3) == 0);
  uint32_t slow = 0, quick = 0;
  CHECK(tricks::total_ticks(t, tricks::kSpeedUnity, &slow));
  g.tempo = 2;
  g.strokes = 20;  // at most kPawStrokesMax
  CHECK(w.build(m, g) && w.trick().repeats == kPawStrokesMax);
  g.strokes = 3;
  CHECK(w.build(m, g) && tricks::total_ticks(w.trick(), tricks::kSpeedUnity, &quick));
  // (the still holds and the way back to STAND do not shorten with the tempo)
  CHECKF(quick < slow * 3 / 4, "tempo 2: %u ticks against %u", (unsigned)quick, (unsigned)slow);
}

// The get-up (engine/pop.h): rc's three poses inside what the servos reach, the throw at the safety slew,
// the head clear of the front legs either way the pan may turn, the gates; the plan for each try.
void test_the_pop() {
  static Pop p;
  planner::BodyModel m;
  CHECKF(p.build(m, PopGoal()), "%s", p.why() ? p.why() : "");
  const tricks::Trick& t = p.trick();
  CHECK(tricks::trick_problem(t) == nullptr && t.n_frames == 3 && (t.flags & tricks::kTrickFallOk) &&
        t.end_posture == KILO_POSTURE_STAND && t.roll_max_a16 == 0 && !p.mirror());
  for (int f = 0; f < 3; f++)
    for (int k = 0; k < kJoints; k++)
      CHECKF(applied(m, Servos::Reseated, k, t.frames[f].ang[k]) == (real)t.frames[f].ang[k], "frame %d joint %d", f, k);
  // the throw: the right legs flat along the body as far as they reach (rc asked -99 and 115), the left straight
  // up, at the safety slew (the largest travel, 120 deg for the right front, in 13 ticks)
  const tricks::Keyframe& w = t.frames[0];
  const tricks::Keyframe& th = t.frames[1];
  CHECK(th.ang[3 + planner::RF] == -90 && th.ang[3 + planner::RB] == 97 && th.ang[3 + planner::LF] == -3 &&
        th.ang[7 + planner::LF] == 81);
  CHECK(p.throw_ticks() == 13 && th.dur == 13 && th.hold == 0 && (th.flags & tricks::kEasingMask) == tricks::kLinear);
  for (int k = 0; k < kJoints; k++) CHECK(std::abs(th.ang[k] - w.ang[k]) <= th.dur * 10);
  // the head: rc's turn (30, then 62 away from the throwing legs: [model.head] pan_sign +1, inferred); not
  // known which way it turns, it comes down to what clears either way; toward the throwing legs, further
  CHECKF(p.head_clear_mm() > 0 && w.ang[0] == kPopPanWind && th.ang[0] == kPopPanThrow, "clear %.2f pan %d",
         (double)p.head_clear_mm(), th.ang[0]);
  planner::BodyModel other = m;
  other.head.pan_sign = 0;
  CHECK(p.build(other, PopGoal()) && p.trick().frames[1].ang[0] > 0 && p.trick().frames[1].ang[0] < kPopPanThrow &&
        p.head_clear_mm() >= 0);
  other.head.pan_sign = -1;
  CHECK(p.build(other, PopGoal()) && p.trick().frames[1].ang[0] <= 20 && p.head_clear_mm() >= 0);
  // the gates: still before the throw, past his side (85 deg, the servos' dead time and the link ahead) before the catch
  CHECK(p.build(m, PopGoal()));
  CHECK(t.gates[0].frame == 0 && t.gates[0].kind == tricks::kGateStill && t.gates[1].frame == 1 &&
        t.gates[1].kind == tricks::kGateRollPast && t.gates[1].past_a16 == 85 * 16 && t.gates[1].lead_ms == 80);
  // more wind-up: the right legs cocked further back, a longer throw
  PopGoal g;
  g.windup = 1;
  g.left = true;
  CHECK(p.build(m, g) && p.mirror() && p.trick().frames[0].ang[3 + planner::RF] == 60 && p.throw_ticks() == 16);
  // the plan: rc's side first (on his back the side he leans to; on a side that side), then the other, then the better
  PopHistory h;
  CHECK(!pop_plan(true, false, -177 * 16, h).left && pop_plan(true, false, 177 * 16, h).left);
  CHECK(pop_plan(false, true, 100 * 16, h).left && !pop_plan(false, false, -100 * 16, h).left);
  CHECK(pop_plan(true, false, -177 * 16, h).windup == 1);
  h.n = 1;
  h.left[0] = false;
  h.best_a16[0] = 150 * 16;
  PopGoal g2 = pop_plan(true, false, -177 * 16, h);
  CHECK(g2.left && g2.windup == 1);
  h.n = 2;
  h.left[1] = true;
  h.best_a16[1] = 120 * 16;
  PopGoal g3 = pop_plan(true, false, -177 * 16, h);
  CHECK(g3.left && g3.windup == 0);
}

// The heading hold on its own (the walker's glue is test_walker's, the closed loop on the virtual
// body mind/tests/test_heading.py's): a turn to the left bends the strides right, never past
// kTrimMax; an error past kErrMaxDeg is followed; no hold turning in place; the gyro's offset.
void test_the_heading_hold() {
  Solver& s = g_s;
  const BodyModel& m = s.model();
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  HeadingHold h;
  h.start(0);
  for (int t = 0; t < 100; t++) {  // 2 s at 1 deg/s to the left
    h.add(1, engine::kTickS);
    h.apply(s, m.track_mm, m.steer_turn_frac);
    s.next();
  }
  CHECKF(h.holding() && h.trim() < -0.05 && h.learned() < 0 && s.trim() == h.trim(), "trim %.3f learned %.3f",
         (double)h.trim(), (double)h.learned());
  CHECKF(s.strides()[0] > s.strides()[1] + 2, "strides %.1f %.1f", (double)s.strides()[0], (double)s.strides()[1]);
  for (int t = 0; t < 1000; t++) {  // 20 s at 10 deg/s: more than the hold may answer
    h.add(10, engine::kTickS);
    h.apply(s, m.track_mm, m.steer_turn_frac);
    s.next();
  }
  CHECKF(h.trim() == -kTrimMax && h.learned() == -kTrimMax && h.at_bound(), "trim %.3f", (double)h.trim());
  CHECKF(h.error() <= kErrMaxDeg + 1e-3 && h.heading() > 150, "error %.1f heading %.1f", (double)h.error(),
         (double)h.heading());
  real longer = s.strides()[0] > s.strides()[1] ? s.strides()[0] : s.strides()[1];
  CHECKF(longer <= find_gait("walk")->stride_mm + 1e-3, "the longer stride %.1f", (double)longer);
  s.set_direction(Direction::Left);  // a turn in place: no hold
  h.add(10, engine::kTickS);
  h.apply(s, m.track_mm, m.steer_turn_frac);
  CHECK(!h.holding() && h.error() == 0);
  // the gyro's offset: still readings teach it, a twitch counts little, a turn or moving not at all
  GyroBias b;
  for (int i = 0; i < 200; i++) b.add((real)-0.5, (real)0.3, (real)-0.2);
  CHECKF(b.known() && std::fabs(b.bias() + 0.5) < 1e-3, "offset %.3f", (double)b.bias());
  b.add(30, 0, 0);
  CHECK(std::fabs(b.bias() + 0.5) < 1e-3);
  b.add(0, 5, 0);
  CHECK(std::fabs(b.bias() + 0.5) < 1e-3);
  b.add((real)0.5, 0, 0);
  CHECK(b.bias() > (real)-0.5 && b.bias() < (real)-0.47);
}

}  // namespace

// The rear-up (engine/rear.h) from the model: one move up onto the tripod, the top the highest pose that
// passes its checks, made a slice at a time, the same at every slice size; quicker at a higher tempo.
void test_the_rear_up() {
  planner::BodyModel m;
  static Rear whole, sliced, quick;
  CHECKF(whole.build(m, RearGoal()), "%s", whole.why() ? whole.why() : "");
  const tricks::Trick& t = whole.trick();
  CHECK(tricks::trick_problem(t) == nullptr && t.end_posture == KILO_POSTURE_SIT && t.track_a16 != nullptr &&
        t.land_to != nullptr && t.frame_names != nullptr);
  const Tripod& top = whole.top();
  // the model's top (2026-12-01): about 48 deg nose up, the paws well clear, the loads inside the limit,
  // the centre of mass behind the feet by the planned margin and far ahead of the tail tip
  CHECKF(top.pitch > 40 && top.pitch <= kRearPitchCap, "top %.1f", (double)top.pitch);
  CHECK(top.fwd_mm >= kRearFwdMm - 1 && top.back_mm >= kRearBackMm && top.paw_mm >= kRearPawClearMm &&
        top.nose_mm >= kRearNoseClearMm && top.sh_kgcm <= kRearTorqueKgcm && top.kn_kgcm <= kRearTorqueKgcm &&
        top.tail_g > 10);
  CHECK(whole.tripod_margin() >= kRearSideMm - 1 && whole.stop_margin() >= 0);
  // the frames: up, the top held, down to SIT; every tripod frame trims the tail; the path rises to the top
  CHECK(std::strcmp(t.frame_names[0], "look") == 0 && std::strcmp(t.frame_names[whole.top_frame()], "top") == 0 &&
        std::strcmp(t.frame_names[t.n_frames - 1], "sit") == 0 && t.frames[whole.top_frame()].hold > 0);
  for (int i = 5; i < whole.top_frame(); i++) {
    CHECK(t.frames[i].flags & tricks::kFrameTailTrim);
    CHECKF(t.track_a16[i] > t.track_a16[i - 1], "frame %d rises", i);
    // a landing to a pose below it (or the settle), never up
    CHECKF(t.land_to[i] > whole.top_frame() && t.track_a16[t.land_to[i]] < t.track_a16[i], "frame %d lands", i);
  }
  for (int i = 0; i < 5; i++) CHECK(t.land_to[i] == tricks::kNoLanding);
  CHECK(t.pitch_max_a16 > t.track_a16[whole.top_frame()] && t.rate_max_a16 > 0 && t.roll_max_a16 > 0);
  CHECK(t.watch_from == 3 && t.watch_until == t.n_frames - 1);
  // a slice at a time: no call past its budget (and the rest() under way), the same trick
  CHECK(sliced.ask(m, RearGoal()) == PlanState::Planning);
  int passes = 0;
  for (; passes < 1000 && sliced.state() == PlanState::Planning; passes++) {
    begin_pass();
    uint32_t before = work().rest_steps;
    sliced.plan(m, slice_left());
    CHECKF(work().rest_steps - before <= kPassRestSteps + kRestCallSteps, "pass %d: %u steps", passes,
           (unsigned)(work().rest_steps - before));
  }
  CHECKF(sliced.state() == PlanState::Ready && passes > 3 && passes < 100, "%d passes", passes);
  CHECK(tricks::trick_crc16(sliced.trick()) == tricks::trick_crc16(t));
  // tempo 2: the same poses, each move at most half as long (and at least a tick)
  CHECK(quick.build(m, [] { RearGoal g; g.tempo = 2; return g; }()));
  uint32_t a = 0, b = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &a);
  tricks::total_ticks(quick.trick(), tricks::kSpeedUnity, &b);
  CHECKF(b * 2 <= a + t.n_frames * 2 && quick.top().pitch == top.pitch, "%u vs %u", b, a);
  // the model with the centre of mass further forward: a lower top, still made (the checks decide it)
  planner::BodyModel fwd = m;
  fwd.com_dx_mm += 4;
  static Rear lower;
  CHECK(lower.build(fwd, RearGoal()) && lower.top().pitch < top.pitch);
  // asked lower: no higher than asked
  static Rear capped;
  RearGoal g;
  g.pitch_max = 30;
  CHECK(capped.build(m, g) && capped.top().pitch <= 31);
}

int main() {
  test_clock_lifts_each_leg_once_a_cycle();
  test_every_gait_walks_inside_its_limits();
  test_speed_cadence_and_steer_change_without_a_stop();
  test_the_planned_stop_ends_at_home();
  test_the_quick_stop();
  test_a_gait_change_goes_through_home();
  test_the_clock_waits_for_the_gate_and_lands_a_caught_foot();
  test_a_copy_solves_the_same_ticks();
  test_the_paw_wash();
  test_the_pop();
  test_the_rear_up();
  test_the_heading_hold();
  return report("test_engine");
}
