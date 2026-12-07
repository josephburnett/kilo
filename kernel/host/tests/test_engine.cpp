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
#include <initializer_list>
#include "engine/heading.h"
#include "engine/paw.h"
#include "engine/posture.h"
#include "engine/pop.h"
#include "engine/rear.h"
#include "engine/work.h"
#include "engine/solve.h"
#include "engine/walker.h"
#include "proto/kilo_protocol.h"
#include "remote/remote.h"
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

// From SIT the paw wash stands up first and sits back down after (the random mode sitting, A5): the same
// moves from STAND in between, every frame one more, the guard and the loop moved with them.
void test_the_paw_wash_from_sit() {
  static PawWash w;
  planner::BodyModel m;
  PawGoal g;
  g.from = KILO_POSTURE_SIT;
  CHECKF(w.build(m, g), "%s", w.why() ? w.why() : "");
  const tricks::Trick& t = w.trick();
  CHECK(tricks::trick_problem(t) == nullptr && t.n_frames == 9 && t.end_posture == KILO_POSTURE_SIT);
  CHECK(t.loop_start == 4 && t.loop_end == 5 && t.guards[0].frame == 3);
  Joints stand, sit;
  CHECK(posture_joints(KILO_POSTURE_STAND, &stand) && posture_joints(KILO_POSTURE_SIT, &sit));
  for (int k = 0; k < kJoints; k++)
    CHECK(t.frames[0].ang[k] == (int8_t)stand.a[k] && t.frames[8].ang[k] == (int8_t)sit.a[k]);
  g.from = KILO_POSTURE_REST;
  CHECK(!w.build(m, g));
}

// The postures' attitudes in the spec (protocol/spec.toml [[postures]]: the board's reference while it holds
// them, the error's zero) are the one model's: the rest finder's TELEMETRY reading in each, with the servos as
// Kilo's calibration reaches them, within a tenth and a half of a degree (the spec keeps one decimal). STANCE:
// four feet at one height, level: the sensor's level reading.
void test_the_postures_attitudes_are_the_models() {
  planner::BodyModel m;
  for (uint8_t p : {KILO_POSTURE_REST, KILO_POSTURE_SIT, KILO_POSTURE_STAND, KILO_POSTURE_CALIB}) {
    Joints j;
    real pitch = 0, roll = 0;
    CHECK(posture_joints(p, &j) && posture_attitude(p, &pitch, &roll));
    Rest r = rest(m, Servos::Reseated, j);
    real tp = telemetry_pitch(m, r), tr = telemetry_roll(m, r);
    CHECKF(std::fabs((double)(tp - pitch)) < 0.15 && std::fabs((double)(tr - roll)) < 0.15,
           "posture %u: the spec says pitch %.2f roll %.2f, the model %.2f %.2f: update [[postures]]", (unsigned)p,
           (double)pitch, (double)roll, (double)tp, (double)tr);
  }
  real pitch = 0, roll = 0;
  CHECK(posture_attitude(KILO_POSTURE_STANCE, &pitch, &roll));
  CHECK(std::fabs((double)(pitch - m.imu_pitch_deg)) < 0.05 && std::fabs((double)(roll - m.imu_roll_deg)) < 0.05);
  CHECK(!posture_attitude(KILO_POSTURE_LIMP, &pitch, &roll));
}

// The get-up (engine/pop.h): rc's three poses inside what the servos reach, the throw at the safety slew,
// the head clear of the front legs either way the pan may turn, the gates; the plan for each try.
void test_the_pop() {
  static Pop p;
  planner::BodyModel m;
  CHECKF(p.build(m, PopGoal()), "%s", p.why() ? p.why() : "");
  const tricks::Trick& t = p.trick();
  CHECK(tricks::trick_problem(t) == nullptr && t.n_frames == kPopFrames && (t.flags & tricks::kTrickFallOk) &&
        t.end_posture == KILO_POSTURE_STAND && t.roll_max_a16 == 0 && !p.mirror());
  for (int f = 0; f < kPopFrames; f++)
    for (int k = 0; k < kJoints; k++)
      CHECKF(applied(m, Servos::Reseated, k, t.frames[f].ang[k]) == (real)t.frames[f].ang[k], "frame %d joint %d", f, k);
  // the throw: the right legs flat along the body as far as they reach (rc asked -99 and 115), the left straight
  // up, at the safety slew (the largest travel, 120 deg for the right front, in 13 ticks)
  const tricks::Keyframe& w = t.frames[0];
  const tricks::Keyframe& th = t.frames[2];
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
  CHECK(p.build(other, PopGoal()) && p.trick().frames[2].ang[0] > 0 && p.trick().frames[2].ang[0] < kPopPanThrow &&
        p.head_clear_mm() >= 0);
  other.head.pan_sign = -1;
  CHECK(p.build(other, PopGoal()) && p.trick().frames[2].ang[0] <= 20 && p.head_clear_mm() >= 0);
  // the gates: still before the throw, past his side (85 deg, the servos' dead time and the link ahead) before the catch
  CHECK(p.build(m, PopGoal()));
  CHECK(t.gates[0].frame == 1 && t.gates[0].kind == tricks::kGateStill && t.gates[1].frame == 2 &&
        t.gates[1].kind == tricks::kGateRollPast && t.gates[1].past_a16 == 85 * 16 && t.gates[1].lead_ms == 80);
  // more wind-up: the right legs cocked further back, a longer throw
  PopGoal g;
  g.windup = 1;
  g.left = true;
  CHECK(p.build(m, g) && p.mirror() && p.trick().frames[0].ang[3 + planner::RF] == 60 && p.throw_ticks() == 16);
  // over his left the poses play mirrored and the left legs' servos decide: the left hind shoulder (joint
  // 11, servo zero 82) stops at 91.4, so the throw asks it for 91, not the right's 97; the left front reaches
  // -99 (rc's) where the right stops at -90. Nothing either way asks a joint past what it reaches.
  const tricks::Keyframe& lt = p.trick().frames[2];
  CHECKF(lt.ang[3 + planner::RB] == 91 && lt.ang[3 + planner::RF] == -99, "left throw %d %d", lt.ang[3 + planner::RB],
         lt.ang[3 + planner::RF]);
  CHECK(travel_cut(m, Servos::Reseated, p.trick(), true).frame < 0);
  CHECK(p.build(m, PopGoal()) && travel_cut(m, Servos::Reseated, p.trick(), false).frame < 0);
  // the throw as built for his right, played over his left (what boot 20's try 1 did): known before it is
  // sent, joint 11 asked for 97 where it reaches 91.4
  TravelCut c = travel_cut(m, Servos::Reseated, p.trick(), true);
  CHECKF(c.frame == 2 && tricks::kCanonical[c.k] == 11 && c.asked == 97 && c.reached > (real)91.3 &&
             c.reached < (real)91.4,
         "frame %d joint %d asked %.1f reaches %.2f", c.frame, c.k, (double)c.asked, (double)c.reached);
  // how far each side pushes, from the calibration: his left 91.4, his right 97.1
  PopReach reach = pop_reach(m);
  CHECKF(reach.hind[0] > (real)91.3 && reach.hind[0] < (real)91.4 && reach.hind[1] > 97 && reach.hind[1] < (real)97.2,
         "reach %.2f %.2f", (double)reach.hind[0], (double)reach.hind[1]);
  // the plan: try 1 over the side that pushes further, else the side he leans to; on a side that side; then
  // the other, then the better
  PopReach same;  // both sides alike: the lean decides (rc's rule)
  PopHistory h;
  CHECK(!pop_plan(true, false, -177 * 16, h, same).left && pop_plan(true, false, 177 * 16, h, same).left);
  CHECK(pop_plan(false, true, 100 * 16, h, same).left && !pop_plan(false, false, -100 * 16, h, same).left);
  CHECK(pop_plan(true, false, -177 * 16, h, same).windup == 1);
  // Kilo's reach: over his right from his back, also leaning to his left (boot 20's start: roll +176.8; a side's
  // reach a degree apart is the same push); lying on a side, still over that side
  CHECK(!pop_plan(true, false, 2829, h, reach).left && pop_plan(false, true, 100 * 16, h, reach).left);
  PopReach close;
  close.hind[0] = 97;
  close.hind[1] = (real)97.8;
  CHECK(pop_plan(true, false, 177 * 16, h, close).left && !pop_plan(true, false, -177 * 16, h, close).left);
  PopReach flipped;  // the left pushes further: over his left
  flipped.hind[0] = 97;
  flipped.hind[1] = 91;
  CHECK(pop_plan(true, false, -177 * 16, h, flipped).left);
  h.n = 1;
  h.left[0] = false;
  h.best_a16[0] = 150 * 16;
  PopGoal g2 = pop_plan(true, false, -177 * 16, h, reach);
  CHECK(g2.left && g2.windup == 1);
  h.n = 2;
  h.left[1] = true;
  h.best_a16[1] = 120 * 16;
  PopGoal g3 = pop_plan(true, false, -177 * 16, h, reach);
  CHECK(g3.left && g3.windup == 0);
  // what the model says of it, from where he lies (boot 20: on his back, roll +176.8): the wind-up on his back
  // (TELEMETRY pitch about +-180, reflected; roll about 180), the throw's mark on his right side (85 from
  // upright), the catch standing as STAND's model attitude; the watch on the wind-up only, its band; the load
  CHECK(p.build(m, PopGoal(), (real)-179.4, (real)176.8));
  const tricks::Trick& pt = p.trick();
  CHECKF(std::abs(p.lie_roll()) > 170 && std::abs(p.lie_pitch()) > 165 && std::abs(p.roll(0)) > 170 &&
             std::abs(p.pitch(0)) > 165,
         "lie %.1f %.1f wind %.1f %.1f", (double)p.lie_pitch(), (double)p.lie_roll(), (double)p.pitch(0),
         (double)p.roll(0));
  CHECK(p.roll(1) == p.roll(0) && p.pitch(1) == p.pitch(0) && p.roll(2) == -kPopCatchDeg &&
        std::abs(p.pitch(3) - m.imu_pitch_deg) < 1 && std::abs(p.roll(3) - m.imu_roll_deg) < 1);
  CHECK(pt.track_a16 != nullptr && pt.track_roll_a16 != nullptr && pt.watch_from == 1 && pt.watch_until == 2 &&
        pt.track_band_a16 == kPopWatchBandDeg * 16 && pt.track_a16[0] == -(int)std::lround(p.pitch(0) * 16));
  CHECKF(pt.load != nullptr && pt.load->kgcm > (real)0.1 && pt.load->kgcm < m.hold_kgcm && pt.load->over_s == 0,
         "load %.2f over %.2f", (double)pt.load->kgcm, (double)pt.load->over_s);
  // from a side the model has the wind-up roll him onto his back, as rc's first pose did 3 of 3 (boot 8)
  CHECK(p.build(m, PopGoal(), (real)178.6, (real)-115.8) && std::abs(p.roll(0)) > 170);
  // over his left: as built over his right in a mirrored world (the player mirrors the roll back)
  g.left = true;
  g.windup = 1;
  CHECK(p.build(m, g, (real)-179.4, (real)176.8) && std::abs(p.roll(0)) > 170 && p.roll(2) == -kPopCatchDeg);
}

// The heading hold on its own (the walker's glue is test_walker's, the closed loop on the virtual
// body mind/tests/test_heading.py's): a turn to the left bends the strides right, never past
// kTrimMax, and is learned as an own turn to the left; an error past kErrMaxDeg is followed; marching
// is not held; the gyro's offset.
void test_the_heading_hold() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  HeadingHold h;
  h.start(0);
  for (int t = 0; t < 100; t++) {  // 2 s at 1 deg/s to the left
    h.add(1, engine::kTickS);
    h.apply(s);
    s.next();
  }
  CHECKF(h.holding() && h.motion() == Motion::Straight && h.plan_dps() == 0 && h.trim() < -0.05 &&
             h.learned() > 0 && s.trim() == h.trim(),
         "trim %.3f learned %.3f", (double)h.trim(), (double)h.learned());
  CHECKF(s.strides()[0] > s.strides()[1] + 2, "strides %.1f %.1f", (double)s.strides()[0], (double)s.strides()[1]);
  for (int t = 0; t < 1000; t++) {  // 20 s at 10 deg/s: more than the hold may answer
    h.add(10, engine::kTickS);
    h.apply(s);
    s.next();
  }
  // at the bound the own turn learns no further that way: no wind-up
  CHECKF(h.trim() == -kTrimMax && h.at_bound() && h.learned() > 0 && h.learned() < kTrimMax * hold_plan(s).gain_dps,
         "trim %.3f learned %.2f", (double)h.trim(), (double)h.learned());
  CHECKF(h.error() <= kErrMaxDeg + 1e-3 && h.heading() > 150, "error %.1f heading %.1f", (double)h.error(),
         (double)h.heading());
  real longer = s.strides()[0] > s.strides()[1] ? s.strides()[0] : s.strides()[1];
  CHECKF(longer <= find_gait("walk")->stride_mm + 1e-3, "the longer stride %.1f", (double)longer);
  s.set_direction(Direction::March);  // marching in place: no hold
  h.add(10, engine::kTickS);
  h.apply(s);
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
  // boot 22: one reading during the board's flash must not seed it, and a bad seed gives way to a
  // consistent run of true still readings
  GyroBias c;
  c.add(25, 0, 0, false);  // the board not running normally (flashing, booting): not a reading
  CHECK(!c.known());
  for (int i = 0; i < 10; i++) c.add((real)8, 0, 0);  // a short still run, then movement
  c.add(0, 5, 0);
  CHECK(!c.known());
  for (uint32_t i = 0; i < kBiasKnown; i++) c.add((real)8, 0, 0);  // a seed from a run (as bad as boot 22's)
  CHECK(c.known() && std::fabs(c.bias() - 8) < 1e-3);
  for (uint32_t i = 0; i + 1 < kBiasReseed; i++) c.add((real)-0.7, 0, 0);
  CHECK(std::fabs(c.bias() - 8) < 1e-3);  // not yet
  c.add((real)-0.7, 0, 0);
  CHECKF(std::fabs(c.bias() + 0.7) < 1e-3 && c.reseeds() == 1, "offset %.3f", (double)c.bias());
  // a turn's readings disagree with each other: they do not replace it
  for (int i = 0; i < 100; i++) c.add((real)(i % 2 ? 20 : 40), 0, 0);
  CHECK(std::fabs(c.bias() + 0.7) < 1e-3 && c.reseeds() == 1);
}

// Turning in place is held like walking straight: the plan's rate is the model's ([model.travel]
// walk_turn_frac of what two wheels turn for the sides' push), the held heading moves at it, and the
// own turn ([model.travel] walk_turn_yaw_dps) is steered off by the same trim both ways (boots 21 and 24:
// +18 deg/s left and -12 right where the plan is 15). A body that turns as the model says turns at the
// plan's rate from the start; one whose own turn is twice the model's is learned and steered off.
void test_the_turn_in_place_is_held() {
  const BodyModel& m = g_s.model();
  const real v = 58;
  const real wheels = 2 * kTurnFrac * v / m.track_mm * (real)(180.0 / 3.14159265358979);
  const real plan = m.turn_frac[0] * wheels;
  CHECKF(plan > 14 && plan < 16.5, "the walk's turn at 58 mm/s: %.2f deg/s", (double)plan);
  for (int left = 0; left < 2; left++)
    for (int twice = 0; twice < 2; twice++) {
      Solver& s = g_s;
      s.start(*find_gait("walk"), left ? Direction::Left : Direction::Right, v, 0);
      HeadingHold h;
      h.start(model_own_dps(m, 0, Motion::Turn));
      const real own = model_own_dps(m, 0, Motion::Turn) * (twice ? 2 : 1);  // the body's own turn
      real turned = 0, planned = 0;
      for (int t = 0; t < 1500; t++) {  // 30 s: the body turns as the plan's strides and its own turn say
        h.apply(s);
        HoldPlan p = hold_plan(s);
        real yaw = p.rate_dps + own + p.gain_dps * h.trim();
        h.add(yaw, engine::kTickS);
        if (t >= 1000) {
          turned += yaw * engine::kTickS;
          planned += p.rate_dps * engine::kTickS;
        }
        s.next();
      }
      HoldPlan p = hold_plan(s);
      CHECKF(h.holding() && h.motion() == Motion::Turn && p.hold &&
                 std::fabs(p.rate_dps - (left ? plan : -plan)) < (real)0.05 && std::fabs(p.gain_dps - plan) < (real)1e-3,
             "left %d plan %.2f gain %.2f", left, (double)p.rate_dps, (double)p.gain_dps);
      // the last 10 s at the plan's rate, the own turn learned, the same trim both ways
      CHECKF(std::fabs(turned - planned) < (real)1.5 && std::fabs(h.learned() - own) < (real)0.3 &&
                 std::fabs(h.trim() + own / plan) < (real)0.03 && !h.at_bound(),
             "left %d twice %d: turned %.1f planned %.1f learned %.2f trim %.3f", left, twice, (double)turned,
             (double)planned, (double)h.learned(), (double)h.trim());
      // the trim on a turn: both sides the same size; a trim to the right (an own turn left) makes the left
      // turn's strides shorter and the right turn's longer
      const real* st = s.strides();
      const real t0 = kTurnFrac * s.timing().stride_mm;
      CHECKF(std::fabs(std::fabs(st[0]) - std::fabs(st[1])) < (real)0.01 &&
                 (left ? st[0] < 0 && st[1] > 0 : st[0] > 0 && st[1] < 0) &&
                 (left ? std::fabs(st[1]) < t0 - 1 : std::fabs(st[1]) > t0 + 1),
             "strides %.2f %.2f", (double)st[0], (double)st[1]);
      real rate, rp;
      CHECK(h.settled_rate(&rate, &rp) && std::fabs(rate - rp) < (real)0.3);
    }
  // a turn reversing (A6 then C6): the plan's rate follows the strides through zero, the hold goes on
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Left, v, 0);
  for (int t = 0; t < 200; t++) s.next();
  s.set_direction(Direction::Right);
  s.next();
  HoldPlan p = hold_plan(s);
  CHECKF(p.hold && p.rate_dps > 0, "reversing: still turning left at first (%.2f)", (double)p.rate_dps);
  for (int t = 0; t < 200; t++) s.next();
  p = hold_plan(s);
  CHECKF(std::fabs(p.rate_dps + plan) < (real)0.05, "then right: %.2f", (double)p.rate_dps);
  // stopping: no hold
  s.stop();
  CHECK(!hold_plan(s).hold);
}

// The heading hold's trim bends the strides; walking straight the feet still push at the speed asked
// (boot 20: with the walk's -0.23 the longer side was cut at the gait's longest stride, and the walk
// pushed 60 mm/s at its 72.5 setting, the crawl 0.70-0.73 of its own). The walk at 58 looks as before:
// the same swing, its cycle within half a tick.
void test_the_trim_keeps_the_speed() {
  const struct {
    const char* gait;
    real v, trim;
  } cases[] = {{"walk", 58, (real)-0.23}, {"walk", (real)40.6, (real)-0.23}, {"crawl", (real)15.5, (real)-0.23},
               {"crawl", (real)22.2, (real)-0.2}, {"walk", 58, (real)0.3}};
  for (const auto& c : cases) {
    Solver& s = g_s;
    s.start(*find_gait(c.gait), Direction::Forward, c.v, 0);
    s.set_trim(c.trim);
    walk(s, 400);
    Walked w = walk(s, 2000, 0);
    Timing tm = s.timing();
    double v = w.dist / ((w.ticks - 1) * 0.02);
    CHECKF(std::fabs(tm.speed_mm_s - c.v) < 0.02 * c.v, "%s %.1f trim %.2f: the timing says %.1f", c.gait,
           (double)c.v, (double)c.trim, (double)tm.speed_mm_s);
    // the crawl's weight waits stretch its cycle a little (the walk's do not)
    double lo = std::strcmp(c.gait, "crawl") == 0 ? 0.93 : 0.98;
    CHECKF(v > lo * c.v && v < 1.02 * c.v, "%s %.1f trim %.2f: the feet pushed %.1f mm/s", c.gait, (double)c.v,
           (double)c.trim, v);
    double longer = std::fmax(std::fabs(s.strides()[0]), std::fabs(s.strides()[1]));
    CHECKF(std::fabs(longer - (1 + std::fabs(c.trim)) * tm.stride_mm) < 0.2, "%s: strides %.1f %.1f", c.gait,
           (double)s.strides()[0], (double)s.strides()[1]);
  }
  Timing a = timing(*find_gait("walk"), 58), b = timing(*find_gait("walk"), 58, Direction::Forward, 0, (real)-0.23);
  CHECKF(a.swing_ticks == b.swing_ticks && std::fabs(a.cycle_ticks - b.cycle_ticks) < 0.5,
         "the walk at 58: %d/%.1f, %d/%.1f", a.swing_ticks, (double)a.cycle_ticks, b.swing_ticks,
         (double)b.cycle_ticks);
  // past what the walk can do with the trim: the timing says how fast it really goes
  Timing top = timing(*find_gait("walk"), (real)72.5, Direction::Forward, 0, (real)-0.23);
  CHECKF(top.speed_mm_s > 60 && top.speed_mm_s < 66, "the walk's top with -0.23: %.1f", (double)top.speed_mm_s);
}

// The walker's odometry (engine/walker.h Odometer): the feet's push x the ground fraction, along the
// heading; ticks solved again from a copy of the solver (the quick stop) are not counted twice.
Solver g_copy;
void test_the_odometry() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  Odometer o, ref;
  for (int t = 0; t < 600; t++) {
    const TickPlan& tp = s.next();
    o.add(tp, (real)0.73, 0);
    ref.add(tp, (real)0.73, 0);
  }
  double secs = o.ticks() * 0.02;
  CHECKF(std::fabs(o.pushed_mm() / secs - 58) < 4, "pushed %.0f mm in %.1f s", (double)o.pushed_mm(), secs);
  CHECKF(std::fabs(o.travel_mm() - 0.73 * o.pushed_mm()) < 0.01 && std::fabs(o.x_mm() - o.travel_mm()) < 0.01 &&
             std::fabs(o.y_mm()) < 0.01,
         "travel %.1f x %.1f y %.1f", (double)o.travel_mm(), (double)o.x_mm(), (double)o.y_mm());
  // a quick stop: three ticks solved, then the solver put back and they are solved again
  g_copy = s;
  for (int t = 0; t < 3; t++) o.add(s.next(), (real)0.73, 0);
  s = g_copy;
  for (int t = 0; t < 40; t++) {
    const TickPlan& tp = s.next();
    o.add(tp, (real)0.73, 0);
    ref.add(tp, (real)0.73, 0);
  }
  CHECKF(std::fabs(o.pushed_mm() - ref.pushed_mm()) < 1e-3 && o.ticks() == ref.ticks(), "replanned: %.2f against %.2f",
         (double)o.pushed_mm(), (double)ref.pushed_mm());
  // turned 90 degrees left: the travel goes to y
  Odometer q;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  for (int t = 0; t < 300; t++) q.add(s.next(), 1, 90);
  CHECKF(std::fabs(q.x_mm()) < 0.5 && std::fabs(q.y_mm() - q.travel_mm()) < 0.5, "x %.1f y %.1f", (double)q.x_mm(),
         (double)q.y_mm());
}

}  // namespace

// The servo loads (engine/rest.h leg_load, worst_load, Along's load): standing and sitting the leg servos
// carry well under what they hold; the old rear-up's poses on the folded hind legs (boot 21: the hind feet
// 80 to 90 mm in front of the hips) load the hind shoulders past it; a pose whose feet are off the floor
// carries nothing; a move's Along keeps its most and the share of it past hold_kgcm.
void test_the_servo_loads() {
  planner::BodyModel m;
  Joints stand, sit;
  posture_joints(KILO_POSTURE_STAND, &stand);
  posture_joints(KILO_POSTURE_SIT, &sit);
  Rest rs = rest(m, Servos::Reseated, stand);
  WorstLoad ws = worst_load(m, Servos::Reseated, stand, rs);
  LegLoad hind = leg_load(m, Servos::Reseated, stand, rs, false), front = leg_load(m, Servos::Reseated, stand, rs, true);
  CHECKF(ws.kgcm > 0.2 && ws.kgcm < 0.6 && ws.kgcm < m.hold_kgcm, "stand %.3f", (double)ws.kgcm);
  CHECKF(planner::m_fabs(hind.feet_g + front.feet_g - m.total_g()) < 1, "%.1f + %.1f", (double)hind.feet_g, (double)front.feet_g);
  Rest rt = rest(m, Servos::Reseated, sit);
  CHECKF(worst_load(m, Servos::Reseated, sit, rt).kgcm < m.hold_kgcm, "sit");
  // boot 21's "paws" (shoulders -76, knees -63) and "rise1" (-70, -40): past what the hind servos hold
  Joints paws = {{0, -15, 0, -15, -15, -76, -76, -25, -25, -63, -63}};
  Joints rise1 = {{0, -16, 0, -15, -15, -70, -70, -25, -25, -40, -40}};
  const Joints* olds[] = {&paws, &rise1};
  Rest r = rest(m, Servos::Reseated, paws);  // then rise1 from there: onto the hind feet and the tail
  for (const Joints* j : olds) {
    r = rest(m, Servos::Reseated, *j, &r);
    WorstLoad w = worst_load(m, Servos::Reseated, *j, r);
    CHECKF(w.kgcm > 1.2 && w.kgcm < 1.5 && (w.joint == shoulder(planner::RB)), "%.3f joint %d", (double)w.kgcm, w.joint);
    CHECK(leg_load(m, Servos::Reseated, *j, r, true).feet_g == 0);  // the paws carry nothing
  }
  // a move: the most along it, and the share of its samples past hold_kgcm
  Rest cur = rs;
  Along a;
  follow(m, Servos::Reseated, stand, paws, &cur, &a);
  CHECKF(a.load_hi > m.hold_kgcm && a.over_frac() > 0 && a.over_frac() < 1, "%.3f %.2f", (double)a.load_hi,
         (double)a.over_frac());
  // a walk's stance (the walker logs it at every start): every gait's height well under what a servo holds
  for (const Gait* g : {find_gait("walk"), find_gait("trot"), find_gait("crawl")}) {
    if (g == nullptr) continue;
    WorstLoad w = stance_load(m, m.stance_height(g->body_h_256));
    CHECKF(w.kgcm > 0.1 && w.kgcm < m.hold_kgcm / 2, "%s: %.3f kg cm", g->name, (double)w.kgcm);
    std::printf("engine: %s's stance: a leg servo holds at most %.2f kg cm\n", g->name, (double)w.kgcm);
  }
}

// The rear-up (engine/rear.h) from the model: the crouch with the hind feet under the knees (the owner after
// boot 25), tall sat back on the rear with the front feet still carrying a share, then up onto the haunches
// and hind feet in one quick move; the top the highest rest there that the servos hold; made a slice at a
// time, the same at every slice size; quicker at a higher tempo.
void test_the_rear_up() {
  // the top on the haunches, the trick as it is when the model's servos refuse the stand: servos that give
  // way after 0.3 s past what they hold (Kilo's model: 1.0 s, the stand below)
  planner::BodyModel m;
  m.hold_over_s = (real)0.3;
  static Rear whole, sliced, quick;
  CHECKF(whole.build(m, RearGoal()), "%s", whole.why() ? whole.why() : "");
  const tricks::Trick& t = whole.trick();
  CHECK(tricks::trick_problem(t) == nullptr && t.end_posture == KILO_POSTURE_SIT && t.track_a16 != nullptr &&
        t.land_to != nullptr && t.frame_names != nullptr);
  const RearTop& top = whole.top();
  // the model's top (2026-12-02): about 48 deg nose up on the haunches, hind feet and tail, the paws well
  // clear, every servo under what it holds
  CHECKF(top.pitch > 40 && top.pitch <= kRearPitchCap, "top %.1f", (double)top.pitch);
  const uint32_t hind = (1u << (kFootLF + planner::RB)) | (1u << (kFootLF + planner::LB));
  const uint32_t hips = (1u << (kHipLF + planner::RB)) | (1u << (kHipLF + planner::LB));  // the hind servos' housings
  CHECKF((top.contacts & hind) == hind && (top.contacts & (kHaunches | hips)) != 0 &&
             (top.contacts & ~(hind | kHaunches | hips | kTail)) == 0,
         "%x", (unsigned)top.contacts);
  // the crouch: the hind feet under the knees (boot 25's were 50 mm behind them), on all four feet, below
  // "tall"; "tall": the feet ahead of the knees, the front feet still carrying, sat back on the rear
  CHECKF(std::fabs((double)whole.crouch_shank_mm()) <= kRearShankMm, "%.1f", (double)whole.crouch_shank_mm());
  CHECKF(whole.crouch_pitch() > 5 && whole.crouch_pitch() < whole.tall_pitch() - 10, "%.1f %.1f",
         (double)whole.crouch_pitch(), (double)whole.tall_pitch());
  CHECKF(whole.crouch_sh_kgcm() <= m.hold_kgcm && whole.crouch_kn_kgcm() <= m.hold_kgcm && whole.tall_shank_mm() > 0,
         "%.2f %.2f %.1f", (double)whole.crouch_sh_kgcm(), (double)whole.crouch_kn_kgcm(), (double)whole.tall_shank_mm());
  CHECK(top.margin >= kRearSideMm && top.paw_mm >= 100 && top.sh_kgcm <= m.hold_kgcm && top.kn_kgcm <= m.hold_kgcm);
  // the servos along the whole move: under kRearPeakFrac x hold, past hold only briefly, up and down
  CHECKF(whole.load_peak() > m.hold_kgcm && whole.load_peak() <= m.hold_kgcm * kRearPeakFrac, "%.3f",
         (double)whole.load_peak());
  CHECK(whole.load_joint() == shoulder(planner::RB));
  CHECKF(whole.over_up_s() > 0 && whole.over_up_s() <= m.hold_over_s && whole.over_down_s() >= 0 &&
             whole.over_down_s() <= m.hold_over_s,
         "%.3f %.3f", (double)whole.over_up_s(), (double)whole.over_down_s());
  CHECK(whole.stop_margin() >= 0);
  // since boot 22 (it rolled right as he rocked back onto his rear, the tail tip propping one side): the tail
  // far aside from the crouch on, its tip off the floor along every move and stop; the one topple on the way up
  // is the rock back onto the haunches in "tall"; every eased move inside the body's slew at its fastest
  CHECKF(whole.tail_clear() >= kRearTailClearMm, "%.1f", (double)whole.tail_clear());
  CHECKF(std::strcmp(whole.up_drop_where(), "tall") == 0 && whole.up_drop() > 4 && whole.up_drop() <= kRearRockMm,
         "%s %.1f", whole.up_drop_where(), (double)whole.up_drop());
  for (int f = 1; f < whole.trick().n_frames; f++) {
    const tricks::Keyframe& a = whole.trick().frames[f - 1];
    const tricks::Keyframe& b = whole.trick().frames[f];
    CHECK(b.ang[2] == (int8_t)kRearTail);
    int big = 0;
    for (int k = 0; k < kJoints; k++) big = std::max(big, std::abs((int)b.ang[k] - (int)a.ang[k]));
    CHECKF(planner::kPi / 2 * (real)big / (real)b.dur <= m.slew_deg_per_tick + (real)0.01, "frame %d: %d deg in %d", f,
           big, (int)b.dur);
  }
  CHECKF(top.pitch <= kRearTopDeg, "%.1f", (double)top.pitch);
  // the frames: look, crouch, tall, up (held), ..., down, sit
  const char* const first[] = {"look", "crouch", "tall", "up"};
  for (int i = 0; i < 4; i++) CHECKF(std::strcmp(t.frame_names[i], first[i]) == 0, "frame %d", i);
  CHECK(whole.top_frame() == 3 && t.frames[3].hold > 0);
  CHECK(std::strcmp(t.frame_names[t.n_frames - 1], "sit") == 0 && std::strcmp(t.frame_names[t.n_frames - 2], "down") == 0);
  CHECKF(t.track_a16[2] > t.track_a16[1] && t.track_a16[3] > t.track_a16[2], "the nose rises to the top");
  // the frames before the top stop straight to SIT; from the top on, the way down
  for (int i = 0; i < 3; i++) CHECK(t.land_to[i] == tricks::kNoLanding);
  for (int i = 3; i < t.n_frames - 2; i++) CHECK(t.land_to[i] == t.n_frames - 2);
  for (int i = t.n_frames - 2; i < t.n_frames; i++) CHECK(t.land_to[i] == i);
  CHECK(t.pitch_max_a16 > t.track_a16[whole.top_frame()] && t.rate_max_a16 > 0 && t.roll_max_a16 > 0);
  // the rate guard: kRearRateMaxDps past the fastest rise the path plans ("up"); the roll guard as it was
  CHECKF(whole.rate_plan() > 20 && t.rate_max_a16 == (int16_t)std::lround(((double)kRearRateMaxDps + whole.rate_plan()) * 16),
         "%.1f %d", (double)whole.rate_plan(), (int)t.rate_max_a16);
  CHECK(t.roll_max_a16 == (int16_t)std::lround((double)kRearRollMaxDeg * 16));
  CHECK(t.watch_from == 3 && t.watch_until == t.n_frames - 1 && t.tail_trim == 0);
  // a slice at a time: no call past its budget (and the rest() under way), the same trick
  CHECK(sliced.ask(m, RearGoal()) == PlanState::Planning);
  int passes = 0;
  for (; passes < 2000 && sliced.state() == PlanState::Planning; passes++) {
    begin_pass();
    uint32_t before = work().rest_steps;
    sliced.plan(m, slice_left());
    CHECKF(work().rest_steps - before <= kPassRestSteps + kRestCallSteps, "pass %d: %u steps", passes,
           (unsigned)(work().rest_steps - before));
  }
  CHECKF(sliced.state() == PlanState::Ready && passes > 3 && passes < 400, "%d passes", passes);
  CHECK(tricks::trick_crc16(sliced.trick()) == tricks::trick_crc16(t));
  // tempo 2: the same poses, quicker (the quick moves stay as quick: they are as quick as they can be)
  CHECK(quick.build(m, [] { RearGoal g; g.tempo = 2; return g; }()));
  uint32_t a = 0, b = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &a);
  tricks::total_ticks(quick.trick(), tricks::kSpeedUnity, &b);
  CHECKF(b < a && quick.top().pitch == top.pitch, "%u vs %u", b, a);
  // servos that hold less: a lower top, or none (the checks decide it)
  planner::BodyModel weak = m;
  weak.hold_kgcm = (real)0.8;
  static Rear lower;
  bool made = lower.build(weak, RearGoal());
  CHECK(!made || lower.top().pitch > top.pitch);  // the top must be higher to load the hind servos less
  // there every way onto the stand keeps a hind servo past what it holds too long (the gather's lean onto the
  // tripod and the rise out of it, after tall's): the top stays on the haunches, and says why
  CHECKF(!whole.standing() && std::strstr(whole.why_no_stand(), "past what it holds") != nullptr &&
             std::strstr(whole.why_no_stand(), "(300 allowed") != nullptr,
         "%s", whole.why_no_stand());
  CHECKF(whole.down_drop() > 40 && std::strcmp(whole.down_drop_where(), "sit") == 0, "%.1f %s",
         (double)whole.down_drop(), whole.down_drop_where());
  // Kilo's model (2026-12-06, the rule every move has: past hold_kgcm for at most hold_over_s): the stand on
  // the hind feet and the tail, the highest the model allows, the hip and the knee sharing the load, the
  // tail centred under him and carrying a share through its servo's shaft
  {
    const planner::BodyModel longer;
    static Rear tall;
    CHECKF(tall.build(longer, RearGoal()), "%s", tall.why() ? tall.why() : "");
    CHECKF(tall.standing(), "%s", tall.why_no_stand());
    CHECKF(tall.over_up_s() > (real)0.3 && tall.over_up_s() <= longer.hold_over_s &&
               tall.over_down_s() <= longer.hold_over_s,
           "%.3f %.3f", (double)tall.over_up_s(), (double)tall.over_down_s());
    CHECKF(tall.down_drop() > 40, "the way down still drops him: %.1f", (double)tall.down_drop());
    const RearStand& st = tall.stand();
    const tricks::Trick& tt = tall.trick();
    CHECKF(st.paw_gain_mm > 50 && st.pitch <= kRearStandPitchMax && st.margin >= kRearSideMm, "+%.0f mm at %.1f",
           (double)st.paw_gain_mm, (double)st.pitch);
    CHECKF(st.sh_kgcm <= m.hold_kgcm && st.kn_kgcm <= m.hold_kgcm && st.tail_kgcm < (real)0.05 && st.tail_g > 20,
           "%.2f %.2f %.3f %.0f g", (double)st.sh_kgcm, (double)st.kn_kgcm, (double)st.tail_kgcm, (double)st.tail_g);
    CHECKF(st.gather_peak <= m.hold_kgcm * kRearPeakFrac && tall.load_peak() <= m.hold_kgcm * kRearPeakFrac, "%.2f",
           (double)st.gather_peak);
    CHECK(std::strcmp(tt.frame_names[tall.top_frame()], "rise") == 0 &&
          std::strcmp(tt.frame_names[tall.haunch_frame()], "tail_in") == 0);
    CHECK(tt.frames[tall.top_frame()].ang[2] == (int8_t)kRearPropTail && tt.frames[tall.top_frame()].hold > 0);
    CHECKF(tt.track_a16[tall.top_frame()] > tt.track_a16[tall.haunch_frame()], "the stand is higher");
    // the way down from the stand: back through the gather and the haunches; every frame from the gather on
    // lands there; the frames before the stand and after it inside the body's slew
    int lower = -1;
    for (int f = 0; f < tt.n_frames; f++)
      if (std::strcmp(tt.frame_names[f], "lower") == 0) lower = f;
    CHECK(lower > tall.top_frame());
    for (int f = tall.haunch_frame() + 1; f < lower; f++) CHECK(tt.land_to[f] == lower);
    for (int f = 1; f < tt.n_frames; f++) {
      int big = 0;
      for (int k = 0; k < kJoints; k++) big = std::max(big, std::abs((int)tt.frames[f].ang[k] - (int)tt.frames[f - 1].ang[k]));
      CHECKF(planner::kPi / 2 * (real)big / (real)tt.frames[f].dur <= m.slew_deg_per_tick + (real)0.01, "frame %d", f);
    }
    std::printf("engine: rear-up stand: the paws +%.0f mm at %.1f deg; hind "
                "shoulders %.2f, knees %.2f, tail %.3f kg cm (%.0f g on the tip); the gather %.2f at %.1f deg (legs %.0f/%.0f, the "
                "tail in to %.0f first); the stand's legs %.0f/%.0f, hips %.0f mm up; over %.0f ms up, %.0f down; peak %.2f; the way down drops %.0f mm in %s\n",
                (double)st.paw_gain_mm, (double)st.pitch, (double)st.sh_kgcm, (double)st.kn_kgcm, (double)st.tail_kgcm,
                (double)st.tail_g, (double)st.gather_peak, (double)st.gather_pitch, (double)st.gather_sh, (double)st.gather_kn,
                (double)st.tail_in, (double)st.sh, (double)st.kn, (double)st.hip_mm, (double)tall.over_up_s() * 1000,
                (double)tall.over_down_s() * 1000, (double)tall.load_peak(), (double)tall.down_drop(), tall.down_drop_where());
    uint32_t at = 0;  // each frame: its end (the move and the hold, at 1x), the nose up and the most load
    for (int f = 0; f < tt.n_frames; f++) {
      at += tt.frames[f].dur + tt.frames[f].hold;
      std::printf("engine: rear-up frame %2d %-9s ends %5.2f s, nose up %+5.1f, most load %.2f\n", f, tt.frame_names[f],
                  (double)at * KILO_TICK_MS / 1000, (double)tt.track_a16[f] / 16, (double)tall.frame_load(f));
    }
  }
  // asked lower than where the servos hold him: refused (lower on the haunches they carry more)
  static Rear capped;
  RearGoal g;
  g.pitch_max = 42;
  CHECK(!capped.build(m, g) && capped.why() != nullptr);
}

// The remote's five levels of the walk and the crawl, each way (remote/remote.h, 2026-12-02): every
// level's feet push measurably faster than the one below (8 % at least, the weight's waits counted:
// the floor takes the same share of each, [model.travel]), with the heading trim Kilo walks straight
// with (-0.23, boot 20; the crawl learned the same); and nothing clips once the walk is under way: no
// joint faster than the body's slew (10 degrees a tick; the walk at 58 mm/s, as on the floor since
// boot 19, reaches 10.2), every joint inside its limits, every foot inside POSE's range and the leg's
// reach, the weight inside three feet; with the trim from -0.3 to +0.3 and the steer to +-1. The top
// level keeps room for a larger trim: at +-0.3 it still goes faster than the level below.
struct Level {
  double pushed = 0;     // mm/s, from 300 ticks on
  double fastest = 0;    // degrees a tick, from 250 ticks on
  double room = 1e9;     // degrees, the least distance of a joint from its limit
  double margin = 1e9;   // mm, on ticks with one foot up, from 250 on
  bool inside = true;    // POSE's range and the leg's reach
};
const int8_t kJointLimits[16][2] = KILO_JOINT_LIMITS_INIT;
Level level_walk(const Gait& g, Direction d, real v, real trim, real steer) {
  Solver& s = g_s;
  s.start(g, d, v, 0, -1, steer, 0);
  s.set_trim(trim);
  Level out;
  TickPlan prev = s.next();
  double dist = 0;
  int n = 0;
  const planner::BodyModel& m = s.model();
  for (int t = 1; t < 1000; t++) {
    TickPlan p = s.next();
    if (t > 250) {
      out.fastest = std::fmax(out.fastest, joint_step(prev, p, m));
      if (bits(p.lifting) == 1) out.margin = std::fmin(out.margin, (double)p.margin);
      for (int leg = 0; leg < kLegs; leg++) {
        real x = (real)p.xq[leg] / 4, z = (real)p.zq[leg] / 4, t1, t2;
        if (p.xq[leg] < -480 || p.xq[leg] > 480 || p.zq[leg] < 60 || p.zq[leg] > 440 || !m.reachable(x, z))
          out.inside = false;
        m.ik(leg, x, z, &t1, &t2);
        double sh = -t1 * 180 / M_PI, kn = -(t2 * 180 / M_PI - (leg < 2 ? 90 : -90));
        out.room = std::fmin(out.room, std::fmin(sh - kJointLimits[8 + leg][0], kJointLimits[8 + leg][1] - sh));
        out.room = std::fmin(out.room, std::fmin(kn - kJointLimits[12 + leg][0], kJointLimits[12 + leg][1] - kn));
      }
    }
    if (t > 300) {
      double dd = 0;
      int k = 0;
      for (int leg = 0; leg < kLegs; leg++)
        if (prev.support & p.support & (1u << leg)) {
          dd += (prev.xq[leg] - p.xq[leg]) / 4.0;
          k++;
        }
      if (k) dist += dd / k;
      n++;
    }
    prev = p;
  }
  out.pushed = std::fabs(dist) / (n * 0.02);
  return out;
}

void test_the_levels_are_honest() {
  const real kTrim = (real)-0.23;
  for (const char* name : {"walk", "crawl"}) {
    const Gait& g = *find_gait(name);
    for (int sign : {1, -1}) {
      Direction d = sign > 0 ? Direction::Forward : Direction::Back;
      double below = 0;
      for (int m = 1; m <= remote::kSpeedSteps; m++) {
        real v = (real)(remote::speed_factor(g, sign * m) * (double)default_speed(g));
        Level l = level_walk(g, d, v, kTrim, 0);
        std::printf("  %s %+d: %.1f mm/s, the feet push %.1f\n", name, sign * m, (double)v, l.pushed);
        CHECKF(l.pushed > 0.9 * (double)v, "%s %+d: %.1f mm/s asked, the feet push %.1f", name, sign * m, (double)v,
               l.pushed);
        CHECKF(l.pushed > 1.08 * below, "%s %+d: the feet push %.1f mm/s, the level below %.1f", name, sign * m,
               l.pushed, below);
        below = l.pushed;
        const real trims[] = {(real)-0.3, kTrim, 0, (real)0.3};
        const real steers[] = {(real)0.5, (real)-0.5, 1, -1};
        for (int k = 0; k < 8; k++) {
          real tr = k < 4 ? trims[k] : kTrim, st = k < 4 ? 0 : steers[k - 4];
          Level c = k == 1 ? l : level_walk(g, d, v, tr, st);
          // (the body's safety slew is 10 a tick: 10.3 is a tick it cuts by a third of a degree; the walk +4 with a
          // trim of 0.30 asks 10.26 since the centre of mass is 3.4 mm higher, [model.correction] com_dz_mm)
          CHECKF(c.fastest <= 10.3,"%s %+d trim %.2f steer %.2f: a joint turned %.2f deg in a tick", name, sign * m,
                 (double)tr, (double)st, c.fastest);
          CHECKF(c.room >= 0 && c.inside, "%s %+d trim %.2f steer %.2f: a joint %.1f deg inside its limit, inside %d",
                 name, sign * m, (double)tr, (double)st, c.room, (int)c.inside);
          CHECKF(c.margin >= g.margin_mm - 1.5, "%s %+d trim %.2f steer %.2f: the weight %.2f mm inside", name,
                 sign * m, (double)tr, (double)st, c.margin);
        }
      }
      // the top keeps room for a larger trim
      for (real tr : {(real)-0.3, (real)0.3}) {
        Timing top = timing(g, (real)(remote::speed_factor(g, sign * 5) * (double)default_speed(g)), d, 0, tr);
        Timing next = timing(g, (real)(remote::speed_factor(g, sign * 4) * (double)default_speed(g)), d, 0, tr);
        CHECKF(top.speed_mm_s > (real)1.04 * next.speed_mm_s, "%s %+d at trim %.1f: %.1f against %.1f mm/s", name,
               sign * 5, (double)tr, (double)top.speed_mm_s, (double)next.speed_mm_s);
      }
    }
  }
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
  test_the_paw_wash_from_sit();
  test_the_postures_attitudes_are_the_models();
  test_the_pop();
  test_the_servo_loads();
  test_the_rear_up();
  test_the_heading_hold();
  test_the_turn_in_place_is_held();
  test_the_trim_keeps_the_speed();
  test_the_odometry();
  test_the_levels_are_honest();
  return report("test_engine");
}
