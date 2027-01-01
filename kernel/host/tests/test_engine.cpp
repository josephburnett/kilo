// The engine's step clock and solver (engine/clock.h, engine/solve.h) on
// their own, tick by tick, no body: every gait walks with its lifts in
// order and its weight target kept, stays inside POSE's ranges and the
// body's slew; speed, steer, direction and cadence change without a stop;
// the planned stop and the quick stop end on four feet at home; a gait
// change goes through home; the clock waits for the gate and for the weight;
// a catch lands the foot; a copy of a solver solves the same ticks (the
// walker's quick stop relies on it); the paw wash and the get-up are made; the heading hold
// bends the strides against a turn, within its bounds. How well the
// walks rock and predict is the simulator's (tools/tests/walksim.py), not
// this file's.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "engine/heading.h"
#include "state/kilo.h"
#include "engine/sway.h"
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
#include "tests/swaying.h"

using namespace kilo;
using namespace kilo::engine;

static const kilo::planner::BodyModel kBody;  // Kilo's body: the (frozen) model as built

namespace {

Solver g_s(kBody);  // static storage: a solver is a few KB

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
    if (numbers_of(kBody, g).margin_mm >= 0)
      CHECKF(w.min_margin >= numbers_of(kBody, g).margin_mm - 1.5, "%s: the weight %.2f mm inside three feet (target %.1f)", g.name,
             w.min_margin, (double)numbers_of(kBody, g).margin_mm);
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
    check_home(s, g.name, kBody.walk.home_mm + (real)0.5);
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
    for (; t < kBody.walk.halt_hold_ticks && !s.done(); t++) {
      const TickPlan& p = s.next();
      if (t >= kBody.walk.catch_ticks) CHECKF(p.lifting == 0, "%s: feet up %x %d ticks after the halt", g.name, p.lifting, t);
    }
    walk(s, 1500);
    check_home(s, g.name, kBody.walk.halt_home_mm + (real)0.5, kept);
  }
}

// The quick stop from every point of a slow gait's cycle: he waits on four feet for his weight and for nothing else, and
// lifts no foot before the weight is where the gait asks it (the weight's wait runs out in none of these).
void test_the_quick_stop_waits_for_the_weight_alone() {
  const auto& n = kBody.walk;
  const struct { const char* gait; real mm_s; Direction d; } cases[] = {
      {"crawl", (real)8.9, Direction::Forward}, {"crawl", (real)22.2, Direction::Forward}, {"crawl", (real)8.9, Direction::Back},
      {"crawl", (real)22.2, Direction::Left}, {"walk", (real)23.2, Direction::Forward}};
  for (const auto& c : cases) {
    const Gait& g = *find_gait(c.gait);
    real least = 1000;
    int longest = 0;
    for (int at = 200; at < 370; at += 5) {
      Solver& s = g_s;
      s.start(g, c.d, c.mm_s, 0);
      walk(s, at);
      s.halt();
      int down = 0;  // ticks on four feet since the hold was over or the last foot landed
      for (int t = 0; t < 1500 && !s.done(); t++) {
        const TickPlan& p = s.next();
        if (t < n.halt_hold_ticks) continue;
        if (p.n_lifting == 0) {
          down++;
          continue;
        }
        longest = std::max(longest, down);
        down = 0;
        least = std::min(least, p.margin);
      }
      CHECK(s.done());
    }
    CHECKF(longest <= n.crawl_gap_min_ticks + n.hold_max_ticks, "%s %.1f: %d ticks on four feet before a lift", c.gait, (double)c.mm_s, longest);
    CHECKF(least >= numbers_of(kBody, g).margin_mm - 2 * n.weight_tol_mm, "%s %.1f: the weight %.1f mm inside with a foot up", c.gait,
           (double)c.mm_s, (double)least);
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
  s.observe(s.model().walk.gate_deg + 3, 0);    // off the plan: no lift
  uint32_t holds = s.stats().holds;
  for (int t = 0; t < s.model().walk.hold_max_ticks + 5; t++) {
    const TickPlan& p = s.next();
    if (s.stats().holds - holds < (uint32_t)s.model().walk.hold_max_ticks)
      CHECKF(p.lifting == 0, "tick %d: lifted %x while off the plan", t, p.lifting);
  }
  CHECKF(s.stats().holds - holds == (uint32_t)s.model().walk.hold_max_ticks, "holds %u", (unsigned)(s.stats().holds - holds));
  s.observe(0, 0);
  while (s.last().lifting == 0) s.next();
  int leg = 0;
  while (!(s.last().lifting & (1u << leg))) leg++;
  // tip toward the swinging leg: + roll for a left leg, + pitch for a front one
  const real tip = s.model().walk.catch_deg + 3;
  s.observe(planner::kFront[leg] ? tip : -tip, 0);
  uint32_t catches = s.stats().catches;
  int t = 0;
  for (; t < kBody.walk.catch_ticks + 2 && (s.last().lifting & (1u << leg)); t++) s.next();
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
// dynamics are checked on the laptop (tools/tests/test_engine_tricks.py).
void test_the_paw_wash() {
  static PawWash w;
  planner::BodyModel m;
  PawGoal g;
  CHECKF(w.build(m, g), "%s", w.why() ? w.why() : "");
  const tricks::Trick& t = w.trick();
  CHECK(tricks::trick_problem(t) == nullptr);
  CHECK(t.n_frames == 7 && t.loop_start == 3 && t.loop_end == 4 && t.repeats == 3);
  CHECK(t.end_posture == KILO_POSTURE_STAND && t.flags == 0);
  const int8_t stand[KILO_JOINT_COUNT] = {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30};
  CHECK(std::memcmp(t.frames[6].ang, stand, sizeof stand) == 0);
  CHECKF(w.margin() >= kBody.wash_face.margin_mm - (real)0.06 && w.lean_dx() < 0 && w.lean_roll() < 0, "margin %.2f lean %.2f %.2f",
         (double)w.margin(), (double)w.lean_dx(), (double)w.lean_roll());
  // the left paw up (its shoulder forward of the lean's), the other legs as in the lean
  CHECK(t.frames[2].ang[3] < t.frames[0].ang[3] && std::memcmp(&t.frames[2].ang[4], &t.frames[0].ang[4], 3) == 0);
  uint32_t slow = 0, quick = 0;
  CHECK(tricks::total_ticks(t, tricks::kSpeedUnity, &slow));
  g.tempo = 2;
  g.strokes = 20;  // at most wash_face.strokes_max
  CHECK(w.build(m, g) && w.trick().repeats == kBody.wash_face.strokes_max);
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
  CHECK(t.loop_start == 4 && t.loop_end == 5);
  Joints stand, sit;
  CHECK(posture_joints(KILO_POSTURE_STAND, &stand) && posture_joints(KILO_POSTURE_SIT, &sit));
  for (int k = 0; k < kJoints; k++)
    CHECK(t.frames[0].ang[k] == (int8_t)stand.a[k] && t.frames[8].ang[k] == (int8_t)sit.a[k]);
  g.from = KILO_POSTURE_REST;
  CHECK(!w.build(m, g));
}

// The postures' attitudes in the spec (protocol/model.toml [[postures]]: the board's reference while it holds
// them, the error's zero) are the one model's: the rest finder's TELEMETRY reading in each, with the servos as
// Kilo's calibration reaches them, within a tenth and a half of a degree (the spec keeps one decimal). STANCE:
// four feet at one height, level: the sensor's level reading.
void test_the_postures_attitudes_are_the_models() {
  planner::BodyModel m;
  for (uint8_t p : {KILO_POSTURE_REST, KILO_POSTURE_SIT, KILO_POSTURE_STAND, KILO_POSTURE_CALIB}) {
    Joints j;
    real pitch = 0, roll = 0;
    CHECK(posture_joints(p, &j) && posture_attitude(p, &pitch, &roll));
    Rest r = rest(m, Servos::Calibrated, j);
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
        t.end_posture == KILO_POSTURE_STAND && !p.mirror());
  for (int f = 0; f < kPopFrames; f++)
    for (int k = 0; k < kJoints; k++)
      CHECKF(applied(m, Servos::Calibrated, k, t.frames[f].ang[k]) == (real)t.frames[f].ang[k], "frame %d joint %d", f, k);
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
  CHECKF(p.head_clear_mm() > 0 && w.ang[0] == kBody.righting.wind_pan_deg && th.ang[0] == kBody.righting.throw_pan_deg, "clear %.2f pan %d",
         (double)p.head_clear_mm(), th.ang[0]);
  planner::BodyModel other = m;
  other.head.pan_sign = 0;
  CHECK(p.build(other, PopGoal()) && p.trick().frames[2].ang[0] > 0 && p.trick().frames[2].ang[0] < kBody.righting.throw_pan_deg &&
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
  CHECK(travel_cut(m, Servos::Calibrated, p.trick(), true).frame < 0);
  CHECK(p.build(m, PopGoal()) && travel_cut(m, Servos::Calibrated, p.trick(), false).frame < 0);
  // the throw as built for his right, played over his left (what boot 20's try 1 did): known before it is
  // sent, joint 11 asked for 97 where it reaches 91.4
  TravelCut c = travel_cut(m, Servos::Calibrated, p.trick(), true);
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
  CHECK(!pop_plan(m, true, false, -177 * 16, h, same).left && pop_plan(m, true, false, 177 * 16, h, same).left);
  CHECK(pop_plan(m, false, true, 100 * 16, h, same).left && !pop_plan(m, false, false, -100 * 16, h, same).left);
  CHECK(pop_plan(m, true, false, -177 * 16, h, same).windup == 1);
  // Kilo's reach: over his right from his back, also leaning to his left (boot 20's start: roll +176.8; a side's
  // reach a degree apart is the same push); lying on a side, still over that side
  CHECK(!pop_plan(m, true, false, 2829, h, reach).left && pop_plan(m, false, true, 100 * 16, h, reach).left);
  PopReach close;
  close.hind[0] = 97;
  close.hind[1] = (real)97.8;
  CHECK(pop_plan(m, true, false, 177 * 16, h, close).left && !pop_plan(m, true, false, -177 * 16, h, close).left);
  PopReach flipped;  // the left pushes further: over his left
  flipped.hind[0] = 97;
  flipped.hind[1] = 91;
  CHECK(pop_plan(m, true, false, -177 * 16, h, flipped).left);
  h.n = 1;
  h.left[0] = false;
  h.best_a16[0] = 150 * 16;
  PopGoal g2 = pop_plan(m, true, false, -177 * 16, h, reach);
  CHECK(g2.left && g2.windup == 1);
  h.n = 2;
  h.left[1] = true;
  h.best_a16[1] = 120 * 16;
  PopGoal g3 = pop_plan(m, true, false, -177 * 16, h, reach);
  CHECK(g3.left && g3.windup == 0);
  // what the model says of it, from where he lies (on his back, roll +176.8): the wind-up on his back
  // (TELEMETRY pitch about +-180, reflected; roll about 180), the throw's mark on his right side (85 from
  // upright), the catch standing as STAND's model attitude; the watch on the wind-up only, its band; the load
  CHECK(p.build(m, PopGoal(), (real)-179.4, (real)176.8));
  const tricks::Trick& pt = p.trick();
  CHECKF(std::abs(p.lie_roll()) > 170 && std::abs(p.lie_pitch()) > 165 && std::abs(p.roll(0)) > 170 &&
             std::abs(p.pitch(0)) > 165,
         "lie %.1f %.1f wind %.1f %.1f", (double)p.lie_pitch(), (double)p.lie_roll(), (double)p.pitch(0),
         (double)p.roll(0));
  CHECK(p.roll(1) == p.roll(0) && p.pitch(1) == p.pitch(0) && p.roll(2) == -kBody.righting.catch_deg &&
        std::abs(p.pitch(3) - m.imu_pitch_deg) < 1 && std::abs(p.roll(3) - m.imu_roll_deg) < 1);
  CHECK(pt.own != nullptr && pt.own->n == pt.n_frames && pt.watch_from == 1 && pt.watch_until == 2 &&
        pt.own->band == kBody.righting.watch_band_deg * 16);
  // (on his side the feet underneath carry his weight, each its own share: the most past hold_kgcm only for an
  // instant)
  CHECKF(pt.own->load_kgcm > (real)0.1 && pt.own->load_kgcm < (real)1.2 && pt.own->load.past((real)0.9) < (real)0.1,
         "load %.2f over %.2f", (double)pt.own->load_kgcm, (double)pt.own->load.past((real)0.9));
  // from a side the model has the wind-up roll him onto his back, as rc's first pose did 3 of 3
  CHECK(p.build(m, PopGoal(), (real)178.6, (real)-115.8) && std::abs(p.roll(0)) > 170);
  // over his left: as built over his right in a mirrored world (the player mirrors the roll back)
  g.left = true;
  g.windup = 1;
  CHECK(p.build(m, g, (real)-179.4, (real)176.8) && std::abs(p.roll(0)) > 170 && p.roll(2) == -kBody.righting.catch_deg);
}

// The heading hold on its own (the walker's glue is test_walker's, the closed loop on the virtual
// body tools/tests/test_heading.py's): a turn to the left bends the strides right, never past
// kBody.heading.trim_max, and is learned as an own turn to the left; an error past kBody.heading.error_max_deg is followed; marching
// is not held; the gyro's offset.
void test_the_heading_hold() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  BodyModel none = s.model();  // no turn of its own known
  none.yaw_dps[0] = 0;
  HeadingHold h(none);
  for (int t = 0; t < 100; t++) {  // 2 s at 1 deg/s to the left
    h.add(1, engine::kTickS);
    h.apply(s);
    s.set_trim(h.trim());
    s.next();
  }
  CHECKF(h.holding() && h.motion() == Motion::Straight && h.plan_dps() == 0 && h.trim() < -0.05 &&
             h.learned() > 0 && s.trim() == h.trim(),
         "trim %.3f learned %.3f", (double)h.trim(), (double)h.learned());
  CHECKF(s.strides()[0] > s.strides()[1] + 2, "strides %.1f %.1f", (double)s.strides()[0], (double)s.strides()[1]);
  for (int t = 0; t < 1000; t++) {  // 20 s at 10 deg/s: more than the hold may answer
    h.add(10, engine::kTickS);
    h.apply(s);
    s.set_trim(h.trim());
    s.next();
  }
  // at the bound the own turn learns no further that way: no wind-up
  CHECKF(h.trim() == -kBody.heading.trim_max && h.at_bound() && h.learned() > 0 && h.learned() < kBody.heading.trim_max * hold_plan(s).gain_dps,
         "trim %.3f learned %.2f", (double)h.trim(), (double)h.learned());
  CHECKF(h.error() <= kBody.heading.error_max_deg + 1e-3 && h.heading() > 150, "error %.1f heading %.1f", (double)h.error(),
         (double)h.heading());
  real longer = s.strides()[0] > s.strides()[1] ? s.strides()[0] : s.strides()[1];
  CHECKF(longer <= numbers_of(kBody, *find_gait("walk")).stride_mm + 1e-3, "the longer stride %.1f", (double)longer);
  s.set_direction(Direction::March);  // marching in place: no hold
  h.add(10, engine::kTickS);
  h.apply(s);
  CHECK(!h.holding() && h.error() == 0);
  // the gyro's offset: still readings teach it, a twitch counts little, a turn or moving not at all
  GyroBias b;
  for (int i = 0; i < 200; i++) b.add(kBody.heading, (real)-0.5, true);
  CHECKF(b.known() && std::fabs(b.bias() + 0.5) < 1e-3, "offset %.3f", (double)b.bias());
  b.add(kBody.heading, 30, true);
  CHECK(std::fabs(b.bias() + 0.5) < 1e-3);
  b.add(kBody.heading, 0, false);
  CHECK(std::fabs(b.bias() + 0.5) < 1e-3);
  b.add(kBody.heading, (real)0.5, true);
  CHECK(b.bias() > (real)-0.5 && b.bias() < (real)-0.47);
  // boot 22: one reading during the board's flash must not seed it, and a bad seed gives way to a
  // consistent run of true still readings
  GyroBias c;
  c.add(kBody.heading, 25, false);  // not still, or the board flashing or booting: not a reading
  CHECK(!c.known());
  for (int i = 0; i < 10; i++) c.add(kBody.heading, (real)8, true);  // a short still run, then movement
  c.add(kBody.heading, 0, false);
  CHECK(!c.known());
  for (uint32_t i = 0; i < (uint32_t)kBody.heading.offset_seed_readings; i++) c.add(kBody.heading, (real)8, true);  // a seed from a run (as bad as boot 22's)
  CHECK(c.known() && std::fabs(c.bias() - 8) < 1e-3);
  for (uint32_t i = 0; i + 1 < (uint32_t)kBody.heading.offset_reseed_readings; i++) c.add(kBody.heading, (real)-0.7, true);
  CHECK(std::fabs(c.bias() - 8) < 1e-3);  // not yet
  c.add(kBody.heading, (real)-0.7, true);
  CHECKF(std::fabs(c.bias() + 0.7) < 1e-3 && c.reseeds() == 1, "offset %.3f", (double)c.bias());
  // a turn's readings disagree with each other: they do not replace it
  for (int i = 0; i < 100; i++) c.add(kBody.heading, (real)(i % 2 ? 20 : 40), true);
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
  const real wheels = 2 * kBody.heading.turn_stride_frac * v / m.track_mm * (real)(180.0 / 3.14159265358979);
  const real plan = m.turn_frac[0] * wheels;
  CHECKF(plan > 14 && plan < 16.5, "the walk's turn at 58 mm/s: %.2f deg/s", (double)plan);
  for (int left = 0; left < 2; left++)
    for (int twice = 0; twice < 2; twice++) {
      Solver& s = g_s;
      s.start(*find_gait("walk"), left ? Direction::Left : Direction::Right, v, 0);
      HeadingHold h(m);
      const real own = model_own_dps(m, 0, Motion::Turn) * (twice ? 2 : 1);  // the body's own turn
      real turned = 0, planned = 0;
      for (int t = 0; t < 1500; t++) {  // 30 s: the body turns as the plan's strides and its own turn say
        h.apply(s);
        s.set_trim(h.trim());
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
      const real t0 = kBody.heading.turn_stride_frac * s.timing().stride_mm;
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
// (with the walk's -0.23 the longer side was cut at the gait's longest stride, and the walk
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
  Timing a = timing(kBody, *find_gait("walk"), 58), b = timing(kBody, *find_gait("walk"), 58, Direction::Forward, 0, (real)-0.23);
  CHECKF(a.swing_ticks == b.swing_ticks && std::fabs(a.cycle_ticks - b.cycle_ticks) < 0.5,
         "the walk at 58: %d/%.1f, %d/%.1f", a.swing_ticks, (double)a.cycle_ticks, b.swing_ticks,
         (double)b.cycle_ticks);
  // past what the walk can do with the trim: the timing says how fast it really goes
  Timing top = timing(kBody, *find_gait("walk"), (real)72.5, Direction::Forward, 0, (real)-0.23);
  CHECKF(top.speed_mm_s > 60 && top.speed_mm_s < 66, "the walk's top with -0.23: %.1f", (double)top.speed_mm_s);
}

// The walker's odometry (engine/walker.h Odometer): the feet's push x the ground fraction, along the
// heading; ticks solved again from a copy of the solver (the quick stop) are not counted twice.
Solver g_copy;
using test::Swaying;
void test_the_odometry() {
  Solver& s = g_s;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  Swaying w(s);
  Odometer o, ref;
  for (int t = 0; t < 600; t++) {
    const Sway& at = w.next();
    o.add(at, 0);
    ref.add(at, 0);
  }
  const double share = kBody.ground_frac[0], secs = o.ticks() * 0.02;
  CHECKF(std::fabs(o.pushed_mm() / secs - 58) < 4, "pushed %.0f mm in %.1f s", (double)o.pushed_mm(), secs);
  CHECKF(std::fabs(o.travel_mm() - share * o.pushed_mm()) < 0.05 && std::fabs(o.x_mm() - o.travel_mm()) < 0.01 &&
             std::fabs(o.y_mm()) < 0.01,
         "travel %.1f x %.1f y %.1f", (double)o.travel_mm(), (double)o.x_mm(), (double)o.y_mm());
  // a quick stop: three ticks solved, then the solver and the sway put back and they are solved again
  g_copy = s;
  const Sway put_back = w.now;
  for (int t = 0; t < 3; t++) o.add(w.next(), 0);
  s = g_copy;
  w.now = put_back;
  for (int t = 0; t < 40; t++) {
    const Sway& at = w.next();
    o.add(at, 0);
    ref.add(at, 0);
  }
  CHECKF(std::fabs(o.pushed_mm() - ref.pushed_mm()) < 1e-3 && o.ticks() == ref.ticks(), "replanned: %.2f against %.2f",
         (double)o.pushed_mm(), (double)ref.pushed_mm());
  // turned 90 degrees left: the travel goes to y
  Odometer q;
  s.start(*find_gait("walk"), Direction::Forward, 58, 0);
  w.now = Sway();
  for (int t = 0; t < 300; t++) q.add(w.next(), 90);
  CHECKF(std::fabs(q.x_mm()) < 0.5 && std::fabs(q.y_mm() - q.travel_mm()) < 0.5, "x %.1f y %.1f", (double)q.x_mm(),
         (double)q.y_mm());
}

// Where the trot lands a pair (engine/solve.h trot_shift()): at every level, forward and back, the sway the solver lands by has
// him rock a few tenths of a degree, and less than half of what the same trot does landing half a stride out, as it would
// for a body whose sway nobody followed.
void test_the_trot_lands_by_the_sway() {
  for (Direction d : {Direction::Forward, Direction::Back})
    for (real v : {(real)57.6, (real)100.8, (real)144, (real)180, (real)201.6}) {
      if (d == Direction::Back && v > 150) continue;
      double rms[2] = {}, land = 0;
      for (int by = 0; by < 2; by++) {
        static BodyModel m = kBody;
        m.walk.trot_land_share = by == 0 ? kBody.walk.trot_land_share : 0;  // 0: half a stride, always
        static Solver s;
        s = Solver(m);
        s.start(*find_gait("trot"), d, v, 0);
        Swaying w(s);
        int n = 0;
        for (int t = 0; t < 500; t++) {
          const Sway& at = w.next();
          if (t < 200) continue;
          const double roll = (double)at.at[kRollAxis] / 16 - (double)at.level[kRollAxis];
          rms[by] += roll * roll, n++;
          if (by == 0 && s.last().support == 0xF) land = (double)s.foot_x(LF);
        }
        rms[by] = std::sqrt(rms[by] / n);
        CHECK(w.now.overs == 0);
      }
      std::printf("engine: the trot %s %.1f mm/s: rocks %.2f deg rms, %.2f half a stride out\n", direction_name(d), (double)v, rms[0], rms[1]);
      CHECKF(rms[0] < 0.4 && rms[0] < 0.5 * rms[1], "%s %.1f: %.2f of %.2f (lands at %.1f)", direction_name(d), (double)v, rms[0], rms[1], land);
    }
}

// Where the pair of the left front foot came down each time in these ticks, ahead of half its stride (mm).
std::vector<double> landings(Solver& s, Swaying& w, int ticks) {
  std::vector<double> at;
  bool up = false;
  for (int t = 0; t < ticks; t++) {
    w.next();
    const bool down = s.last().support >> LF & 1;
    if (up && down) at.push_back((double)(s.foot_x(LF) - s.strides()[0] / 2));
    up = !down;
  }
  return at;
}

// What asks for a landing past the bound (his weight 15 mm further ahead, or 25 back) has him land at the bound, which the
// planner's count says, and no further asking is kept: with his weight back where the model has it he lands within a few
// steps where he did before.
void test_the_trot_comes_back_from_its_bound() {
  for (const int ahead : {15, -25}) {
    static BodyModel m = kBody;
    m = kBody;
    static Solver s;
    s = Solver(m);
    s.start(*find_gait("trot"), Direction::Forward, 144, 0);
    Swaying w(s);
    const double before = landings(s, w, 400).back();
    const uint32_t none = s.stats().at_bound;
    m.com_dx_mm = kBody.com_dx_mm + (real)ahead;
    const double pushed = landings(s, w, 600).back();
    const uint32_t bound = s.stats().at_bound;
    m.com_dx_mm = kBody.com_dx_mm;
    const std::vector<double> after = landings(s, w, 400);
    CHECK(s.stats().at_bound - bound <= 1);  // (nothing holds him there)
    const double past = (double)kBody.walk.trot_land_past_mm, half = (double)s.strides()[0] / 2;
    std::printf("engine: the trot's landing %.1f, his weight %+d mm %.1f, back %.1f %.1f .. %.1f; %u at the bound\n", before, ahead, pushed,
                after[0], after[3], after.back(), (unsigned)(bound - none));
    CHECKF(none == 0 && bound > 5, "%u and %u pairs at the bound", (unsigned)none, (unsigned)bound);
    CHECKF(std::fabs(pushed - (ahead > 0 ? past : -half - past)) < 0.3, "pushed %+d mm he lands at %.1f", ahead, pushed);
    // (from step to step he lands within a millimetre and a half of where he rocks least)
    CHECKF(after.size() > 12 && *std::max_element(after.begin() + 6, after.end()) - before < 2.5 &&
               before - *std::min_element(after.begin() + 6, after.end()) < 2.5,
           "back at %.1f, before %.1f", after.back(), before);
  }
}

// The sway (engine/sway.h): stopped on four feet he stands as the feet do, level on what the sensor reads; the trot, whose
// feet say nothing of it, takes him onto two of them on every pair; and a turn asked is the model's share of the wheels'.
void test_the_sway() {
  Solver& s = g_s;
  Swaying w(s);
  s.start(*find_gait("trot"), Direction::Forward, 144, 0);
  int16_t lo = 0, hi = 0;
  uint32_t two = 0;
  for (int t = 0; t < 400; t++) {
    const Sway& at = w.next();
    if (t < 100) continue;
    const int16_t roll = (int16_t)planner::round_i(at.swing_deg(kRollAxis) * 16);
    lo = roll < lo ? roll : lo, hi = roll > hi ? roll : hi;
    int n = 0;
    for (int leg = 0; leg < kLegs; leg++) n += at.carries >> leg & 1;
    two += n == 2;
    CHECK(at.room_deg[kRollAxis] > 10 && at.room_deg[kPitchAxis] > at.room_deg[kRollAxis]);
  }
  CHECKF(hi - lo < 2 * 16 && two > 50, "%.1f deg from side to side, %u ticks on two feet", (hi - lo) / 16.0,
         (unsigned)two);
  s.stop();
  for (int t = 0; t < 400; t++) w.next();
  CHECKF(s.done() && w.now.carries == 0xF && std::fabs(w.now.swing_deg(kRollAxis)) < 0.3 && std::fabs(w.now.swing_deg(kPitchAxis)) < 0.8,
         "standing: %.2f and %.2f off the feet", (double)w.now.swing_deg(kRollAxis), (double)w.now.swing_deg(kPitchAxis));
  CHECK(w.now.overs == 0);
  // the model's own fall is not taken for his: with both left legs up it goes over, and stands up again
  TickPlan p = s.last();
  p.support = p.support & (uint8_t)~((1u << LF) | (1u << LB));
  p.zq[LF] = p.zq[LB] = 4 * 40;
  double most = 0;
  for (int t = 0; t < 100; t++) {
    const Sway before = w.now;
    p.tick++;
    sway(kBody, p, 0, false, before, &w.now);
    most = std::fmax(most, std::fabs(w.now.swing_deg(kRollAxis)));
  }
  CHECKF(w.now.overs > 0 && most > 20 && most < 45, "over %u times, %.0f deg at most", (unsigned)w.now.overs, most);
  w.now = Sway();
  s.start(*find_gait("walk"), Direction::Left, 58, 0);
  double turned = 0;
  for (int t = 0; t < 600; t++) {
    const double dps = (double)w.next().turn_dps;
    if (t >= 200) turned += dps / 400;
  }
  const double asked = hold_plan(s).rate_dps;
  CHECKF(asked > 10 && std::fabs(turned - asked) < 0.1 * asked, "turns %.1f deg/s, asked %.1f", turned, asked);
}

}  // namespace

// The servo loads (engine/rest.h leg_load, worst_load, Along's load): standing and sitting the leg servos
// carry well under what they hold; the old rear-up's poses on the folded hind legs (the hind feet
// 80 to 90 mm in front of the hips) load the hind shoulders past it; a pose whose feet are off the floor
// carries nothing; a move's Along keeps its most and the share of it past hold_kgcm.
void test_the_servo_loads() {
  planner::BodyModel m;
  Joints stand, sit;
  posture_joints(KILO_POSTURE_STAND, &stand);
  posture_joints(KILO_POSTURE_SIT, &sit);
  Rest rs = rest(m, Servos::Calibrated, stand);
  WorstLoad ws = worst_load(m, Servos::Calibrated, stand, rs);
  LegLoad hind = leg_load(m, Servos::Calibrated, stand, rs, false), front = leg_load(m, Servos::Calibrated, stand, rs, true);
  CHECKF(ws.kgcm > 0.2 && ws.kgcm < 0.6 && ws.kgcm < m.hold_kgcm, "stand %.3f", (double)ws.kgcm);
  CHECKF(planner::m_fabs(hind.feet_g + front.feet_g - m.total_g()) < 1, "%.1f + %.1f", (double)hind.feet_g, (double)front.feet_g);
  Rest rt = rest(m, Servos::Calibrated, sit);
  CHECKF(worst_load(m, Servos::Calibrated, sit, rt).kgcm < m.hold_kgcm, "sit");
  // boot 21's "paws" (shoulders -76, knees -63) and "rise1" (-70, -40): past what the hind servos hold (on the
  // hind feet and the tail, the hind foot he leans to: 1.29 level, 1.57 leaned)
  Joints paws = {{0, -15, 0, -15, -15, -76, -76, -25, -25, -63, -63}};
  Joints rise1 = {{0, -16, 0, -15, -15, -70, -70, -25, -25, -40, -40}};
  const Joints* olds[] = {&paws, &rise1};
  Rest r = rest(m, Servos::Calibrated, paws);  // then rise1 from there: onto the hind feet and the tail
  for (const Joints* j : olds) {
    r = rest(m, Servos::Calibrated, *j, &r);
    WorstLoad w = worst_load(m, Servos::Calibrated, *j, r);
    CHECKF(w.kgcm > 1.2 && w.kgcm < 1.65 && (w.joint == shoulder(planner::RB)), "%.3f joint %d", (double)w.kgcm, w.joint);
    CHECK(leg_load(m, Servos::Calibrated, *j, r, true).feet_g == 0);  // the paws carry nothing
  }
  // a move: the most along it, and how much of a second's way is past hold_kgcm
  Rest cur = rs;
  Along a;
  follow(m, Servos::Calibrated, stand, paws, &cur, &a);
  ServoLoad way;
  a.load_over(1, 1, &way);
  CHECKF(a.load_hi > m.hold_kgcm && way.past(m.hold_kgcm) > 0 && way.past(m.hold_kgcm) < 1, "%.3f %.2f", (double)a.load_hi,
         (double)way.past(m.hold_kgcm));
  for (int g = 0; g < kServoGroups; g++)  // no longer past a heavier load than past a lighter one
    for (int l = 1; l < kLoadLevels; l++) CHECK(way.past_s[g][l] <= way.past_s[g][l - 1]);
  // a walk's stance (the walker logs it at every start): every gait's height well under what a servo holds
  for (const Gait* g : {find_gait("walk"), find_gait("trot"), find_gait("crawl")}) {
    if (g == nullptr) continue;
    WorstLoad w = stance_load(m, m.stance_height(numbers_of(m, *g).body_h_256));
    CHECKF(w.kgcm > 0.1 && w.kgcm < m.hold_kgcm / 2, "%s: %.3f kg cm", g->name, (double)w.kgcm);
    std::printf("engine: %s's stance: a leg servo holds at most %.2f kg cm\n", g->name, (double)w.kgcm);
  }
}

// The rear-up (engine/rear.h) from the model: the crouch with the hind feet under the knees,
// the tail put down centred under him with the four feet still carrying, the quick
// gather over the hind feet and the tail tip, the stand on them alone (held), the stretch and the bats, and
// down the way it went up, ending standing; never nearer than watch.com_uncertain_mm to the edge of what carries him, no
// topple over change.drop_max_mm; made a slice at a time,
// the same at every slice size; quicker at a higher tempo.
void test_the_rear_up() {
  // The stand the hind servos hold least loaded (each hind foot as he stands leaned toward it, [model.correction]
  // tripod_lean_deg) with room for the board's balance to take that lean back: near rear_pitch_cap. Under 58 deg
  // no stand has all it is meant to have: the one that misses least is made, and says so
  {
    static Rear low;
    RearGoal g;
    g.pitch_max = 58;
    CHECK(low.build(planner::BodyModel(), g) && low.stand().misses > 0);
  }
  const planner::BodyModel m;
  static Rear whole, sliced, quick;
  CHECKF(whole.build(m, RearGoal()), "%s", whole.why() ? whole.why() : "");
  const tricks::Trick& t = whole.trick();
  CHECK(whole.stand().misses == 0);
  CHECK(tricks::trick_problem(t) == nullptr && t.end_posture == KILO_POSTURE_STAND && t.nominal_band && !t.may_hold &&
        t.land_to != nullptr && t.frame_names != nullptr);
  const RearStand& st = whole.stand();
  // the stand: near 70 deg nose up on the hind feet and the tail tip, the paws over 20 cm up, every servo
  // under what it holds there (the hip more than the knee), the tail servo next to nothing; room for the
  // board's balance to take back the lean he stands with; he pitches back rear_up.back_margin_deg before going over
  // the tail tip, and the stand stays under the board's fall reflex on the tripod by the planning margins
  CHECKF(st.pitch > 66 && st.pitch <= rear_pitch_cap(kBody) && st.margin >= kBody.rear_up.side_mm, "%.1f %.1f", (double)st.pitch,
         (double)st.margin);
  CHECK(rear_pitch_cap(kBody) + kBody.rear_up.back_margin_deg + kBody.rear_up.fall_room_deg == (real)kBody.fall.tripod_pitch_deg);
  CHECKF(st.room_deg >= m.tripod_lean_deg && st.room_kn_deg > 0 && st.back_deg > kBody.rear_up.back_margin_deg, "%.1f %.1f %.1f",
         (double)st.room_deg, (double)st.room_kn_deg, (double)st.back_deg);
  // a stand without that room is passed over, though its servos carry less: the hind knees folded back near
  // the end of their travel (45 / -110: under a degree for the left), or 60 / -105 (under 2)
  {
    Joints j = whole.pose(whole.top_frame());
    const real old[2][2] = {{45, -110}, {60, -105}};
    for (const auto& hk : old) {
      for (int leg = planner::RB; leg <= planner::LB; leg++) {
        j.a[shoulder(leg)] = hk[0];
        j.a[knee(leg)] = hk[1];
      }
      CHECKF(tripod_room_deg(m, j) < m.tripod_lean_deg, "%.0f/%.0f: %.2f", (double)hk[0], (double)hk[1],
             (double)tripod_room_deg(m, j));
    }
    CHECK(tripod_room_deg(m, whole.pose(whole.top_frame())) >= m.tripod_lean_deg);
  }
  CHECKF(st.paw_mm > 200 && st.reach_mm > st.paw_mm, "%.0f %.0f", (double)st.paw_mm, (double)st.reach_mm);
  CHECKF(st.sh_kgcm <= m.hold_kgcm && st.kn_kgcm <= m.hold_kgcm && st.tail_kgcm < (real)0.01 && st.tail_g > 10,
         "%.2f %.2f %.4f %.0f g", (double)st.sh_kgcm, (double)st.kn_kgcm, (double)st.tail_kgcm, (double)st.tail_g);
  // the crouch: the hind feet under the knees, on all four feet
  CHECKF(std::fabs((double)whole.crouch_shank_mm()) <= kBody.rear_shank_mm, "%.1f", (double)whole.crouch_shank_mm());
  CHECK(whole.crouch_sh_kgcm() <= m.hold_kgcm && whole.crouch_kn_kgcm() <= m.hold_kgcm);
  // the gather within 5 deg of the settle (the front feet stay down), rear_up.side_mm inside the hind feet and the tail tip once the paws lift
  CHECKF(std::fabs((double)(st.gather_pitch - st.settle_pitch)) < 5 && st.gather_margin >= kBody.rear_up.side_mm, "%.1f %.1f",
         (double)st.gather_pitch, (double)st.settle_pitch);
  // along the whole move: clear of the edge, no fall (where a stop takes him: engine/stops.h)
  CHECKF(whole.edge() >= kBody.watch.com_uncertain_mm && whole.drop() <= kBody.change.drop_max_mm, "%.1f %.1f",
         (double)whole.edge(), (double)whole.drop());
  CHECKF(whole.load_peak() > m.hold_kgcm && whole.over_up_s() > 0 && whole.over_down_s() > 0, "%.3f %.3f %.3f",
         (double)whole.load_peak(), (double)whole.over_up_s(), (double)whole.over_down_s());
  CHECK(whole.load_joint() == shoulder(planner::RB));
  // the tail centred in every frame; every eased move inside the body's slew at its fastest
  for (int f = 0; f < t.n_frames; f++) CHECK(t.frames[f].ang[2] == (int8_t)kBody.rear_up.tail_deg);
  for (int f = 1; f < t.n_frames; f++) {
    const tricks::Keyframe& a = t.frames[f - 1];
    const tricks::Keyframe& b = t.frames[f];
    int big = 0;
    for (int k = 0; k < kJoints; k++) big = std::max(big, std::abs((int)b.ang[k] - (int)a.ang[k]));
    CHECKF(planner::kPi / 2 * (real)big / (real)b.dur <= m.slew_deg_per_tick + (real)0.01, "frame %d: %d deg in %d", f,
           big, (int)b.dur);
  }
  // the frames: look, crouch, settle, gather, rear (held), stretch, bats ..., lower, resettle, recrouch, stand
  const char* const first[] = {"look", "crouch", "settle", "gather", "rear", "stretch"};
  for (int i = 0; i < 6; i++) CHECKF(std::strcmp(t.frame_names[i], first[i]) == 0, "frame %d", i);
  CHECK(whole.top_frame() == 4 && t.frames[4].hold > 0 && whole.pawed());
  const int dn = whole.down_frame();
  CHECK(std::strcmp(t.frame_names[dn], "lower") == 0 && dn == t.n_frames - 4);
  CHECK(std::strcmp(t.frame_names[t.n_frames - 1], "stand") == 0);
  CHECKF(whole.predicted(4) > whole.predicted(3) + 30, "the nose rises to the stand");
  // before the settle a stop is the straight line to STAND; the settle goes back to the crouch; from the
  // gather on, the way down
  for (int i = 0; i < 2; i++) CHECK(t.land_to[i] == tricks::kNoLanding);
  CHECK(t.land_to[2] == t.n_frames - 2);
  for (int i = 3; i < dn; i++) CHECK(t.land_to[i] == dn);
  for (int i = dn; i < t.n_frames; i++) CHECK(t.land_to[i] == i);
  CHECK(t.watch_from == 1 && t.watch_until == t.n_frames - 1);
  // the one predictor (with the centre of mass's corners) agrees: he does not tip; the same time past hold
  {
    static Predictor p;
    CHECK(p.build(m, t, false, nullptr));
    CHECKF(!p.result().tips, "%s", p.result().why ? p.result().why : "");
    CHECKF(std::fabs((double)(p.result().over_s - (whole.over_up_s() + whole.over_down_s()))) < 0.02, "%.3f %.3f",
           (double)p.result().over_s, (double)(whole.over_up_s() + whole.over_down_s()));
  }
  // a slice at a time: no call past its budget (and the rest() under way), the same trick
  CHECK(sliced.ask(m, RearGoal()) == PlanState::Planning);
  int passes = 0;
  for (; passes < 2000 && sliced.state() == PlanState::Planning; passes++) {
    begin_pass((uint32_t)kSpec.loops.mind.slice_steps);
    uint32_t before = work().rest_steps;
    sliced.plan(m, slice_left());
    CHECKF(work().rest_steps - before <= (uint32_t)kSpec.loops.mind.slice_steps + kRestCallSteps, "pass %d: %u steps", passes,
           (unsigned)(work().rest_steps - before));
  }
  CHECKF(sliced.state() == PlanState::Ready && passes > 3 && passes < 400, "%d passes", passes);
  CHECK(tricks::trick_crc16(sliced.trick()) == tricks::trick_crc16(t));
  // tempo 2: the same poses, quicker (the quick moves stay as quick: they are as quick as they can be)
  CHECK(quick.build(m, [] { RearGoal g; g.tempo = 2; return g; }()));
  uint32_t a = 0, b = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &a);
  tricks::total_ticks(quick.trick(), tricks::kSpeedUnity, &b);
  CHECKF(b < a && quick.stand().pitch == st.pitch, "%u vs %u", b, a);
  // where no pose he can reach has him on the hind feet and the tail alone there is no such move: a tail that points up
  {
    static Rear capped;
    planner::BodyModel up;
    up.tail.droop_deg = -60;
    CHECK(!capped.build(up, RearGoal()) && capped.not_made().why != KILO_NOT_MADE_NONE);
  }
  std::printf("engine: rear-up stand: %.1f deg nose up, the paws %.0f mm up (%.0f stretched), the muzzle %.0f, the hips "
              "%.0f; hind shoulders %.2f, knees %.2f, tail %.4f kg cm (%.0f g on the tip); legs %.0f/%.0f; the gather "
              "%.0f/%.0f at %.1f deg, %.1f mm inside, %.2f kg cm; edge %.1f mm in %s; drop %.1f mm in %s; "
              "over %.0f ms up, %.0f down; peak %.2f in %s; room %.1f deg (knee %.1f), over backward %.1f past\n",
              (double)st.pitch, (double)st.paw_mm, (double)st.reach_mm, (double)st.nose_mm, (double)st.hip_mm,
              (double)st.sh_kgcm, (double)st.kn_kgcm, (double)st.tail_kgcm, (double)st.tail_g, (double)st.sh,
              (double)st.kn, (double)st.gather_sh, (double)st.gather_kn, (double)st.gather_pitch,
              (double)st.gather_margin, (double)st.gather_kgcm, (double)whole.edge(), whole.edge_where(),
              (double)whole.drop(), whole.drop_where(), (double)whole.over_up_s() * 1000,
              (double)whole.over_down_s() * 1000, (double)whole.load_peak(), whole.load_where(), (double)st.room_deg,
              (double)st.room_kn_deg, (double)st.back_deg);
  uint32_t at = 0;  // each frame: its end (the move and the hold, at 1x), the nose up and the most load
  for (int f = 0; f < t.n_frames; f++) {
    at += t.frames[f].dur + t.frames[f].hold;
    std::printf("engine: rear-up frame %2d %-9s ends %5.2f s, nose up %+5.1f, most load %.2f\n", f, t.frame_names[f],
                (double)at * KILO_TICK_MS / 1000, (double)whole.predicted(f), (double)whole.frame_load(f));
  }
}

// The remote's five levels of the walk and the crawl, each way (remote/remote.h): every
// level's feet push measurably faster than the one below (8 % at least, the weight's waits counted:
// the floor takes the same share of each, [model.travel]), with the heading trim Kilo walks straight
// with (-0.23, boot 20; the crawl learned the same). The top level keeps room for a larger trim: at +-0.3
// it still goes faster than the level below. That nothing clips at any level, trim or steer (the board's
// slew, the joints' limits, the weight inside three feet) is a requirement on Kilo's own body:
// tests/test_requirements.cpp.
double level_pushed(const Gait& g, Direction d, real v, real trim) {
  Solver& s = g_s;
  s.start(g, d, v, 0, -1, 0, 0);
  s.set_trim(trim);
  TickPlan prev = s.next();
  double dist = 0;
  int n = 0;
  for (int t = 1; t < 1000; t++) {
    TickPlan p = s.next();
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
  return std::fabs(dist) / (n * 0.02);
}

void test_the_levels_are_honest() {
  const real kTrim = (real)-0.23;
  for (const char* name : {"walk", "crawl"}) {
    const Gait& g = *find_gait(name);
    for (int sign : {1, -1}) {
      Direction d = sign > 0 ? Direction::Forward : Direction::Back;
      double below = 0;
      for (int m = 1; m <= remote::kSpeedSteps; m++) {
        real v = (real)(remote::speed_factor(kSpec.loops.levels, g, sign * m) * (double)default_speed(kBody, g));
        double pushed = level_pushed(g, d, v, kTrim);
        std::printf("  %s %+d: %.1f mm/s, the feet push %.1f\n", name, sign * m, (double)v, pushed);
        CHECKF(pushed > 0.9 * (double)v, "%s %+d: %.1f mm/s asked, the feet push %.1f", name, sign * m, (double)v,
               pushed);
        CHECKF(pushed > 1.08 * below, "%s %+d: the feet push %.1f mm/s, the level below %.1f", name, sign * m,
               pushed, below);
        below = pushed;
      }
      // the top keeps room for a larger trim
      for (real tr : {(real)-0.3, (real)0.3}) {
        Timing top = timing(kBody, g, (real)(remote::speed_factor(kSpec.loops.levels, g, sign * 5) * (double)default_speed(kBody, g)), d, 0, tr);
        Timing next = timing(kBody, g, (real)(remote::speed_factor(kSpec.loops.levels, g, sign * 4) * (double)default_speed(kBody, g)), d, 0, tr);
        CHECKF(top.speed_mm_s > (real)1.04 * next.speed_mm_s, "%s %+d at trim %.1f: %.1f against %.1f mm/s", name,
               sign * 5, (double)tr, (double)top.speed_mm_s, (double)next.speed_mm_s);
      }
    }
  }
}

int main() {
  return run_cases("test_engine", {
      CASE(test_clock_lifts_each_leg_once_a_cycle),
      CASE(test_every_gait_walks_inside_its_limits),
      CASE(test_speed_cadence_and_steer_change_without_a_stop),
      CASE(test_the_planned_stop_ends_at_home),
      CASE(test_the_quick_stop),
      CASE(test_the_quick_stop_waits_for_the_weight_alone),
      CASE(test_a_gait_change_goes_through_home),
      CASE(test_the_clock_waits_for_the_gate_and_lands_a_caught_foot),
      CASE(test_a_copy_solves_the_same_ticks),
      CASE(test_the_paw_wash),
      CASE(test_the_paw_wash_from_sit),
      CASE(test_the_postures_attitudes_are_the_models),
      CASE(test_the_pop),
      CASE(test_the_servo_loads),
      CASE(test_the_rear_up),
      CASE(test_the_heading_hold),
      CASE(test_the_turn_in_place_is_held),
      CASE(test_the_trim_keeps_the_speed),
      CASE(test_the_odometry),
      CASE(test_the_trot_lands_by_the_sway),
      CASE(test_the_trot_comes_back_from_its_bound),
      CASE(test_the_sway),
      CASE(test_the_levels_are_honest),
  });
}
