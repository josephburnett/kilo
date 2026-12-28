// What the recordings teach (learn/), on readings made with known numbers in them: the middles and lines the fits count
// with, a range reading corrected for how he stands, the push of the plan's feet.
#include "core/over.h"
#include "learn/bound.h"
#include "learn/evidence.h"
#include "learn/held_out.h"
#include "learn/low.h"
#include "learn/pack.h"
#include "learn/play.h"
#include "learn/score.h"
#include "learn/segment.h"
#include "learn/stages.h"
#include "learn/stats.h"
#include "learn/travel.h"
#include "learn/walk.h"
#include "learn/walk_error.h"
#include "learn/wall.h"
#include "tests/check.h"
#include "tests/tape.h"

using namespace kilo;
using namespace kilo::learn;

namespace {

bool near(double a, double b, double by = 1e-9) { return fabs(a - b) <= by; }

void test_a_result_is_rounded_as_the_exact_number_lies() {
  CHECK(rounded(2.675, 2) == 2.67);  // (the double is just under)
  CHECK(rounded(0.125, 2) == 0.12);
  CHECK(rounded(-1234.56, 1) == -1234.6);
  CHECK(isnan(rounded(NAN, 1)));
}

void test_middles_and_spreads() {
  CHECK(median({3, 1, 2}) == 2 && median({4, 1, 2, 3}) == 2.5 && isnan(median({})));
  CHECK(near(robust_sd({1, 2, 3, 4, 100}), 1.4826));
  CHECK(robust_sd({5}) == 0);
}

void test_a_line_through_points() {
  const Line l = line({0, 1, 2, 3}, {1, 3, 5, 7});
  CHECK(l.any && near(l.a, 1) && near(l.b, 2) && near(l.rms, 0) && near(l.b_se, 0));
  CHECK(!line({1, 2}, {1, 2}).any);
  CHECK(!line({1, 1, 1}, {1, 2, 3}).any);
  // one stray reading in twenty is left out of the robust line and bends the plain one
  Values x, y;
  for (int i = 0; i < 20; i++) x.push_back(i), y.push_back(500 - 3 * i + (i == 17 ? 300 : 0));
  CHECK(near(robust_line(x, y, 5).b, -3) && !near(line(x, y).b, -3, 0.5));
}

void test_the_noise_of_one_reading_from_its_neighbours() {
  Values v, even;
  uint32_t seed = 1;
  auto uniform = [&seed]() { return (double)(seed = seed * 1664525u + 1013904223u) / 4294967296.0; };
  for (int i = 0; i < 4000; i++) {
    const double gauss = sqrt(-2 * log(uniform() + 1e-12)) * cos(2 * kPi * uniform());
    v.push_back(900 - 0.2 * i + 5 * gauss);
    even.push_back(900 - 3.2 * i);
  }
  CHECKF(near(neighbours_noise(v), 5, 0.5), "%f", neighbours_noise(v));
  CHECK(near(neighbours_noise(even), 0));
  Values ranges;  // each the median of the last three: its own noise is 0.67 of a reading's
  for (size_t i = 2; i < v.size(); i++) ranges.push_back(median({v[i - 2], v[i - 1], v[i]}));
  CHECKF(near(kMedianOfThreeHides * neighbours_noise(ranges), 0.67 * 5, 0.35), "%f", kMedianOfThreeHides * neighbours_noise(ranges));
}

void test_a_reading_corrected_for_pitch_place_and_heading() {
  const planner::BodyModel m;
  const double nx = m.outline.nose_x, nz = m.outline.nose_z, level = m.imu_pitch_deg;
  // level and square: the reading and the sensor's place ahead of the origin
  Ranged r = ranged(m, 500, level, 0);
  CHECK(near(r.wall, 500 + nx) && near(r.by_pitch, 0) && r.by_heading == 0);
  // nose down 3 degrees: the beam's part along the floor, the nose a little lower and back
  r = ranged(m, 500, level + 3, 0);
  CHECK(near(r.wall, (500 + nx) * cos(radians(3)) + nz * sin(radians(3)), 1e-6) && r.by_pitch < 0 && r.by_pitch > -2);
  // turned 10 degrees: the beam reads the wall 1/cos further
  r = ranged(m, 500, level, 10);
  CHECK(near(r.wall, (500 + nx) * cos(radians(10))) && r.by_heading < -9);
}

std::map<int64_t, Sent> two_feet_back_a_mm_a_tick() {
  std::map<int64_t, Sent> feet;
  for (int k = 0; k < 10; k++) {
    Sent& s = feet[k] = {k * 20000, k, {}};
    s.pose.leg[0] = s.pose.leg[2] = (int16_t)(4 * (10 - k));
    s.pose.support = 0b0011;
  }
  return feet;
}

void test_the_push_is_the_feet_on_the_floor_travelling_back() {
  auto feet = two_feet_back_a_mm_a_tick();
  CHECK(near(pushed(feet).at(9), 9));
  // a foot in the air does not push; one that just landed starts to on its next tick
  feet[5].pose.leg[2] = 30 * 4;
  feet[5].pose.support = 0b0001;
  CHECK(near(pushed(feet).at(9), 9));
  // nothing is known of a tick the plan did not send
  feet.erase(5);
  CHECK(near(pushed(feet).at(9), 7));
}

void test_a_tick_is_counted_on_past_the_boards_16_bits() {
  CHECK(Walk::unwrap(2, 65534) == 65538);
  CHECK(Walk::unwrap(65534, 65538) == 65534);
  CHECK(Walk::unwrap(5, 5) == 5);
}

// ---- how he travels --------------------------------------------------------------------------------------

// A walk as the mind records it: on the spot for two seconds, then turning left, the right side's feet going back
// `push` mm a tick further than the left's (kept on the floor all the time), and the gyro reading `yaw` deg/s over an
// offset; the roll swings +-3 deg over a cycle of 20 ticks and the plan says +-2.
constexpr int kStillTicks = 100, kWalkTicks = 300, kFirst = 65500;  // the board's count wraps on the way

// From failed_from on his motion sensor has failed: it gives a yaw he does not make, and says so.
void a_turn(double push, double yaw, double offset, Recording* r, int failed_from = kWalkTicks) {
  Tape tape(13);
  const int64_t t0 = 10000000;
  auto at = [t0](int k) { return t0 + (k + kStillTicks) * 20000ll; };
  tape.typed(KILO_WALK_RECORD_RUN, at(0), kilo_run_mark_t{3, KILO_RUN_KIND_WALK, KILO_RUN_EVENT_BEGIN});
  kilo_rec_walk_timing_t set{};
  set.run = 3, set.tick = kFirst, set.begins = 1, set.direction = KILO_WALK_DIRECTION_LEFT, set.speed = set.speed_set = 580;
  set.period = 4000, set.cadence = 100, set.swing_ticks = 8;
  tape.typed(KILO_WALK_RECORD_WALK_TIMING, at(0), set, std::string("walk\0", 5));
  for (int k = -kStillTicks; k < kWalkTicks; k++) {
    const bool walks = k >= 0;
    const double wave = sin(2 * kPi * k / 20);
    kilo_telemetry_t t{};
    t.tick = (uint16_t)(kFirst + k);
    t.mode = walks ? KILO_MODE_STREAM : KILO_MODE_IDLE;
    t.rate_yaw = (int16_t)lrint(((walks ? yaw : 0) + offset) * 16);
    t.roll = (int16_t)lrint(walks ? 48 * wave : 0);
    t.rate_roll = walks ? 400 : 0;
    t.corr_roll = -8;
    if (k >= failed_from) t.flags |= KILO_TELEMETRY_FLAGS_IMU_FAULT, t.rate_yaw = 90 * 16;
    t.batt_mv = (uint16_t)(7900 - (walks ? k : 0));
    if (walks) {
      kilo_walk_plan_t plan{};
      plan.tick = (uint32_t)(kFirst + k), plan.sent = 1, plan.support = 0xF;
      tape.typed(KILO_WALK_RECORD_PLAN, at(k) - 60000, plan);
      kilo_pose_t p{};
      p.tick = (uint16_t)(kFirst + k), p.support = 0xF, p.roll = (int16_t)lrint(32 * wave);
      p.flags = 1u << 4;  // (protocol 3.0's BALANCE)
      const int q = (int)lrint(-push * 4) * (k % 10);  // (they step forward again every tenth tick: no foot is that long)
      p.leg[2] = p.leg[4] = (int16_t)q;
      tape.frame(at(k) - 60000, KILO_MSG_POSE, p, sizeof p, KILO_WALK_RECORD_TX);
    }
    tape.frame(at(k), KILO_MSG_TELEMETRY, t);
  }
  tape.typed(KILO_WALK_RECORD_RUN, at(kWalkTicks), kilo_run_mark_t{3, KILO_RUN_KIND_WALK, KILO_RUN_EVENT_END});
  const std::vector<uint8_t> bytes = tape.bytes();
  CHECK(r->open(bytes.data(), bytes.size()));
}

void test_a_stretch_says_the_turn_asked_and_the_turn_made() {
  Recording r;
  a_turn(1, 12, 1.5, &r);
  const auto runs = recording::runs(r);
  CHECK(runs.size() == 1);
  const Walk w(r, runs[0]);
  const auto ticks = w.ticks();
  CHECK(ticks.size() == kWalkTicks && ticks.begin()->first == kFirst && ticks.rbegin()->first == kFirst + kWalkTicks - 1);
  const planner::BodyModel m;
  const auto all = stretches_of(w, offset_before(w), m);
  CHECK(all.size() == 1);
  if (all.empty()) return;
  const Stretch& s = all[0];
  CHECK(s.clocked && s.gait == "walk" && s.speed == 58 && motion_of(s.direction) == Motion::Turn && s.from_s == 1);
  CHECKF(near(s.offset, 1.5, 0.05) && near(s.yaw, 12, 0.05), "%f %f", s.offset, s.yaw);
  // nine ticks of a mm back and one of nine forward: nothing in the mean, whatever the track
  CHECKF(near(s.wheels, 0, 6), "%f", s.wheels);
  CHECKF(near(s.roll_swing, 6, 0.1) && near(s.roll_swing_plan, 4, 0.1), "%f %f", s.roll_swing, s.roll_swing_plan);
  CHECK(near(s.corr_roll, -0.5) && s.low_mv == 7900 - (kWalkTicks - 2));
  CHECK(near(own_yaw(m, s) + model_yaw(m, "walk", Motion::Turn, s.wheels) - engine::model_own_dps(m, 0, Motion::Turn), s.yaw, 1e-4));
  CHECK(isnan(model_yaw(m, "longtrot", Motion::Turn, 1)));
}

void test_what_a_failed_sensor_gives_teaches_nothing() {
  Recording whole, failed;
  a_turn(1, 12, 1.5, &whole), a_turn(1, 12, 1.5, &failed, 200);
  const auto a = Walk(whole, recording::runs(whole)[0]), b = Walk(failed, recording::runs(failed)[0]);
  CHECKF(a.read.size() == b.read.size() + kWalkTicks - 200, "%zu %zu", a.read.size(), b.read.size());
  const auto x = stretches_of(a, 1.5, planner::BodyModel()), y = stretches_of(b, 1.5, planner::BodyModel());
  CHECK(x.size() == 1 && y.size() == 1 && y[0].seconds < x[0].seconds && near(x[0].yaw, y[0].yaw, 0.01));
}

void test_a_run_as_the_model_is_judged_on_it() {
  Recording r;
  a_turn(1, 12, 1.5, &r);
  const auto runs = recording::runs(r);
  Segment s;
  CHECK(segment_of(r, runs[0], false, 50, &s));
  CHECK(s.what == "walk" && s.from == kFirst && s.steps.empty());
  CHECK(s.keys.size() == kWalkTicks && s.ticks.size() == kWalkTicks);
  // as they were sent, protocol 3.0's flag among them (whoever hands them to today's board takes it off); in time
  for (const auto& key : s.keys)
    CHECK((key.pose.flags & ~KILO_POSE_OLD_FLAGS) == 0 && key.pose.support == 0xF && key.pose.tick == (uint16_t)key.tick && isnan(key.at_s));
  CHECK(s.start == KILO_POSTURE_STANCE && !s.lying);
  CHECK(s.ticks[5].roll == 3 && s.ticks[5].corr_roll == -0.5 && s.ticks[5].corr_pitch == 0);
  CHECK(!segment_of(r, runs[0], false, kWalkTicks + 1, &s));  // too short to count
}

// Stretches of a gait that turns `share` of its wheels and `own` by itself, in `boots` boots.
std::vector<Stretch> made(double share, double own, int boots) {
  std::vector<Stretch> all;
  for (int b = 0; b < boots; b++)
    for (int i = -2; i <= 2; i++) {
      Stretch s;
      s.boot = (uint32_t)(20 + b), s.clocked = true, s.gait = "trot", s.direction = KILO_WALK_DIRECTION_FORWARD;
      s.speed = 60, s.seconds = 5, s.wheels = 40 * i, s.yaw = share * s.wheels + own + (b % 2 ? 0.2 : -0.2);
      all.push_back(s);
    }
  return all;
}

void test_the_share_and_the_own_turn_are_found() {
  planner::BodyModel m;
  m.steer_frac[1] = 0.25, m.yaw_dps[1] = 1;
  auto all = made(0.25, 3, 6);
  all.push_back(all[0]);
  all.back().clocked = false;
  const auto says = turning(all, m);
  CHECK(says.size() == 1);
  if (says.empty()) return;
  const Turning& t = says[0];
  CHECK(t.gait == 1 && t.motion == Motion::Straight && t.stretches == 30 && t.unclocked == 1 && t.boots.size() == 6);
  CHECK(t.by_wheels.line.any && near(t.by_wheels.line.slope, 0.25) && near(t.by_wheels.line.at0, 3));
  CHECK(t.by_wheels.slope_sd < 0.01 && t.by_wheels.at0_sd > 0.02 && t.by_wheels.at0_sd < 0.2);
  CHECK(near(t.own, 3) && near(t.own_sd, 0.22) && near(t.off, 2) && t.boots[0].boot == 20 && near(t.boots[0].own, 2.8));
  CHECK(!t.by_speed.line.any && !t.by_pack.line.any);  // one speed, no pack known
  CHECK(isnan(turning(made(0.25, 3, 2), m)[0].by_wheels.slope_sd));  // too few boots to draw again
}

void test_what_counts_of_the_ground() {
  CHECK(ground_counts(400, 0.02) && !ground_counts(100, 0.02) && !ground_counts(400, 0.2) && !ground_counts(400, NAN));
  const Ground g = ground({0.7, 0.8, 0.9});
  CHECK(g.n == 3 && near(g.mean, 0.8) && near(g.sd, 0.1) && isnan(ground({}).mean) && isnan(ground({0.8}).sd));
}

void test_the_swing_by_gait_and_speed() {
  auto all = made(0.2, 0, 2);
  for (size_t i = 0; i < all.size(); i++) all[i].roll_swing = i < 5 ? 4 : 6, all[i].roll_swing_plan = 0, all[i].nose_swing = 1;
  const auto r = rocks(all);
  CHECK(r.size() == 1 && near(r[0].roll, 5) && r[0].roll_plan == 0 && isnan(r[0].nose_plan) && r[0].boots.size() == 2);
  CHECK(r[0].stretches == 10 && near(r[0].seconds, 50));
}

constexpr int64_t kReadingUs = 40000;

// A pack read every 40 ms: each stretch so long (s) in a state, which draws so much (mV), while the charge falls by so much
// a minute.
struct Drawing {
  uint8_t load;
  double s, sag;
};
Pack pack_read(const std::vector<Drawing>& stretches, double full_mv, double fall_per_min) {
  std::vector<PackReading> readings;
  std::vector<PackRest> rests;
  double through = 0;
  int64_t t = 1000000;
  const int64_t start = t;
  for (const Drawing& d : stretches)
    for (const int64_t end = t + (int64_t)(d.s * 1e6); t < end; t += kReadingUs) {
      through += (d.sag - through) * power::filtered(ModelNumbers(), readings.empty() ? 1e9 : kReadingUs / 1e6);
      const double mv = full_mv - (double)(t - start) / 6e7 * fall_per_min;
      readings.push_back({t, (uint16_t)lround(mv - through), d.load, d.load != KILO_PACK_LOAD_LIMP});
      rests.push_back({t, (uint16_t)lround(mv)});
    }
  return Pack(readings, rests, false, {});
}

void test_what_each_state_draws_is_found() {
  constexpr uint8_t kLimp = KILO_PACK_LOAD_LIMP, kStand = KILO_PACK_LOAD_STANDING, kWalk = KILO_PACK_LOAD_WALKING;
  std::vector<SagSums> boots;
  for (int b = 0; b < 6; b++)
    boots.push_back(sag_of(pack_read({{kLimp, 20, 0}, {kStand, 15. + b, 70}, {kWalk, 20, 130}, {kStand, 10, 70}}, 8300 - 100 * b, 30)));
  const Sag s = sag(boots);
  CHECK(s.boots == 6 && s.known[kStand] && s.known[kWalk] && !s.known[KILO_PACK_LOAD_LYING] && isnan(s.sd[KILO_PACK_LOAD_LYING]));
  CHECKF(near(s.mv[kStand], 70, 1) && near(s.mv[kWalk], 130, 1) && s.mv[kLimp] == 0 && s.mv[KILO_PACK_LOAD_LYING] == 0, "%f %f", s.mv[kStand], s.mv[kWalk]);
  CHECKF(s.rms < 1 && s.rms_without > 10 && s.sd[kStand] < 1, "%f of %f", s.rms, s.rms_without);
}

void test_what_a_play_took() {
  // 20 s at rest, a play of 2 s that draws 300 mV, rest again
  const Pack p = pack_read({{KILO_PACK_LOAD_STANDING, 25, 0}, {KILO_PACK_LOAD_MOVE, 2, 300}, {KILO_PACK_LOAD_STANDING, 10, 0}}, 8000, 0);
  const int64_t begin = 26000000, end = 28000000;
  Dip d = dip_of(p, begin, end, recording::kNoTime, true);
  CHECKF(d.why == DipWhy::Known && d.rested_mv == 8000 && !d.cut && d.low_us >= end - kReadingUs && near(8000 - d.low_mv, 300 * (1 - exp(-2 / 1.55)), 3),
         "%d mV", d.low_mv);
  d = dip_of(p, begin, end, end - 1000000, true);  // the next move began in it
  CHECK(d.why == DipWhy::Known && d.cut && d.low_us < end - 1000000);
  CHECK(dip_of(p, 3000000, 4000000, recording::kNoTime, false).why == DipWhy::NotCovered);  // 2 s of readings before it
  CHECK(dip_of(p, 3000000, 4000000, recording::kNoTime, true).why == DipWhy::Known);        // ... and the boot's start
  CHECK(dip_of(p, begin, end + 7000000, recording::kNoTime, true).why == DipWhy::EndsEarly);
  CHECK(dip_of(p, 900000, 950000, recording::kNoTime, true).why == DipWhy::NoRest);
  // read in maintenance it teaches nothing
  const Pack charged(p.all(), {{1000000, 8000}}, true, {{20000000, 40000000}});
  CHECK(charged.at(15000000) == 8000 && charged.at(26000000) == 0 && charged.at(59000000) == 0 && charged.pack().size() < p.pack().size());
}

void test_the_battery_a_move_needs() {
  std::vector<Need> table = {{"hi", 7000, 2, 1, 3, 4, 5000}};
  const auto play = [](const char* move, int boot, int64_t ms, int dip) { return Taken{move, boot, ms * 1000, dip, 1, 1, true}; };
  std::vector<Taken> plays = {play("hi", 4, 5000, 900), play("hi", 4, 6000, 200), play("kick", 5, 100, 401), play("kick", 2, 100, 900)};
  Taken redesigned = play("kick", 6, 100, 900), short_one = play("kick", 6, 200, 900), other = play("nothing", 6, 300, 900);
  redesigned.design_now = 2, short_one.whole = false, other.design_now = 0;
  for (const Taken& t : {redesigned, short_one, other}) plays.push_back(t);
  const auto c = count(&table, plays, 6000, 6600, 3);
  CHECK(c[0].why == NotCounted::Already && c[1].why == NotCounted::Counted && c[1].limit_mv == 6600);
  CHECK(c[2].limit_mv == 6501 && c[3].why == NotCounted::BeforeThePack);  // from empty; rounded up
  CHECK(c[4].why == NotCounted::OtherDesign && c[5].why == NotCounted::NotWhole && c[6].why == NotCounted::NotJudged);
  CHECK(table.size() == 2 && table[0].plays == 3 && table[0].last_ms == 6000 && table[1].move == "kick" && table[1].plays == 1 && table[1].first_boot == 5);
}

void test_what_a_play_says() {
  CHECK(outcome_of(true, true, true, false) == Outcome::Fell && outcome_of(false, true, true, false) == Outcome::OffBalance);
  CHECK(outcome_of(false, false, true, false) == Outcome::Held && outcome_of(false, false, false, true) == Outcome::Replaced);
  // it ran to its end past what the watch allows: not held, and no fall; that he did not rise is his legs'
  CHECK(outcome_of(false, false, true, false, KILO_WATCH_RULE_ROOM) == Outcome::Lurched && tells_balance(Outcome::Lurched));
  CHECK(outcome_of(false, false, true, false, KILO_WATCH_RULE_NOT_UP) == Outcome::Held && outcome_of(true, false, true, false, KILO_WATCH_RULE_ROOM) == Outcome::Fell);
  CHECK(legs_of(KILO_WATCH_RULE_NOT_UP, Outcome::Fell) == Legs::GaveWay && legs_of(KILO_WATCH_RULE_NONE, Outcome::Held) == Legs::Held);
  CHECK(legs_of(KILO_WATCH_RULE_LOSING, Outcome::OffBalance) == Legs::None && legs_of(KILO_WATCH_RULE_NONE, Outcome::Stopped) == Legs::None);
  CHECK(legs_of(KILO_WATCH_RULE_ROOM, Outcome::Held) == Legs::None);  // (it ran on where today's watch stops it)
}

void test_a_number_put_to_the_boots_it_was_not_learned_from() {
  // the mean of the others misses each of n values by n / (n - 1) of its distance from the mean of all
  const Values boots = {3, 5, 4, 8};
  const HeldOut h = held_out(boots, Middle::Mean, 5.0);
  CHECKF(h.boots == 4 && near(h.told, sqrt(14.0 / 4)) && near(h.left_out, h.told * 4 / 3) && near(h.nothing, sqrt(114.0 / 4)), "%f %f %f", h.left_out, h.told, h.nothing);
  CHECK(h.left_out_sd > 0 && isnan(held_out({3, 5}, Middle::Mean, 4).left_out_sd));  // (too few boots to draw again)
  CHECK(isnan(held_out({3}, Middle::Mean, 3).left_out) && near(held_out({3}, Middle::Mean, 3).nothing, 3));
  CHECK(near(held_out({1, 1, 1, 9}, Middle::Median, 1).left_out, 4));  // one wild boot does not move the others'
  const HeldOut m = held_out({Miss{1, 3, 9}, Miss{1, 4, 9}, Miss{2, 0, 9}, Miss{2, 0, 9}});
  CHECK(m.boots == 2 && near(m.left_out, 2.5) && near(m.nothing, 9));
}

void test_the_draw_put_to_a_boot_it_was_not_learned_from() {
  constexpr uint8_t kLimp = KILO_PACK_LOAD_LIMP, kStand = KILO_PACK_LOAD_STANDING;
  std::vector<SagSums> boots;
  for (int b = 0; b < 5; b++) boots.push_back(sag_of(pack_read({{kLimp, 20, 0}, {kStand, 15. + b, 70}, {kLimp, 10, 0}}, 8300 - 100 * b, 30)));
  std::array<double, kLoads> told{};
  told[kStand] = 70;
  HeldOut h = held_out(boots, told);
  CHECKF(h.boots == 5 && h.left_out < 1 && h.told < 1 && h.nothing > 10, "%f %f %f", h.left_out, h.told, h.nothing);
  // a boot of another pack, on which standing draws twice as much: left out, it is not told
  boots.back() = sag_of(pack_read({{kLimp, 20, 0}, {kStand, 15, 140}, {kLimp, 10, 0}}, 8000, 30));
  CHECK(held_out(boots, told).left_out > 10 * h.left_out);
}

void test_a_bound_against_what_is_left_over() {
  Values off;
  for (int i = 0; i < 10000; i++) off.push_back((i % 2 != 0 ? 1 : -1) * i / 1000.0);  // to 10 either way
  const Stands s = stands(off, 9);
  CHECKF(s.n == 10000 && s.past == 999 && near(s.usual, 9.989, 0.002) && near(s.most, 9.999), "%d %f", s.past, s.usual);
  CHECK(stands({}, 1).n == 0 && isnan(stands({}, 1).usual));
}

void test_what_the_evidence_allows() {
  Rests was, now;
  was.boots = now.boots = 4, was.his_body = now.his_body = true;
  was.left_out = 1, was.left_out_sd = 0.5, now.left_out = 1.4, now.nothing = 3, now.told = 2, now.value = 3, now.tolerance = 0.5;
  Ruling r = ruled(now, was, false);
  CHECK(r.differs && r.enough && !r.worse && r.writes && r.cautions == 0);
  now.left_out = 1.01 + 0.5 * kSpec.loops.evidence.worse_sds;
  r = ruled(now, was, false);
  CHECK(r.worse && r.refused && !r.writes && ruled(now, was, true).writes && !ruled(now, Rests(), false).worse);
  now.tally = true;  // what happened is written whatever it leaves
  CHECK(ruled(now, was, false).worse && ruled(now, was, false).writes);
  now.by_hand = true;
  CHECK(!ruled(now, was, false).writes && ruled(now, was, false).differs);
  now.boots = 1, now.his_body = false, now.left_out = 3;
  CHECK(ruled(now, was, true).cautions == (kFewBoots | kNotHisBody | kNoBetterThanNone));
  now.boots = 0;
  CHECK(ruled(now, was, true).cautions == (kFewBoots | kNoBetterThanNone) && !ruled(now, was, true).enough);
}

void test_a_stage_is_due_when_what_it_reads_changed() {
  const streams::Learning boot = {"over a boot", false, "PITCH", "loops.watch !loops.watch.near_deg", "MADE", "", "a.cpp"};
  const streams::Learning all = {"over all", true, "MADE", "model.*.sign", "", "", "b.cpp"};
  CHECK(names("loops.watch model.*.sign", "loops.watch.near_deg") && names("model.*.sign", "model.tail.sign") && !names("loops.wat", "loops.watch.near_deg"));
  CHECK(!names(boot.goes_by, "loops.watch.near_deg") && names(boot.goes_by, "loops.watch.losing_band_deg"));
  Learner l;
  std::string why;
  const auto to = [&](const char* losing, const char* near_deg, const char* recording, const char* rows, const char* code) {
    l.now(Input::Number, "loops.watch.losing_band_deg", losing), l.now(Input::Number, "loops.watch.near_deg", near_deg);
    l.now(Input::Number, "model.tail.sign", "1"), l.now(Input::Recording, "7", recording), l.now(Input::Recording, "8", "eight");
    l.now(Input::Rows, "MADE 7", rows), l.now(Input::Code, "over a boot a.cpp", code), l.now(Input::Code, "over all b.cpp", "b");
  };
  to("6", "3", "a", "[1]", "x");
  CHECK(l.due(boot, 7, &why) && l.due(all, 0, &why));  // (never made)
  l.made(boot, 7), l.made(boot, 8), l.made(all, 0);
  CHECK(!l.due(boot, 7, &why) && !l.due(boot, 8, &why) && !l.due(all, 0, &why));
  Learner again;  // from what was kept of it
  CHECK(again.read(l.text()) && again.text() == l.text() && !again.read("no such text") && again.due(boot, 7, &why));
  to("6", "4", "a", "[1]", "x");
  CHECK(!l.due(boot, 7, &why));  // a number it does not read
  to("7", "4", "a", "[1]", "x");
  CHECK(l.due(boot, 7, &why) && why == "number loops.watch.losing_band_deg changed" && l.due(boot, 8, &why) && !l.due(all, 0, &why));
  to("6", "4", "b", "[1]", "x");
  CHECK(l.due(boot, 7, &why) && why == "recording 7 changed" && !l.due(boot, 8, &why));
  to("6", "4", "a", "[2]", "x");  // (rows that are not those it made; and what is learned of them)
  CHECK(l.due(boot, 7, &why) && !l.due(boot, 8, &why) && l.due(all, 0, &why) && why == "rows MADE 7 changed");
  to("6", "4", "a", "[1]", "y");
  CHECK(l.due(boot, 8, &why) && why == "code a.cpp changed" && !l.due(all, 0, &why));
}

void test_what_the_hardware_survived_and_where_it_failed() {
  const LowSign restart = {Fails::BoardRestart, 5800, 1000, true}, flag = {Fails::PiUndervoltage, 6000, 2000, false}, unread = {Fails::BoardLimp, 0, 0, false};
  const std::vector<LowBoot> boots = {{3, 5700, 0, true, {restart, flag, unread}}, {4, 5900, 6100, false, {}}, {5, 5600, 0, true, {{Fails::PiRestart, 5950, 50, false}}}};
  const LowBounds b = low_bounds(boots, {});
  const auto of = [&](Fails k) { return b[(size_t)k]; };
  CHECK(of(Fails::BoardRestart).survived_mv == 5600 && of(Fails::BoardRestart).failed_mv == 5800 && of(Fails::BoardRestart).failed_boot == 3);
  CHECK(of(Fails::BoardLimp).failed_mv == 0 && of(Fails::BoardLimp).survived_mv == 5600);
  CHECK(of(Fails::PiUndervoltage).survived_boot == 5 && of(Fails::ServoGaveWay).survived_mv == 6100);
  // boot 5 says that the Pi went down in boot 4; of boot 3 the next one's mind does not read the flag
  CHECK(of(Fails::PiRestart).failed_boot == 4 && of(Fails::PiRestart).survived_mv == 0 && b[1].boot_at == 0 && b[1].sign_at == 0);
  std::array<bool, kFails> raises{};
  CHECK(low_floor(5000, raises, b) == 5000);
  raises[(size_t)Fails::BoardRestart] = true;
  CHECK(low_floor(5000, raises, b) == 5800 && low_floor(5900, raises, b) == 5900);
  const LowJudged j = low_judged(boots);  // the restart at 5800 and the flag at 6000: boot 5 went under both unharmed
  CHECKF(j.signs == 3 && j.unforeseen == 2, "%d %d", j.signs, j.unforeseen);
  LowBounds had;
  had[1].failed_mv = 6500, had[1].failed_boot = 1, had[1].survived_mv = 5000, had[1].survived_boot = 4;  // boot 4 is here, 1 is not
  CHECK(low_bounds(boots, had)[1].failed_mv == 6500 && low_bounds(boots, had)[1].survived_mv == 5600 && low_bounds(boots, had)[1].sign_at == -1);
}

void test_a_gain_is_scored_on_the_boots_it_was_not_chosen_by() {
  // what each of five values leaves of a boot whose own best is at `at`
  const auto boot = [](double at, double more) {
    std::vector<LeftOver> v;
    for (int i = 0; i < 5; i++) v.push_back({100 * (1 + more + (i - at) * (i - at)), 100});
    return v;
  };
  Scored s = scored({boot(3, 0), boot(3, 2), boot(3.2, 1), boot(2.9, 0)}, 1, Wants::Least);
  CHECKF(s.best == 3 && !s.edge && s.prefers && s.held.left_out < s.told && near(s.n, 400), "%d %f %f", s.best, s.held.left_out, s.told);
  CHECK(!scored({boot(3, 0), boot(3, 2), boot(3.2, 1), boot(2.9, 0)}, 3, Wants::Least).prefers);  // it is the model's
  s = scored({boot(9, 0), boot(9, 2), boot(9, 1)}, 1, Wants::Least);  // the best lies past the last one tried
  CHECK(s.best == 4 && s.edge && !s.prefers && !s.few && scored({boot(3, 0), boot(3, 1)}, 1, Wants::Least).few);
  s = scored({boot(3, 0), boot(0, 0), boot(3, 0), boot(0, 0)}, 2, Wants::Least);  // the boots do not agree
  CHECK(!s.prefers);
  // a wait: the shortest that leaves no more than the longest
  const auto wait = [](double more) { return std::vector<LeftOver>{{900 + more, 100}, {400 + more, 100}, {101 + more, 100}, {100 + more, 100}, {100 + more, 100}}; };
  s = scored({wait(0), wait(5), wait(9), wait(3)}, 3, Wants::Shortest);
  CHECKF(s.best == 2 && s.prefers && scored({}, 0, Wants::Least).best == -1, "%d", s.best);
}

void test_the_plays_as_evidence_and_judged_by_the_other_boots() {
  const auto play = [](uint32_t boot, uint8_t body, Outcome o) {
    Shown p;
    p.move = "hi", p.design = 1, p.boot = boot, p.body = body, p.outcome = o;
    return p;
  };
  std::vector<Shown> plays = {play(1, 1, Outcome::Held), play(2, 1, Outcome::Held), play(3, 1, Outcome::Fell), play(4, 2, Outcome::Held), play(4, 2, Outcome::Lurched)};
  plays[3].legs = Legs::Held, plays[3].past_s[1][0] = 2, plays[3].off_deg = 4;
  const Tally t = tally(plays);
  CHECK(t.balance.size() == 2 && t.balance[0].body == 1 && t.balance[0].held == 2 && t.balance[0].fell == 1 && t.balance[1].off == 1 && near(t.balance[1].off_deg, 4));
  CHECK(t.loads.size() == 1 && t.loads[0].group == 1 && !t.loads[0].gave && t.loads[0].boots.size() == 1);
  const std::vector<Judged> j = balance_judged(plays);
  CHECK(j[2].failed_allowed() && j[2].says.held == 2 && j[0].held_refused() && j[1].says.gave == 1);
  CHECK(j[3].says.says == KILO_LIMIT_SAYS_PROBE && j[4].any && !j[4].held && !loads_judged(plays, 1)[0].any);
  // a stop is a failure as the fall was, and one from sitting says nothing of those from another posture
  plays[2].outcome = Outcome::OffBalance;
  CHECK(balance_judged(plays)[2].failed_allowed() && balance_judged(plays)[0].held_refused());
  plays[2].from = KILO_POSTURE_SIT;
  const std::vector<Judged> apart = balance_judged(plays);
  CHECK(apart[2].says.says == KILO_LIMIT_SAYS_PROBE && apart[0].says.says == KILO_LIMIT_SAYS_HELD && tally(plays).balance.size() == 3);
}

void test_the_lag_of_a_walk_is_found_to_a_part_of_a_tick() {
  std::vector<WalkReading> w;
  for (int i = 0; i < 300; i++) w.push_back({i, 0.4, 8 * sin(2 * kPi * (i - 2.5) / 75) + 1.5, 0, 8 * sin(2 * kPi * i / 75), 0, -0.5});
  WalkError e;
  CHECKF(walk_error(planner::BodyModel(), w, &e) && near(e.lag_ms, 2.5 * KILO_TICK_MS, 1) && near(e.offset_roll, 1.5, 0.2) && e.corr > 0.99, "%f %f", e.lag_ms, e.corr);
  CHECK(isnan(walk_lag(planner::BodyModel(), w, 0, 2).at) && near(walk_lag(planner::BodyModel(), w, 0, 10).at, 2.5, 0.05));  // (at the last lag looked at: it may lie beyond)
  // one that is a whole number of ticks comes out as it is, wherever in his sway the walk begins and ends
  for (int late = 1; late < 9; late++)
    for (int n : {90, 287, 400}) {
      std::vector<WalkReading> v;
      for (int i = 0; i < n; i++) v.push_back({i, 0, 8 * sin(2 * kPi * (i - late) / 57 + n), 0, 8 * sin(2 * kPi * i / 57 + n), 0, 0});
      CHECKF(near(walk_lag(planner::BodyModel(), v, 0, 10).at, late, 1e-6), "%f", walk_lag(planner::BodyModel(), v, 0, 10).at);
    }
  w.resize(10);
  CHECK(!walk_error(planner::BodyModel(), w, &e));
}

}  // namespace

int main() {
  test_what_the_evidence_allows();
  test_a_stage_is_due_when_what_it_reads_changed();
  test_what_the_hardware_survived_and_where_it_failed();
  test_a_gain_is_scored_on_the_boots_it_was_not_chosen_by();
  test_the_plays_as_evidence_and_judged_by_the_other_boots();
  test_the_lag_of_a_walk_is_found_to_a_part_of_a_tick();
  test_a_number_put_to_the_boots_it_was_not_learned_from();
  test_the_draw_put_to_a_boot_it_was_not_learned_from();
  test_a_bound_against_what_is_left_over();
  test_what_each_state_draws_is_found();
  test_what_a_play_took();
  test_the_battery_a_move_needs();
  test_what_a_play_says();
  test_a_result_is_rounded_as_the_exact_number_lies();
  test_middles_and_spreads();
  test_a_line_through_points();
  test_the_noise_of_one_reading_from_its_neighbours();
  test_a_reading_corrected_for_pitch_place_and_heading();
  test_the_push_is_the_feet_on_the_floor_travelling_back();
  test_a_tick_is_counted_on_past_the_boards_16_bits();
  test_a_stretch_says_the_turn_asked_and_the_turn_made();
  test_what_a_failed_sensor_gives_teaches_nothing();
  test_a_run_as_the_model_is_judged_on_it();
  test_the_share_and_the_own_turn_are_found();
  test_what_counts_of_the_ground();
  test_the_swing_by_gait_and_speed();
  return report("learn");
}
