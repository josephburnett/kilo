// What the recordings teach (learn/), on readings made with known numbers in them: the middles and lines the fits count
// with, a range reading corrected for how he stands, the push of the plan's feet.
#include <string.h>
#include "learn/segment.h"
#include "learn/stats.h"
#include "learn/travel.h"
#include "learn/walk.h"
#include "learn/wall.h"
#include "record/flight.h"
#include "tests/check.h"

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
struct Tape {
  std::vector<uint8_t> mem = std::vector<uint8_t>(16 * record::kBlockBytes);
  record::FlightStore f;
  Tape() {
    const kilo_rec_start_t s = {1000000, 0, 13, 0};
    f.attach(mem.data(), (uint32_t)mem.size(), &s);
    f.set_boot(7);
  }
  template <class T>
  void typed(uint8_t kind, int64_t t, const T& v, const std::string& more = "") {
    const std::string all = std::string((const char*)&v, sizeof v) + more;
    CHECK(f.append(kind, (uint64_t)t, all.data(), (uint32_t)all.size()));
  }
  template <class T>
  void frame(uint8_t kind, int64_t t, uint8_t msg, const T& v) {
    const std::string all = std::string({(char)msg, (char)0}) + std::string((const char*)&v, sizeof v);
    CHECK(f.append(kind, (uint64_t)t, all.data(), (uint32_t)all.size()));
  }
  void open(Recording* r) const {
    std::vector<uint8_t> out;
    for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) out.insert(out.end(), f.block(s), f.block(s) + f.used(s));
    CHECK(r->open(out.data(), out.size()));
  }
};
constexpr int kStillTicks = 100, kWalkTicks = 300, kFirst = 65500;  // the board's count wraps on the way

void a_turn(double push, double yaw, double offset, Recording* r) {
  Tape tape;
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
      tape.frame(KILO_WALK_RECORD_TX, at(k) - 60000, KILO_MSG_POSE, p);
    }
    tape.frame(KILO_WALK_RECORD_RX, at(k), KILO_MSG_TELEMETRY, t);
  }
  tape.typed(KILO_WALK_RECORD_RUN, at(kWalkTicks), kilo_run_mark_t{3, KILO_RUN_KIND_WALK, KILO_RUN_EVENT_END});
  tape.open(r);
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
  const auto all = stretches_of(w, m);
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

void test_a_run_as_the_model_is_judged_on_it() {
  Recording r;
  a_turn(1, 12, 1.5, &r);
  const auto runs = recording::runs(r);
  Segment s;
  CHECK(segment_of(r, runs[0], false, 50, &s));
  CHECK(s.what == "walk" && s.from == kFirst && s.steps.empty());
  CHECK(s.keys.size() == kWalkTicks && s.ticks.size() == kWalkTicks);
  // the board of today refuses a key with protocol 3.0's flag: the replay asks for the pose without it
  for (const auto& [tick, key] : s.keys) CHECK(key.flags == 0 && key.support == 0xF && key.tick == (uint16_t)tick);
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

}  // namespace

int main() {
  test_a_result_is_rounded_as_the_exact_number_lies();
  test_middles_and_spreads();
  test_a_line_through_points();
  test_the_noise_of_one_reading_from_its_neighbours();
  test_a_reading_corrected_for_pitch_place_and_heading();
  test_the_push_is_the_feet_on_the_floor_travelling_back();
  test_a_tick_is_counted_on_past_the_boards_16_bits();
  test_a_stretch_says_the_turn_asked_and_the_turn_made();
  test_a_run_as_the_model_is_judged_on_it();
  test_the_share_and_the_own_turn_are_found();
  test_what_counts_of_the_ground();
  test_the_swing_by_gait_and_speed();
  return report("learn");
}
