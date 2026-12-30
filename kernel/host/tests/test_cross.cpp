// His sources held against each other (cross/), and how late, noisy and far off each is measured from a recording
// (learn/lag.h): made motions with known errors in them.
#include <cmath>
#include <functional>
#include <memory>
#include <algorithm>
#include <random>
#include <vector>
#include "core/replay.h"
#include "cross/checks.h"
#include "learn/lag.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "tests/tape.h"

using namespace kilo;
using namespace kilo::cross;

namespace {

constexpr double kPi = 3.14159265358979323846;
ModelNumbers numbers() {
  ModelNumbers n;
  n.sources.gyro.lag_ms = 0;  // (made here, not his)
  return n;
}
state::Body* body_with(const ModelNumbers& n) {
  static std::vector<std::unique_ptr<state::Body>> kept;
  kept.push_back(std::make_unique<state::Body>(MindRig::kFreshPack, n));
  return kept.back().get();
}

// ---- a hard landing ------------------------------------------------------------------------------------
// He turns `dps` nose down at his fastest, over half a second, and is stopped by a knock of `g`; how many the stage tells.
int landings(double dps, double g, bool down, cross::Landing* last) {
  const state::Body& b = *body_with(ModelNumbers());
  const auto& gyro = b.numbers.sources.gyro;
  state::Sensed sensed(b, b.numbers);
  sensed.reflex = down;
  Samples samples;
  cross::Landing l;
  int told = 0;
  for (int i = 0; i < 100; i++) {
    Sample s;
    s.tick = 1000 + i, s.at_us = 5000000 + i * (int64_t)kTickUs, s.raw = true;
    s.rate[0] = i < 25 ? 0 : i < 50 ? dps * (i - 24) / 25 : 0;
    const double feels = i == 50 ? g : i == 51 ? g / 2 : 1;
    for (int k = 0; k < 3; k++) s.accel[k] = (k == 2 ? feels : 0) + gyro.accel_offset_counts[k] / gyro.counts_per_g;
    samples.add(s);
    streams::Landing::run(b, samples, sensed, &l);
    if (!l.due) continue;
    told++;
    *last = l;
    CHECKF(l.record.tick == 1050 && (i - 50) * KILO_TICK_MS >= b.numbers.loops.landing.within_ms, "tick %u told at %d", l.record.tick, 1000 + i);
  }
  return told;
}
void test_landing() {
  cross::Landing l;
  CHECK(landings(400, 3, false, &l) == 1 && l.record.rate_pitch == 400 && l.record.rate_roll == 0 && l.record.jolt == 3000);
  CHECK(landings(-400, 2, false, &l) == 1 && l.record.rate_pitch == -400);
  CHECK(landings(400, 3, true, &l) == 0);    // down already: that fall's own rocking, or a get-up's throw
  CHECK(landings(260, 2.5, false, &l) == 0);  // a landing he stands through
  CHECK(landings(400, 1.2, false, &l) == 0);  // nothing stopped him
}

// ---- turning -------------------------------------------------------------------------------------------
void test_up() {
  for (double pitch : {-170.0, -100.0, -60.0, 0.0, 26.0, 80.0, 110.0})
    for (double roll : {-85.0, 0.0, 30.0, 88.0}) {
      const bool over = std::fabs(pitch) > 90;  // (then TELEMETRY's roll says so too)
      const double r = over ? (roll > 0 ? roll - 180 : roll + 180) : roll;
      double p2, r2;
      attitude_of(up_of(pitch, r), &p2, &r2);
      CHECKF(std::fabs(p2 - pitch) < 0.01 && std::fabs(std::remainder(r2 - r, 360)) < 0.01, "%.1f %.1f came back %.3f %.3f", pitch, r, p2, r2);
    }
  const auto turned = [](Up u, double pitch, double roll, double yaw) {
    const double rate[3] = {pitch, roll, yaw};
    for (int i = 0; i < 100; i++) u = carried(u, 0.01, rate);
    return u;
  };
  double p, r;
  attitude_of(turned(up_of(0, 0), 0, 50, 0), &p, &r);
  CHECKF(std::fabs(p) < 0.01 && std::fabs(r - 50) < 0.01, "a second at 50 deg/s of roll: %.3f %.3f", p, r);
  attitude_of(turned(up_of(0, 0), 40, 0, 0), &p, &r);
  CHECKF(std::fabs(p - 40) < 0.01 && std::fabs(r) < 0.01, "... of pitch: %.3f %.3f", p, r);
  attitude_of(turned(up_of(10, 0), 0, 0, 90), &p, &r);
  CHECKF(std::fabs(p) < 0.05 && std::fabs(std::fabs(r) - 10) < 0.05, "nose down 10, a quarter turn about his own up: %.3f %.3f", p, r);
  apart(up_of(3, 0), up_of(1, 0), &p, &r);
  CHECKF(std::fabs(p - 2) < 0.01 && std::fabs(r) < 0.01, "%.3f %.3f", p, r);
  apart(up_of(0, 88), up_of(0, 90), &p, &r);
  CHECKF(std::fabs(p) < 0.01 && std::fabs(r + 2) < 0.01, "on his side: %.3f %.3f", p, r);
  apart(up_of(2, 90), up_of(0, 90), &p, &r);
  CHECKF(std::fabs(p - 2) < 0.01 && std::fabs(r) < 0.01, "on his side, the nose lower: %.3f %.3f", p, r);
}

// Where a point of the room is in the picture, by the plain geometry of the head on the body: turned about up (yaw, + left),
// the side axis (pitch, nose down +) and ahead (roll, right side up +), then the head's pan and tilt.
struct M3 {
  double a[3][3];
};
M3 times(const M3& a, const M3& b) {
  M3 o = {};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      for (int k = 0; k < 3; k++) o.a[i][j] += a.a[i][k] * b.a[k][j];
  return o;
}
M3 about(int axis, double deg) {  // right handed: x ahead, y left, z up
  const double c = std::cos(deg * kPi / 180), s = std::sin(deg * kPi / 180);
  M3 o = {};
  o.a[axis][axis] = 1;
  const int u = (axis + 1) % 3, v = (axis + 2) % 3;
  o.a[u][u] = o.a[v][v] = c, o.a[u][v] = -s, o.a[v][u] = s;
  return o;
}
// (right, down) in degrees off the picture's middle, for a point the camera has ahead of it
void seen(const M3& camera, const double p[3], double* right, double* down) {
  double q[3] = {};  // in the camera's axes
  for (int i = 0; i < 3; i++)
    for (int k = 0; k < 3; k++) q[i] += camera.a[k][i] * p[k];
  *right = -std::atan2(q[1], q[0]) * 180 / kPi, *down = -std::atan2(q[2], q[0]) * 180 / kPi;
}

void test_picture_turn() {
  const double small = 0.2;
  struct Case {
    double turn[3], pan0, tilt0, pan1, tilt1;
  };
  // a neck as the model has it upright, and one tipped, leaned and with servos that turn less than they are told: the
  // head by hand is the pan about the neck's axis (up, tipped forward, then leaned to his left), then the tilt
  struct Neck {
    double tip, lean, pan, tilt;
  };
  for (const Neck& neck : {Neck{0, 0, 1, 1}, Neck{48, 3, 0.9, 0.8}})
  for (const Case& c : {Case{{0, 0, small}, 0, 0, 0, 0}, Case{{small, 0, 0}, 0, 0, 0, 0}, Case{{0, small, 0}, 0, 0, 0, 0},
                        Case{{small, small, small}, 40, 0, 40, 0}, Case{{-small, small, small}, -30, 25, -30, 25},
                        Case{{0, 0, 0}, 10, 5, 10 + small, 5}, Case{{0, 0, 0}, 20, 5, 20, 5 + small}, Case{{small, -small, small}, 30, -20, 30 + small, -20 - small}}) {
    ModelNumbers n;
    n.model.head.pan_tip_deg = neck.tip, n.model.head.pan_lean_deg = neck.lean, n.model.head.pan_scale = neck.pan, n.model.head.tilt_scale = neck.tilt;
    const state::Body& model = *body_with(n);
    const M3 axis = times(about(1, neck.tip), about(0, -neck.lean)), back = times(about(0, neck.lean), about(1, -neck.tip));
    const auto head = [&](double pan, double tilt) { return times(times(times(axis, about(2, neck.pan * pan)), back), about(1, -neck.tilt * tilt)); };
    const M3 before = head(c.pan0, c.tilt0);
    const M3 body = times(times(about(2, c.turn[2]), about(1, c.turn[0])), about(0, -c.turn[1]));
    const M3 after = times(body, head(c.pan1, c.tilt1));
    double way[3];
    picture_turn(model, c.turn, {c.pan0, c.tilt0}, {c.pan1, c.tilt1}, way);
    // the middle of the picture, and a point 10 degrees above it, which a turn clockwise carries to the right
    const double lift = std::tan(10 * kPi / 180);
    double mid[3], up[3], x0, y0, x1, y1, ux0, uy0, ux1, uy1;
    for (int i = 0; i < 3; i++) mid[i] = before.a[i][0], up[i] = before.a[i][0] + lift * before.a[i][2];
    seen(before, mid, &x0, &y0), seen(after, mid, &x1, &y1);
    seen(before, up, &ux0, &uy0), seen(after, up, &ux1, &uy1);
    const double roll = ((ux1 - ux0) - (x1 - x0)) / lift * kPi / 180;  // deg of turn
    CHECKF(std::fabs(way[0] - (x1 - x0)) < 0.004 && std::fabs(way[1] - (y1 - y0)) < 0.004, "pan %.0f tilt %.0f: right %.3f down %.3f, is %.3f %.3f",
           c.pan0, c.tilt0, way[0], way[1], x1 - x0, y1 - y0);
    CHECKF(std::fabs(way[2] - roll * 180 / kPi) < 0.02, "pan %.0f tilt %.0f: clockwise %.3f, is %.3f", c.pan0, c.tilt0, way[2], roll * 180 / kPi);
  }
}

// ---- the board, made ----------------------------------------------------------------------------------------
// He rocks: each attitude as a function of time (s), the gyro its rate, read `late_ms` after the attitude.
struct Rocking {
  double gyro_late_ms = 0, gyro_scale = 1, gravity_tip = 0;
  double roll(double t) const { return 12 * std::sin(2 * kPi * 0.7 * t) + 5 * std::sin(2 * kPi * 1.9 * t + 1); }
  double roll_rate(double t) const {
    return 2 * kPi * (0.7 * 12 * std::cos(2 * kPi * 0.7 * t) + 1.9 * 5 * std::cos(2 * kPi * 1.9 * t + 1));
  }
  // What the sensor reads `ago_ms` before the board takes a tick's newest.
  kilo_imu_sample_t sample(int tick, bool still = false, double ago_ms = 0) const {
    const double t = tick * 0.02 - ago_ms / 1000;
    kilo_imu_sample_t m = {};
    m.gyro_x = (int16_t)std::lround(still ? 0 : gyro_scale * 16.4 * roll_rate(t - gyro_late_ms / 1000));
    const double r = ((still ? 0 : roll(t)) + gravity_tip) * kPi / 180;
    m.accel_y = (int16_t)std::lround(16384 * std::sin(r)), m.accel_z = (int16_t)std::lround(16384 * std::cos(r));
    return m;
  }
  kilo_imu_raw_t raw(int tick, bool still = false) const {
    return {(uint16_t)tick, 2, 2, {sample(tick, still, 10), sample(tick, still), {}}};
  }
  kilo_telemetry_t telemetry(int tick, bool still = false) const {
    kilo_telemetry_t t = {};
    t.tick = (uint16_t)tick;
    t.roll = (int16_t)std::lround(still ? 0 : roll(tick * 0.02) * 16);
    t.rate_roll = (int16_t)(((int32_t)sample(tick, still).gyro_x * 999) >> 10);  // (body/src/core/attitude.cpp)
    return t;
  }
};

// The checks run on it as in the mind: 25 TELEMETRY and 50 samples a second, each read some of a pass late.
std::vector<Tilt> run_tilt(const Rocking& he, bool still, const ModelNumbers& n = numbers()) {
  const state::Body& b = *body_with(n);
  BoardClock clock;
  Samples samples;
  Tilt tilt;
  std::vector<Tilt> out;
  std::mt19937 rng(4);
  uint32_t count = 0;
  for (int tick = 60000; tick < 60000 + 1000 && count < 70000; tick++) {  // (past the tick's wrap at 65536 below)
    const uint64_t at = 5000000 + (uint64_t)(tick - 60000) * 20000 + rng() % 4000;
    if (tick % 2 == 0) {
      state::Reading r;
      r.heard_us = at, r.count = ++count, r.t = he.telemetry(tick, still);
      board_clock(b, r, &clock);
      samples.add(sample_of(r.t, clock.clock.tick(), clock.taken_us));
      tilt_check(b, r, samples, clock, &tilt);
      if (tilt.any()) out.push_back(tilt);
    }
    const kilo_imu_raw_t m = he.raw(tick, still);
    Sample two[KILO_IMU_SAMPLES_MAX];
    for (int k = 0, n = samples_of(b.numbers, (const uint8_t*)&m, KILO_IMU_RAW_LEN_FOR(m.n), clock, two); k < n; k++) samples.add(two[k]);
  }
  CHECK(samples.unlike() == 0 && samples.size() == Samples::kKept);
  return out;
}

double worst_roll(const std::vector<Tilt>& ts) {
  double w = 0;
  for (const Tilt& t : ts)
    if (t.gyro) w = std::max(w, std::fabs(t.residual.roll / 256.0));
  return w;
}

void test_tilt() {
  const std::vector<Tilt> good = run_tilt(Rocking(), false);
  CHECKF(good.size() >= 48 && worst_roll(good) < 0.4, "%zu windows, worst %.2f deg", good.size(), worst_roll(good));
  for (const Tilt& t : good) CHECK(t.gyro && t.expected.over_ms >= 398 && t.expected.over_ms <= 445 && !(t.residual.flags & KILO_TILT_FLAGS_UNLIKE));
  Rocking half;
  half.gyro_scale = 0.5;
  CHECKF(worst_roll(run_tilt(half, false)) > 8, "a gyro that says half is told: %.2f deg", worst_roll(run_tilt(half, false)));
  Rocking late;
  late.gyro_late_ms = 40;
  ModelNumbers n = numbers();
  const double off = worst_roll(run_tilt(late, false, n));
  n.sources.gyro.lag_ms = 40;
  const double told = worst_roll(run_tilt(late, false, n));
  CHECKF(off > 2 && told < 0.5, "a late one: %.2f deg off, %.2f once the model says how late", off, told);
  Rocking tipped;
  tipped.gravity_tip = 3;
  const std::vector<Tilt> still = run_tilt(tipped, true);
  int asked = 0;
  for (const Tilt& t : still) {
    asked += t.gravity;
    if (t.gravity) CHECKF(std::fabs(t.residual.gravity_roll / 256.0 - 3) < 0.05 && t.residual.gravity == 1000, "%.2f deg, %u", t.residual.gravity_roll / 256.0, t.residual.gravity);
  }
  CHECKF(asked >= 48, "%d of %zu", asked, still.size());
  for (const Tilt& t : good) CHECK(!t.gravity);
}

void test_samples() {
  const state::Body& b = *body_with(numbers());
  const Rocking he;
  Samples s;
  BoardClock clock;
  const auto take = [&](const kilo_imu_raw_t& m, const void* p, uint32_t len) {
    clock.clock.add(m.tick, 1000 + m.tick * 20000, kSpec.loops.feed), clock.taken_us = 1000 + m.tick * 20000;
    Sample of_tick[KILO_IMU_SAMPLES_MAX];
    const int n = samples_of(b.numbers, (const uint8_t*)p, len, clock, of_tick);
    for (int k = 0; k < n; k++) s.add(of_tick[k]);
    return n;
  };
  const auto two = [&](int tick) {
    const kilo_imu_raw_t m = he.raw(tick);
    return take(m, &m, KILO_IMU_RAW_LEN_FOR(m.n));
  };
  for (int i = 0; i < 20; i++) CHECK(two(i) == 2);
  CHECK(s.size() == 40);
  for (int i = 1; i < s.size(); i++) CHECK(s[i].at_us - s[i - 1].at_us == 10000 && s[i].tick == i / 2);
  double sum = 0, secs = 0;
  const auto add = [&](double dt, const double* rate) { sum += dt * rate[1], secs += dt; };
  CHECK(over(s, 11000, 311000, 50000, add));
  CHECKF(std::fabs(secs - 0.3) < 1e-9 && std::fabs(sum - (he.roll(0.31) - he.roll(0.01))) < 0.1, "%.3f s, %.3f deg", secs, sum);
  CHECKF(!over(s, -20000, 100000, 50000, add) && !over(s, 300000, 390000, 50000, add), "not from before the first, nor past the last");
  two(30);
  CHECKF(!over(s, 370000, 500000, 50000, add), "nothing is known of what lay in a gap");
  kilo_telemetry_t t = he.telemetry(30);
  s.add(sample_of(t, 30, 1000 + 30 * 20000));
  CHECK(s.unlike() == 0 && s.size() == 42);
  t.rate_roll += 16;
  s.add(sample_of(t, 30, 1000 + 30 * 20000));
  CHECK(s.unlike() == 1 && s.last().raw);
  // A TELEMETRY comes before its tick's samples: the newest is its own, the one before goes in front of it.
  s.add(sample_of(he.telemetry(31), 31, 1000 + 31 * 20000));
  CHECK(two(31) == 2 && s.size() == 44 && s.last().tick == 31 && s.last().raw && s[42].at_us == s.last().at_us - 10000 && s[42].older);
  // Three (the clocks drifted by one): in order still, between the last of the tick before and the newest. None: none.
  kilo_imu_raw_t m = he.raw(32);
  m.taken = m.n = 3, m.samples[2] = m.samples[1];
  CHECK(take(m, &m, sizeof m) == 3 && s.size() == 47);
  for (int i = 41; i < 47; i++) CHECK(s[i].at_us > s[i - 1].at_us);
  m = {33, 0, 0, {}};
  CHECK(take(m, &m, KILO_IMU_RAW_MIN_LEN) == 0 && s.size() == 47);
  // A board from before protocol 3.8: one of a tick.
  kilo_old_imu_raw_t old = {};
  old.tick = 34, old.gyro_x = 164, old.accel_z = 16384;
  CHECK(take({34, 0, 0, {}}, &old, sizeof old) == 1 && s.size() == 48 && std::fabs(s.last().rate[1] - 10) < 1e-9 && s.last().accel[2] == 1);
  s.add(sample_of(t, 2, 1000 + 35 * 20000));
  CHECKF(s.size() == 1, "the board started again");
}

void test_board_clock() {
  const state::Body& b = *body_with(numbers());
  BoardClock c;
  uint32_t count = 0;
  const auto read = [&](int tick, uint64_t at) {
    state::Reading r;
    r.heard_us = at, r.count = ++count, r.t.tick = (uint16_t)tick;
    board_clock(b, r, &c);
    return r;
  };
  // each comes 1 ms after its tick is due; tick 40 waits 25 ms in the line and is read with tick 41
  for (int k = 0; k < 40; k++) read(k, 1000 + (uint64_t)k * 20000);
  CHECK(c.taken_us == 1000 + 39 * 20000 && c.late_max_us == 0 && c.together == 0 && !c.due);
  read(40, 26000 + 40 * 20000);
  CHECKF(c.taken_us == 1000 + 40 * 20000 && c.late_max_us == 25000, "taken %lld", (long long)c.taken_us);
  read(41, 26000 + 40 * 20000);
  CHECK(c.taken_us == 1000 + 41 * 20000 && c.together == 1);
  int k = 42;
  while (!c.due) read(k, 1000 + (uint64_t)k * 20000), k++;
  const kilo_rec_board_clock_t r = c.record();
  CHECKF(r.readings == 51 && r.together == 1 && r.late_max_us == 25000 && r.late_mean_us == 30000 / 51, "%u readings, %u together, mean %u",
         r.readings, r.together, (unsigned)r.late_mean_us);
  read(k, 1000 + (uint64_t)k * 20000);
  CHECK(!c.due && c.readings == 1 && c.together == 0 && c.late_max_us == 0);
  CHECK(c.tick_of((uint16_t)(k + 1)) == k + 1 && c.taken_of(k + 1) == 1000 + (k + 1) * 20000);
}

// ---- whether the attitude is to be believed ------------------------------------------------------------------
// A board from its start on: a TELEMETRY every so many ticks, the raw sample of every tick after it, as the mind takes them.
struct Settling {
  const state::Body& b = *body_with(numbers());
  BoardProto proto = {KILO_SETTLING_PROTO_MINOR};
  BoardClock clock;
  Samples samples;
  Settle s;
  uint64_t at = 9000;
  uint32_t count = 0;
  int every = 2;  // ticks from one TELEMETRY to the next (1 while a stream plays)
  std::vector<kilo_rec_settled_t> said;

  // One tick: the attitude's roll, the accelerometer's and its length, the board's flag.
  void tick(int tick, bool flag, double roll, double accel_roll, double g = 0.98, bool fault = false) {
    at += 20000;
    if (tick % every == 0) {
      state::Reading r;
      r.heard_us = at, r.count = ++count, r.t.tick = (uint16_t)tick, r.t.roll = (int16_t)std::lround(roll * 16);
      r.t.flags = (uint16_t)((flag ? KILO_TELEMETRY_FLAGS_SETTLING : 0) | (fault ? KILO_TELEMETRY_FLAGS_IMU_FAULT : 0));
      board_clock(b, r, &clock);
      settle(b, r, samples, clock, proto, &s);
      if (s.due) said.push_back(s.record);
      samples.add(sample_of(r.t, clock.clock.tick(), clock.taken_us));
    }
    if (count == 0 || fault) return;
    kilo_imu_raw_t m = {};
    m.tick = (uint16_t)tick, m.taken = m.n = 1;
    m.samples[0].accel_y = (int16_t)std::lround(16384 * g * std::sin(accel_roll * M_PI / 180));
    m.samples[0].accel_z = (int16_t)std::lround(16384 * g * std::cos(accel_roll * M_PI / 180));
    Sample one[KILO_IMU_SAMPLES_MAX];
    if (samples_of(b.numbers, (const uint8_t*)&m, KILO_IMU_RAW_LEN_FOR(1), clock, one) == 1) samples.add(one[0]);
  }
};
const int kMost = ModelNumbers().board_imu.settled_most_ticks;

void test_a_board_that_settles() {
  Settling x;
  for (int t = 20; t < 100; t++) x.tick(t, t < 90, t < 80 ? 30 : 5, 5);  // (they agree from tick 80 on, ten in a row: 89)
  CHECKF(x.said.size() == 2 && x.s.settled && !x.s.unproven(), "%zu records", x.said.size());
  CHECK(x.said[0].how == KILO_SETTLED_HOW_WAITS && x.said[0].tick == 20 && x.said[0].waited_ms == 400);
  const auto& e = x.said[1];
  CHECKF(e.how == KILO_SETTLED_HOW_AGREED && e.tick == 90 && e.waited_ms == 1800 && e.compared == 70 && e.failed == 60 && e.off_tick == 79 &&
             std::abs(e.off_roll + 12.5 * 256) < 256 && e.gravity == 980,
         "how %u at %u after %u: %u of %u failed, the last at %u by %d, %u", e.how, e.tick, e.waited_ms, e.failed, e.compared, e.off_tick, e.off_roll, e.gravity);
  // The board started again: waited for anew, whether its tick falls back or its sensor alone was started again.
  x.tick(2, true, 0, 0);
  CHECK(x.said.size() == 3 && !x.s.settled && x.said.back().how == KILO_SETTLED_HOW_WAITS && x.said.back().waited_ms == 40);
  for (int t = 3; t < 1000; t++) x.tick(t, t < 12, 0, 0);
  CHECK(x.said.size() == 4 && x.s.settled);
  x.tick(1000, true, 0, 0);
  CHECK(x.said.size() == 5 && !x.s.settled && x.said.back().waited_ms == 0);
  // (a tick that falls back half its range looks as if it went on: the flag says it)
  for (int t = 1001; t < 40000; t += 1) x.tick(t, t < 1012, 0, 0);
  x.tick(6, true, 0, 0);
  CHECKF(!x.s.settled && x.said.back().how == KILO_SETTLED_HOW_WAITS && x.said.back().waited_ms == 120, "waited %u", x.said.back().waited_ms);
}

// One whose accelerometer never says the same: the board's most is over (its flag goes), or the flag never goes and the
// mind's is; believed as it is at the same tick, with what was off. Later they agree after all.
void test_a_board_that_never_settles() {
  for (const bool stuck : {false, true}) {
    Settling x;
    int t = 10;
    for (; t < kMost; t++) {
      x.tick(t, true, 40, 10, 0.96);
      CHECK(!x.s.settled);
    }
    x.tick(t++, stuck, 40, 10, 0.96);
    CHECKF(x.s.settled && x.s.unproven() && x.said.size() == 2, "stuck %d: %zu records", stuck, x.said.size());
    const auto& e = x.said.back();
    CHECKF(e.how == KILO_SETTLED_HOW_TAKEN && e.tick == kMost && e.waited_ms == kMost * KILO_TICK_MS && e.compared == e.failed && e.compared == kMost - 10 &&
               e.off_tick == kMost - 1 && std::abs(e.off_roll + 29 * 256) < 2 * 256 && e.off_pitch == 0 && e.gravity == 960,
           "how %u at %u after %u: %u of %u failed, the last at %u by %d, %u", e.how, e.tick, e.waited_ms, e.failed, e.compared, e.off_tick, e.off_roll, e.gravity);
    for (; t < kMost + 100; t++) x.tick(t, stuck, 40, 10);
    CHECK(x.s.unproven() && x.said.size() == 2);
    x.every = stuck ? 1 : 2;  // (as long, however often he is read)
    for (; t < kMost + 200; t++) x.tick(t, stuck, 40, 40);
    CHECKF(x.s.settled && !x.s.unproven() && x.said.size() == 3 && x.said.back().how == KILO_SETTLED_HOW_PROVEN && x.said.back().tick == kMost + 100 + kSpec.board_imu.settled_ticks,
           "%zu records, at %u", x.said.size(), x.said.back().tick);
  }
}

// The samples between two readings count: one of them off, he is not PROVEN; and what was lost with the readings is not
// taken for agreeing.
void test_a_sample_between_readings_counts() {
  const int ticks = kSpec.board_imu.settled_ticks;
  Settling x;
  int t = 6000;
  for (; t < 6200; t++) x.tick(t, false, 40, t % ticks == 1 ? 30 : 40);  // (an odd tick: no reading's own)
  CHECKF(x.s.unproven() && x.said.size() == 1 && x.s.record.failed == 200 / ticks, "%u of %u failed", x.s.record.failed, x.s.record.compared);
  Settling y;  // a reading in four ticks gets here: one sample in four has an attitude to be held against
  y.every = 4;
  for (t = 6000; y.s.unproven() || t == 6000; t++) y.tick(t, false, 40, 40);
  CHECKF(y.said.back().how == KILO_SETTLED_HOW_PROVEN && y.said.back().tick == 6000 + 4 * ticks && y.s.record.compared == ticks, "at %u, %u compared", y.said.back().tick, y.s.record.compared);
}

// First heard when its wait is over, or in it with nobody knowing since when: how it ended is said only by what was seen
// to agree. (The tick has 16 bits: a small one is no proof of a start.)
void test_a_wait_not_seen() {
  for (const int from : {6754, 120}) {
    Settling x;
    int t = from;
    for (; t < from + 100; t++) x.tick(t, false, 40, 10);
    CHECKF(x.s.settled && x.s.unproven() && x.said.size() == 1 && x.said[0].how == KILO_SETTLED_HOW_UNSEEN && x.said[0].compared == 0, "from %d: %zu records", from, x.said.size());
    for (; t < from + 200; t++) x.tick(t, false, 40, 40);
    CHECK(x.s.settled && !x.s.unproven() && x.said.size() == 2 && x.said.back().how == KILO_SETTLED_HOW_PROVEN);
  }
  Settling x;  // (its sensor started again at tick 3000, say)
  for (int t = 3100; t < 3200; t++) x.tick(t, true, 40, 10);
  CHECK(!x.s.settled);
  x.tick(3200, false, 40, 10);
  CHECK(x.s.unproven() && x.said.size() == 2 && x.said.back().how == KILO_SETTLED_HOW_UNSEEN);
  Settling y;  // (no HELLO yet: it may be one that says so)
  y.proto = {};
  for (int t = 2000; t < 2010; t++) y.tick(t, false, 40, 10);
  CHECK(y.s.unproven() && y.said.size() == 1);
}

// The board's tick has 16 bits: 21 min 51 s after its start it is small again, and no proof of one. Heard first there, its
// flag up (its sensor was started again, nobody knows when): once its age is known (STATS) the wait counts from when it was
// heard, and the flag going says nothing of how it ended. A board just started has the tick's time behind it.
void test_a_tick_that_has_wrapped() {
  for (const bool old : {true, false}) {
    Settling x;
    x.proto.up_s = old ? 0 : 2;
    int t = 65536 + 100;
    for (; t < 65536 + 110; t++) x.tick(t, true, 40, 10);
    x.proto.up_s = old ? 1313 : 2;
    for (; t < 65536 + kMost - 2; t++) x.tick(t, true, 40, 10);
    CHECK(!x.s.settled);
    for (; !x.s.settled; t++) x.tick(t, true, 40, 10);
    CHECKF(x.said.back().how == KILO_SETTLED_HOW_TAKEN && std::abs((int)x.said.back().waited_ms - (int)(kMost * KILO_TICK_MS)) <= 40 && std::abs((t - 1 - 65536) - (kMost + (old ? 100 : 0))) <= 2,
           "old %d: how %u at %d after %u ms", old, x.said.back().how, t - 1 - 65536, x.said.back().waited_ms);
  }
  // across the wrap itself nothing begins again
  Settling x;
  for (int t = 65400; t < 65700; t++) x.tick(t, false, 5, 5);
  CHECK(x.s.settled && x.said.size() == 2 && x.said[0].how == KILO_SETTLED_HOW_UNSEEN && x.said[0].waited_ms == 0 && x.said[1].how == KILO_SETTLED_HOW_PROVEN);
  // its sensor started again just after the wrap: the wait begins there
  for (int t = 65700; t < 65720; t++) x.tick(t, true, 5, 5);
  CHECKF(!x.s.settled && x.said.back().how == KILO_SETTLED_HOW_WAITS && x.said.back().waited_ms == 0, "waited %u", x.said.back().waited_ms);
}

// Its sensor fails: not believed from that reading on, whatever it was before, for as long as that lasts; then waited for anew.
void test_a_sensor_that_fails() {
  Settling x;
  int t = 20;
  for (; t < 100; t++) x.tick(t, t < 40, 5, 5);
  CHECK(x.s.settled && !x.s.failed());
  for (; t < 2000; t++) x.tick(t, false, 5, 5, 0.98, true);
  CHECKF(!x.s.settled && x.s.failed() && !x.s.unproven() && x.said.size() == 3 && x.said.back().how == KILO_SETTLED_HOW_FAULT && x.said.back().tick == 100, "%zu records", x.said.size());
  for (; t < 2010; t++) x.tick(t, true, 5, 30);
  CHECK(!x.s.settled && !x.s.failed() && x.said.size() == 4 && x.said.back().how == KILO_SETTLED_HOW_WAITS && x.said.back().waited_ms == 0);
  for (; t < 2100; t++) x.tick(t, t < 2050, 5, 5);
  CHECK(x.s.settled && x.said.size() == 5 && x.said.back().how == KILO_SETTLED_HOW_AGREED);
  Settling y;  // from the start: past the board's most too
  for (int k = 0; k < 2 * kMost; k++) y.tick(k, k < kMost, 0, 0, 0.98, true);
  CHECK(!y.s.settled && y.said.size() == 1 && y.said[0].how == KILO_SETTLED_HOW_FAULT);
}

// A board from before it said so: by the time since its start alone. Everything goes by when a reading was taken.
void test_a_board_that_does_not_say() {
  Settling x;
  x.proto = {KILO_SETTLING_PROTO_MINOR - 1};
  const int settles = (int)(x.b.numbers.sources.gyro.attitude_settle_ms / KILO_TICK_MS);
  for (int t = 2; t < settles + 10; t++) {
    x.tick(t, false, 40, 0);
    CHECKF(x.s.settled == (t >= settles) && x.clock.taken_us == 9000 + (t / 2 * 2 - 1) * 20000, "tick %d", t);
  }
  CHECK(x.said.size() == 2 && x.said.back().how == KILO_SETTLED_HOW_AGREED);
  x.tick(4, false, 0, 0);
  CHECK(!x.s.settled);
}

// ---- the joints -----------------------------------------------------------------------------------------------
void test_joints() {
  const state::Body& b = *body_with(numbers());
  state::Sent sent;
  state::Reading r;
  r.count = 1;
  const auto key = [&](uint16_t tick, int shoulder, int pan, bool ease, bool feet = false) {
    kilo_pose_t p = {};
    p.tick = tick;
    p.flags = (uint8_t)((feet ? 0 : KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB) |
                        (ease ? KILO_POSE_FLAGS_EASE : 0));
    for (int leg = 0; leg < 4; leg++) p.leg[2 * leg] = (int16_t)(feet ? shoulder * 4 : shoulder * 16), p.leg[2 * leg + 1] = (int16_t)(feet ? 80 * 4 : 30 * 16);
    p.head[0] = (int16_t)(pan * 16), p.head[1] = p.head[2] = KILO_HEAD_NOT_HELD;
    sent.on_sent(0, KILO_MSG_POSE, (const uint8_t*)&p, sizeof p, r);
  };
  const auto ask = [&](uint16_t tick, int shoulder_a16, int pan_a16) {
    Joints j;
    j.m.tick = r.t.tick = tick;
    for (int k = 0; k < kDriven; k++) j.m.angle[k] = (int16_t)(k == 0 ? pan_a16 : k >= 3 && k < 7 ? shoulder_a16 : 30 * 16);
    JointsOff o;
    joints_check(b, j, r, sent, &o);
    return o;
  };
  r.t.tick = 100;
  key(120, 0, 0, false);
  r.t.flags = KILO_TELEMETRY_FLAGS_STREAM;
  JointsOff o = ask(110, 5, 0);
  CHECKF(!o.any, "where a posture had the legs no key says, nor the head before its key is reached");
  key(140, 40, 20, true);
  o = ask(130, 20 * 16, 10 * 16);
  CHECKF(o.any && o.residual.off[3] == 0 && std::abs(o.residual.off[0]) <= 1 && o.residual.off[7] == 0 && o.residual.off[1] == kNoKey, "half way: %d %d",
         o.residual.off[3], o.residual.off[0]);
  o = ask(125, 10 * 16, 0);
  CHECKF(std::abs(o.expected.angle[3] - (int)std::lround(40 * 16 * (1 - std::cos(kPi / 4)) / 2)) <= 1, "eased: %d", o.expected.angle[3]);
  o = ask(500, 40 * 16, 20 * 16);
  CHECKF(o.any && o.residual.off[3] == 0, "it holds the last key while the stream lasts");
  r.t.flags = 0;
  o = ask(501, 40 * 16, 20 * 16);
  CHECKF(o.any && o.residual.off[3] == kNoKey && o.residual.off[0] == 0, "no stream: a posture has the legs; the head is known all the same");
  r.t.tick = 600;
  key(620, 10, 0, false, true);
  r.t.flags = KILO_TELEMETRY_FLAGS_STREAM;
  key(640, 20, 0, false, true);
  planner::real sh, kn;
  engine::leg_joints(b, 0, 15, 80, &sh, &kn);
  o = ask(630, 0, 0);
  CHECKF(std::abs(o.expected.angle[3] - (int)std::lround(sh * 16)) <= 1 && std::abs(o.expected.angle[7] - (int)std::lround(kn * 16)) <= 1,
         "feet through the leg's geometry: %d %d", o.expected.angle[3], o.expected.angle[7]);
}

// ---- the picture --------------------------------------------------------------------------------------------------
void test_sight() {
  ModelNumbers n = numbers();
  n.sources.camera.lag_ms = 0;
  n.model.camera.focal = 1.5 / (80 * kPi / 180);  // 1.5 px a degree
  Samples s;
  for (int i = 0; i < 40; i++) {
    Sample x;
    x.tick = i, x.at_us = 1000000 + i * 20000;
    x.rate[0] = -10, x.rate[1] = 20, x.rate[2] = 30;
    s.add(x);
  }
  state::Sent sent;
  vision::SelfMotionResult m = {};
  m.before_us = 1100000, m.t_us = 1200000;  // a tenth of a second
  m.motion.seq = 9, m.motion.before = 8, m.motion.quality = 80;
  m.motion.shift_x = 6 * 256, m.motion.shift_y = 1 * 256, m.motion.roll = 256;
  Sight o;
  sight_check(*body_with(n), m, s, sent, &o);
  CHECKF(o.any && o.seen && o.expected.x == 3 * 256 && o.expected.y == 256 && o.expected.roll == 2 * 256, "%d %d %d", o.expected.x, o.expected.y, o.expected.roll);
  CHECK(o.residual.seq == 9 && o.residual.roll == -256);
  CHECKF((o.residual.flags & KILO_SIGHT_FLAGS_SCALE) && o.residual.x == 384 && o.residual.y == -128, "%d %d", o.residual.x, o.residual.y);
  m.motion.quality = 0;
  sight_check(*body_with(n), m, s, sent, &o);
  CHECKF(o.any && !o.seen, "a motion not to be used is not judged");
  m.t_us = 5000000;
  sight_check(*body_with(n), m, s, sent, &o);
  CHECKF(!o.any, "past the samples");
}

// ---- the lag ---------------------------------------------------------------------------------------------------------
void test_lag() {
  const ModelNumbers n = numbers();
  const learn::Values ls = learn::lags(n);
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0, 0.2);
  const Rocking he;
  const auto made = [&](double late_ms, double scale, double offset, bool moves) {
    learn::Pair p{"made", "gyro", "", "deg", NAN, {}, {}, {}};
    p.said.resize(ls.size());
    for (int i = 0; i < 300; i++) {
      const double t = i * 0.13, late = late_ms / 1000;
      p.at_s.push_back(t);
      p.seen.push_back(offset + scale * (moves ? he.roll(t - late) - he.roll(t - late - 0.1) : 0) + noise(rng));
      for (size_t l = 0; l < ls.size(); l++)
        p.said[l].push_back(moves ? he.roll(t - ls[l] / 1000) - he.roll(t - ls[l] / 1000 - 0.1) : 0.001 * ((i + (int)l) % 3));
    }
    return learn::lag_of(p, n);
  };
  for (double late : {-40.0, 0.0, 63.0, 210.0}) {
    const learn::Lag l = made(late, 1.7, 0.5, true);
    CHECKF(l.parts >= 8 && std::fabs(l.lag_ms - late) < 5 && l.pm_ms < 5, "late %.0f: %.1f +- %.1f of %d parts", late, l.lag_ms, l.pm_ms, l.parts);
    CHECKF(std::fabs(l.scale - 1.7) < 0.1 && std::fabs(l.offset - 0.5) < 0.1 && l.noise > 0.1 && l.noise < 0.4, "scale %.2f offset %.2f noise %.2f",
           l.scale, l.offset, l.noise);
  }
  const learn::Lag none = made(100, 1, 0, false);
  CHECKF(none.parts == 0 && !std::isfinite(none.lag_ms), "nothing moved: no lag");
}

// A whole recording: the same rocking, the gyro late by a known time; the replay's checks and the lag say so.
void test_recorded() {
  Rocking he;
  he.gyro_late_ms = 30;
  Tape tape(KILO_HOST_WALK_FORMAT);
  std::mt19937 rng(3);
  uint32_t seq = 0;
  int64_t frame_us = 0;
  for (int tick = 0; tick < 5000; tick++) {
    const int64_t at = 2000000 + tick * 20000 + (int64_t)(rng() % 3000);
    if (tick % 2 == 0) tape.frame(at, KILO_MSG_TELEMETRY, he.telemetry(tick));
    tape.frame(at, KILO_MSG_IMU_RAW, he.raw(tick), KILO_IMU_RAW_LEN_FOR(2));
    if (tick % 4 != 3) continue;
    // a picture every 80 ms, stamped 90 ms after the light: it turns as he rolls
    const int64_t taken = 2000000 + tick * 20000;
    kilo_rec_frame_t f = {++seq, (uint32_t)taken, 0};
    tape.typed(KILO_WALK_RECORD_FRAME, at + 1, f);
    if (seq > 1) {
      const auto at_light = [&](int64_t us) { return he.roll((double)(us - 2000000) / 1e6 - 0.09); };
      kilo_rec_motion_t m = {};
      m.seq = seq, m.before = seq - 1, m.quality = 90;
      m.roll = (int16_t)std::lround(256 * (at_light(taken) - at_light(frame_us)));
      tape.typed(KILO_WALK_RECORD_MOTION, at + 2, m);
    }
    frame_us = taken;
  }
  recording::Recording r;
  const std::vector<uint8_t> bytes = tape.bytes();
  CHECK(r.open(bytes.data(), bytes.size()));
  ModelNumbers n = numbers();
  int told = 0;
  for (const learn::Pair& p : learn::pairs(r, *body_with(n))) {
    const learn::Lag l = learn::lag_of(p, n);
    const std::string name = p.name;
    if (name == "gyro roll") {
      told++;
      CHECKF(l.parts >= 3 && std::fabs(l.lag_ms - 30) < 4 && std::fabs(l.scale - 1) < 0.03, "%d parts, %.1f ms, scale %.3f", l.parts, l.lag_ms, l.scale);
    } else if (name == "picture roll") {
      told++;  // (behind the gyro, which is itself 30 late)
      CHECKF(l.parts >= 3 && std::fabs(l.lag_ms - 60) < 6 && std::fabs(l.scale - 1) < 0.05, "%d parts, %.1f ms, scale %.3f", l.parts, l.lag_ms, l.scale);
    } else if (name == "gyro pitch") {
      CHECKF(!std::isfinite(l.lag_ms), "he does not pitch");
    }
  }
  CHECK(told == 2);
  // the lag is his and not the row's it is looked for in: the row begun elsewhere gives the same
  learn::Values found;
  for (int from = 0; from < n.loops.cross.lag_step_ms; from++) {
    ModelNumbers m = n;
    m.loops.cross.lag_from_ms += from;
    for (const learn::Pair& p : learn::pairs(r, *body_with(m)))
      if (std::string(p.name) == "gyro roll") found.push_back(learn::lag_of(p, m).lag_ms);
  }
  const auto [least, most] = std::minmax_element(found.begin(), found.end());
  CHECKF(found.size() == (size_t)n.loops.cross.lag_step_ms && *most - *least < 0.5, "%.2f to %.2f ms", *least, *most);
  // the check on sight, on the recording's MOTION alone: right once the model has the lag
  for (const double lag : {0.0, 60.0}) {
    n.sources.camera.lag_ms = lag;
    auto run = std::make_unique<Replay>(n, MindRig::kFreshPack);
    double worst = 0;
    int asked = 0;
    for (const recording::Item& i : r.items()) {
      const uint32_t head = i.kind == KILO_WALK_RECORD_RX ? 2 : 0;
      run->feed(i.kind, (uint64_t)i.t_us, r.payload(i) - head, i.len + head);
      if (const Sight* s = run->checked().sight) asked++, worst = std::max(worst, std::fabs(s->residual.roll / 256.0));
    }
    CHECKF(asked > 1000 && (lag == 0 ? worst > 2 : worst < 0.6), "lag %.0f: %d pictures, worst %.2f deg", lag, asked, worst);
  }
}

}  // namespace

int main() {
  test_up();
  test_picture_turn();
  test_landing();
  test_samples();
  test_board_clock();
  test_a_board_that_settles();
  test_a_board_that_never_settles();
  test_a_board_that_does_not_say();
  test_a_sample_between_readings_counts();
  test_a_wait_not_seen();
  test_a_tick_that_has_wrapped();
  test_a_sensor_that_fails();
  test_tilt();
  test_joints();
  test_sight();
  test_lag();
  test_recorded();
  return report("cross");
}
