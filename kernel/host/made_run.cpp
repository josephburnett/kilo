#include "made_run.h"
#include <math.h>
#include <string.h>
#include <algorithm>
#include "engine/posture.h"
#include "engine/solve.h"
#include "engine/sway.h"
#include "engine/walker.h"
#include "state/sensed.h"

namespace made {

using namespace kilo;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kMore = 4;          // ticks of the truth past the last one asked for: a rate is taken across a moment
constexpr int kStanceTicks = 40;  // the board's way to STANCE and a moment's rest, before the first key
constexpr uint8_t kEpoch = 1;

double rad(double deg) { return deg * kPi / 180; }

// `u` of 1 of the way, begun and ended at rest.
double eased(double u) { return u <= 0 ? 0 : u >= 1 ? 1 : u * u * (3 - 2 * u); }

// He stands on his feet: tipped, his body goes over them (`height` above them) and does not stay where it was.
P3 over_feet(double height, double pitch, double roll) { return {height * sin(rad(pitch)), height * sin(rad(roll)), 0}; }

template <class T>
std::string bytes(const T& v, size_t n = sizeof(T)) {
  return std::string((const char*)&v, n);
}

int16_t whole(double v, double most = 32767) { return (int16_t)lround(std::max(-most, std::min(most, v))); }

}  // namespace

Plan& Plan::stand(double s) {
  Act a{Act::STAND};
  a.s = s;
  acts.push_back(a);
  return *this;
}
Plan& Plan::walk(double s, double mm_s, double steer, const char* gait) {
  Act a{Act::WALK};
  a.s = s, a.speed = mm_s, a.steer = steer, a.gait = gait;
  acts.push_back(a);
  return *this;
}
Plan& Plan::turn(double s, bool left, const char* gait) {
  Act a{Act::TURN};
  a.s = s, a.speed = -1, a.left = left, a.gait = gait;
  acts.push_back(a);
  return *this;
}
Plan& Plan::look(double pan, double tilt, double dps) {
  Act a{Act::LOOK};
  a.pan = pan, a.tilt = tilt, a.dps = dps;
  acts.push_back(a);
  return *this;
}

Run::Run(const state::Body& body, const Plan& plan, const Off& off) : body_(body), off_(off) {
  go(plan);
  say();
}

// Where he is at each tick, and the keys that have him there.
void Run::go(const Plan& plan) {
  state::Moment stand;
  engine::posture_moment(KILO_POSTURE_STAND, &stand);
  Where at;
  state::body_attitude(body_, stand.at[state::kPitch] / 16.0, stand.at[state::kRoll] / 16.0, &at);
  at.height = state::height_of(body_, stand, at.pitch, at.roll);
  // where his feet have him: his body's place less how he is tipped over them
  P3 feet = P3() - over_feet(at.height, at.pitch, at.roll);
  double heading = 0;
  const auto put = [&](double height, double pitch, double roll, bool walks) {
    const P3 o = over_feet(height, pitch, roll);
    const double c = cos(rad(heading)), s = sin(rad(heading));
    Where w;
    w.x = feet.x + c * o.x - s * o.y, w.y = feet.y + s * o.x + c * o.y;
    w.heading = heading, w.height = height, w.pitch = pitch, w.roll = roll;
    where_.push_back(w);
    walks_.push_back(walks);
  };
  const auto key = [&](int tick, uint8_t type, const std::string& payload) { keys_.push_back({tick, type, payload}); };
  const auto posture = [&](uint8_t code, uint8_t ticks) {
    key((int)where_.size(), KILO_MSG_SET_POSTURE, bytes(kilo_set_posture_t{kEpoch, code, ticks, 0}));
  };

  posture(KILO_POSTURE_STAND, 0);
  for (const Act& a : plan.acts) {
    if (a.kind == Act::LOOK) {
      key((int)where_.size(), KILO_MSG_SET_HEAD,
          bytes(kilo_set_head_t{kEpoch, KILO_HEAD_MODE_HOLD, whole(a.pan * 16), whole(a.tilt * 16), KILO_HEAD_NOT_HELD, (uint16_t)a.dps}));
      continue;
    }
    const int n = (int)lround(a.s * 1000 / KILO_TICK_MS);
    const Where still = where_.empty() ? at : where_.back();
    if (a.kind == Act::STAND) {
      for (int k = 0; k < n; k++) put(still.height, still.pitch, still.roll, false);
      continue;
    }
    // to STANCE, then a key a tick from the walk's own solver, and how the model has him sway on it
    posture(KILO_POSTURE_STANCE, 0);
    const int first = (int)where_.size() + kStanceTicks;
    engine::Asked asked;
    if (const engine::Gait* g = engine::find_gait(a.gait)) asked.gait = g;
    asked.direction = a.kind == Act::WALK ? engine::Direction::Forward : a.left ? engine::Direction::Left : engine::Direction::Right;
    asked.speed_mm_s = (planner::real)(a.speed < 0 ? (double)engine::default_speed(body_, *asked.gait) : a.speed);
    asked.steer = (planner::real)a.steer;
    engine::Solver solver(body_);
    solver.start(asked, (uint32_t)(kTick0 + first));
    engine::Sway sway;
    // his way over the floor follows the keys as his servos do (the turn has that in it already: Sway turn_dps)
    double sent[engine::Sway::kSent] = {}, going = 0;
    const double lag = std::min((double)body_.lag_ticks(), engine::Sway::kSent - 1.01), alpha = (double)body_.response_alpha();
    for (int k = 0; !solver.done() && k < n + 1000; k++) {
      if (k == n) solver.stop();
      solver.next();
      const engine::Sway before = sway;
      engine::walk_sway(body_, solver, before, &sway);
      const planner::V3 com = body_.com(sway.x, sway.z);
      const double height = (double)(sway.h + sway.tilt[engine::kRollAxis] * com.y + sway.tilt[engine::kPitchAxis] * com.x);
      Where w;
      state::body_attitude(body_, sway.at[engine::kPitchAxis] / 16.0, sway.at[engine::kRollAxis] / 16.0, &w);
      if (k == 0)
        for (int j = 1; j <= kStanceTicks; j++) {
          const double u = eased((double)j / (kStanceTicks / 2));
          put(still.height + u * (height - still.height), still.pitch + u * (w.pitch - still.pitch), still.roll + u * (w.roll - still.roll), false);
        }
      std::copy_backward(sent, sent + engine::Sway::kSent - 1, sent + engine::Sway::kSent);
      sent[0] = (double)sway.travel_mm;
      const int i = (int)lag;
      going += (sent[i] + (sent[i + 1] - sent[i]) * (lag - i) - going) * alpha;
      const double turned = (double)sway.turn_dps * KILO_TICK_MS / 1000 * off_.turn, half = rad(heading + turned / 2);
      feet.x += going * off_.ground * cos(half), feet.y += going * off_.ground * sin(half);
      heading += turned;
      kilo_pose_t pose;
      engine::pack_pose(kEpoch, solver.last(), body_, &pose);
      if (solver.done()) pose.flags |= KILO_POSE_FLAGS_LAST;
      key((int)where_.size() - engine::kLookahead, KILO_MSG_POSE, bytes(pose));
      put(height, w.pitch, w.roll, true);
    }
    posture(KILO_POSTURE_STANCE, 0);
  }
  ticks_ = (int)where_.size();
  for (int k = 0; k < kMore; k++) put(where_.back().height, where_.back().pitch, where_.back().roll, false);
  std::stable_sort(keys_.begin(), keys_.end(), [](const Key& a, const Key& b) { return a.tick < b.tick; });
}

namespace {
double hermite(double a, double b, double c, double d, double u) {  // from b to c, the slopes those across each
  const double m0 = (c - a) / 2, m1 = (d - b) / 2, u2 = u * u, u3 = u2 * u;
  return (2 * u3 - 3 * u2 + 1) * b + (u3 - 2 * u2 + u) * m0 + (3 * u2 - 2 * u3) * c + (u3 - u2) * m1;
}
}  // namespace

// Between two ticks: a smooth way, so that he has a rate at every moment.
Where Run::where(int64_t t_us) const {
  const double x = (double)(t_us - kBegins) / (double)kTickUs;
  const int n = (int)where_.size(), k = std::max(0, std::min(n - 2, (int)floor(x)));
  const Where &a = where_[std::max(0, k - 1)], &b = where_[k], &c = where_[k + 1], &d = where_[std::min(n - 1, k + 2)];
  const double u = std::max(0.0, std::min(1.0, x - k));
  const auto at = [&](double Where::*f) { return hermite(a.*f, b.*f, c.*f, d.*f, u); };
  Where w;
  w.x = at(&Where::x), w.y = at(&Where::y), w.heading = at(&Where::heading), w.height = at(&Where::height);
  w.pitch = at(&Where::pitch), w.roll = at(&Where::roll);
  return w;
}

Head Run::head(int64_t t_us) const {
  const double x = (double)(t_us - kBegins) / (double)kTickUs;
  const int n = (int)head_.size(), k = std::max(0, std::min(n - 2, (int)floor(x)));
  const double u = std::max(0.0, std::min(1.0, x - k));
  return {head_[k].pan + u * (head_[k + 1].pan - head_[k].pan), head_[k].tilt + u * (head_[k + 1].tilt - head_[k].tilt)};
}

bool Run::walking(int64_t t_us) const {
  const int64_t k = (t_us - kBegins) / kTickUs;
  return k >= 0 && k < (int64_t)walks_.size() && walks_[(size_t)k];
}

// What the link carried of it.
void Run::say() {
  const auto& gyro = body_.numbers.sources.gyro;
  Dice dice(off_.seed);
  uint8_t seq[2] = {};
  const auto put = [&](bool tx, int64_t t, uint8_t type, const std::string& payload) {
    records_.push_back({t, (uint8_t)(tx ? KILO_WALK_RECORD_TX : KILO_WALK_RECORD_RX),
                        std::string({(char)type, (char)seq[tx]++}) + payload});
  };
  // How fast he turns, about ahead, left and up of his own (rad/s), from how he stands a little before and after.
  const auto turns = [&](int64_t t, double w[3]) {
    const int64_t d = 1000;
    const state::Frame3 a = state::body_in_world(where(t - d)), b = state::body_in_world(where(t + d));
    double r[3][3] = {};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        for (int k = 0; k < 3; k++) r[i][j] += a.R[k][i] * b.R[k][j];
    const double by = 2 * (2 * (double)d / 1e6);
    w[0] = (r[2][1] - r[1][2]) / by, w[1] = (r[0][2] - r[2][0]) / by, w[2] = (r[1][0] - r[0][1]) / by;
  };
  // A sample as the sensor's own axes have it (x back, y right, z up: cross/samples.h).
  const auto sample = [&](int64_t t) {
    double w[3];
    turns(t, w);
    const double rate[3] = {w[1] * 180 / kPi, -w[0] * 180 / kPi, w[2] * 180 / kPi};  // pitch, roll, yaw
    double read[3];
    for (int k = 0; k < 3; k++) read[k] = (rate[k] + off_.gyro_dps[k] + (off_.gyro_noise_dps > 0 ? off_.gyro_noise_dps * dice.bell() : 0)) * gyro.counts_per_dps;
    kilo_imu_sample_t s = {};
    s.gyro_y = whole(-read[0]), s.gyro_x = whole(read[1]), s.gyro_z = whole(read[2]);
    // where TELEMETRY's attitude has up: the accelerometer's zeros are in both ([sources.gyro] gravity_offset_deg)
    const Where at = where(t);
    const cross::Up up = cross::up_of(at.pitch + (double)body_.imu_pitch_deg, at.roll + (double)body_.imu_roll_deg);
    s.accel_x = whole(up.x * gyro.counts_per_g);
    s.accel_y = whole(up.y * gyro.counts_per_g);
    s.accel_z = whole(up.z * gyro.counts_per_g);
    return s;
  };

  kilo_hello_t hello = {};
  hello.proto_major = KILO_PROTO_MAJOR, hello.proto_minor = KILO_PROTO_MINOR;
  hello.board_spec = KILO_BOARD_SPEC;
  hello.epoch = kEpoch;
  put(false, kBegins - 1000, KILO_MSG_HELLO, bytes(hello));

  state::Sent sent;  // the board's rules for the head, as the mind follows them
  state::Reading reading;
  size_t next = 0;
  for (int k = 0; k < (int)where_.size(); k++) {
    const int64_t t = kBegins + k * kTickUs;
    const Where w = where(t);
    const bool stream = walks_[(size_t)k];
    kilo_telemetry_t m = {};
    m.tick = (uint16_t)(kTick0 + k);
    m.pitch = whole((w.pitch + (double)body_.imu_pitch_deg) * 16), m.roll = whole((w.roll + (double)body_.imu_roll_deg) * 16);
    double rate[3];
    turns(t, rate);
    m.rate_pitch = whole((rate[1] * 180 / kPi + off_.gyro_dps[0]) * 16);
    m.rate_roll = whole((-rate[0] * 180 / kPi + off_.gyro_dps[1]) * 16);
    m.rate_yaw = whole((rate[2] * 180 / kPi + off_.gyro_dps[2]) * 16);
    m.batt_mv = 8000;
    m.mode = stream ? KILO_MODE_STREAM : KILO_MODE_IDLE;
    m.flags = (uint16_t)(KILO_TELEMETRY_FLAGS_SERVOS_POWERED | KILO_TELEMETRY_FLAGS_LINK_OK | (stream ? KILO_TELEMETRY_FLAGS_STREAM : 0));
    m.support = 0xF;
    m.epoch = kEpoch;
    if (stream || k % KILO_TELEMETRY_DEFAULT_DIV == 0) {
      put(false, t, KILO_MSG_TELEMETRY, bytes(m));
      reading.at_us = (uint64_t)t, reading.heard_us = (uint64_t)t, reading.settled = true, reading.count++, reading.t = m;
      sent.on_reading(reading);
    }
    // what the board puts out for his joints, once a second, while he stands in the posture (JOINTS)
    if (!stream && k % (1000 / KILO_TICK_MS) == 0) {
      state::Moment stand;
      engine::posture_moment(KILO_POSTURE_STAND, &stand);
      kilo_joints_t j = {};
      j.tick = m.tick;
      for (int i = 0; i < (int)KILO_JOINT_COUNT; i++) j.angle[i] = stand.joint[i];
      put(false, t + kSampleUs / 2, KILO_MSG_JOINTS, bytes(j));
    }
    kilo_imu_raw_t raw = {};
    raw.tick = m.tick, raw.taken = raw.n = 2;
    raw.samples[0] = sample(t - (int64_t)(gyro.sample_ms * 1000)), raw.samples[1] = sample(t);
    put(false, t + kSampleUs, KILO_MSG_IMU_RAW, bytes(raw, KILO_IMU_RAW_LEN_FOR(2)));
    int64_t at = t + kKeyUs;
    for (; next < keys_.size() && keys_[next].tick <= k; next++, at += 20) {
      const Key& key = keys_[next];
      put(true, at, key.type, key.payload);
      sent.on_sent((uint64_t)at, key.type, (const uint8_t*)key.payload.data(), (uint8_t)key.payload.size(), reading);
    }
    // where the servos have the head: as far behind its keys as the model has them (cross/checks.h head_turned)
    double pan[2], tilt[2];
    cross::head_turned(body_, sent, kTick0 + k, kTick0 + k, pan, tilt);
    head_.push_back({pan[0], tilt[0]});
  }
  while (!records_.empty() && records_.back().t_us > to_us() + kTickUs) records_.pop_back();
}

}  // namespace made
