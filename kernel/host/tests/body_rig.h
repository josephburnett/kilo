// A scripted body on a FakeSerial for the unit tests of the parts above the
// link (tricks, remote, Mind): HELLO on connect, TELEMETRY every 20 ms of
// the fake clock, an ACK for every command (status from `answer`, OK by
// default), EVENTs on demand. Time moves in 4 ms passes.
#ifndef KILO_HOST_TESTS_BODY_RIG_H
#define KILO_HOST_TESTS_BODY_RIG_H
#include <cmath>
#include <cstring>
#include <functional>
#include <vector>
#include "cross/turn.h"
#include "link/serial_link.h"
#include "proto/kilo_model.h"
#include "tests/fakes.h"

namespace kilo {

struct FakeBody {
  FakeSerial serial;
  FakeClock clock;
  uint8_t seq = 0;
  uint16_t tick = 1000;  // it has been up a while: its attitude has settled (sources.gyro.attitude_settle_ms)
  uint8_t epoch = 4;
  uint8_t mode = KILO_MODE_IDLE;
  uint16_t flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
  int16_t pitch = 0, roll = 0;
  int16_t rate_roll = 0;  // a16 deg/s (the others 0)
  bool imu_raw = true;       // the motion sensor's sample after each TELEMETRY: gravity where the attitude has it ...
  double accel_off_roll = 0;  // ... but for this much, deg
  bool imu_fault = false;    // the sensor has failed: the attitude and the rates stand still, no sample, the flag
  int16_t frozen[3] = {};    // (the last pitch, roll and rate it gave)
  uint16_t dist_mm = 0;
  uint8_t support = 0;  // TELEMETRY support: 0 as in REST (the real body: 0xF in SIT, STAND, STANCE)
  uint16_t batt_mv = 8000;
  bool telemetry_on = true;
  bool eyes = false;  // HELLO caps EYES (the body firmware on)
  unsigned pose_refused = 0;   // POSEs refused in LIMP and the calibration pose
  bool calib = false;          // the calibration pose is held
  bool posture_pitch = false;  // SET_POSTURE SIT tips the nose up (TELEMETRY pitch -26 deg), the others level
  uint32_t streams = 0;        // POSE streams started (a walk, a trick: the first POSE from IDLE)
  int drop_hellos = 0;   // this many HELLO_REQ go unanswered (the answer lost in a stalled loop)
  int16_t cal[16] = {};  // the calibration offsets (a16): CAL_GET answers (CAL_VALUES)
  int16_t params[KILO_PARAM_COUNT] = KILO_PARAM_DEFAULTS_INIT;  // PARAM_GET answers (PARAM_VALUE) with these
  uint64_t next_tel = 0;
  std::vector<Sent> sent;  // every frame the mind wrote
  // the ACK status for a command (return 0xFF: no answer)
  std::function<uint8_t(const Sent&)> answer = [](const Sent&) -> uint8_t { return KILO_ACK_STATUS_OK; };

  void hello() {
    kilo_hello_t h = body_hello(epoch);
    h.pose_depth = KILO_POSE_DEPTH;
    h.caps = eyes ? KILO_HELLO_CAPS_EYES : 0;
    serial.feed_hello(seq++, h);
  }
  // A body that does what the model says: from a trick's first key (joint angles) until a posture ends the
  // stream, the attitude it reports is the POSE keys' (the mind's prediction; the first key's move from the
  // posture's attitude it held), along the key's ease, in straight lines (the model's bends, engine/predict.h
  // knots, are not in it),
  // answered as the model's servos answer ([model] servo_lag_ms, then a first-order servo_tau_ms, as the
  // mind's watch has it), plus `pitch` and `roll` (what a test adds: a push, a tip);
  // otherwise `pitch` and `roll` plus the attitude the model predicts for the posture it holds (the spec's
  // [[postures]]: SIT about 26 deg nose up, REST rolled on three feet, the sensor's 2.3 deg nose down level),
  // so the state estimate reads what the mind asked for. follow_model = false: only `pitch` and `roll` (and,
  // with posture_pitch, SIT's -26 deg), as the tests that script the attitude want.
  bool follow_model = true;
  bool posture_model = true;     // a posture's attitude the model's (false: level, the test scripts it)
  int16_t posture_att = 0;       // the posture's own attitude (a16, TELEMETRY's): pitch ...
  int16_t posture_att_roll = 0;  // ... and roll
  void posture_attitude(uint8_t code) {
    static const struct {
      int8_t ang[KILO_JOINT_COUNT];
      int16_t roll, pitch;
    } kRows[KILO_POSTURE_ROWS] = KILO_POSTURE_TABLE_INIT;
    int row = code == KILO_POSTURE_REST ? KILO_POSTURE_ROW_REST : code == KILO_POSTURE_SIT ? KILO_POSTURE_ROW_SIT
              : code == KILO_POSTURE_STAND ? KILO_POSTURE_ROW_STAND
              : code == KILO_POSTURE_CALIB || code == KILO_POSTURE_ZERO ? KILO_POSTURE_ROW_CALIB : -1;
    if (code == KILO_POSTURE_STANCE) {
      posture_att = KILO_POSTURE_STANCE_PITCH_A16;
      posture_att_roll = KILO_POSTURE_STANCE_ROLL_A16;
    } else if (row >= 0) {
      posture_att = kRows[row].pitch;
      posture_att_roll = kRows[row].roll;
    }
  }
  static constexpr double kDeadTicks = (double)kSpec.model.servo_lag_ms / KILO_TICK_MS;
  struct ModelKey {
    int32_t tick;
    int16_t pitch, roll;
    bool ease;
  };
  std::vector<ModelKey> model_keys;
  int32_t tick_unwrapped(uint16_t t16) const { return (int32_t)tick + (int16_t)(t16 - tick); }
  bool following() const { return follow_model && !model_keys.empty(); }
  // the keys' attitude at tick `at` (as commanded)
  void model_attitude(double at, double* p, double* r) const {
    *p = *r = 0;
    if (!following()) {
      *p = posture_att;
      *r = posture_att_roll;
      return;
    }
    const ModelKey* prev = nullptr;
    for (const ModelKey& k : model_keys) {
      if (k.tick > at) {
        if (prev == nullptr) {
          *p = k.pitch;
          *r = k.roll;
          return;
        }
        double u = (at - prev->tick) / (double)(k.tick - prev->tick);
        if (u < 0) u = 0;
        if (k.ease) u = (1 - std::cos(3.14159265358979 * u)) / 2;
        *p = prev->pitch + (k.pitch - prev->pitch) * u;
        *r = prev->roll + (k.roll - prev->roll) * u;
        return;
      }
      prev = &k;
    }
    *p = model_keys.back().pitch;
    *r = model_keys.back().roll;
  }
  // the body's answer to the keys (a16), stepped in quarter ticks up to answered_at_
  double answer_[2] = {};
  double answered_at_ = 0;
  bool answering_ = false;
  void servo_answer(int16_t* p, int16_t* r) {
    double x = (double)tick - kDeadTicks, cp = 0, cr = 0;
    if (!following() || !answering_) {
      model_attitude(x, &cp, &cr);
      answer_[0] = cp;
      answer_[1] = cr;
      answered_at_ = x;
      answering_ = following();
    }
    while (answered_at_ < x) {
      double dt = x - answered_at_ < 0.25 ? x - answered_at_ : 0.25;
      answered_at_ += dt;
      model_attitude(answered_at_, &cp, &cr);
      double k = 1 - std::exp(-dt * KILO_TICK_MS / kSpec.model.servo_tau_ms);
      answer_[0] += (cp - answer_[0]) * k;
      answer_[1] += (cr - answer_[1]) * k;
    }
    *p = (int16_t)std::lround(answer_[0]);
    *r = (int16_t)std::lround(answer_[1]);
  }
  void telemetry() {
    kilo_telemetry_t t = {};
    int16_t mp = 0, mr = 0;
    servo_answer(&mp, &mr);
    t.tick = tick++;
    t.mode = calib && mode == KILO_MODE_IDLE ? (uint8_t)KILO_MODE_CALIB : mode;  // (body_mode())
    t.epoch = epoch;
    t.flags = (uint16_t)(flags | (mode == KILO_MODE_STREAM ? KILO_TELEMETRY_FLAGS_STREAM : 0));  // (body_stream_on)
    t.pitch = (int16_t)(pitch + mp);
    t.roll = (int16_t)(roll + mr);
    t.rate_roll = rate_roll;
    if (imu_fault) t.flags |= KILO_TELEMETRY_FLAGS_IMU_FAULT, t.pitch = frozen[0], t.roll = frozen[1], t.rate_roll = frozen[2];
    frozen[0] = t.pitch, frozen[1] = t.roll, frozen[2] = t.rate_roll;
    t.dist_mm = dist_mm;
    t.support = support;
    t.batt_mv = batt_mv;
    serial.feed_frame(KILO_MSG_TELEMETRY, seq++, &t, sizeof t);
    if (!imu_raw || imu_fault) return;
    kilo_imu_raw_t m = {};
    m.tick = t.tick, m.taken = m.n = 1;
    const cross::Up up = cross::up_of(t.pitch / 16.0, t.roll / 16.0 + accel_off_roll);
    const double counts[3] = {up.x * 16384, up.y * 16384, up.z * 16384};
    m.samples[0].accel_x = (int16_t)std::lround(counts[0]);
    m.samples[0].accel_y = (int16_t)std::lround(counts[1]);
    m.samples[0].accel_z = (int16_t)std::lround(counts[2]);
    m.samples[0].gyro_x = (int16_t)std::lround(t.rate_roll / 16.0 * kSpec.sources.gyro.counts_per_dps);
    serial.feed_frame(KILO_MSG_IMU_RAW, seq++, &m, KILO_IMU_RAW_LEN_FOR(1));
  }
  void event(uint8_t code, int16_t arg) {
    serial.feed_event(seq++, code, arg, epoch, tick);
  }
  // Read what the mind wrote; ACK its commands. POSE starts a stream (mode
  // STREAM); any posture ends it (EVENT STREAM_STOPPED 0), as the body does.
  void react() {
    for (const Sent& s : serial.take_sent()) {
      sent.push_back(s);
      if (s.type == KILO_MSG_POSE && (mode == KILO_MODE_LIMP || calib)) {  // no pose is taken there
        pose_refused++;
        event(KILO_EVENT_GOAL_REFUSED, (int16_t)((KILO_MSG_POSE << 8) | KILO_GOAL_REFUSED_REASON_BUSY));
        continue;
      }
      if (s.type == KILO_MSG_POSE && mode == KILO_MODE_IDLE) {
        mode = KILO_MODE_STREAM;
        streams++;
      }
      if (s.type == KILO_MSG_POSE && s.payload.size() == sizeof(kilo_pose_t)) {
        kilo_pose_t k;
        std::memcpy(&k, s.payload.data(), sizeof k);
        if ((k.flags & 0x0F) == 0x0F) {  // joint angles: a trick
          // the first key's move starts where he is (the posture's attitude), not at its end
          if (model_keys.empty()) model_keys.push_back({(int32_t)tick, posture_att, posture_att_roll, false});
          model_keys.push_back({tick_unwrapped(k.tick), k.pitch, k.roll, (k.flags & KILO_POSE_FLAGS_EASE) != 0});
        } else
          model_keys.clear();  // a walk's feet
      }
      if (s.type == KILO_MSG_SET_POSTURE) model_keys.clear();  // a posture ends the stream
      if (s.type == KILO_MSG_POSE && s.payload.size() > 3 && (s.payload[3] & 0x0F) == 0) {  // a walk's four feet: STANCE
        if (follow_model && posture_model) posture_attitude(KILO_POSTURE_STANCE);
        else if (posture_pitch) posture_att = 0;
      }
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4) {
        if (follow_model && posture_model) posture_attitude(s.payload[1]);
        else if (posture_pitch) posture_att = s.payload[1] == KILO_POSTURE_SIT ? (int16_t)(-26 * 16) : (int16_t)0;
      }
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && mode == KILO_MODE_STREAM) {
        mode = KILO_MODE_IDLE;
        event(KILO_EVENT_STREAM_STOPPED, 0);
      }
      // the servos off, the calibration pose: the board takes no POSE there
      // (body/src/core/body.cpp body_pose); any other posture leaves them; the fall reflex lets go of him for LIMP alone
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4) {
        const uint8_t code = s.payload[1];
        if (mode != KILO_MODE_FALLEN) calib = code == KILO_POSTURE_CALIB;
        if (code == KILO_POSTURE_LIMP) mode = KILO_MODE_LIMP;
        else if (mode == KILO_MODE_LIMP) mode = KILO_MODE_IDLE;
      }
      if (s.type == 0xFF || kilo_msg_kind(s.type) != KILO_KIND_COMMAND) continue;
      if (s.type == KILO_MSG_HELLO_REQ) {
        if (drop_hellos > 0) {
          drop_hellos--;
          continue;
        }
        hello();
        continue;
      }
      uint8_t st = answer(s);
      if (st == 0xFF) continue;
      if (query_reply(s.type) != 0 && st == KILO_ACK_STATUS_OK) {
        if (s.type == KILO_MSG_STATS_REQ) {
          kilo_stats_t r = {};
          serial.feed_frame(KILO_MSG_STATS, seq++, &r, sizeof r);
        }
        if (s.type == KILO_MSG_CAL_GET) serial.feed_frame(KILO_MSG_CAL_VALUES, seq++, cal, sizeof cal);
        if (s.type == KILO_MSG_PARAM_GET && s.payload.size() == 1 && s.payload[0] < KILO_PARAM_COUNT) {
          static const int16_t kRange[KILO_PARAM_COUNT][3] = KILO_PARAM_TABLE_INIT;  // min, max, default
          uint8_t id = s.payload[0];
          kilo_param_value_t v = {id, params[id], kRange[id][0], kRange[id][1], kRange[id][2]};
          serial.feed_frame(KILO_MSG_PARAM_VALUE, seq++, &v, sizeof v);
        }
        continue;
      }
      kilo_ack_t a = {s.seq, s.type, st};
      serial.feed_frame(KILO_MSG_ACK, seq++, &a, sizeof a);
    }
  }
  // Fast-forward the body's clock by n ticks (a trick's stream played to its end at once: the
  // player sends the keys left and sees the last one reached).
  void skip_ticks(uint16_t n) { tick = (uint16_t)(tick + n); }
  // Called once per 4 ms pass, before the mind polls.
  void step() {
    clock.advance_ms(4);
    if (telemetry_on && clock.t >= next_tel) {
      next_tel = clock.t + 20000;
      telemetry();
    }
  }
  std::vector<Sent> of(uint8_t type) const {
    std::vector<Sent> out;
    for (const Sent& s : sent)
      if (s.type == type) out.push_back(s);
    return out;
  }
  size_t count(uint8_t type) const { return of(type).size(); }
};

}  // namespace kilo

#endif
