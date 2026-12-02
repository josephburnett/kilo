// A scripted body on a FakeSerial for the unit tests of the parts above the
// link (tricks, remote, Mind): HELLO on connect, TELEMETRY every 20 ms of
// the fake clock, an ACK for every command (status from `answer`, OK by
// default), EVENTs on demand. Time moves in 4 ms passes.
#ifndef KILO_HOST_TESTS_BODY_RIG_H
#define KILO_HOST_TESTS_BODY_RIG_H
#include <cstring>
#include <functional>
#include <vector>
#include "link/serial_link.h"
#include "tests/fakes.h"

namespace kilo {

struct FakeBody {
  FakeSerial serial;
  FakeClock clock;
  uint8_t seq = 0;
  uint16_t tick = 100;
  uint8_t epoch = 4;
  uint8_t mode = KILO_MODE_IDLE;
  uint16_t flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
  int16_t pitch = 0, roll = 0;
  int16_t rate_roll = 0;  // a16 deg/s (the others 0)
  uint16_t dist_mm = 0;
  uint8_t support = 0;  // TELEMETRY support: 0 as in REST (the real body: 0xF in SIT, STAND, STANCE)
  uint16_t batt_mv = 8000;
  bool telemetry_on = true;
  bool eyes = false;  // HELLO caps EYES (the body firmware of 2026-11-17 on)
  bool posture_pitch = false;  // SET_POSTURE SIT tips the nose up (TELEMETRY pitch -26 deg), the others level
  uint32_t streams = 0;        // POSE streams started (a walk, a trick: the first POSE from IDLE)
  int drop_hellos = 0;
  int16_t cal[16] = {};  // the calibration offsets (a16): CAL_SET changes, CAL_GET answers (CAL_VALUES)  // this many HELLO_REQ go unanswered (the answer lost in a stalled loop)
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
  void telemetry() {
    kilo_telemetry_t t = {};
    t.tick = tick++;
    t.mode = mode;
    t.epoch = epoch;
    t.flags = flags;
    t.pitch = pitch;
    t.roll = roll;
    t.rate_roll = rate_roll;
    t.dist_mm = dist_mm;
    t.support = support;
    t.batt_mv = batt_mv;
    serial.feed_frame(KILO_MSG_TELEMETRY, seq++, &t, sizeof t);
  }
  void event(uint8_t code, int16_t arg) {
    serial.feed_event(seq++, code, arg, epoch, tick);
  }
  // Read what the mind wrote; ACK its commands. POSE starts a stream (mode
  // STREAM); any posture ends it (EVENT STREAM_STOPPED 0), as the body does.
  void react() {
    for (const Sent& s : serial.take_sent()) {
      sent.push_back(s);
      if (s.type == KILO_MSG_POSE && mode == KILO_MODE_IDLE) {
        mode = KILO_MODE_STREAM;
        streams++;
      }
      if (s.type == KILO_MSG_POSE && posture_pitch && s.payload.size() > 3 && s.payload[3] == 0) pitch = 0;  // a walk's four feet: level
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && posture_pitch)
        pitch = s.payload[1] == KILO_POSTURE_SIT ? (int16_t)(-26 * 16) : (int16_t)0;
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && mode == KILO_MODE_STREAM) {
        mode = KILO_MODE_IDLE;
        event(KILO_EVENT_STREAM_STOPPED, 0);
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
        continue;
      }
      if (s.type == KILO_MSG_CAL_SET && st == KILO_ACK_STATUS_OK && s.payload.size() == 3)
        cal[s.payload[0] & 15] = (int16_t)(s.payload[1] | (s.payload[2] << 8));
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
