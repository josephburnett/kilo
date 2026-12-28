// The link layer (core/link.cpp): every Pi->body frame in
// protocol/vectors/frames.json is fed to the real dispatch and must produce
// the expected reply type / ACK status / event; plus de-dup, the query rules,
// GOAL_REFUSED mapping and rate limit, HELLO, the streams and the TX drop
// priority, calibration and params.
#include <cstring>
#include <fstream>
#include <algorithm>
#include <map>
#include <sstream>
#include <string>
#include "../src/core/body.h"
#include "../src/core/link.h"
#include "../src/core/params.h"
#include "../src/core/posture.h"
#include "../src/core/reset.h"
#include "../src/core/times.h"
#include "check.h"
#include "body_fixture.h"
#include "fake_link_hal.h"

static Body& b = g_body;

static void setup() {
  body_init(b, nullptr, true);
  g_lh.reset();
  link_init(0xC0FFEE01u, KILO_HELLO_CAPS_DMP);
}

// Feed wire bytes, run the RX side, flush the event queue; return what was sent.
static std::vector<TxFrame> rx(const std::vector<uint8_t>& wire) {
  g_lh.feed(wire);
  link_poll();
  link_send_events();
  return g_lh.take();
}

static std::vector<TxFrame> rx(uint8_t type, uint8_t seq, const std::vector<uint8_t>& payload) {
  return rx(frame(type, seq, payload));
}

static bool is_ack(const std::vector<TxFrame>& out, uint8_t seq, uint8_t type, uint8_t status) {
  return out.size() == 1 && out[0].type == KILO_MSG_ACK && out[0].payload.size() == 3 &&
         out[0].payload[0] == seq && out[0].payload[1] == type && out[0].payload[2] == status;
}

static int16_t i16(const std::vector<uint8_t>& p, size_t off) { return (int16_t)(p[off] | (p[off + 1] << 8)); }

static bool is_refused(const std::vector<TxFrame>& out, uint8_t type, uint8_t reason) {
  return out.size() == 1 && out[0].type == KILO_MSG_EVENT && out[0].payload[0] == KILO_EVENT_GOAL_REFUSED &&
         (uint16_t)i16(out[0].payload, 1) == (uint16_t)((type << 8) | reason);
}

// ---- frames.json, read line by line (gen.py writes one key per line) ----
struct Vec {
  std::string name, dir, wire, error;
  int type = -1;
};

static std::string str_val(const std::string& line) {
  size_t a = line.find(':');
  a = line.find('"', a);
  size_t z = line.find('"', a + 1);
  return line.substr(a + 1, z - a - 1);
}

static void load_vectors(std::vector<Vec>& frames, std::vector<Vec>& errors) {
  std::ifstream f(std::string(REPO_ROOT) + "/protocol/vectors/frames.json");
  std::string line;
  std::vector<Vec>* cur = nullptr;
  while (std::getline(f, line)) {
    if (line.find("\"frames\": [") != std::string::npos) cur = &frames;
    if (line.find("\"errors\": [") != std::string::npos) cur = &errors;
    if (line.find("\"streams\": [") != std::string::npos) cur = nullptr;
    if (!cur) continue;
    // Only top-level keys of each entry (one space of indent deeper than the array).
    if (line.rfind("   \"", 0) != 0 || line.rfind("    ", 0) == 0) continue;
    if (line.find("\"name\":") != std::string::npos) {
      cur->push_back(Vec());
      cur->back().name = str_val(line);
    } else if (cur->empty()) {
      continue;
    } else if (line.find("\"dir\":") != std::string::npos) {
      cur->back().dir = str_val(line);
    } else if (line.find("\"wire\":") != std::string::npos) {
      cur->back().wire = str_val(line);
    } else if (line.find("\"error\":") != std::string::npos) {
      cur->back().error = str_val(line);
    } else if (line.find("\"type\":") != std::string::npos) {
      cur->back().type = std::stoi(line.substr(line.find(':') + 1));
    }
  }
}

// Expected result of each Pi->body vector against a fresh body (epoch 0,
// config MIGRATED, battery OK): reply type, or ACK + status, or EVENT
// GOAL_REFUSED + reason, or nothing.
enum Kind { NOTHING, REPLY, ACK, REFUSED };
struct Expect {
  Kind kind;
  uint8_t v;
};
static const std::map<std::string, Expect> EXPECT = {
    {"doc_hello_req_seq0", {REPLY, KILO_MSG_HELLO}},
    {"doc_set_posture_stand_seq1", {NOTHING, 0}},
    {"hello_req_seq7", {REPLY, KILO_MSG_HELLO}},
    {"heartbeat", {NOTHING, 0}},
    {"heartbeat_seq255", {NOTHING, 0}},
    {"set_stream_default", {ACK, KILO_ACK_STATUS_OK}},
    {"stats_req", {REPLY, KILO_MSG_STATS}},
    {"set_posture_rest_epoch255", {NOTHING, 0}},  // REST is never stale
    {"pose_walk", {REFUSED, KILO_GOAL_REFUSED_REASON_STALE}},  // epoch 3, body at 0; a stream: never acked
    {"pose_zero", {REFUSED, KILO_GOAL_REFUSED_REASON_BUSY}},  // the fresh body is limp: a stream starts from a posture
    {"pose_joints", {REFUSED, KILO_GOAL_REFUSED_REASON_STALE}},  // epoch 7, body at 0
    {"set_head_hold", {REFUSED, KILO_GOAL_REFUSED_REASON_STALE}},  // epoch 3, body at 0
    {"set_balance", {NOTHING, 0}},

    {"set_eyes_left_green", {NOTHING, 0}},  // shown (link_hal_eyes), never acked
    {"cal_get", {REPLY, KILO_MSG_CAL_VALUES}},
    {"param_get", {REPLY, KILO_MSG_PARAM_VALUE}},
};

static void test_vectors(void) {
  std::vector<Vec> frames, errors;
  load_vectors(frames, errors);
  CHECKF(frames.size() >= 30 && errors.size() >= 13, "frames.json: %zu frames, %zu errors", frames.size(),
         errors.size());
  bool seen[256] = {};
  for (const Vec& v : frames) {
    setup();
    std::vector<uint8_t> w = unhex(v.wire);
    std::vector<TxFrame> out = rx(w);
    if (v.dir != "pi_to_body") {
      CHECKF(out.empty(), "%s: a body->Pi frame must be ignored", v.name.c_str());
      continue;
    }
    auto it = EXPECT.find(v.name);
    if (it == EXPECT.end()) {
      CHECKF(false, "%s: no expectation (add it to EXPECT)", v.name.c_str());
      continue;
    }
    // The vector's own type and seq, recovered with the codec.
    kilo_rx_t r;
    kilo_rx_init(&r);
    kilo_frame_t f = {};
    for (uint8_t c : w) kilo_rx_push(&r, c, &f);
    uint8_t type = f.type;
    seen[type] = true;
    const Expect& e = it->second;
    switch (e.kind) {
      case NOTHING:
        CHECKF(out.empty(), "%s: expected no reply, got %zu frames", v.name.c_str(), out.size());
        break;
      case REPLY:
        CHECKF(out.size() == 1 && out[0].type == e.v, "%s: expected reply 0x%02X", v.name.c_str(), e.v);
        break;
      case ACK:
        CHECKF(is_ack(out, f.seq, type, e.v), "%s: expected ACK status %d", v.name.c_str(), e.v);
        break;
      case REFUSED:
        CHECKF(is_refused(out, type, e.v), "%s: expected GOAL_REFUSED reason %d", v.name.c_str(), e.v);
        break;
    }
  }
  // Every Pi->body message of the spec was exercised.
  for (int t = 1; t < 0x80; t++)
    if (kilo_msg_kind((uint8_t)t) != KILO_KIND_UNKNOWN) CHECKF(seen[t], "no vector exercised type 0x%02X", t);

  // Error vectors: untrusted headers get nothing (and count), trusted ones
  // get ACK BAD_LEN / UNKNOWN_TYPE (commands) or GOAL_REFUSED (goals).
  for (const Vec& v : errors) {
    setup();
    std::vector<TxFrame> out = rx(unhex(v.wire));
    const LinkCounters& c = link_counters();
    if (v.type < 0) {
      // (As a byte stream, "cobs_empty" is just a delimiter, "cobs_zero_inside"
      // two bad segments and "encoded_too_long" an overflow.)
      bool counted = v.name == "cobs_empty" || c.rx_crc_err + c.rx_overflow >= 1;
      CHECKF(out.empty() && counted, "%s: untrusted frame must be dropped and counted", v.name.c_str());
      CHECKF(!b.wd.armed, "%s: an untrusted frame must not feed the watchdog", v.name.c_str());
      continue;
    }
    CHECKF(b.wd.armed, "%s: a CRC-valid frame feeds the watchdog", v.name.c_str());
    uint8_t t = (uint8_t)v.type;
    if (v.error == "unknown_type") {
      CHECKF(out.size() == 1 && out[0].type == KILO_MSG_ACK && out[0].payload[2] == KILO_ACK_STATUS_UNKNOWN_TYPE,
             "%s: expected ACK UNKNOWN_TYPE", v.name.c_str());
    } else if (t & 0x80) {
      CHECKF(out.empty(), "%s: body->Pi type ignored", v.name.c_str());
    } else if (kilo_msg_is_goal(t)) {
      CHECKF(is_refused(out, t, KILO_GOAL_REFUSED_REASON_BAD_LEN), "%s: expected GOAL_REFUSED BAD_LEN",
             v.name.c_str());
    } else {
      CHECKF(out.size() == 1 && out[0].type == KILO_MSG_ACK && out[0].payload[2] == KILO_ACK_STATUS_BAD_LEN,
             "%s: expected ACK BAD_LEN", v.name.c_str());
    }
  }
}

static void test_hello_and_queries(void) {
  setup();
  b.epoch = 7;
  link_boot(RESET_FLASHED, 1234);
  std::vector<TxFrame> out = g_lh.take();
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_HELLO && out[0].payload.size() == KILO_HELLO_LEN);
  kilo_hello_t h;
  std::memcpy(&h, out[0].payload.data(), sizeof h);
  CHECK(h.proto_major == KILO_PROTO_MAJOR && h.proto_minor == KILO_PROTO_MINOR && h.fw_build == 0xC0FFEE01u);
  CHECK(h.reset_cause == RESET_FLASHED && h.last_alive_tick == 1234 && h.caps == KILO_HELLO_CAPS_DMP);
  CHECK(h.max_payload == 60 && h.pose_depth == POSE_DEPTH && h.joint_count == 11);
  CHECK(h.epoch == 7);
  // A boot epoch from the reset record (body_init) is what HELLO reports.
  body_init(b, nullptr, true, 0x2A);
  link_boot(RESET_WARM_UNEXPECTED, 77);
  out = g_lh.take();
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_HELLO);
  std::memcpy(&h, out[0].payload.data(), sizeof h);
  CHECK(h.reset_cause == RESET_WARM_UNEXPECTED && h.epoch == 0x2A);
  // A query is never de-duplicated: a repeat (same seq) is answered again.
  for (int i = 0; i < 2; i++) CHECK(rx(KILO_MSG_CAL_GET, 9, {}).size() == 1);
  // PARAM_GET: value and bounds from the spec; an unknown id is ACK BAD_ARG.
  out = rx(KILO_MSG_PARAM_GET, 10, {KILO_PARAM_WD_STOP_MS});
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_PARAM_VALUE && out[0].payload[0] == KILO_PARAM_WD_STOP_MS &&
        i16(out[0].payload, 1) == 500 && i16(out[0].payload, 3) == 100 && i16(out[0].payload, 5) == 5000 &&
        i16(out[0].payload, 7) == 500);
  CHECK(is_ack(rx(KILO_MSG_PARAM_GET, 11, {KILO_PARAM_COUNT}), 11, KILO_MSG_PARAM_GET, KILO_ACK_STATUS_BAD_ARG));
  // STATS: hardware fields from the HAL, the link's own counters added.
  g_lh.stats.max_tick_us = 4321;
  g_lh.stats.rx_overflow = 2;
  rx({0x05, 0x01, 0x00});  // garbage: one bad frame
  out = rx(KILO_MSG_STATS_REQ, 17, {});
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_STATS);
  kilo_stats_t s;
  std::memcpy(&s, out[0].payload.data(), sizeof s);
  CHECK(s.max_tick_us == 4321 && s.rx_overflow == 2 && s.rx_crc_err == 1);
}

// SET_STREAM twice with the same seq is taken once and acked twice; a new seq, or the same after 500 ms (a new
// session's), is another command. The streams that then come say which was taken.
static void test_dedup(void) {
  setup();
  b.tick = 10;  // (and stays: a tick of every divisor)
  const auto joints = [] {
    link_tick();
    int n = 0;
    for (const TxFrame& f : g_lh.take()) n += f.type == KILO_MSG_JOINTS;
    return n == 1;
  };
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 40, {0, 1, 0}), 40, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK) && joints());
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 40, {0, 0, 0}), 40, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK) && joints());
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 41, {0, 0, 0}), 41, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK) && !joints());
  b.tick = (uint16_t)(b.tick + KILO_DEDUP_WINDOW_MS / 20);
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 41, {0, 1, 0}), 41, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK) && joints());
}

static void test_goals(void) {
  setup();
  // STAND with the current epoch: taken. A stale epoch: GOAL_REFUSED STALE,
  // once per second per type.
  CHECK(rx(KILO_MSG_SET_POSTURE, 1, {0, POSTURE_STAND, 0, 1}).empty());
  CHECK(arbiter_idle_posture(b.arb) == POSTURE_STAND && b.balance_req == 1);
  // SET_BALANCE: no epoch, never acked; sets enable and the gains live.
  CHECK(rx(KILO_MSG_SET_BALANCE, 1, {1, 200, 40, 3, 12}).empty());
  CHECK(b.bal.enable == 1 && b.bal.kp_q8 == 200 && b.bal.kd_ms == 40 && b.bal.db_deg == 3 && b.bal.max_deg == 12);
  CHECK(is_refused(rx(KILO_MSG_SET_BALANCE, 1, {2, 128, 30, 2, 15}), KILO_MSG_SET_BALANCE,
                   KILO_GOAL_REFUSED_REASON_BAD_ARG));
  CHECK(rx(KILO_MSG_SET_BALANCE, 1, {0, 128, 30, 2, 31}).empty());  // BAD_ARG again, rate-limited
  CHECK(b.bal.enable == 1 && b.bal.max_deg == 12);                  // unchanged
  b.epoch = 3;
  CHECK(is_refused(rx(KILO_MSG_SET_POSTURE, 2, {2, POSTURE_SIT, 0, 0}), KILO_MSG_SET_POSTURE,
                   KILO_GOAL_REFUSED_REASON_STALE));
  CHECK(rx(KILO_MSG_SET_POSTURE, 3, {2, POSTURE_SIT, 0, 0}).empty());  // rate-limited
  for (int i = 0; i < 50; i++) link_tick();
  g_lh.take();
  CHECK(is_refused(rx(KILO_MSG_SET_POSTURE, 4, {2, POSTURE_SIT, 0, 0}), KILO_MSG_SET_POSTURE,
                   KILO_GOAL_REFUSED_REASON_STALE));
  // REST and LIMP are never stale. Bad posture codes are BAD_ARG.
  CHECK(rx(KILO_MSG_SET_POSTURE, 5, {99, POSTURE_REST, 0, 0}).empty());
  CHECK(arbiter_idle_posture(b.arb) == POSTURE_REST);
  for (int i = 0; i < 50; i++) link_tick();  // next rate-limit window
  g_lh.take();
  CHECK(is_refused(rx(KILO_MSG_SET_POSTURE, 6, {3, 9, 0, 0}), KILO_MSG_SET_POSTURE, KILO_GOAL_REFUSED_REASON_BAD_ARG));
  // Low battery: motion postures refused, REST still fine.
  setup();
  b.batt.level = BATT_LOW;
  CHECK(is_refused(rx(KILO_MSG_SET_POSTURE, 7, {0, POSTURE_SIT, 0, 0}), KILO_MSG_SET_POSTURE,
                   KILO_GOAL_REFUSED_REASON_LOW_BATT));
  CHECK(rx(KILO_MSG_SET_POSTURE, 8, {0, POSTURE_REST, 0, 0}).empty());
  // SET_EYES goes to the eyes as it comes (every refresh).
  setup();
  int shown = g_lh.eyes_shown;
  CHECK(rx(KILO_MSG_SET_EYES, 14, {0x3F, 1, 2, 3}).empty());
  CHECK(rx(KILO_MSG_SET_EYES, 14, {0x3F, 1, 2, 3}).empty());
  CHECK(g_lh.eyes_shown == shown + 2 && g_lh.eyes[0] == 0x3F && g_lh.eyes[1] == 1 && g_lh.eyes[3] == 3);
  CHECK(is_refused(rx(KILO_MSG_SET_EYES, 16, {0x3F, 1, 2}), KILO_MSG_SET_EYES, KILO_GOAL_REFUSED_REASON_BAD_LEN));
  // Wrong length on a goal: GOAL_REFUSED BAD_LEN (not an ACK).
  CHECK(is_refused(rx(KILO_MSG_SET_POSTURE, 15, {0, 3, 0}), KILO_MSG_SET_POSTURE, KILO_GOAL_REFUSED_REASON_BAD_LEN));
}

static void test_commands(void) {
  setup();
  // CAL_GET: his calibration, whole degrees, as the board has reported it at every start on record.
  static const int8_t CAL[16] = {-17, 6, -5, 0, 0, 0, 0, 0, 11, -3, 14, 2, -21, 7, 7, 1};
  std::vector<TxFrame> out = rx(KILO_MSG_CAL_GET, 2, {});
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_CAL_VALUES && out[0].payload.size() == 32);
  for (size_t j = 0; j < 16 && out.size() == 1; j++)
    CHECKF(i16(out[0].payload, 2 * j) == CAL[j] * 16, "joint %zu: %d", j, i16(out[0].payload, 2 * j));
  // SET_STREAM: JOINTS and IMU_RAW every tick, no TELEMETRY.
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 19, {0, 1, 1}), 19, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK));
  b.tick = 10;
  link_tick();
  std::vector<TxFrame> s = g_lh.take();
  CHECK(s.size() == 2 && s[0].type == KILO_MSG_JOINTS && s[1].type == KILO_MSG_IMU_RAW);
  CHECK(s.size() == 2 && i16(s[0].payload, 2) == JOINT_OFF);  // cold boot: limp
  // IMU_RAW is every sample of the tick, and says when there was none.
  CHECK(s.size() == 2 && s[1].payload.size() == 4 && s[1].payload[2] == 0 && s[1].payload[3] == 0);
  g_lh.raw.taken = 5, g_lh.raw.n = 3;
  for (int k = 0; k < 3; k++) g_lh.raw.samples[k].gyro_z = (int16_t)(100 + k);
  link_tick();
  s = g_lh.take();
  CHECK(s.size() == 2 && s[1].payload.size() == KILO_IMU_RAW_MAX_LEN && s[1].payload[2] == 5 && s[1].payload[3] == 3 &&
        i16(s[1].payload, 4 + 10) == 100 && i16(s[1].payload, 4 + 24 + 10) == 102);
}

// Each step of the tick, in turn: its laps of a second added up, the longest tick, and begun again.
static void test_times(void) {
  setup();
  b.wd.armed = 0;
  g_lh.us_step = 0;
  const auto step = [](uint8_t stage, uint16_t us) {
    g_lh.now_us = (uint16_t)(g_lh.now_us + us);
    times_lap(stage);
  };
  b.tick = 24;  // (the limits are told at 38, 88: i 13 and 63)
  std::vector<kilo_board_times_t> of[2];
  int told[16] = {};
  for (int i = 0; i < 101; i++) {
    times_tick();
    step(KILO_BOARD_STAGE_LINK_IN, 10);
    step(KILO_BOARD_STAGE_BOARD_LIMITS, (uint16_t)(i == 40 ? 900 : 200));
    step(KILO_BOARD_STAGE_LINK_IN, 30);  // in two pieces: 40 a tick
    b.tick++;
    link_tick();
    for (const TxFrame& f : g_lh.take()) {
      if (f.type != KILO_MSG_BOARD_TIMES) continue;
      kilo_board_times_t m;
      std::memcpy(&m, f.payload.data(), sizeof m);
      told[m.stage]++;
      if (m.stage == KILO_BOARD_STAGE_BOARD_LIMITS) of[0].push_back(m);
      if (m.stage == KILO_BOARD_STAGE_LINK_IN) of[1].push_back(m);
    }
  }
  for (int k = 0; k < 10; k++) CHECKF(told[k] == 2 || told[k] == 3, "step %d told %d times in two seconds", k, told[k]);
  CHECK(of[0].size() >= 2 && of[1].size() >= 2);
  // (the tick's own time is added up as the next begins)
  int worst = 0;
  for (size_t k = 1; k < of[0].size(); k++) {
    worst = std::max<int>(worst, of[0][k].max_us);
    CHECKF(of[0][k].runs == 50 && (of[0][k].sum_us == 50u * 200 || of[0][k].sum_us == 50u * 200 + 700), "sum %u", (unsigned)of[0][k].sum_us);
  }
  CHECKF(worst == 900 && of[1][1].sum_us == 50u * 40 && of[1][1].max_us == 40, "worst %d, in two pieces %u, %u at most", worst,
         (unsigned)of[1][1].sum_us, of[1][1].max_us);
}

static void test_streams_and_priority(void) {
  setup();
  // Default: TELEMETRY on even ticks (TELEM_DIV 2), nothing else.
  b.tick = 41;
  link_tick();
  CHECK(g_lh.take().empty());
  b.tick = 42;
  b.epoch = 9;
  g_lh.sample.dist_mm = 345;
  g_lh.sample.dist_fresh = 1;
  g_lh.sample.tick_load = 47;
  link_tick();
  std::vector<TxFrame> out = g_lh.take();
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_TELEMETRY && out[0].payload.size() == KILO_TELEMETRY_LEN);
  kilo_telemetry_t t;
  std::memcpy(&t, out[0].payload.data(), sizeof t);
  CHECK(t.tick == 42 && t.epoch == 9 && t.dist_mm == 345 && t.tick_load == 47 && t.mode == KILO_MODE_LIMP);
  CHECK((t.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) && !(t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED));
  CHECK(!(t.flags & KILO_TELEMETRY_FLAGS_LINK_OK) && t.limited == 0 && t.pose_queued == 0);
  // The first valid frame arms the watchdog; LINK_OK follows.
  rx(KILO_MSG_HEARTBEAT, 0, {});
  b.tick = 44;
  link_tick();
  out = g_lh.take();
  std::memcpy(&t, out[0].payload.data(), sizeof t);
  CHECK(b.wd.armed && (t.flags & KILO_TELEMETRY_FLAGS_LINK_OK) && t.last_rx_seq == 0);
  CHECK(!(t.flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE));
  // Flags bit 0 reports the balance layer running this tick.
  b.bal.active = 1;
  b.tick = 46;
  link_tick();
  out = g_lh.take();
  std::memcpy(&t, out[0].payload.data(), sizeof t);
  CHECK(t.flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE);
  b.bal.active = 0;
  // A pack sample: its ADC counts go out on the tick that took them, and only then.
  b.batt.fresh = 1;
  b.batt.raw = 765;
  b.batt.raw_bg = 226;
  b.tick = 47;
  link_tick();
  out = g_lh.take();
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_BATTERY_RAW && out[0].payload.size() == KILO_BATTERY_RAW_LEN);
  CHECK(i16(out[0].payload, 0) == 47 && i16(out[0].payload, 2) == 765 && i16(out[0].payload, 4) == 226);
  b.batt.fresh = 0;
  link_tick();
  CHECK(g_lh.take().empty());
  // TX priority: with no room for TELEMETRY, the events still go (they are
  // never dropped, only delayed), the stream frame is dropped and counted,
  // and a TX_DROPPED event follows within a second.
  g_lh.drain = 0;
  g_lh.ring_used = g_lh.cap - 2 * (KILO_EVENT_LEN + KILO_FRAME_OVERHEAD);  // room for exactly two events
  events_push(b.ev, EV_IMU_FAULT, 0, b.tick, b.epoch);
  events_push(b.ev, EV_IMU_OK, 0, b.tick, b.epoch);
  events_push(b.ev, EV_BATTERY_OK, 0, b.tick, b.epoch);
  b.tick = 46;
  link_tick();
  out = g_lh.take();
  CHECK(out.size() == 2 && out[0].type == KILO_MSG_EVENT && out[1].type == KILO_MSG_EVENT);
  CHECK(out.size() == 2 && out[0].payload[0] == KILO_EVENT_IMU_FAULT && out[1].payload[0] == KILO_EVENT_IMU_OK);
  CHECK(link_counters().tx_dropped == 1 && b.ev.count == 1);
  g_lh.drain = 1000;
  for (int i = 0; i < 50; i++) {
    b.tick++;
    link_tick();
  }
  out = g_lh.take();
  int ev_ok = 0, ev_drop = 0;
  for (const TxFrame& f : out)
    if (f.type == KILO_MSG_EVENT) {
      if (f.payload[0] == KILO_EVENT_BATTERY_OK) ev_ok++;
      if (f.payload[0] == KILO_EVENT_TX_DROPPED && i16(f.payload, 1) == 1) ev_drop++;
    }
  CHECK(ev_ok == 1 && ev_drop == 1);
  // Watchdog: silence for WD_STOP -> EVENT WATCHDOG with the bumped epoch;
  // the next frame -> LINK_RESTORED.
  setup();
  rx(KILO_MSG_HEARTBEAT, 1, {});
  uint16_t cnt[16];
  TickIn in = fixture_upright();
  for (int i = 0; i < 26; i++) body_tick(b, in, cnt);
  link_send_events();
  out = g_lh.take();
  CHECK(out.size() == 1 && out[0].type == KILO_MSG_EVENT && out[0].payload[0] == KILO_EVENT_WATCHDOG &&
        out[0].payload[5] == 1);
  out = rx(KILO_MSG_HEARTBEAT, 2, {});
  CHECK(out.size() == 1 && out[0].payload[0] == KILO_EVENT_LINK_RESTORED);
}

// The most the board has to say in one tick, not a byte of it gone before the last is queued: every stream due, with a
// pack sample and three motion samples. It fits, and an EVENT with it. Full of EVENTs, the least important go: the last
// ones queued, each counted and told.
static void test_worst_tick() {
  const auto worst = [](int events, int cap) {
    setup();
    rx(KILO_MSG_SET_STREAM, 1, {2, 50, 1});
    g_lh.drain = 0, g_lh.ring_used = 0, g_lh.cap = cap;
    g_lh.raw.taken = g_lh.raw.n = 3;
    b.batt.fresh = 1;
    b.tick = 100;
    for (int i = 0; i < events; i++) events_push(b.ev, EV_IR_KEY, (int16_t)i, b.tick, b.epoch);
    link_tick();
    std::vector<int> types;
    for (const TxFrame& f : g_lh.take())
      if (f.type != KILO_MSG_EVENT) types.push_back(f.type);
    return types;
  };
  const int ring = KILO_TX_RING_BYTES - 1;
  const std::vector<int> all = {KILO_MSG_TELEMETRY, KILO_MSG_BATTERY_RAW, KILO_MSG_JOINTS, KILO_MSG_IMU_RAW};
  CHECK(worst(1, ring) == all && link_counters().tx_dropped == 0);
  CHECKF(g_lh.ring_used == 129 + KILO_EVENT_LEN + KILO_FRAME_OVERHEAD && g_lh.ring_used <= ring, "%d bytes of %d", g_lh.ring_used, ring);
  // two bytes short: IMU_RAW is left out, and an EVENT within the second says how many
  CHECK(worst(0, 127) == std::vector<int>(all.begin(), all.end() - 1) && link_counters().tx_dropped == 1);
  g_lh.drain = 1000, b.batt.fresh = 0;
  int told = 0;
  for (int i = 0; i < 50; i++) b.tick++, link_tick();
  for (const TxFrame& f : g_lh.take()) told += f.type == KILO_MSG_EVENT && f.payload[0] == KILO_EVENT_TX_DROPPED ? i16(f.payload, 1) : 0;
  CHECKF(told == 1, "%d told", told);
  // the queue of events full: they go first, then what still has room
  CHECK(worst(KILO_EVENT_QUEUE_DEPTH, ring) == (std::vector<int>{KILO_MSG_TELEMETRY}) && link_counters().tx_dropped == 3 && b.ev.count == 0);
}

// A stalled TX ring (the UDRE ISR not draining): a reply or ACK waits at
// most TX_WAIT_US (8 ms) of link_hal_us() time, then is dropped and counted,
// instead of spinning until the hardware watchdog fires. The command still
// executed, so the mind's retry (same seq) is re-acked from the de-dup cache.
static void test_tx_stall() {
  setup();
  g_lh.drain = 0;
  g_lh.ring_used = g_lh.cap;  // full, and nothing drains it
  g_lh.us_step = 100;         // 100 us per clock read
  g_lh.us_calls = 0;
  std::vector<TxFrame> out = rx(KILO_MSG_SET_STREAM, 50, {2, 0, 0});
  CHECK(out.empty());
  CHECK(link_counters().tx_dropped == 1);
  // 8000 us / 100 us per read: about 80 reads, i.e. it waited ~8 ms, not forever.
  CHECKF(g_lh.us_calls >= 80 && g_lh.us_calls <= 82, "us_calls %d", g_lh.us_calls);
  // A query reply is bounded the same way.
  g_lh.us_calls = 0;
  out = rx(KILO_MSG_CAL_GET, 51, {});
  CHECK(out.empty() && link_counters().tx_dropped == 2 && g_lh.us_calls <= 82);
  // The clock wraps (16-bit microseconds): the bound still holds.
  g_lh.now_us = 0xFFF0;
  g_lh.us_calls = 0;
  out = rx(KILO_MSG_CAL_GET, 52, {});
  CHECK(out.empty() && link_counters().tx_dropped == 3 && g_lh.us_calls >= 80 && g_lh.us_calls <= 82);
  // A slow drain that frees room within the bound: the ACK waits and goes.
  g_lh.ring_used = g_lh.cap;
  g_lh.drain = 1;  // one byte per tx_free() poll
  g_lh.us_step = 10;
  out = rx(KILO_MSG_SET_STREAM, 53, {1, 0, 0});
  CHECK(is_ack(out, 53, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK) && link_counters().tx_dropped == 3);
  // The retry of the dropped ACK (seq 50) is re-acked from the de-dup cache.
  g_lh.drain = 1000;
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 50, {2, 0, 0}), 50, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK));
  // The drops are reported by EVENT TX_DROPPED within the second.
  for (int i = 0; i < 50; i++) {
    b.tick++;
    link_tick();
  }
  int ev_drop = 0;
  for (const TxFrame& f : g_lh.take())
    if (f.type == KILO_MSG_EVENT && f.payload[0] == KILO_EVENT_TX_DROPPED && i16(f.payload, 1) == 3) ev_drop++;
  CHECK(ev_drop == 1);
  // A fast path with room never reads the clock.
  g_lh.us_calls = 0;
  CHECK(is_ack(rx(KILO_MSG_SET_STREAM, 54, {0, 0, 0}), 54, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK));
  CHECK(g_lh.us_calls == 0);
}

int main() {
  test_vectors();
  test_hello_and_queries();
  test_dedup();
  test_goals();
  test_commands();
  test_times();
  test_streams_and_priority();
  test_worst_tick();
  test_tx_stall();
  return report("link");
}
