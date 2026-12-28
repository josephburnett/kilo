#include "board_replay.h"
#include <string.h>
#include <deque>
#include <vector>
#include <stdlib.h>
#include "../src/core/fx.h"
#include "../src/core/posture.h"
#include "../src/core/reset.h"
#include "fake_link_hal.h"
#include "virtual_board.h"

namespace {
constexpr int64_t kTickUs = KILO_TICK_MS * 1000;
// A frame the mind sent reached the board this long before the TELEMETRY of the tick that acted on it was read: the
// tick from its first look at the line to TELEMETRY's going out, and that frame's own time on the line. (Of 2 to 12 ms,
// 5 to 7 leave the fewest readings of 7 recorded boots unlike.)
constexpr int64_t kSeenUs = 6000;
constexpr int64_t kByteUs = 10 * 1000000 / KILO_BAUD;
constexpr int kEventTicks = 30;   // an EVENT the other side has not after this long is one it does not have
constexpr int kLostReadings = 25;  // so many readings in a row of another mode or epoch: this is not his state

constexpr uint8_t kBalanceFlag = 0x10;  // POSE's until protocol 3.3: the support each key declares says it since

struct Sent {
  int64_t at_us;  // whole at the board
  uint8_t msg, seq;
  std::vector<uint8_t> payload;
};
struct Rates {
  uint16_t tick;
  bool none;     // the sensor had none for it: the board went on with the reading before
  Attitude att;  // its rates alone
};
struct Reading {
  int64_t t_us;
  kilo_telemetry_t t;
};

struct Replay {
  bool on = false;         // the board is his, up to `at`
  bool pack = false;       // ... with the converter's counts
  Reading at = {}, next = {};
  bool has_at = false, has_next = false;
  std::deque<Sent> sent;
  std::vector<kilo_battery_raw_t> counts;
  std::vector<kilo_joints_t> joints;
  std::vector<Rates> rates;  // of each tick with a fresh sample (IMU_RAW)
  std::vector<vb_event_held> events;     // not met yet
  std::vector<vb_event_held> events_out;
  std::vector<vb_held> out;
  uint8_t posture = 0, balance_req = 0;  // what was last asked of him
  kilo_set_balance_t balance = {0, KILO_BALANCE_KP_Q8, KILO_BALANCE_KD_MS, KILO_BALANCE_DEADBAND_DEG, KILO_BALANCE_MAX_CORR_DEG};
  bool booted = false;
  bool tells = false;      // his board tells DOWN and the mode CALIB (protocol 3.8)
  int since = 0, unlike = 0;
  vb_replayed n = {};
};
Replay R;

int32_t since_tick(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b); }

void hand(Sent s) {
  if (s.msg == KILO_MSG_POSE) s.payload[3] &= (uint8_t)~kBalanceFlag;
  g_lh.feed(frame(s.msg, s.seq, s.payload));
}

// The board streams everything every tick: which of it he recorded is asked afterwards.
void every_tick() { g_lh.feed(frame(KILO_MSG_SET_STREAM, 0, {1, 1, 0})); }

bool judged(uint8_t code) {  // (what the core cannot know of: the remote, the line, the start)
  return code != KILO_EVENT_IR_KEY && code != KILO_EVENT_TX_DROPPED && code != KILO_EVENT_BOOT &&
         code != KILO_EVENT_IMU_FAULT && code != KILO_EVENT_IMU_OK && code != KILO_EVENT_EEPROM_SAVED;
}

void meet(int64_t t_us, const kilo_event_t& e, bool said) {
  if (!judged(e.code)) return;
  for (size_t i = 0; i < R.events.size(); i++) {
    vb_event_held& w = R.events[i];
    if (w.code != e.code || (said ? w.said : w.made)) continue;
    w.said = w.made = 1;
    if (said) w.t_us = t_us;
    R.events_out.push_back(w);
    R.events.erase(R.events.begin() + (long)i);
    return;
  }
  R.events.push_back({t_us, e.tick, e.code, e.arg, said, !said});
}

vb_report report(const kilo_telemetry_t& t) {
  vb_report r = {};
  r.mode = !R.tells && t.mode == KILO_MODE_CALIB ? (uint8_t)KILO_MODE_IDLE : t.mode, r.owners = t.owners;
  r.flags = t.flags & (R.tells ? 0xFFFF : (uint16_t)~KILO_TELEMETRY_FLAGS_DOWN), r.limited = t.limited, r.pose_queued = t.pose_queued;
  r.support = t.support, r.epoch = t.epoch;
  r.ref[0] = t.ref_pitch, r.ref[1] = t.ref_roll, r.corr[0] = t.corr_pitch, r.corr[1] = t.corr_roll;
  return r;
}

// The board as this reading has it; false: it does not say enough.
bool take_up(const Reading& r) {
  const kilo_telemetry_t& t = r.t;
  const kilo_joints_t* held = nullptr;
  for (const kilo_joints_t& j : R.joints)
    if (j.tick == t.tick) held = &j;
  const bool idle = t.mode == KILO_MODE_IDLE && t.owners == 0 && !t.corr_pitch && !t.corr_roll && !t.limited &&
                    held != nullptr && (R.posture == POSTURE_REST || R.posture == POSTURE_SIT || R.posture == POSTURE_STAND);
  if (t.mode != KILO_MODE_LIMP && !idle) return false;
  if (idle)
    for (uint8_t k = 0; k < DRIVEN_COUNT; k++)
      if (held->angle[k] != posture_angle(R.posture, k)) return false;  // (on its way there)
  board_boot(false, RESET_COLD, t.epoch, 0, !(t.flags & KILO_TELEMETRY_FLAGS_IMU_FAULT));
  every_tick();
  link_poll();
  Body& b = g_body;
  b.tick = t.tick;
  b.wd.armed = 1;
  b.att.pitch = t.pitch, b.att.roll = t.roll;
  b.att.rate_pitch = t.rate_pitch, b.att.rate_roll = t.rate_roll, b.att.rate_yaw = t.rate_yaw;
  b.settled = t.flags & KILO_TELEMETRY_FLAGS_SETTLING ? 0 : SETTLED_TICKS;
  b.fall.past = t.flags & KILO_TELEMETRY_FLAGS_DOWN ? FALL_SAMPLES : 0;
  b.batt.filt_q1 = (uint16_t)(t.batt_mv << 1);
  b.batt.seeded = t.batt_mv != 0;  // (0: no sample yet)
  b.batt.no_battery = (t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) != 0;
  b.batt.warn.active = (t.flags & KILO_TELEMETRY_FLAGS_BATT_WARN) != 0;
  b.batt.level = b.batt.warn.active ? BATT_WARN : BATT_OK;
  b.bal.enable = R.balance.enable, b.bal.kp_q8 = R.balance.kp_q8, b.bal.kd_ms = R.balance.kd_ms;
  b.bal.db_deg = R.balance.deadband_deg, b.bal.max_deg = R.balance.max_corr_deg;
  if (idle) {
    arbiter_set_idle(b.arb, R.posture, 1);
    b.arb.idle.i = b.arb.idle.n;
    for (uint8_t k = 0; k < DRIVEN_COUNT; k++) b.arb.out[k] = b.arb.last_on[k] = held->angle[k];
    b.balance_req = R.balance_req;
  }
  g_lh.take();
  R.on = true, R.since = 0, R.unlike = 0, R.pack = false;
  R.events.clear();
  R.n.begun++;
  return true;
}

bool had(uint8_t seq, uint8_t newest) { return (uint8_t)(newest - seq) < 128; }

uint8_t newest = 0;
bool heard = false;  // the line said something since the reading before
void rest_of_it() {  // what the board had by the end of the tick
  if (heard) g_lh.feed(frame(KILO_MSG_HEARTBEAT, 0, {}));  // (the mind's are only counted in a recording)
  while (!R.sent.empty() && had(R.sent.front().seq, newest)) {
    hand(R.sent.front());
    R.sent.pop_front();
  }
}

int16_t between(int16_t a, int16_t b, int32_t i, int32_t n) { return (int16_t)(a + (int32_t)(b - a) * i / n); }

// The ticks after R.at up to `r`, and what the board says at it.
void run_to(const Reading& r) {
  const int32_t n = since_tick(r.t.tick, R.at.t.tick);
  const kilo_telemetry_t &a = R.at.t, &z = r.t;
  newest = z.last_rx_seq;
  heard = newest != a.last_rx_seq;
  kilo_telemetry_t made = {};
  kilo_joints_t made_joints = {};
  for (int32_t i = 1; i <= n; i++) {
    const uint16_t tick = (uint16_t)(a.tick + i);
    const int64_t seen = r.t_us - kSeenUs - (n - i) * kTickUs;
    while (!R.sent.empty() && had(R.sent.front().seq, newest) && R.sent.front().at_us <= seen) {
      hand(R.sent.front());
      R.sent.pop_front();
    }
    TickIn in = TickIn();
    in.imu = z.flags & KILO_TELEMETRY_FLAGS_IMU_FAULT ? IMU_NONE : IMU_FRESH;
    // (a pitch or roll through the half turn is not on a straight line: the nearer reading)
    const bool round = abs(z.pitch - a.pitch) > A16_180 || abs(z.roll - a.roll) > A16_180;
    in.att.pitch = round && i < n ? a.pitch : between(a.pitch, z.pitch, i, n);
    in.att.roll = round && i < n ? a.roll : between(a.roll, z.roll, i, n);
    in.att.rate_pitch = between(a.rate_pitch, z.rate_pitch, i, n);
    in.att.rate_roll = between(a.rate_roll, z.rate_roll, i, n);
    in.att.rate_yaw = between(a.rate_yaw, z.rate_yaw, i, n);
    in.att.agrees = !(z.flags & KILO_TELEMETRY_FLAGS_SETTLING);
    in.att.gz = abs(z.roll) > A16_90 || abs(z.pitch) > A16_90 ? -Q14_ONE : Q14_ONE;
    for (const Rates& s : R.rates)
      if (s.tick == tick && s.none) in.imu = IMU_NONE;
      else if (s.tick == tick) in.att.rate_pitch = s.att.rate_pitch, in.att.rate_roll = s.att.rate_roll, in.att.rate_yaw = s.att.rate_yaw;
    for (const kilo_battery_raw_t& c : R.counts)
      if (c.tick == tick) {
        in.batt_valid = 1, in.batt_counts = c.pack_counts;
        in.bg_valid = c.supply_counts != 0, in.bg_counts = c.supply_counts;
        R.pack = true;
      }
    board_tick(in, i == n ? rest_of_it : nullptr);
    if (!R.pack) g_body.batt.filt_q1 = (uint16_t)(z.batt_mv << 1);
    R.n.ticks++;
    for (const TxFrame& f : g_lh.take()) {
      if (f.type == KILO_MSG_TELEMETRY) memcpy(&made, f.payload.data(), sizeof made);
      if (f.type == KILO_MSG_JOINTS) memcpy(&made_joints, f.payload.data(), sizeof made_joints);
      if (f.type == KILO_MSG_EVENT) {
        kilo_event_t e;
        memcpy(&e, f.payload.data(), sizeof e);
        meet(r.t_us, e, false);
      }
    }
  }
  R.since += n;
  vb_held h = {r.t_us, z.tick, R.since, report(z), report(made)};
  for (const kilo_joints_t& j : R.joints)
    if (j.tick == z.tick) {
      h.said.has_joints = h.made.has_joints = 1;
      for (int k = 0; k < (int)DRIVEN_COUNT; k++) h.said.joints[k] = j.angle[k], h.made.joints[k] = made_joints.angle[k];
    }
  R.out.push_back(h);
  R.unlike = h.said.mode != h.made.mode || z.epoch != made.epoch ? R.unlike + 1 : 0;
  if (R.unlike >= kLostReadings) R.on = false, R.n.lost++;
}

// (those of a tick no TELEMETRY is of belong to the next reading's)
template <class M>
void gone(std::vector<M>* v) {
  size_t keep = 0;
  for (const M& m : *v)
    if (since_tick(m.tick, R.at.t.tick) > 0) (*v)[keep++] = m;
  v->resize(keep);
}

// The next reading's ticks are over: what came with them (BATTERY_RAW, JOINTS) is here.
void advance() {
  if (!R.has_next) return;
  R.has_next = false;
  R.n.readings++;
  const int32_t n = R.has_at ? since_tick(R.next.t.tick, R.at.t.tick) : 0;
  if (R.on && n > 0 && n <= (int32_t)KILO_TICK_HZ && !R.booted) {
    run_to(R.next);
  } else {
    R.on = false;
  }
  R.booted = false;
  if (!R.on) {
    while (!R.sent.empty() && had(R.sent.front().seq, R.next.t.last_rx_seq)) R.sent.pop_front();
    take_up(R.next);
  }
  R.at = R.next;
  R.has_at = true;
  gone(&R.counts), gone(&R.joints), gone(&R.rates);
  for (size_t i = 0; i < R.events.size();) {
    if (abs(since_tick(R.at.t.tick, (uint16_t)R.events[i].tick)) <= kEventTicks) {
      i++;
      continue;
    }
    R.events_out.push_back(R.events[i]);
    R.events.erase(R.events.begin() + (long)i);
  }
}

// The board's own rates of a tick's newest sample: a packet that has it, and an attitude (level) that nobody reads.
Attitude rates_of(const kilo_imu_raw_t& m) {
  Attitude a = {};
  if (m.n == 0) return a;
  uint8_t packet[DMP_PACKET_SIZE] = {0x40};
  uint8_t sample[sizeof(kilo_imu_sample_t)];
  memcpy(sample, &m.samples[m.n - 1], sizeof sample);
  for (size_t i = 0; i < sizeof sample; i++) packet[16 + (i ^ 1)] = sample[i];  // (big-endian there)
  attitude_from_packet(packet, a);
  return a;
}

void feed(const vb_frame& f, const uint8_t* p) {
  if (f.tx) {
    if (f.msg == KILO_MSG_SET_POSTURE && f.n == KILO_SET_POSTURE_LEN) R.posture = p[1], R.balance_req = p[3] & 1;
    if (f.msg == KILO_MSG_SET_BALANCE && f.n == KILO_SET_BALANCE_LEN) memcpy(&R.balance, p, sizeof R.balance);
    if (f.msg == KILO_MSG_SET_STREAM || f.msg == KILO_MSG_HEARTBEAT) return;
    R.sent.push_back({f.t_us + (int64_t)(f.n + KILO_FRAME_OVERHEAD) * kByteUs, f.msg, f.seq, std::vector<uint8_t>(p, p + f.n)});
  } else if (f.msg == KILO_MSG_HELLO && f.n == KILO_HELLO_LEN) {
    R.tells = p[0] == KILO_PROTO_MAJOR && p[1] >= 8;
  } else if (f.msg == KILO_MSG_TELEMETRY && f.n == KILO_TELEMETRY_LEN) {
    advance();
    R.next.t_us = f.t_us;
    memcpy(&R.next.t, p, sizeof R.next.t);
    R.has_next = true;
  } else if (f.msg == KILO_MSG_BATTERY_RAW && f.n == KILO_BATTERY_RAW_LEN) {
    R.counts.emplace_back();
    memcpy(&R.counts.back(), p, sizeof R.counts.back());
  } else if (f.msg == KILO_MSG_IMU_RAW && f.n >= KILO_IMU_RAW_MIN_LEN && f.n <= KILO_IMU_RAW_MAX_LEN) {
    kilo_imu_raw_t m = {};
    memcpy(&m, p, f.n);
    R.rates.push_back({m.tick, m.n == 0, rates_of(m)});
  } else if (f.msg == KILO_MSG_JOINTS && f.n == KILO_JOINTS_LEN) {
    R.joints.emplace_back();
    memcpy(&R.joints.back(), p, sizeof R.joints.back());
  } else if (f.msg == KILO_MSG_EVENT && f.n == KILO_EVENT_LEN) {
    kilo_event_t e;
    memcpy(&e, p, sizeof e);
    if (R.on) meet(f.t_us, e, true);
    if (e.code == KILO_EVENT_BOOT) R.booted = true;
  }
}
}  // namespace

void vb_replay(const uint8_t* bytes, const vb_frame* frames, int n, vb_replayed* out) {
  R = Replay();
  g_body = Body();
  g_lh.reset();
  for (int i = 0; i < n; i++) feed(frames[i], bytes + frames[i].at);
  advance();  // (the last reading waited for what came after it)
  for (const vb_event_held& e : R.events) R.events_out.push_back(e);
  R.n.held = (int32_t)R.out.size();
  R.n.events = (int32_t)R.events_out.size();
  *out = R.n;
}

void vb_replay_take(vb_held* held, vb_event_held* events) {
  for (const vb_held& h : R.out) *held++ = h;
  for (const vb_event_held& e : R.events_out) *events++ = e;
}
