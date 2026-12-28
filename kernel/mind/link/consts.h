// consts: message classes and link timings the link needs beyond what the
// generated header gives (kilo_msg_kind, kilo_msg_is_goal, kilo_msg_is_query,
// kilo_msg_has_epoch).
#ifndef KILO_MIND_LINK_CONSTS_H
#define KILO_MIND_LINK_CONSTS_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {

// The data reply that answers a query (HELLO_REQ -> HELLO, ...), 0 for
// none. protocol/gen.py emits this table for Python only, so it is listed
// here; kernel/host/tests/test_names.cpp checks it against protocol/py/kilo_protocol.py's QUERY_REPLY.
uint8_t query_reply(uint8_t type);

// A goal latched by the link and refreshed (every goal but HEARTBEAT).
inline bool is_latched_goal(uint8_t type) { return kilo_msg_is_goal(type) && type != KILO_MSG_HEARTBEAT; }
// The motion goals: goals whose payload starts with
// the epoch byte (SET_POSTURE, SET_HEAD). Cleared on an
// epoch change.
inline bool is_epoch_goal(uint8_t type) { return kilo_msg_is_goal(type) && kilo_msg_has_epoch(type); }
// A Pi->body stream (POSE): sent as made, never acked, refreshed or retried.
inline bool is_stream_out(uint8_t type) { return type < 0x80 && kilo_msg_kind(type) == KILO_KIND_STREAM; }
// Events that clear the motion goals whatever the epoch.
inline bool is_clearing_event(uint8_t code) {
  return code == KILO_EVENT_FELL || code == KILO_EVENT_WATCHDOG || code == KILO_EVENT_LOW_BATTERY;
}

// EVENT JOINT_TRAVEL's arg: the joint (legacy id 0..15) asked past the end of its servo's travel, and by
// how much, in quarter degrees (asked - reached, signed 12 bits). The laptop reads it in kilo.logs.decode.joint_travel.
inline uint8_t joint_travel_joint(int16_t arg) { return (uint8_t)((uint16_t)arg >> 12); }
inline int16_t joint_travel_cut_q4(int16_t arg) {
  int16_t q = (int16_t)((uint16_t)arg & 0xFFFu);
  return q >= 0x800 ? (int16_t)(q - 0x1000) : q;
}

// The body's control tick (KILO_TICK_MS: 50 Hz) and the wire's angle unit,
// 1/16 degree ("a16": TELEMETRY's pitch and roll, SET_HEAD).
constexpr uint32_t kTickUs = KILO_TICK_MS * 1000u;
constexpr double kTickS = KILO_TICK_MS / 1000.0;      // 0.02
constexpr double kTicksPerS = 1000.0 / KILO_TICK_MS;  // 50
constexpr uint64_t ticks_to_us(uint64_t ticks) { return ticks * kTickUs; }
constexpr uint64_t ms_to_us(int64_t ms) { return (uint64_t)ms * 1000u; }
// Exact in any type (a power of two): the same bits as the literal * 16 and / 16.
template <class T>
constexpr T to_a16(T deg) { return deg * (T)16; }
template <class T>
constexpr T from_a16(T a16) { return a16 / (T)16; }

// What the board streams for the recording alone ([loops.feed] joints_div, imu_raw_div; link/body_reading.h asks for
// them after each body boot; the walker and the self-measurement keep them when they raise TELEMETRY to 50 a second):
//   JOINTS   the body's own joint angles, once a second: 30 B a second on the link, 32 in the recording;
//   IMU_RAW  the raw accelerometer and gyro of every sample the sensor makes, those of a tick together, whatever TELEMETRY's
//            rate: 1700 B a second on the link (7 % of what it carries), 1800 in the recording. The board sends it after
//            what steers him and leaves it out when the line is full (EVENT TX_DROPPED); the run card counts what is missing.

// Timings: the protocol's, and the mind's own ([loops.link]).
struct LinkConfig {
  LinkConfig() : LinkConfig(kSpec.loops.link) {}
  explicit LinkConfig(const ModelNumbers::Loops::Link& n)
      : hello_retry_us((uint32_t)ms_to_us(n.hello_retry_ms)), hello_answer_us((uint32_t)ms_to_us(n.hello_answer_ms)),
        reboot_once_us((uint32_t)ms_to_us(n.reboot_once_ms)), card_hello_us((uint32_t)ms_to_us(n.card_hello_ms)),
        card_telemetry_us((uint32_t)ms_to_us(n.card_telemetry_ms)), flash_announce_us((uint32_t)ms_to_us(n.flash_announce_ms)),
        flash_hello_us((uint32_t)ms_to_us(n.flash_hello_ms)), relay_wait_us((uint32_t)ms_to_us(n.relay_wait_ms)),
        laptop_stall_us((uint32_t)ms_to_us(n.laptop_stall_ms)), flash_attempts((uint8_t)n.flash_attempts) {}
  uint32_t heartbeat_idle_us = KILO_HEARTBEAT_IDLE_MS * 1000u;  // HEARTBEAT after this much TX silence
  uint32_t liveness_window_us = KILO_MIND_ALIVE_MS * 1000u;     // autonomous TX only while the mind is alive
  uint32_t goal_refresh_us = 1000000u / KILO_GOAL_REFRESH_HZ;   // latched goals re-sent at 5 Hz
  uint32_t ack_timeout_us = KILO_CMD_RETRY_MS * 1000u;          // a command is retried after 50 ms
  uint8_t retries = KILO_CMD_MAX_RETRIES;                       // ... up to 3 times
  uint32_t hello_poll_us = 1000000u / KILO_HELLO_POLL_HZ;       // HELLO_REQ at 2 Hz while the body is lost
  uint32_t hello_retry_us;                                      // ... and at 1 Hz while alive without a HELLO yet
  uint32_t body_lost_us = KILO_BODY_LOST_MS * 1000u;            // no TELEMETRY this long: the body is lost
  uint32_t hello_answer_us;  // a HELLO this soon after a HELLO_REQ answers it
  uint32_t reboot_once_us;   // one reboot's HELLO and tick reset count once
  uint32_t card_hello_us;    // no HELLO this long after the start: the card is read, a flash decided, without one
  uint32_t card_telemetry_us, flash_announce_us, flash_hello_us, relay_wait_us, laptop_stall_us;
  uint8_t flash_attempts;
};

}  // namespace kilo

#endif
