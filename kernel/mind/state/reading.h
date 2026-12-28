// reading: one TELEMETRY as every stage that takes values of it gets it (protocol/streams.toml [slots]): the
// frame, when it arrived by the mind's clock, and which one it is; and what its mode and flags say of the board,
// each once. What he is, made of the readings, is state/sensed.h.
#ifndef KILO_MIND_STATE_READING_H
#define KILO_MIND_STATE_READING_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

// The board is in LIMP: it takes no pose (a posture first).
inline bool in_limp(const kilo_telemetry_t& t) { return t.mode == KILO_MODE_LIMP; }
// Nothing holds his joints: LIMP, or the servos have no power.
inline bool servos_off(const kilo_telemetry_t& t) { return in_limp(t) || !(t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED); }
// The board plays a stream of poses.
inline bool streams(const kilo_telemetry_t& t) { return (t.flags & KILO_TELEMETRY_FLAGS_STREAM) || t.mode == KILO_MODE_STREAM; }
// The modes in which the board moves him by itself: a POSE stream, the fall reflex, the calibration, its boot.
inline bool board_moves(const kilo_telemetry_t& t) {
  return t.mode == KILO_MODE_STREAM || t.mode == KILO_MODE_FALLEN || t.mode == KILO_MODE_CALIB || t.mode == KILO_MODE_BOOT;
}

struct Reading {
  uint64_t at_us = 0;
  uint32_t count = 0;  // TELEMETRY since the start, this one included (0: none yet)
  kilo_telemetry_t t{};
  bool any() const { return count != 0; }
  bool limp() const { return any() && in_limp(t); }
};

}  // namespace state
}  // namespace kilo

#endif
