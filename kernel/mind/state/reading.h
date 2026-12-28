// reading: one TELEMETRY as every stage that takes values of it gets it (protocol/streams.toml [slots]): the
// frame, when the board took it and when the mind read it, both by the mind's clock (cross/checks.h board_clock says the
// first), whether its attitude is to be believed, and which one it is; and what its mode and flags say of the board,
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
// The modes in which the board moves him by itself: a POSE stream, the fall reflex, its boot. (Not CALIB: that is a
// posture it holds, as IDLE's others are.)
inline bool board_moves(uint8_t mode) {
  return mode == KILO_MODE_STREAM || mode == KILO_MODE_FALLEN || mode == KILO_MODE_BOOT;
}
inline bool board_moves(const kilo_telemetry_t& t) { return board_moves(t.mode); }
// ... but by the fall reflex, which holds him where he fell: what is done to him then is still to be felt.
inline bool board_moves_unfallen(uint8_t mode) { return board_moves(mode) && mode != KILO_MODE_FALLEN; }

struct Reading {
  uint64_t at_us = 0;     // when it was taken: what every reader goes by
  uint64_t heard_us = 0;  // when it was read from the line: its record's time
  bool settled = false;   // the board's attitude has settled since the board started (spec sources.gyro.attitude_settle_ms)
  uint32_t count = 0;  // TELEMETRY since the start, this one included (0: none yet)
  kilo_telemetry_t t{};
  bool any() const { return count != 0; }
  bool limp() const { return any() && in_limp(t); }
};

}  // namespace state
}  // namespace kilo

#endif
