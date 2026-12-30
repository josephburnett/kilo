// reading: one TELEMETRY as every stage that takes values of it gets it (protocol/streams.toml [slots]): the
// frame, when the board took it and when the mind read it, both by the mind's clock (cross/checks.h board_clock says the
// first), whether its attitude is to be believed, and which one it is; and what its mode and flags say of the board,
// each once. What he is, made of the readings, is state/sensed.h.
#ifndef KILO_MIND_STATE_READING_H
#define KILO_MIND_STATE_READING_H
#include <stdint.h>
#include "proto/kilo_protocol.h"
#include "util/angle.h"

namespace kilo {
namespace state {

// His attitude by a reading, a16: what the percepts, the stillness, the estimate, the watch and a move's start go by. What
// is found to be off in it (the accelerometer's zeros, sources.gyro) is taken off here, for all of them at once. Not for
// the checks of the sources against each other (cross/), which hold what was read.
inline PitchRoll<int32_t> attitude_of(const kilo_telemetry_t& t) { return {t.pitch, t.roll}; }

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

// The board's motion sensor has failed: the attitude and the rates are the last it gave, and stand still; the board neither
// balances nor feels a fall, and starts the sensor again once he is limp (body/src/app/main.cpp).
inline bool sensor_failed(const kilo_telemetry_t& t) { return t.flags & KILO_TELEMETRY_FLAGS_IMU_FAULT; }

struct Reading {
  uint64_t at_us = 0;     // when it was taken: what every reader goes by
  uint64_t heard_us = 0;  // when it was read from the line: its record's time
  bool settled = false;   // its attitude is to be believed (cross/settle.h: some seconds after the board's start, and not once its sensor has failed)
  uint32_t count = 0;  // TELEMETRY since the start, this one included (0: none yet)
  kilo_telemetry_t t{};
  bool any() const { return count != 0; }
  bool limp() const { return any() && in_limp(t); }
  bool failed() const { return any() && sensor_failed(t); }
};

// Whether something his steps do not explain moves him (enum off_feet: a fall, a hand, a trick or a get-up that plays, his
// servos off), as the mind holds it from what he is and who has his body (Mind::off_feet_now). It is told to the
// estimator's core, where it means: where he is no longer goes on from where he was (map/estimate.h).
struct OffFeet {
  uint8_t by = 0;      // enum off_feet; 0 (NONE): he is on his own feet
  uint32_t count = 0;  // times it has become one that moves him: one that came and went between two pictures is still seen
  // Times a mode that moves him by the floor he knows has begun (the exploring mode, ACT MODE_ON): nothing watched that
  // floor while the mode was off, and a hand may have set him down elsewhere, level all the while. What he knew of it
  // is let go (map/footing.h).
  uint32_t began = 0;
  // The one meaning of "it moves him": every kind but a posture of his own that keeps his feet where they stand.
  static bool moves(uint8_t by) { return by != KILO_OFF_FEET_NONE && by != KILO_OFF_FEET_POSED; }
  bool moves() const { return moves(by); }
};

}  // namespace state
}  // namespace kilo

#endif
