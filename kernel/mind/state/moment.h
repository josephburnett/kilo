// moment: Kilo at one moment, as the one model has him: his joints, the attitude TELEMETRY reads, what he stands on
// and how far he can be tipped there. It is what he starts a move from (Kilo::moment(), or a posture's:
// engine/posture.h posture_moment), what the predictor returns for each frame of a move (engine/predict.h), what a
// POSE key asks for (pose_key), and what the watch compares a reading with (watch/stages.h Segment). Tests set a
// situation as one.
#ifndef KILO_MIND_STATE_MOMENT_H
#define KILO_MIND_STATE_MOMENT_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

constexpr int kRoll = 0, kPitch = 1;  // the axes, everywhere an [2] is one

struct Moment {
  // 1/16 degree, in the tricks' canonical order (engine/rest.h Joints); KILO_HEAD_NOT_HELD: a head joint left to the
  // posture the board holds. Not all zero is not the same as known: whoever makes one says whether it is.
  int16_t joint[KILO_JOINT_COUNT] = {};
  int16_t at[2] = {};       // TELEMETRY's attitude, 1/16 degree: roll right side up +, pitch nose down +
  uint8_t support = 0;      // what of him that can push is on the floor (POSE support bits)
  int16_t room[2][2] = {};  // per axis: how far he can be tipped with it growing, falling (1/16 degree)
};

// The key that has the body reach `m` by `tick`: every leg as joint angles, the head joints it gives, its attitude (cut
// to what POSE carries) as the balance's reference, its support. flags: beside the legs' (EASE, FALL_OK).
inline kilo_pose_t pose_key(const Moment& m, uint8_t epoch, uint16_t tick, uint8_t flags = 0) {
  auto cut = [](int16_t v, int lo, int hi) { return (int16_t)(v < lo ? lo : v > hi ? hi : v); };
  kilo_pose_t k = {};
  k.epoch = epoch;
  k.tick = tick;
  k.flags = (uint8_t)(flags | KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB);
  for (int l = 0; l < 4; l++) k.leg[2 * l] = m.joint[3 + l], k.leg[2 * l + 1] = m.joint[7 + l];
  for (int j = 0; j < 3; j++) k.head[j] = m.joint[j];
  k.pitch = cut(m.at[kPitch], KILO_POSE_PITCH_MIN, KILO_POSE_PITCH_MAX);
  k.roll = cut(m.at[kRoll], KILO_POSE_ROLL_MIN, KILO_POSE_ROLL_MAX);
  k.support = m.support;
  return k;
}

// On the straight way from one to the other, `part` of 1024 along: where he is on it. On the way he stands on what both
// ends have on the floor, as the board has it (body/src/core/stream.cpp advance()): a foot that is to leave it carries
// nothing any more, one that is to come down nothing yet. The room there is the way's, the second's.
inline Moment between(const Moment& a, const Moment& b, int32_t part) {
  auto mix = [part](int16_t x, int16_t y) { return (int16_t)(x + (y - x) * part / 1024); };
  Moment m = a;
  for (uint32_t k = 0; k < KILO_JOINT_COUNT; k++)
    if (a.joint[k] != (int16_t)KILO_HEAD_NOT_HELD && b.joint[k] != (int16_t)KILO_HEAD_NOT_HELD) m.joint[k] = mix(a.joint[k], b.joint[k]);
  for (int w = 0; w < 2; w++) m.at[w] = mix(a.at[w], b.at[w]);
  if (part <= 0) return m;
  m.support = part < 1024 ? (uint8_t)(a.support & b.support) : b.support;
  for (int w = 0; w < 2; w++) m.room[w][0] = b.room[w][0], m.room[w][1] = b.room[w][1];
  return m;
}

}  // namespace state
}  // namespace kilo

#endif
