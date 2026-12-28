// pose: what the mind last commanded of the joints (Kilo::now.sent), whoever sent it (a trick, the alive layer's
// small moves, a walk, the self-measurement): the last POSE key (the joints or feet it commands, the attitude the
// model expects there and what the model has him stand on, its support bits), and his own motion by the last keys and
// SET_HEADs: where they have the head, and how far the planted feet have pushed him ahead. What the body reports back
// is the last reading (state/reading.h). The Mind writes it (the link's frame tap); it adds nothing to the recording:
// every POSE and SET_HEAD is already a recorded frame.
#ifndef KILO_MIND_STATE_POSE_H
#define KILO_MIND_STATE_POSE_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

struct Sent {
  bool has = false;
  uint64_t at_us = 0;
  kilo_pose_t key{};  // legs (a16 joints, or q2 feet: its JOINT_* flags), head, the expected attitude, support
  // Leg joint `k` of the key (canonical 3..10, shoulders then knees; degrees), when that leg is in joint mode.
  bool joint_deg(int k, double* deg) const;
  // A frame the link sent; now: the last reading. Only POSE and SET_HEAD tell it anything.
  void on_sent(uint64_t at, uint8_t type, const uint8_t* payload, uint8_t len, const kilo_telemetry_t& now);

  // Where the commands have him at a tick.
  struct Way {
    uint16_t tick = 0;
    double pan = 0, tilt = 0;  // degrees; a head joint left to the posture stays where it was last commanded
    double ahead_mm = 0;       // since the start, by the feet on the ground through both of two keys that give feet
    // What the keys themselves say of the joints: `given`, a bit each: kPan, kTilt, kTail, kLegs. The others are the
    // board's own (a posture's), which no command tells.
    uint8_t given = 0;
    uint8_t flags = 0;         // the key's: which legs are joints (else feet), and whether the way to it is eased
    int16_t tail = 0;          // a16
    int16_t leg[8] = {};       // as POSE has them
  };
  static constexpr uint8_t kPan = 1, kTilt = 2, kTail = 4, kLegs = 8;
  // Where the last SET_HEAD holds the pan (0) or the tilt (1), degrees; false: it is not held.
  bool held(int axis, double* deg) const;
  Way at(uint16_t tick) const;  // on a straight line between two ways; before the oldest and after the newest: that one
  // The two ways a tick lies between and how far along, 0 to 1; after the newest: that one twice. False: before the oldest.
  bool between(uint16_t tick, const Way** a, const Way** b, double* u) const;

 private:
  static constexpr int kWays = 32;  // the keys the board queues, the servos' dead time, and room
  Way ways_[kWays];
  int n_ = 0;
  int16_t held_[2] = {KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD};  // the last SET_HEAD's (it is refreshed)
  Way begin(const kilo_telemetry_t& now);  // where a command arriving now starts from
  void add(const Way& w);
};

}  // namespace state
}  // namespace kilo

#endif
