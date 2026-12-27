// pose: the last POSE key the mind sent (Kilo::now.sent), whoever sent it (a trick, the alive layer's small
// moves, a walk, the self-measurement): the joints or feet it commands, the attitude the model expects there and
// what the model has him stand on (its support bits), and when it went. What the body reports back is the last
// reading (state/reading.h). The Mind writes it (the link's frame tap); it adds nothing to the recording: every
// POSE is already a recorded frame.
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
  void on_sent(uint64_t at, const uint8_t* payload, uint8_t len);  // a POSE frame the link sent
};

}  // namespace state
}  // namespace kilo

#endif
