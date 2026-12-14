// pose: Kilo's body now as a kinematic state (Kilo::now.pose), from the stream both ways, in one place:
//
//   measured  the last TELEMETRY: when it came, the body tick, the attitude and its rates, the board's balance
//             reference and the correction its legs carry, the feet it balances through (TELEMETRY support);
//   sent      the last POSE key the mind sent, whoever sent it (a trick, the alive layer's small moves, a walk,
//             the self-measurement): the joints or feet it commands, the attitude the model expects there
//             and what the model has him stand on (its support bits), and when it went.
//
// The Mind writes it (on_telemetry first, and the link's frame tap for each POSE sent); nothing else keeps a
// copy of either. It adds nothing to the recording: every TELEMETRY and every POSE is already a recorded frame.
#ifndef KILO_MIND_STATE_POSE_H
#define KILO_MIND_STATE_POSE_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

struct Measured {
  bool has = false;
  uint64_t at_us = 0;          // its arrival
  uint32_t count = 0;          // TELEMETRY seen so far (a reader's "a new reading")
  uint16_t tick = 0;           // the body's tick (low 16 bits)
  int16_t pitch = 0, roll = 0;                       // a16: nose down +, right side up +
  int16_t rate_pitch = 0, rate_roll = 0, rate_yaw = 0;  // a16/s
  int16_t ref_pitch = 0, ref_roll = 0;               // the board's balance reference (a16)
  int16_t corr_pitch = 0, corr_roll = 0;             // the correction its legs carry (a16)
  uint8_t support = 0;                               // the feet it balances through (support_flags)
};

struct Sent {
  bool has = false;
  uint64_t at_us = 0;
  kilo_pose_t key{};  // legs (a16 joints, or q2 feet: its JOINT_* flags), head, the expected attitude, support
  // Leg joint `k` of the key (canonical 3..10, shoulders then knees; degrees), when that leg is in joint mode.
  bool joint_deg(int k, double* deg) const;
};

class Pose {
 public:
  void on_telemetry(uint64_t at_us, const kilo_telemetry_t& t);
  void on_sent(uint64_t at_us, const uint8_t* payload, uint8_t len);  // a POSE frame the link sent

  const Measured& measured() const { return measured_; }
  const Sent& sent() const { return sent_; }

 private:
  Measured measured_;
  Sent sent_;
};

}  // namespace state
}  // namespace kilo

#endif
