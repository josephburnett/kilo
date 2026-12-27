#include "state/pose.h"
#include "util/mem.h"

namespace kilo {
namespace state {

void Sent::on_sent(uint64_t at, const uint8_t* payload, uint8_t len) {
  if (len < sizeof(kilo_pose_t)) return;
  mem_copy(&key, payload, sizeof(kilo_pose_t));
  has = true;
  at_us = at;
}

bool Sent::joint_deg(int k, double* deg) const {
  if (!has || k < 3 || k > 10) return false;
  int leg = (k - 3) % 4;
  static const uint8_t kJointFlag[4] = {KILO_POSE_FLAGS_JOINT_LF, KILO_POSE_FLAGS_JOINT_RF, KILO_POSE_FLAGS_JOINT_RB,
                                        KILO_POSE_FLAGS_JOINT_LB};
  if (!(key.flags & kJointFlag[leg])) return false;
  *deg = (double)key.leg[2 * leg + (k >= 7 ? 1 : 0)] / 16;
  return true;
}

}  // namespace state
}  // namespace kilo
