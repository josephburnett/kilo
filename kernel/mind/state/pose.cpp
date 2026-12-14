#include "state/pose.h"
#include "util/mem.h"

namespace kilo {
namespace state {

void Pose::on_telemetry(uint64_t at_us, const kilo_telemetry_t& t) {
  Measured& m = measured_;
  m.has = true;
  m.at_us = at_us;
  m.count++;
  m.tick = t.tick;
  m.pitch = t.pitch;
  m.roll = t.roll;
  m.rate_pitch = t.rate_pitch;
  m.rate_roll = t.rate_roll;
  m.rate_yaw = t.rate_yaw;
  m.ref_pitch = t.ref_pitch;
  m.ref_roll = t.ref_roll;
  m.corr_pitch = t.corr_pitch;
  m.corr_roll = t.corr_roll;
  m.support = t.support;
}

void Pose::on_sent(uint64_t at_us, const uint8_t* payload, uint8_t len) {
  if (len < sizeof(kilo_pose_t)) return;
  mem_copy(&sent_.key, payload, sizeof(kilo_pose_t));
  sent_.has = true;
  sent_.at_us = at_us;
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
