#include "state/kilo.h"
#include "engine/posture.h"

namespace kilo {
namespace state {

kilo_now_posture_t posture_now(const Now& now) {
  const Asked& a = now.asked.now();
  const Sensed& s = now.sensed;
  kilo_now_posture_t r = {};
  r.state = (uint8_t)s.is();
  r.before = (uint8_t)s.turn.before;
  r.confidence = s.turn.confidence;
  r.pitch = s.turn.pitch;
  r.roll = s.turn.roll;
  r.resting = (uint8_t)s.estimator.resting();
  r.down = s.down() ? 1 : 0;
  r.reflex = s.reflex ? 1 : 0;
  r.posture = a.posture;
  r.flags = a.flags;
  r.asked = (uint8_t)a.cmd();
  r.source = a.source;
  r.asker = a.asker;
  return r;
}

bool differs(const kilo_now_posture_t& a, const kilo_now_posture_t& b) {
  return a.state != b.state || a.resting != b.resting || a.down != b.down || a.reflex != b.reflex ||
         a.posture != b.posture || a.flags != b.flags || a.asked != b.asked || a.source != b.source ||
         a.asker != b.asker;
}

bool moment_now(const Asked& asked, const Reading& reading, Moment* out) {
  if (!engine::posture_moment(asked.posture, out)) return false;
  if (reading.any()) out->at[kRoll] = reading.t.roll, out->at[kPitch] = reading.t.pitch;
  return true;
}

uint8_t posture_at(const Now& now) {
  const uint8_t is = now.sensed.where();
  if (is != 0) return is;
  switch (now.asked.now().posture) {
    case KILO_POSTURE_SIT: return KILO_POSTURE_SIT;
    case KILO_POSTURE_REST: return KILO_POSTURE_REST;
    case KILO_POSTURE_STAND:
    case KILO_POSTURE_STANCE:
    case kNoPosture: return KILO_POSTURE_STAND;
    default: return 0;
  }
}

double head_tilt(const Now& now) {
  if (now.owner.playing()) {
    const Sent::Way w = now.sent.at(now.reading.t.tick);
    if (w.given & Sent::kTilt) return w.tilt;
  }
  double deg = 0;
  if (now.sent.held(1, &deg)) return deg;
  engine::Joints j;
  return engine::posture_joints(now.asked.now().posture, &j) ? (double)j.a[engine::kTilt] : 0;
}

bool Kilo::rest_held(uint64_t now_us) const {
  if (!now.sensed.board_rest || now.owner.walking() || now.owner.playing()) return false;
  const Asked& a = now.asked.now();
  if (a.source == KILO_POSTURE_SOURCE_GOAL) return a.posture == KILO_POSTURE_REST;
  const auto& n = body.numbers.loops.posture;
  double mm = 0;
  return now.sensed.range.echo((double)now_us / 1e6, n.floor_fresh_ms / 1000.0, &mm) && mm >= n.floor_min_mm &&
         mm <= n.floor_max_mm;
}

}  // namespace state
}  // namespace kilo
