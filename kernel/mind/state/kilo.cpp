#include "state/kilo.h"
#include "engine/posture.h"
#include "link/consts.h"
#include "util/dmath.h"

namespace kilo {
namespace state {

namespace {
Around nothing;  // (all 0: no room in the image)
}
const Around& kNothingAround = nothing;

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

bool moment_now(const Asked& asked, const Reading& reading, const Sent* sent, Moment* out) {
  if (!engine::posture_moment(asked.posture, out)) return false;
  if (sent != nullptr && reading.any()) {
    const Sent::Own own = sent->at(reading.t.tick);
    for (int k = 0; k < Sent::kHead; k++)
      if (own.given >> k & 1) out->joint[k] = (int16_t)d_iround(to_a16(own.head[k]));
  }
  const PitchRoll<int32_t> at = attitude_of(reading.t);
  if (reading.any() && !reading.failed()) out->at[kRoll] = (int16_t)at.roll, out->at[kPitch] = (int16_t)at.pitch;
  return true;
}

uint8_t posture_at(const Now& now) {
  const uint8_t is = now.sensed.where();
  return is != 0 ? is : now.asked.now().into();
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

Lying Kilo::lying(uint64_t now_us, bool heard) const {
  const Owner& o = now.owner;
  const Asked& asked = now.asked.now();
  const bool rests = rest_held(now_us);
  Lying l;
  l.limp = now.reading.any() && servos_off(now.reading.t);
  l.laid_down = o.limp() || (asked.lying() && !o.walking());
  l.up = !l.laid_down && !now.sensed.down() && !now.sensed.board_says.down &&
         (asked.source != KILO_POSTURE_SOURCE_NONE || !now.sensed.board_rest);
  // (whatever the board already says of him: a reading of REST or LIMP may come while his play still goes)
  l.how = o.change_refusal() != nullptr ? KILO_LIES_NO
          : heard                       ? (o.limp() || rests ? KILO_LIES_YES : KILO_LIES_NO)
          : !now.reading.any()          ? KILO_LIES_NOT_HEARD
          : now.lay && (asked.source == KILO_POSTURE_SOURCE_NONE || asked.lying()) ? KILO_LIES_LOST_LYING  // (nobody asked him up since)
                                        : KILO_LIES_LOST_UP;
  if (o.limp() || rests || o.mover() != KILO_ACTIVITY_IDLE || now.want.pending() || asked.posture == KILO_POSTURE_LIMP) return l;
  if (now.want.step() == KILO_WANT_STEP_CLEARED) l.why = KILO_KEY_REASON_STOPPED;  // (A7 stopped him on his way down: remote.h)
  else if (now.sensed.down()) l.why = KILO_KEY_REASON_FALLEN;
  else if (!asked.lying()) {  // (else the board's reading of it is on its way)
    l.why = now.want.step() == KILO_WANT_STEP_REFUSED ? now.want.now().reason : (uint8_t)KILO_KEY_REASON_NONE;
    if (l.why == KILO_KEY_REASON_NONE) l.why = KILO_KEY_REASON_OTHER;
  }
  return l;
}

}  // namespace state
}  // namespace kilo
