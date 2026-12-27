#include "state/sensed.h"
#include "link/consts.h"
#include "state/kilo.h"

namespace kilo {
namespace state {

void state_estimate(const Body&, const Reading& r, const Prior& prior, Sensed* s) {
  const kilo_telemetry_t& t = r.t;
  s->still.on_telemetry(r.at_us, t);

  // the beam's tilt below level: the head held down, plus the body nose down
  const double down = from_a16((double)t.pitch - (double)prior.head_tilt);
  s->floor_mm = prior.lying ? -1 : s->range.floor_from(down);
  s->range.feed((double)r.at_us / 1e6, t.dist_mm, (t.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0, s->floor_mm,
                (double)prior.ahead_mm / 16);

  s->reflex = t.mode == KILO_MODE_FALLEN;
  s->board_rest = t.mode == KILO_MODE_IDLE && (t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) &&
                  !(t.flags & KILO_TELEMETRY_FLAGS_STREAM) && t.support == 0;
  const intent::State before = s->is();
  const bool first = !s->estimator.started();
  if (s->estimator.feed({r.at_us, t.pitch, t.roll, s->still.for_us(perception::Still::Rest, r.at_us), t.mode,
                         (intent::Cmd)prior.asked}) ||
      first)
    s->turn = {before, s->estimator.estimate().confidence, t.pitch, t.roll};
}

bool Sensed::down() const {
  if (reflex) return true;
  return intent::fallen(is()) || (is() == intent::State::Moving && intent::fallen(estimator.resting()));
}

bool Sensed::upright() const {
  return is() == intent::State::Standing || is() == intent::State::Sitting || is() == intent::State::Resting;
}

uint8_t Sensed::where() const {
  switch (is()) {
    case intent::State::Standing: return KILO_POSTURE_STAND;
    case intent::State::Sitting: return KILO_POSTURE_SIT;
    case intent::State::Resting: return KILO_POSTURE_REST;
    default: return 0;
  }
}

const char* Sensed::down_words() const {
  if (!down()) return nullptr;
  switch (is()) {
    case intent::State::OnBack: return "he is on his back";
    case intent::State::OnLeftSide: return "he lies on his left side";
    case intent::State::OnRightSide: return "he lies on his right side";
    case intent::State::OnEnd: return "he is on his end (nose or tail down)";
    default: return reflex ? "his fall reflex holds him" : "he is moving after a fall";
  }
}

}  // namespace state
}  // namespace kilo
