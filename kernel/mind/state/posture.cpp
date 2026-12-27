#include "state/posture.h"
#include "util/mem.h"

namespace kilo {
namespace state {

bool Posture::ask(const uint8_t* goal, bool mind_moves) {
  if (goal != nullptr) {
    left_ = Asked();  // (a later play's end, or the reflex's REST, sets it again)
    asked_ = {goal[0], goal[1], (uint8_t)KILO_POSTURE_SOURCE_GOAL, asker_};
  } else if (mind_moves) {
    left_ = Asked();
    asked_ = Asked();
  } else {
    asked_ = left_;
  }
  rec_.posture = asked_.posture;
  rec_.flags = asked_.flags;
  rec_.asked = (uint8_t)asked_.cmd();
  rec_.source = asked_.source;
  rec_.asker = asked_.asker;
  return changed();
}

bool Posture::on_telemetry(uint64_t at_us, const kilo_telemetry_t& t, const perception::Stillness& still) {
  constexpr uint16_t kFloorMinMm = KILO_LOOP_POSTURE_FLOOR_MIN_MM, kFloorMaxMm = KILO_LOOP_POSTURE_FLOOR_MAX_MM;
  reflex_ = t.mode == KILO_MODE_FALLEN;
  board_rest_ = t.mode == KILO_MODE_IDLE && (t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) &&
                !(t.flags & KILO_TELEMETRY_FLAGS_STREAM) && t.support == 0;
  if (t.dist_mm >= kFloorMinMm && t.dist_mm <= kFloorMaxMm) {
    floor_seen_ = true;
    floor_us_ = at_us;
  }
  intent::Sample s = {at_us, t.pitch, t.roll, still.for_us(perception::Still::Rest, at_us), t.mode, asked_.cmd()};
  intent::State before = est_.state();
  if (est_.feed(s) || !recorded_once_) {
    const intent::Estimate& e = est_.estimate();
    rec_.state = (uint8_t)e.state;
    rec_.before = (uint8_t)before;
    rec_.confidence = e.confidence;
    rec_.pitch = t.pitch;
    rec_.roll = t.roll;
  }
  rec_.resting = (uint8_t)est_.resting();
  rec_.down = down() ? 1 : 0;
  rec_.reflex = reflex_ ? 1 : 0;
  return changed();
}

bool Posture::rest_held(uint64_t now_us) const {
  constexpr uint64_t kFloorFreshUs = KILO_LOOP_POSTURE_FLOOR_FRESH_MS * 1000u;
  if (!board_rest_) return false;
  if (asked_.source == KILO_POSTURE_SOURCE_GOAL) return asked_.posture == KILO_POSTURE_REST;
  return floor_seen_ && now_us - floor_us_ < kFloorFreshUs;
}

void Posture::on_event(const kilo_event_t& e) {
  if (e.code == KILO_EVENT_FELL) left_ = Asked();
  else if (e.code == KILO_EVENT_LYING)  // the body's fall reflex lays him down (REST), then LIMP
    left_ = {(uint8_t)KILO_POSTURE_REST, 0, (uint8_t)KILO_POSTURE_SOURCE_REFLEX, kNoAsker};
}

void Posture::play_ended(bool done, uint8_t end, uint8_t asker) {
  left_ = done ? Asked{end, 0, (uint8_t)KILO_POSTURE_SOURCE_PLAY_END, asker} : Asked();
}

bool Posture::changed() const {
  if (!recorded_once_) return true;
  // what changes only with the estimate's state (its confidence then, the reading) is compared with it
  return rec_.state != last_.state || rec_.resting != last_.resting || rec_.down != last_.down ||
         rec_.reflex != last_.reflex || rec_.posture != last_.posture || rec_.flags != last_.flags ||
         rec_.asked != last_.asked || rec_.source != last_.source || rec_.asker != last_.asker;
}

bool Posture::down() const {
  if (reflex_) return true;
  intent::State s = est_.state();
  return intent::fallen(s) || (s == intent::State::Moving && intent::fallen(est_.resting()));
}

bool Posture::upright() const {
  intent::State s = est_.state();
  return s == intent::State::Standing || s == intent::State::Sitting || s == intent::State::Resting;
}

bool Posture::standing(View v) const {
  if (v == View::Is) return est_.state() == intent::State::Standing;
  return asked_.posture == KILO_POSTURE_STAND || asked_.posture == KILO_POSTURE_STANCE;
}

bool Posture::sitting(View v) const {
  return v == View::Is ? est_.state() == intent::State::Sitting : asked_.posture == KILO_POSTURE_SIT;
}

bool Posture::resting(View v) const {
  return v == View::Is ? est_.state() == intent::State::Resting : asked_.posture == KILO_POSTURE_REST;
}

bool Posture::lying(View v) const {
  if (v == View::Is) return resting(View::Is) || down();
  return asked_.posture == KILO_POSTURE_REST || asked_.posture == KILO_POSTURE_LIMP;
}

uint8_t Posture::where() const {
  switch (est_.state()) {
    case intent::State::Standing: return KILO_POSTURE_STAND;
    case intent::State::Sitting: return KILO_POSTURE_SIT;
    case intent::State::Resting: return KILO_POSTURE_REST;
    default: return 0;
  }
}

const char* Posture::down_words() const {
  if (!down()) return nullptr;
  switch (est_.state()) {
    case intent::State::OnBack: return "he is on his back";
    case intent::State::OnLeftSide: return "he lies on his left side";
    case intent::State::OnRightSide: return "he lies on his right side";
    case intent::State::OnEnd: return "he is on his end (nose or tail down)";
    default: return reflex_ ? "his fall reflex holds him" : "he is moving after a fall";
  }
}

}  // namespace state
}  // namespace kilo
