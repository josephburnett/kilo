#include "state/asked.h"

namespace kilo {
namespace state {

void Asking::ask(const uint8_t* goal, bool mind_moves) {
  if (goal != nullptr) {
    left_ = Asked();  // (a later play's end, or the reflex's REST, sets it again)
    asked_ = {goal[0], goal[1], (uint8_t)KILO_POSTURE_SOURCE_GOAL, asker_};
  } else if (mind_moves) {
    left_ = Asked();
    asked_ = Asked();
  } else {
    asked_ = left_;
  }
}

void Asking::on_event(const kilo_event_t& e) {
  if (e.code == KILO_EVENT_FELL) left_ = Asked();
  else if (e.code == KILO_EVENT_LYING)  // the body's fall reflex lays him down (REST), then LIMP
    left_ = {(uint8_t)KILO_POSTURE_REST, 0, (uint8_t)KILO_POSTURE_SOURCE_REFLEX, kNoAsker};
}

void Asking::play_ended(bool done, uint8_t end, uint8_t asker) {
  left_ = done ? Asked{end, 0, (uint8_t)KILO_POSTURE_SOURCE_PLAY_END, asker} : Asked();
}

}  // namespace state
}  // namespace kilo
