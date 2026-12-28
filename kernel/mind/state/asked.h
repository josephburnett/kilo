// asked: the posture asked of Kilo's body (Kilo::now.asked), the mind's own half of his posture (what he is:
// state/sensed.h): the SET_POSTURE goal latched, and who asked the move or posture that put it there; without a
// goal, the end posture of a trick that ended DONE or STOPPED, or the REST the board's fall reflex laid him down
// in; nothing while a walk, a trick or the self-measurement moves him, or after a fall (spec enum posture_source).
//
// The Mind writes it (ask, on_event), the request path tells it who asked (asked_by) and which play ended
// (play_ended); nothing else keeps a copy.
#ifndef KILO_MIND_STATE_ASKED_H
#define KILO_MIND_STATE_ASKED_H
#include <stdint.h>
#include "intent/table.h"
#include "proto/kilo_protocol.h"
#include "state/owner.h"

namespace kilo {
namespace state {

struct Asked {
  uint8_t posture = kNoPosture;  // enum posture
  uint8_t flags = 0;             // posture_flags (a goal's)
  uint8_t source = KILO_POSTURE_SOURCE_NONE;
  uint8_t asker = kNobody;      // enum request_asker
  intent::Cmd cmd() const { return posture == kNoPosture ? intent::Cmd::None : intent::cmd_of_posture(posture); }
  // The posture he was last asked into (enum posture STAND, SIT, REST); a walk leaves him standing. 0: another one.
  uint8_t into() const {
    switch (posture) {
      case KILO_POSTURE_SIT:
      case KILO_POSTURE_REST: return posture;
      case KILO_POSTURE_STAND:
      case KILO_POSTURE_STANCE:
      case kNoPosture: return KILO_POSTURE_STAND;
      default: return 0;
    }
  }
  // Laid down: REST or LIMP.
  bool lying() const { return posture == KILO_POSTURE_REST || posture == KILO_POSTURE_LIMP; }
};

class Asking {
 public:
  // What is asked now (goal: the SET_POSTURE goal latched, posture and flags, or null; mind_moves: a walk, a
  // trick or the self-measurement moves him): before every TELEMETRY's estimate and whenever a reader needs it
  // current within a pass.
  void ask(const uint8_t* goal, bool mind_moves);
  // Every EVENT: FELL forgets what was asked, LYING (the reflex laid him down) is REST.
  void on_event(const kilo_event_t& e);
  // The request path: who asked the move or posture accepted last (enum request_asker).
  void asked_by(uint8_t asker) { asker_ = asker; }
  // The request path: a play ended; done: DONE or STOPPED, in its end posture `end` (enum posture).
  void play_ended(bool done, uint8_t end, uint8_t asker);

  const Asked& now() const { return asked_; }

 private:
  Asked asked_;
  Asked left_;  // without a goal: what the body was left in (a play's end, the reflex's REST)
  uint8_t asker_ = kNobody;
};

}  // namespace state
}  // namespace kilo

#endif
