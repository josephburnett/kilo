// owner: who has the body now (Kilo::now.owner), written by the request path alone (request/request.h, the
// arbiter): it grants the body as a move is asked for, and takes it back as the owner says it has ended. Nobody
// works it out from what another part does; everybody who wants to know reads it here.
//
//   the move   one owner at a time: the self-measurement, the get-up, a posture move, a walk, or a trick (one of
//              the alive layer's small moves is the same, marked small). A posture move, the get-up included,
//              plays its steps in the trick player: that play is its own and goes with it. A posture move dropped
//              while its play still brings him down leaves the play the owner until he is down.
//   the modes  what decides who may ask at all, each on until the part that is it says it is over: a body flash,
//              a kernel update, a laptop holding the body, frozen (C7), maintenance, the behaviour runner, light
//              sleep.
//                frozen       C7: he holds still until B6 or A7. Nothing moves him by itself: the guard, the get-up
//                             he starts alone, the behaviour and the idle moves are refused; only what lays him
//                             down (settles()) goes.
//                maintenance  the laptop's, while he is charged or worked on, until the laptop ends it or a restart:
//                             everybody is refused, a person too; only what lays him down goes.
//              Neither has a flag (activity_flags): the holder alone tells them.
//              From the start, and again from the end of maintenance, he is left lying: until a person's request has
//              moved him, or a person has switched the random mode on, the get-up he starts alone is refused.
//   the board  what TELEMETRY says of it: moving him by itself, limp, streaming. Readings, nobody's grant.
//   the wish   a key's or the laptop's, on its way (state/want.h): the move that comes next.
//
// now() is the ACTIVITY record of it (spec now_activity, enum activity): the holder is the first of flags.
// The questions the rest of the mind asks of it are here, each once:
//   change_refusal()  a board flash, a kernel update: refused while a move has him
//   card_busy()       the card saver's: no card call from the loop while he moves
//   sleep_busy()      light sleep: no idle count while something has him
//   alive_waits()     the alive layer waits while a posture move, the get-up, a walk or a wish has him
//   idle_busy()       the alive layer's Standing mode: nothing asked of him
//   guard_not_now()   the distance guard does not act
#ifndef KILO_MIND_STATE_OWNER_H
#define KILO_MIND_STATE_OWNER_H
#include <stdint.h>
#include "proto/kilo_protocol.h"
#include "state/want.h"

namespace kilo {
namespace request {
class Requests;
}
namespace state {

constexpr uint8_t kNobody = 255;  // an asker: none

class Owner {
 public:
  explicit Owner(const Want& want) : want_(want) {}
  Owner(const Owner&) = delete;
  Owner& operator=(const Owner&) = delete;

  // ---- the move ----------------------------------------------------------------------------------------
  // Who has him to move him (enum activity: MEASURE, GET_UP, POSTURE_MOVE, WALK, TRICK, IDLE_MOVE; IDLE: nobody).
  uint8_t mover() const {
    return body_.id != 0 ? body_.what
           : play_.id == 0 ? (uint8_t)KILO_ACTIVITY_IDLE
           : play_.small ? (uint8_t)KILO_ACTIVITY_IDLE_MOVE
                         : (uint8_t)KILO_ACTIVITY_TRICK;
  }
  bool measuring() const { return body_.id != 0 && body_.what == KILO_ACTIVITY_MEASURE; }
  bool getting_up() const { return body_.id != 0 && body_.what == KILO_ACTIVITY_GET_UP; }
  bool walking() const { return body_.id != 0 && body_.what == KILO_ACTIVITY_WALK; }
  // A posture move, the get-up included, whether it moves him now or lets him settle between its steps.
  bool posing() const { return getting_up() || (body_.id != 0 && body_.what == KILO_ACTIVITY_POSTURE_MOVE); }
  // ... to this posture (enum posture).
  bool posing_to(uint8_t posture) const { return posing() && body_.posture == posture; }
  // A trick plays, whoever it is of (a step of a posture move, a small move, a landing).
  bool playing() const { return play_.id != 0; }
  bool trick() const { return play_.id != 0 && !play_.small; }  // ... not a small move
  bool small_move() const { return play_.id != 0 && play_.small; }
  // The grant (a walk's, a posture move's, the self-measurement's: request::Answer::id) or the play is still on.
  bool holds(uint32_t grant) const { return grant != 0 && body_.id == grant; }
  bool plays(uint32_t play) const { return play != 0 && play_.id == play; }
  // A trick a person asked for is on its way or plays: the behaviour's tree holds off, and goes on after it.
  bool asked_trick() const {
    return (want_.pending() && want_.kind() == KILO_WANT_KIND_TRICK) || (play_.id != 0 && person(play_.asker));
  }
  // Who asked the move (enum request_asker; kNobody).
  uint8_t asker() const { return body_.id != 0 ? body_.asker : play_.id != 0 ? play_.asker : kNobody; }
  const char* mover_name() const { return body_.id != 0 ? body_.name : play_.id != 0 ? play_.name : ""; }
  static bool person(uint8_t asker) { return asker == KILO_REQUEST_ASKER_KEY || asker == KILO_REQUEST_ASKER_LAPTOP; }

  // ---- the modes ---------------------------------------------------------------------------------------
  // The laptop's side has the body: a client's hold, a body flash, a kernel update.
  bool laptop() const { return (modes_ & (kFlash | kUpdate | kLaptop)) != 0; }
  bool linkless() const { return (modes_ & (kFlash | kUpdate)) != 0; }
  bool behaviour() const { return (modes_ & kBehaviour) != 0; }
  bool random() const { return behaviour() && !laptop() && !maintenance(); }  // the behaviour runner runs and is not held off
  bool frozen() const { return (modes_ & kFrozen) != 0; }
  bool asleep() const { return (modes_ & kAsleep) != 0; }
  bool maintenance() const { return (modes_ & kMaintenance) != 0; }
  bool left_lying() const { return (modes_ & kLeftLying) != 0; }

  // ---- the board ---------------------------------------------------------------------------------------
  // The modes of the board's that move him by themselves: a POSE stream, the fall reflex, the calibration, its boot.
  static bool board_moves(uint8_t mode);
  bool board_moving() const { return (board_ & KILO_ACTIVITY_FLAGS_BOARD) != 0; }
  bool streaming() const { return (board_ & KILO_ACTIVITY_FLAGS_STREAM) != 0; }
  bool limp() const { return (board_ & KILO_ACTIVITY_FLAGS_LIMP) != 0; }

  // ---- the gates ---------------------------------------------------------------------------------------
  uint16_t flags() const;
  uint8_t holder() const;
  bool has(uint16_t f) const { return (flags() & f) != 0; }
  // The words for one holder ("a walk", "the get-up").
  static const char* words(uint8_t holder);
  // Why the board's flash or the mind's kernel must not change now, or null: a
  // move or a wish has him, or the behaviour runner runs.
  const char* change_refusal() const;
  // Words or null; not between a posture move's steps, when nothing moves.
  const char* card_busy() const;
  bool sleep_busy() const { return has(kMoves | KILO_ACTIVITY_FLAGS_BEHAVIOUR); }
  bool alive_waits() const {
    return has(kPosture | KILO_ACTIVITY_FLAGS_GET_UP | KILO_ACTIVITY_FLAGS_WALK | KILO_ACTIVITY_FLAGS_KEY);
  }
  bool idle_busy() const {
    return has((kMoves & ~KILO_ACTIVITY_FLAGS_IDLE_MOVE) | kPosture | KILO_ACTIVITY_FLAGS_LAPTOP | KILO_ACTIVITY_FLAGS_FLASH |
               KILO_ACTIVITY_FLAGS_UPDATE | KILO_ACTIVITY_FLAGS_BEHAVIOUR | KILO_ACTIVITY_FLAGS_LIMP) ||
           frozen() || maintenance();
  }
  // "laptop", "paused", "maintenance", "frozen", "asleep", "measuring", "trick" (not a small move); null: it may.
  const char* guard_not_now() const;

  // The record of it now (spec now_activity; name: its text).
  kilo_now_activity_t now() const;
  const char* name() const { return moving_named() ? mover_name() : want_.pending() ? want_.name() : ""; }

 private:
  friend class request::Requests;  // the arbiter: the only writer

  static constexpr uint16_t kMoves = KILO_ACTIVITY_FLAGS_MEASURE | KILO_ACTIVITY_FLAGS_GET_UP |
                                     KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_WALK |
                                     KILO_ACTIVITY_FLAGS_TRICK | KILO_ACTIVITY_FLAGS_IDLE_MOVE | KILO_ACTIVITY_FLAGS_KEY;
  static constexpr uint16_t kPosture = KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_POSTURE_CHECK;
  bool moving_named() const { return body_.id != 0 || play_.id != 0; }

  struct Body {  // the self-measurement, a posture move or the get-up, a walk
    uint32_t id = 0;  // the grant's number; 0: none
    uint8_t what = KILO_ACTIVITY_IDLE;
    uint8_t asker = kNobody;
    uint8_t posture = 255;  // a posture move: where to (enum posture)
    bool still = false;     // a posture move between its steps: nothing moves, the estimate settles
    bool leaving = false;   // the self-measurement at its end: whoever asks next may have him
    char name[24] = {};
  };
  struct Play {  // what the trick player plays
    uint32_t id = 0;  // the player's number for it; 0: none
    uint8_t asker = kNobody;
    bool small = false;  // one of the alive layer's small moves
    char name[24] = {};
  };
  static constexpr uint8_t kFlash = 1, kUpdate = 2, kLaptop = 4, kFrozen = 8, kBehaviour = 16, kAsleep = 32,
                           kMaintenance = 64, kLeftLying = 128;

  const Want& want_;
  Body body_;
  Play play_;
  uint8_t modes_ = kLeftLying;
  uint16_t board_ = KILO_ACTIVITY_FLAGS_LIMP;  // no TELEMETRY yet
};

}  // namespace state
}  // namespace kilo

#endif
