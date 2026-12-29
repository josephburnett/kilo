// owner: who has the body now (Kilo::now.owner), made by the stage arbiter (protocol/streams.toml) of what it is told
// (Turn, recorded as TURN), one thing at a time: a move is asked for, one began, one is over, a mode came or went, the
// wish changed (WANT), the board says otherwise (TELEMETRY). The request path tells it (request/request.h) and nobody
// else. It is a function of those alone, in their order: a recording has them all, so the laptop can run it over one
// (kernel/host/core/replay.h). Nobody works it out from what another part does; everybody who wants to know reads it
// here.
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
//              started: a person has moved him since he was switched on, or has switched the random mode on. Until
//              then he is limp and the get-up he starts alone is refused; from then on nothing takes it back.
//   the board  what TELEMETRY says of it: moving him by itself, limp, streaming. Readings, nobody's grant.
//   the wish   a key's or the laptop's, on its way (state/want.h): the move that comes next.
//
// What is asked is judged against who has him (ruling(), of the last ASKED):
//   - a step of the move that has him (a posture move's play, the self-measurement's posture) goes;
//   - a flash or an update refuses everybody (HELD), the laptop's side holding the body everybody else (LAPTOP);
//   - maintenance refuses everybody (MAINTENANCE), frozen everybody who does not ask as a person (FROZEN), but for
//     what lays him down: a person's REST, LIMP, the REST before a restart;
//   - out of LIMP and the calibration pose only a posture leads: the board takes no pose there;
//   - a trick playing is never cut short by a start: a play, a walk and the get-up are refused (HELD); a posture may
//     be asked over it (the request path has it wait for the trick's end);
//   - his own way down when his motion sensor has failed (Asker::Mind's REST) is refused like anybody's by a laptop that
//     holds him and by frozen: a person is at him and has said so; and in the calibration pose, where he never balances and
//     a hand may be on his legs; it is asked again as that is over (mind.cpp blind_step);
//   - otherwise rank decides (rank(): a person and the guard, then the behaviour's tree, then the alive layer and light
//     sleep): equal or higher takes the body, lower is refused (HELD). A startle ranks as the tree does, but gives way
//     to all a person asked, on its way or playing. The get-up he starts by himself takes it from nobody, nor before a
//     wish on its way, nor before he is started, nor where he has not fallen but was turned over by hand (LEFT_LYING both).
// So who may act does not hang on who asks first in a pass.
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
#include "state/reading.h"

namespace kilo {
namespace state {

struct Body;

constexpr uint8_t kNobody = 255;    // an asker: none
constexpr uint8_t kNoPosture = 255;  // enum posture: none

// What the arbiter is told, as it is recorded (TURN), and the text with it: what is asked for or began ("trot").
struct Turn {
  kilo_rec_turn_t r = {KILO_TURN_EVENT_WISH, 0, kNobody, KILO_REQUEST_CHECK_PLANNED, kNoPosture, 0, 0};
  const char* name = "";
  bool has(uint8_t flag) const { return (r.flags & flag) != 0; }
};

// May it move him: null why, or the reason (enum key_reason) and the words.
struct Ruling {
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* why = nullptr;
};

class Owner {
 public:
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
  // What has him besides a play (a walk's, a posture move's, the self-measurement's: request::Answer::id); 0: nothing.
  uint32_t grant() const { return body_.id; }
  // The grant or the play is still on.
  bool holds(uint32_t grant) const { return grant != 0 && body_.id == grant; }
  uint32_t play() const { return play_.id; }  // the player's number for what plays; 0: nothing
  bool plays(uint32_t play) const { return play != 0 && play_.id == play; }
  // A trick a person asked for is on its way or plays: the behaviour's tree holds off, and goes on after it.
  bool asked_trick() const {
    return coming(KILO_WANT_KIND_TRICK) || (play_.id != 0 && person(play_.asker));
  }
  // A wish of this kind (enum want_kind) is on its way.
  bool coming(uint8_t kind) const { return wish_.on && wish_.kind == kind; }
  // Who asked the move (enum request_asker; kNobody).
  uint8_t asker() const { return body_.id != 0 ? body_.asker : play_.id != 0 ? play_.asker : kNobody; }
  uint8_t play_asker() const { return play_.asker; }
  const char* play_name() const { return play_.name; }
  bool leaving() const { return body_.leaving; }                 // the self-measurement at its end
  bool settling() const { return posing() && body_.still; }  // a posture move between its steps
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
  bool on(uint8_t activity) const { return (modes_ & mode_bit(activity)) != 0; }  // a mode, by its enum activity
  bool started() const { return (modes_ & kStarted) != 0; }

  // ---- the board ---------------------------------------------------------------------------------------
  bool board_moving() const { return (board_ & KILO_ACTIVITY_FLAGS_BOARD) != 0; }
  bool streaming() const { return (board_ & KILO_ACTIVITY_FLAGS_STREAM) != 0; }
  bool limp() const { return (board_ & KILO_ACTIVITY_FLAGS_LIMP) != 0; }

  // ---- what is asked ------------------------------------------------------------------------------------
  // The last ASKED's.
  const Ruling& ruling() const { return ruling_; }
  // Why who has him now refuses it (a Turn ASKED), or null: what the arbiter would say of it.
  Ruling judge(const Turn& asked, const Reading& reading) const;
  // What of that is refused whatever moves him: by a mode (a flash, an update, maintenance, frozen, the laptop's side), and
  // his own way down out of the calibration pose.
  Ruling mode_refusal(const kilo_rec_turn_t& asked) const;
  // Whether what is asked lays him down and no more: what goes in maintenance, and while he is frozen.
  static bool settles(const kilo_rec_turn_t& asked);
  // Who gives way to whom: equal or higher takes the body.
  static int rank(uint8_t asker);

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
  const char* name() const { return moving_named() ? mover_name() : wish_.on ? wish_.name : ""; }

 private:
  friend void arbiter(const Body&, const Turn&, const Reading&, const kilo_now_want_t&, Owner*);  // the only writer

  static constexpr uint16_t kMoves = KILO_ACTIVITY_FLAGS_MEASURE | KILO_ACTIVITY_FLAGS_GET_UP |
                                     KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_WALK |
                                     KILO_ACTIVITY_FLAGS_TRICK | KILO_ACTIVITY_FLAGS_IDLE_MOVE | KILO_ACTIVITY_FLAGS_KEY;
  static constexpr uint16_t kPosture = KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_POSTURE_CHECK;
  bool moving_named() const { return body_.id != 0 || play_.id != 0; }

  struct Has {  // the self-measurement, a posture move or the get-up, a walk
    uint32_t id = 0;  // the grant's number; 0: none
    uint8_t what = KILO_ACTIVITY_IDLE;
    uint8_t asker = kNobody;
    uint8_t posture = kNoPosture;  // a posture move: where to (enum posture)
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
  struct Wish {  // the wish on its way
    bool on = false;
    uint8_t kind = KILO_WANT_KIND_NONE, asker = kNobody;
    char name[24] = {};
  };
  static constexpr uint8_t kFlash = 1, kUpdate = 2, kLaptop = 4, kFrozen = 8, kBehaviour = 16, kAsleep = 32,
                           kMaintenance = 64, kStarted = 128;

  static uint8_t mode_bit(uint8_t activity);
  Ruling held(const Turn& asked, const Reading& reading) const;  // judge(), but for who has moved him
  void given(const Turn& turn);
  void mode(uint8_t activity, bool on, uint8_t asker);
  void board(const Reading& reading, bool connected);

  Has body_;
  Play play_;
  Wish wish_;
  Ruling ruling_;
  uint32_t grants_ = 0;  // the last grant's number
  uint8_t modes_ = 0;
  uint16_t board_ = KILO_ACTIVITY_FLAGS_LIMP;  // no TELEMETRY yet
};

// The stage. reading: the last. want: the wish now. owner: who had him.
void arbiter(const Body& body, const Turn& turn, const Reading& reading, const kilo_now_want_t& want, Owner* owner);

}  // namespace state
}  // namespace kilo

#endif
