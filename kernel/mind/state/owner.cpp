#include "state/owner.h"
#include "state/want.h"
#include "util/fmt.h"

namespace kilo {
namespace state {

void arbiter(const Body&, const Turn& turn, const Reading& reading, const kilo_now_want_t& want, Owner* o) {
  const kilo_rec_turn_t& r = turn.r;
  switch (r.event) {
    case KILO_TURN_EVENT_ASKED: o->ruling_ = o->judge(turn, reading); break;
    case KILO_TURN_EVENT_GIVEN: o->given(turn); break;
    case KILO_TURN_EVENT_OVER:
      if (r.what == KILO_ACTIVITY_TRICK || r.what == KILO_ACTIVITY_IDLE_MOVE) {
        if (o->plays(r.id)) o->play_ = Owner::Play();
      } else if (o->holds(r.id)) {
        o->body_ = Owner::Has();
      }
      break;
    case KILO_TURN_EVENT_MODE: o->mode(r.what, turn.has(KILO_TURN_FLAGS_ON), r.asker); break;
    case KILO_TURN_EVENT_STEP: o->body_.still = turn.has(KILO_TURN_FLAGS_ON); break;
    case KILO_TURN_EVENT_LEAVING: o->body_.leaving = true; break;
    case KILO_TURN_EVENT_WISH:
      o->wish_.on = pending(want);
      o->wish_.kind = want.kind;
      o->wish_.asker = want.asker;
      format(o->wish_.name, sizeof o->wish_.name, "%s", turn.name);
      break;
    case KILO_TURN_EVENT_BOARD: o->board(reading, turn.has(KILO_TURN_FLAGS_ON)); break;
    default: break;
  }
}

void Owner::given(const Turn& turn) {
  const kilo_rec_turn_t& r = turn.r;
  if (person(r.asker) && !settles(r)) modes_ |= kStarted;  // a person moves him
  if (turn.has(KILO_TURN_FLAGS_NO_GRANT)) return;
  if (r.what == KILO_REQUEST_WHAT_PLAY) {
    play_ = Play();
    play_.id = r.id;
    play_.asker = r.asker;
    play_.small = turn.has(KILO_TURN_FLAGS_SMALL);
    format(play_.name, sizeof play_.name, "%s", turn.name);
    return;
  }
  const bool get_up = turn.has(KILO_TURN_FLAGS_GET_UP);
  const bool same = r.what == KILO_REQUEST_WHAT_WALK ? walking() : r.what == KILO_REQUEST_WHAT_POSTURE && posing();
  if (!same) {
    body_ = Has();
    body_.id = ++grants_;
    body_.what = r.what == KILO_REQUEST_WHAT_WALK      ? KILO_ACTIVITY_WALK
                 : r.what == KILO_REQUEST_WHAT_MEASURE ? KILO_ACTIVITY_MEASURE
                                                       : KILO_ACTIVITY_POSTURE_MOVE;
    body_.still = r.what == KILO_REQUEST_WHAT_POSTURE;  // it settles first
  }
  // the same walk changed, whoever changed it, or the same posture move going there now, by who ranks no lower
  if (!same || r.what == KILO_REQUEST_WHAT_WALK || rank(r.asker) >= rank(body_.asker)) body_.asker = r.asker;
  if (get_up) body_.what = KILO_ACTIVITY_GET_UP;
  body_.posture = r.posture;
  format(body_.name, sizeof body_.name, "%s", turn.name);
}

uint8_t Owner::mode_bit(uint8_t activity) {
  switch (activity) {
    case KILO_ACTIVITY_FLASH: return kFlash;
    case KILO_ACTIVITY_UPDATE: return kUpdate;
    case KILO_ACTIVITY_LAPTOP: return kLaptop;
    case KILO_ACTIVITY_FROZEN: return kFrozen;
    case KILO_ACTIVITY_BEHAVIOUR: return kBehaviour;
    case KILO_ACTIVITY_MAINTENANCE: return kMaintenance;
    default: return kAsleep;
  }
}

void Owner::mode(uint8_t activity, bool on, uint8_t asker) {
  const uint8_t bit = mode_bit(activity);
  modes_ = (uint8_t)(on ? modes_ | bit : modes_ & ~bit);
  if (bit == kBehaviour && on && person(asker)) modes_ |= kStarted;
}

void Owner::board(const Reading& r, bool connected) {
  board_ = 0;
  if (r.any() && board_moves(r.t)) board_ |= KILO_ACTIVITY_FLAGS_BOARD;
  if (!r.any() || !connected || servos_off(r.t)) board_ |= KILO_ACTIVITY_FLAGS_LIMP;
  if (r.any() && streams(r.t)) board_ |= KILO_ACTIVITY_FLAGS_STREAM;
}

int Owner::rank(uint8_t asker) {
  switch (asker) {
    case KILO_REQUEST_ASKER_IDLE:
    case KILO_REQUEST_ASKER_SLEEP: return 0;
    case KILO_REQUEST_ASKER_BEHAVIOUR:
    case KILO_REQUEST_ASKER_STARTLE:
    case KILO_REQUEST_ASKER_MIND: return 1;
    default: return 2;  // a person (a key, the laptop, the self-measurement he asked for) and the guard
  }
}

bool Owner::settles(const kilo_rec_turn_t& r) {
  if (r.what != KILO_REQUEST_WHAT_POSTURE || (r.flags & KILO_TURN_FLAGS_GET_UP)) return false;
  return r.posture == KILO_POSTURE_LIMP || (r.posture == KILO_POSTURE_REST && person(r.asker));
}

Ruling Owner::judge(const Turn& asked, const Reading& reading) const {
  const Ruling by = held(asked, reading);
  if (by.why != nullptr || !asked.has(KILO_TURN_FLAGS_GET_UP) || asked.r.asker != KILO_REQUEST_ASKER_MIND) return by;
  if (!started()) return {KILO_KEY_REASON_LEFT_LYING, "nobody has moved him since he was switched on: only a person gets him up"};
  if (asked.has(KILO_TURN_FLAGS_BY_HAND)) return {KILO_KEY_REASON_LEFT_LYING, "he was turned over by hand and has not fallen: only a person gets him up"};
  return by;
}

Ruling Owner::mode_refusal(const kilo_rec_turn_t& r) const {
  if (linkless()) return {KILO_KEY_REASON_HELD, words((modes_ & kFlash) != 0 ? KILO_ACTIVITY_FLASH : KILO_ACTIVITY_UPDATE)};
  if (!settles(r)) {
    if (maintenance()) return {KILO_KEY_REASON_MAINTENANCE, words(KILO_ACTIVITY_MAINTENANCE)};
    if (frozen() && !person(r.asker)) return {KILO_KEY_REASON_FROZEN, words(KILO_ACTIVITY_FROZEN)};
  }
  if (laptop() && r.asker != KILO_REQUEST_ASKER_LAPTOP && !maintenance())  // (maintenance lays him down whoever has him)
    return {KILO_KEY_REASON_LAPTOP, words(KILO_ACTIVITY_LAPTOP)};
  if (r.asker == KILO_REQUEST_ASKER_MIND && r.what == KILO_REQUEST_WHAT_POSTURE && r.posture == KILO_POSTURE_REST && (r.flags & KILO_TURN_FLAGS_CALIB))
    return {KILO_KEY_REASON_HELD, "the calibration pose: a hand may be on his legs"};
  return {};
}

Ruling Owner::held(const Turn& asked, const Reading& reading) const {
  const kilo_rec_turn_t& r = asked.r;
  const Ruling free;
  auto by = [](const char* why) { return Ruling{KILO_KEY_REASON_HELD, why}; };
  const bool posture = r.what == KILO_REQUEST_WHAT_POSTURE, get_up = posture && asked.has(KILO_TURN_FLAGS_GET_UP);
  // a step of the move that has him
  if (r.asker == KILO_REQUEST_ASKER_INTENT) return posing() ? free : by("it has the body no more");
  if (r.asker == KILO_REQUEST_ASKER_MEASURE && posture) return measuring() ? free : by("it has the body no more");
  if (const Ruling mode = mode_refusal(r); mode.why != nullptr) return mode;
  if (r.asker == KILO_REQUEST_ASKER_STARTLE) {
    if (asleep()) return by(words(KILO_ACTIVITY_ASLEEP));
    if (wish_.on || person(asker()) || asked.has(KILO_TURN_FLAGS_PROMISED)) return by("what a person asked for");
  }
  const bool limp = reading.limp(), calib = asked.has(KILO_TURN_FLAGS_CALIB);
  if (r.what == KILO_REQUEST_WHAT_PLAY || r.what == KILO_REQUEST_WHAT_WALK) {
    if (limp) return by("the servos are off: a posture first");
    if (calib) return by("he holds the calibration pose: a posture first");
  }
  // the board's own change (REST, where he lies in LIMP and before a restart, apart): not from there either
  if (posture && r.check == KILO_REQUEST_CHECK_UNCHECKED && r.posture != KILO_POSTURE_REST) {
    if (limp) return by("the servos are off: stand, sit or rest first");
    if (calib && r.posture != KILO_POSTURE_CALIB) return by("he holds the calibration pose: stand first");
  }
  if (playing() && (!posture || get_up)) return by("a trick is still playing: stop it first");
  const bool himself = get_up && r.asker == KILO_REQUEST_ASKER_MIND;
  if (mover() == KILO_ACTIVITY_IDLE) return himself && wish_.on ? by("a wish on its way (it asks the get-up itself)") : free;
  if (measuring()) return body_.leaving ? free : by("the self-measurement is running");
  if (himself) return by(words(mover()));
  // where he is on his way to already: the same wish
  if (posture && r.check == KILO_REQUEST_CHECK_PLANNED && posing_to(r.posture)) return free;
  return rank(r.asker) < rank(asker()) ? by(words(mover())) : free;
}

uint16_t Owner::flags() const {
  uint16_t f = board_;
  if (modes_ & kFlash) f |= KILO_ACTIVITY_FLAGS_FLASH;
  if (modes_ & kUpdate) f |= KILO_ACTIVITY_FLAGS_UPDATE;
  if (modes_ & kLaptop) f |= KILO_ACTIVITY_FLAGS_LAPTOP;
  if (random()) f |= KILO_ACTIVITY_FLAGS_BEHAVIOUR;
  if (modes_ & kAsleep) f |= KILO_ACTIVITY_FLAGS_ASLEEP;
  if (body_.id != 0) {
    f |= body_.what == KILO_ACTIVITY_POSTURE_MOVE && body_.still ? (uint16_t)KILO_ACTIVITY_FLAGS_POSTURE_CHECK
                                                                 : (uint16_t)(1u << (body_.what - 1));
  }
  if (play_.id != 0) f |= play_.small ? KILO_ACTIVITY_FLAGS_IDLE_MOVE : KILO_ACTIVITY_FLAGS_TRICK;
  if (wish_.on || (play_.id != 0 && person(play_.asker))) f |= KILO_ACTIVITY_FLAGS_KEY;
  return f;
}

uint8_t Owner::holder() const {
  if (maintenance()) return KILO_ACTIVITY_MAINTENANCE;  // for as long as it lasts: a reader finds its span by it
  const uint16_t f = flags();
  for (int b = 0; b < 16; b++) {
    // (frozen has no flag: it comes after whoever moves him, before the board by itself)
    if (frozen() && b + 1 == KILO_ACTIVITY_BOARD) return KILO_ACTIVITY_FROZEN;
    if (f & (1u << b)) return (uint8_t)(b + 1);  // enum activity: flag bit n is activity n + 1
  }
  return KILO_ACTIVITY_IDLE;
}

kilo_now_activity_t Owner::now() const {
  kilo_now_activity_t a;
  a.holder = holder();
  a.asker = moving_named() ? asker() : wish_.on ? wish_.asker : kNobody;
  a.flags = flags();
  return a;
}

const char* Owner::words(uint8_t holder) {
  switch (holder) {
    case KILO_ACTIVITY_FLASH: return "a body flash";
    case KILO_ACTIVITY_UPDATE: return "a kernel update";
    case KILO_ACTIVITY_LAPTOP: return "a laptop client holds the body";
    case KILO_ACTIVITY_MEASURE: return "the self-measurement";
    case KILO_ACTIVITY_GET_UP: return "the get-up";
    case KILO_ACTIVITY_POSTURE_MOVE: return "a posture move";
    case KILO_ACTIVITY_WALK: return "a walk";
    case KILO_ACTIVITY_TRICK: return "a trick";
    case KILO_ACTIVITY_IDLE_MOVE: return "one of the alive layer's small moves";
    case KILO_ACTIVITY_KEY: return "a remote key's action";
    case KILO_ACTIVITY_BEHAVIOUR: return "the behaviour runner";
    case KILO_ACTIVITY_BOARD: return "the body moving by itself (stream, fallen, calibration or boot)";
    case KILO_ACTIVITY_ASLEEP: return "light sleep";
    case KILO_ACTIVITY_LIMP: return "limp";
    case KILO_ACTIVITY_STREAM: return "a POSE stream";
    case KILO_ACTIVITY_POSTURE_CHECK: return "a posture move's checks";
    case KILO_ACTIVITY_FROZEN: return "frozen (C7)";
    case KILO_ACTIVITY_MAINTENANCE: return "maintenance";
    default: return "nobody";
  }
}

const char* Owner::card_busy() const {
  const uint16_t f = (uint16_t)(flags() & (kMoves | KILO_ACTIVITY_FLAGS_BOARD | KILO_ACTIVITY_FLAGS_FLASH |
                                           KILO_ACTIVITY_FLAGS_UPDATE));
  for (int b = 0; b < 16; b++)
    if (f & (1u << b)) return words((uint8_t)(b + 1));
  return nullptr;
}

const char* Owner::change_refusal() const {
  switch (mover()) {
    case KILO_ACTIVITY_MEASURE: return "the self-measurement is running (any key stops it)";
    case KILO_ACTIVITY_GET_UP: return "the get-up is under way";
    case KILO_ACTIVITY_POSTURE_MOVE: return "a posture move is under way";
    case KILO_ACTIVITY_WALK: return "a walk is running: stop it first";
    case KILO_ACTIVITY_TRICK:
    case KILO_ACTIVITY_IDLE_MOVE: return "a trick is playing";
    default: break;
  }
  if (wish_.on) return "a remote key's action is under way";
  if (random()) return "the behaviour runner is on (B6 stops it)";
  return nullptr;
}

const char* Owner::guard_not_now() const {
  if (modes_ & kLaptop) return "laptop";
  if (linkless()) return "paused";
  if (maintenance()) return "maintenance";
  if (frozen()) return "frozen";
  if (asleep()) return "asleep";
  if (measuring()) return "measuring";
  if (trick()) return "trick";
  return nullptr;
}

}  // namespace state
}  // namespace kilo
