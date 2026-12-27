#include "state/owner.h"

namespace kilo {
namespace state {

bool Owner::board_moves(uint8_t mode) {
  return mode == KILO_MODE_STREAM || mode == KILO_MODE_FALLEN || mode == KILO_MODE_CALIB || mode == KILO_MODE_BOOT;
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
  if (want_.pending() || (play_.id != 0 && person(play_.asker))) f |= KILO_ACTIVITY_FLAGS_KEY;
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
  a.asker = moving_named() ? asker() : want_.pending() ? want_.now().asker : kNobody;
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
  if (want_.pending()) return "a remote key's action is under way";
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
