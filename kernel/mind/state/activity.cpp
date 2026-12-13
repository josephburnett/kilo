#include "state/activity.h"
#include "util/fmt.h"
#include "util/str.h"

namespace kilo {
namespace state {

bool Activity::board_moves(uint8_t mode) {
  return mode == KILO_MODE_STREAM || mode == KILO_MODE_FALLEN || mode == KILO_MODE_CALIB || mode == KILO_MODE_BOOT;
}

bool Activity::update(const Parts& p) {
  uint16_t f = 0;
  auto set = [&f](bool on, uint16_t bit) {
    if (on) f |= bit;
  };
  set(p.flash, KILO_ACTIVITY_FLAGS_FLASH);
  set(p.update, KILO_ACTIVITY_FLAGS_UPDATE);
  set(p.laptop, KILO_ACTIVITY_FLAGS_LAPTOP);
  set(p.measure, KILO_ACTIVITY_FLAGS_MEASURE);
  set(p.get_up, KILO_ACTIVITY_FLAGS_GET_UP);
  set(p.posture_move && !p.get_up, KILO_ACTIVITY_FLAGS_POSTURE_MOVE);
  set(p.posture_check && !p.get_up, KILO_ACTIVITY_FLAGS_POSTURE_CHECK);
  set(p.walk, KILO_ACTIVITY_FLAGS_WALK);
  set(p.trick, KILO_ACTIVITY_FLAGS_TRICK);
  set(p.idle_move, KILO_ACTIVITY_FLAGS_IDLE_MOVE);
  set(p.key, KILO_ACTIVITY_FLAGS_KEY);
  set(p.behaviour, KILO_ACTIVITY_FLAGS_BEHAVIOUR);
  set(p.has_telemetry && board_moves(p.mode), KILO_ACTIVITY_FLAGS_BOARD);
  set(p.asleep, KILO_ACTIVITY_FLAGS_ASLEEP);
  set(!p.has_telemetry || !p.connected || p.mode == KILO_MODE_LIMP ||
          !(p.tflags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED),
      KILO_ACTIVITY_FLAGS_LIMP);
  set(p.has_telemetry && ((p.tflags & KILO_TELEMETRY_FLAGS_STREAM) || p.mode == KILO_MODE_STREAM),
      KILO_ACTIVITY_FLAGS_STREAM);
  rec_.flags = f;
  rec_.holder = KILO_ACTIVITY_IDLE;
  for (int b = 0; b < 16; b++)
    if (f & (1u << b)) {
      rec_.holder = (uint8_t)(b + 1);  // enum activity: flag bit n is activity n + 1
      break;
    }
  bool moving = has(kMoves | kPosture);
  rec_.asker = moving ? p.asker : (uint8_t)255;
  format(name_, sizeof name_, "%s", moving && p.name != nullptr ? p.name : "");
  return changed();
}

const char* Activity::words(uint16_t flag) {
  switch (flag) {
    case KILO_ACTIVITY_FLAGS_FLASH: return "a body flash";
    case KILO_ACTIVITY_FLAGS_UPDATE: return "a kernel update";
    case KILO_ACTIVITY_FLAGS_LAPTOP: return "a laptop client holds the body";
    case KILO_ACTIVITY_FLAGS_MEASURE: return "the self-measurement";
    case KILO_ACTIVITY_FLAGS_GET_UP: return "the get-up";
    case KILO_ACTIVITY_FLAGS_POSTURE_MOVE: return "a posture move";
    case KILO_ACTIVITY_FLAGS_WALK: return "a walk";
    case KILO_ACTIVITY_FLAGS_TRICK: return "a trick";
    case KILO_ACTIVITY_FLAGS_IDLE_MOVE: return "one of the alive layer's small moves";
    case KILO_ACTIVITY_FLAGS_KEY: return "a remote key's action";
    case KILO_ACTIVITY_FLAGS_BEHAVIOUR: return "the behaviour runner";
    case KILO_ACTIVITY_FLAGS_BOARD: return "the body moving by itself (stream, fallen, calibration or boot)";
    case KILO_ACTIVITY_FLAGS_ASLEEP: return "light sleep";
    case KILO_ACTIVITY_FLAGS_LIMP: return "limp";
    case KILO_ACTIVITY_FLAGS_STREAM: return "a POSE stream";
    case KILO_ACTIVITY_FLAGS_POSTURE_CHECK: return "a posture move's checks";
    default: return "?";
  }
}

const char* Activity::first(uint16_t among) const {
  uint16_t f = rec_.flags & among;
  for (int b = 0; b < 16; b++)
    if (f & (1u << b)) return words((uint16_t)(1u << b));
  return nullptr;
}

const char* Activity::change_refusal() const {
  // the one that asked first: the measurement's, the get-up's and a posture move's own moves are tricks too
  if (has(KILO_ACTIVITY_FLAGS_MEASURE)) return "the self-measurement is running (any key stops it)";
  if (has(KILO_ACTIVITY_FLAGS_GET_UP)) return "the get-up is under way";
  if (has(kPosture)) return "a posture move is under way";
  if (has(KILO_ACTIVITY_FLAGS_WALK)) return "a walk is running: stop it first";
  if (has(KILO_ACTIVITY_FLAGS_TRICK | KILO_ACTIVITY_FLAGS_IDLE_MOVE)) return "a trick is playing";
  if (has(KILO_ACTIVITY_FLAGS_KEY)) return "a remote key's action is under way";
  if (has(KILO_ACTIVITY_FLAGS_BEHAVIOUR)) return "the behaviour runner is on (B6 stops it)";
  return nullptr;
}

const char* Activity::guard_not_now() const {
  if (has(KILO_ACTIVITY_FLAGS_LAPTOP)) return "laptop";
  if (has(KILO_ACTIVITY_FLAGS_FLASH | KILO_ACTIVITY_FLAGS_UPDATE)) return "paused";
  if (has(KILO_ACTIVITY_FLAGS_ASLEEP)) return "asleep";
  if (has(KILO_ACTIVITY_FLAGS_MEASURE)) return "measuring";
  if (has(KILO_ACTIVITY_FLAGS_TRICK)) return "trick";
  return nullptr;
}

bool Activity::changed() const {
  return !recorded_once_ || rec_.flags != last_.flags || rec_.holder != last_.holder ||
         rec_.asker != last_.asker || !str_eq(name_, last_name_);
}

void Activity::recorded() {
  last_ = rec_;
  format(last_name_, sizeof last_name_, "%s", name_);
  recorded_once_ = true;
}

}  // namespace state
}  // namespace kilo
