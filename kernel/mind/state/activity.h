// activity: who has the body now (Kilo::now.activity), one record a pass of everything that holds it and the
// first of them (spec enum activity, flags activity_flags, in one order: a body flash, a kernel update, a
// laptop holding the body, the self-measurement, the get-up, a posture move, a walk, a trick, one of the alive
// layer's small moves, a remote key's action, the behaviour runner, the board moving by itself, light sleep,
// limp, whether the board reports a POSE stream; and a posture move between its moves, the estimate settling). The Mind fills it from the parts the request path
// starts and the ones that take the body themselves (update(), at the points of its pass where the gates read
// it); every gate reads it, none keeps its own list:
//   change_refusal()  a calibration or param change, a board flash, a kernel update: refused while a move has him
//   card_busy()       the card saver's: no card call from the loop while he moves
//   sleep_busy()      light sleep: no idle count while something has him
//   alive_waits()     the alive layer waits while a posture move, the get-up, a walk or a key's action has him
//   idle_busy()       the alive layer's Standing mode: nothing asked of him
//   guard_not_now()   the distance guard does not act
// The board's own moving modes (board_moves()) are defined here once. Each change is an ACTIVITY record.
#ifndef KILO_MIND_STATE_ACTIVITY_H
#define KILO_MIND_STATE_ACTIVITY_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

class Activity {
 public:
  // What the parts say this pass.
  struct Parts {
    bool flash = false, update = false, laptop = false, measure = false, get_up = false;
    bool posture_move = false;   // a posture intent moves him (intent moving())
    bool posture_check = false;  // ... is between its moves (active, not moving): nothing moves him
    bool walk = false, trick = false, idle_move = false, key = false, behaviour = false, asleep = false;
    bool has_telemetry = false;
    uint8_t mode = 0;      // TELEMETRY's
    uint16_t tflags = 0;   // TELEMETRY's flags
    bool connected = false;
    uint8_t asker = 255;   // who asked the move under way (enum request_asker; 255 none)
    const char* name = "";  // the move under way: the trick, the gait, the posture asked
  };
  // True when the record (now()) changed.
  bool update(const Parts& p);

  uint16_t flags() const { return rec_.flags; }
  uint8_t holder() const { return rec_.holder; }
  bool has(uint16_t f) const { return (rec_.flags & f) != 0; }
  // The words for one flag ("a walk", "the get-up") and the first of `among` set now, or null.
  static const char* words(uint16_t flag);
  const char* first(uint16_t among) const;

  // The board's TELEMETRY mode moves him by itself: a POSE stream, the fall reflex, the calibration, its boot.
  static bool board_moves(uint8_t mode);

  // ---- the gates ---------------------------------------------------------------------------------------
  static constexpr uint16_t kMoves = KILO_ACTIVITY_FLAGS_MEASURE | KILO_ACTIVITY_FLAGS_GET_UP |
                                     KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_WALK |
                                     KILO_ACTIVITY_FLAGS_TRICK | KILO_ACTIVITY_FLAGS_IDLE_MOVE | KILO_ACTIVITY_FLAGS_KEY;
  // A posture move, moving him or between its moves.
  static constexpr uint16_t kPosture = KILO_ACTIVITY_FLAGS_POSTURE_MOVE | KILO_ACTIVITY_FLAGS_POSTURE_CHECK;
  // Why the board's calibration or params, its flash or the mind's kernel must not change now, or null: a
  // move has him (the self-measurement, the get-up, a posture move or its checks, a walk, a trick, a key's
  // action), or the behaviour runner runs.
  const char* change_refusal() const;
  // The card saver: busy while he moves (a move, the board by itself, a flash or update; not a posture move's
  // checks between its moves, when nothing moves him); words or null.
  const char* card_busy() const {
    return first(kMoves | KILO_ACTIVITY_FLAGS_BOARD | KILO_ACTIVITY_FLAGS_FLASH | KILO_ACTIVITY_FLAGS_UPDATE);
  }
  // Light sleep: something has him (a move, the behaviour runner; not a posture move's checks).
  bool sleep_busy() const { return has(kMoves | KILO_ACTIVITY_FLAGS_BEHAVIOUR); }
  bool board_moving() const { return has(KILO_ACTIVITY_FLAGS_BOARD); }
  // The alive layer waits: a posture move (or its checks), the get-up, a walk or a key's action.
  bool alive_waits() const {
    return has(kPosture | KILO_ACTIVITY_FLAGS_GET_UP | KILO_ACTIVITY_FLAGS_WALK | KILO_ACTIVITY_FLAGS_KEY);
  }
  // The alive layer's Standing mode: anything but its own small moves has him, or he is limp.
  bool idle_busy() const {
    return has((kMoves & ~KILO_ACTIVITY_FLAGS_IDLE_MOVE) | kPosture | KILO_ACTIVITY_FLAGS_LAPTOP | KILO_ACTIVITY_FLAGS_FLASH |
               KILO_ACTIVITY_FLAGS_UPDATE | KILO_ACTIVITY_FLAGS_BEHAVIOUR | KILO_ACTIVITY_FLAGS_LIMP);
  }
  // The distance guard does not act: "laptop", "paused", "asleep", "measuring", "trick"; null: it may.
  const char* guard_not_now() const;
  // A trick plays (not one of the alive layer's small moves).
  bool trick() const { return has(KILO_ACTIVITY_FLAGS_TRICK); }
  // The board reports a POSE stream.
  bool streaming() const { return has(KILO_ACTIVITY_FLAGS_STREAM); }
  bool limp() const { return has(KILO_ACTIVITY_FLAGS_LIMP); }
  bool walking() const { return has(KILO_ACTIVITY_FLAGS_WALK); }

  // The record of it now (spec now_activity; name: its text), whether it changed since recorded() last.
  const kilo_now_activity_t& now() const { return rec_; }
  const char* name() const { return name_; }
  bool changed() const;
  void recorded();

 private:
  kilo_now_activity_t rec_{};
  kilo_now_activity_t last_{};
  char name_[24] = {};
  char last_name_[24] = {};
  bool recorded_once_ = false;
};

}  // namespace state
}  // namespace kilo

#endif
