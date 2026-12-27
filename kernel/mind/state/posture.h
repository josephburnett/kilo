// posture: Kilo's posture now (Kilo::now.posture), the one place that holds both halves of it:
//
//   asked  what the mind asked the body to hold, or what the body was left in: the SET_POSTURE goal latched
//          (and who asked the move or posture that put it there); without a goal, the end posture of a trick
//          that ended DONE or STOPPED, or the REST the board's fall reflex laid him down in; nothing while a
//          walk, a trick or the self-measurement moves him, or after a fall (spec enum posture_source).
//   is     what he is: the state estimate (intent/estimate.h) fed from every TELEMETRY with `asked` as its
//          prior, its confidence and the last upright or fallen state it held, and whether the board's fall
//          reflex holds him (mode FALLEN).
//
// Every reader says which half it wants (View): the guard's "standing" and the alive layer's moves go by what
// he is; the ultrasonic's floor and light sleep's REST by what was asked. Each idea is defined here once:
//   down()      the fall reflex holds him, or the estimate has him on a side, his back or his end, or moving
//               since it last had him so (carried, or the get-up under way); the behaviour's "fallen", its
//               startle, the automatic righting, the remote's refusals and the request path's rule read it
//   upright()   the estimate has him standing, sitting or resting
//   standing(), sitting(), resting(), lying()   by what he is or by what was asked
//   where()     what he is as a posture code (STAND, SIT, REST; 0 for none): what a move is made from
//   rest_held() the board holds REST with the servos powered (light sleep's lying still in REST)
// The Mind writes it (on_telemetry, on_event), the request path tells it who asked (asked_by) and which play
// ended (play_ended); nothing else keeps a copy. Each change is recorded as a POSTURE record (now()).
#ifndef KILO_MIND_STATE_POSTURE_H
#define KILO_MIND_STATE_POSTURE_H
#include <stdint.h>
#include "intent/estimate.h"
#include "perception/range.h"
#include "perception/stillness.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

// Which half of the posture a reader goes by.
enum class View : uint8_t { Asked, Is };

constexpr uint8_t kNoPosture = 255;  // enum posture: none
constexpr uint8_t kNoAsker = 255;    // enum request_asker: none (the board, or nobody)

struct Asked {
  uint8_t posture = kNoPosture;  // enum posture
  uint8_t flags = 0;             // posture_flags (a goal's)
  uint8_t source = KILO_POSTURE_SOURCE_NONE;
  uint8_t asker = kNoAsker;      // enum request_asker
  intent::Cmd cmd() const { return posture == kNoPosture ? intent::Cmd::None : intent::cmd_of_posture(posture); }
};

class Posture {
 public:
  // m: what he is; the estimate judges by the attitude it has him read in each posture.
  explicit Posture(const planner::BodyModel& m) : est_(intent::Table(m)) {}

  // ---- the writers -------------------------------------------------------------------------------------
  // What was asked now (goal: the SET_POSTURE goal latched, posture and flags, or null; mind_moves: a walk,
  // a trick or the self-measurement moves him): before every TELEMETRY's and whenever a reader needs it
  // current within a pass. True when the record (now()) changed.
  bool ask(const uint8_t* goal, bool mind_moves);
  // Every TELEMETRY (at_us: its arrival), after ask(): the estimate fed with what was asked as its prior.
  // still: Kilo::now.still, fed this TELEMETRY already.
  // True when the record (now()) changed.
  bool on_telemetry(uint64_t at_us, const kilo_telemetry_t& t, const perception::Stillness& still);
  // Every EVENT: FELL forgets what was asked, LYING (the reflex laid him down) is REST.
  void on_event(const kilo_event_t& e);
  // The request path: who asked the move or posture accepted last (enum request_asker).
  void asked_by(uint8_t asker) { asker_ = asker; }
  // The request path: a play ended; done: DONE or STOPPED, in its end posture `end` (enum posture).
  void play_ended(bool done, uint8_t end, uint8_t asker);

  // ---- the readers -------------------------------------------------------------------------------------
  const Asked& asked() const { return asked_; }
  const intent::Estimator& estimator() const { return est_; }
  const intent::Estimate& estimate() const { return est_.estimate(); }
  intent::State is() const { return est_.state(); }
  bool reflex() const { return reflex_; }

  bool down() const;
  bool upright() const;
  bool standing(View v) const;
  bool sitting(View v) const;
  bool resting(View v) const;
  // Is: resting or down. Asked: REST or LIMP.
  bool lying(View v) const;
  uint8_t where() const;  // KILO_POSTURE_STAND, _SIT or _REST by what he is; 0 for none
  // For a person: "he lies on his left side", "he is on his back", ...; null when not down.
  const char* down_words() const;
  // Lying in REST with the servos powered, for light sleep's idle count (power/sleep.h): the board IDLE with
  // its servos on, no POSE stream, no feet it balances on (TELEMETRY support 0: the board reports all four
  // feet in SIT, STAND and STANCE, none in REST, LIMP, CALIB and ZERO), and REST the goal asked. With no goal
  // (after a mind restart the board kept the REST its watchdog took, or the last one asked) TELEMETRY alone
  // must say it; support 0 is also the pose held after a warm reboot and the calibration postures, so then
  // the range (Kilo::now.range echo(): every echo's median) must also have had the floor under his nose, from
  // [loops.posture] floor_min_mm to floor_max_mm, within floor_fresh_ms of now_us (a missed echo does not
  // count against it). A walk or a trick is the caller's (Kilo::now.activity).
  bool rest_held(uint64_t now_us, const perception::Range& range) const;

  // The record of it now (spec now_posture), and whether it changed since recorded() last.
  const kilo_now_posture_t& now() const { return rec_; }
  bool changed() const;
  void recorded() {
    last_ = rec_;
    recorded_once_ = true;
  }

 private:
  intent::Estimator est_;
  Asked asked_;
  Asked left_;              // without a goal: what the body was left in (a play's end, the reflex's REST)
  uint8_t asker_ = kNoAsker;
  bool reflex_ = false;
  bool board_rest_ = false;    // the last TELEMETRY: IDLE, powered, no stream, support 0
  kilo_now_posture_t rec_{};
  kilo_now_posture_t last_{};
  bool recorded_once_ = false;
};

}  // namespace state
}  // namespace kilo

#endif
