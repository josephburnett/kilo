// check: whether a move may play, by the model and by what his recorded plays show. One check for every move, whoever
// asks: the stage move_check (protocol/streams.toml) of its prediction (engine/predict.h). What it finds is one thing,
// what refuses is another: everything found is recorded (CHECK), and Trick.checks says which findings its maker has
// answered for already.
//
//   found (flags move_found)
//     TIPS      he goes over in it, in any of the models the predictor follows (CORNER: only with his centre of mass off)
//     MARGINS   the nominal model takes him past [loops.check]: the named margins of the original's tricks
//     ROCKS     a topple, or another stance within what the model does not know (never refuses)
//     NO_DESIGN its name is no move's (tricks/model.h move_of): nothing recorded can be held against it (never refuses)
//   refused (enum move_check), the first of these:
//     NO_PREDICTION  the model gives none of it (a get-up brings its own: engine/pop.h)
//     MARGINS        for a key and the random mode, one of the original's (Checks::Screen): asked as it is made
//                    (engine/skill.h), so that nothing is made ready that would not play
//     FALLS          he fell or was stopped off balance in as many of its recorded plays from that posture as he held, or
//                    more (limits/limits.h)
//     TIPS           by the model, and no play shows otherwise; not a move checked otherwise (Checks::Screen, Own)
//     SERVO_LOAD, UNTRIED  what it asks of his leg servos, against what the plays showed them to carry
// A get-up is never refused for what it asks: nothing is safer.
#ifndef KILO_MIND_ENGINE_CHECK_H
#define KILO_MIND_ENGINE_CHECK_H
#include <stdint.h>
#include "engine/predict.h"
#include "limits/limits.h"
#include "planner/fmath.h"
#include "tricks/model.h"

namespace kilo {
namespace state {
struct Body;
}
namespace engine {

// Which of the named margins the nominal model passes, in words; null: none. n: [loops.check], in either precision.
template <typename N>
const char* past_margins(const N& n, const Prediction& p) {
  if ((p.touched & ~kMayCarry) != 0) return "something but his feet, knees, haunches, belly or tail on the floor";
  if (p.roll_most > (real)n.margin_roll_deg) return "on his side";
  if (p.nose_lo < -(real)n.margin_nose_down_deg) return "on his nose";
  if (p.nose_hi > (real)n.margin_nose_up_deg) return "over backward";
  if (p.topple > (real)n.margin_drop_mm) return "tips over on the way";
  return nullptr;
}

// What is asked: a play (a trick at its speed, from the posture he is in), and the evidence to hold it against.
struct CheckAsk {
  const tricks::Trick* trick = nullptr;
  uint8_t speed_q6 = tricks::kSpeedUnity;
  uint8_t from = limits::kAnyPosture;  // enum posture (engine/posture.h posture_of)
  limits::Evidence evidence = {};
};

struct Checked {
  bool done = false;
  uint8_t refused = KILO_MOVE_CHECK_NONE;  // enum move_check
  uint8_t found = 0;                       // flags move_found
  const char* margin = nullptr;            // MARGINS: which
  limits::Verdict limit;                   // what the recorded plays say of it: the check that weighs most
  limits::Verdict balance, load;           // ... of his balance in it, of his servos
  // Something it found refuses other moves, and not this one: its maker answers for it (Trick.checks).
  bool over() const { return refused == KILO_MOVE_CHECK_NONE && (found & (KILO_MOVE_FOUND_TIPS | KILO_MOVE_FOUND_MARGINS)) != 0; }
  bool refuses() const { return refused != KILO_MOVE_CHECK_NONE; }
};
void move_check(const state::Body& body, const CheckAsk& ask, const Predictor& foreseen, Checked* out);

}  // namespace engine
}  // namespace kilo

#endif
