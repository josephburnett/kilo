// check: what a move is expected to do to him, by the model and by what his recorded plays show, and whether it may play.
// One check for every move, whoever asks: the stage move_check (protocol/streams.toml) of its prediction (engine/predict.h).
// Everything it finds is recorded (CHECK), so that every play tests it (kilo.logs moves and limits score that):
//
//   found (flags move_found)
//     TIPS      he goes over in it, in any of the models the predictor follows (CORNER: only with his centre of mass off)
//     ROCKS     a topple, or another stance within what the model does not know
//     EDGE      his weight comes nearer the edge of what carries him than the model knows where his weight is
//     NO_DESIGN its name is no move's (tricks/model.h move_of): nothing recorded can be held against it
//   expects (enum move_expects)
//     FAILS     he fell or was stopped off balance in as many of its recorded plays from that posture as he held, or more;
//               or his servos gave way under as much (limits/limits.h); or no play says anything, and the model has him go
//               over
//     PROBE     nothing recorded says it, of his balance in it or of what it asks of his servos
//     HOLDS     his plays held as much
//   refused (enum move_check): only NO_PREDICTION, where the model gives none of it, so that no attitude can go out with
//               its keys. What is expected refuses nothing: the play is what tells.
//
// What else keeps a move from playing is not the model's to say: the battery (request/request.h battery_allows), a motion
// sensor that has failed (Requests::unbelieved), and a move that cannot be made, for a pose he cannot reach or no way there
// (engine/not_made.h). The makers judge nothing of what this check does: they make the best move they find, however good.
#ifndef KILO_MIND_ENGINE_CHECK_H
#define KILO_MIND_ENGINE_CHECK_H
#include <stdint.h>
#include "engine/predict.h"
#include "limits/limits.h"
#include "tricks/model.h"

namespace kilo {
namespace state {
struct Body;
}
namespace engine {

// What is asked: a play (a trick at its speed, from the posture he is in), and the evidence to hold it against.
struct CheckAsk {
  const tricks::Trick* trick = nullptr;
  uint8_t speed_q6 = tricks::kSpeedUnity;
  uint8_t from = limits::kAnyPosture;  // enum posture (engine/posture.h posture_of)
  limits::Evidence evidence = {};
};

// How it is to end (enum move_expects) by what his plays say of his balance and of his servos, and by whether the model has him
// go over in it.
uint8_t expected(const limits::Verdict& balance, const limits::Verdict& load, bool goes_over);

struct Checked {
  bool done = false;
  uint8_t refused = KILO_MOVE_CHECK_NONE;  // enum move_check
  uint8_t found = 0;                       // flags move_found
  uint8_t expects = KILO_MOVE_EXPECTS_NOT_SAID;  // enum move_expects
  limits::Verdict limit;                   // what the recorded plays say of it: the one that weighs most
  limits::Verdict balance, load;           // ... of his balance in it, of his servos
};
void move_check(const state::Body& body, const CheckAsk& ask, const Predictor& foreseen, Checked* out);

}  // namespace engine
}  // namespace kilo

#endif
