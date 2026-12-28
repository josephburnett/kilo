// table: the states Kilo can be in, how each upright one reads in TELEMETRY as the body model has it
// (Table), and which step leads from the state he is in to the one he is asked for (next_step).
#ifndef KILO_MIND_INTENT_TABLE_H
#define KILO_MIND_INTENT_TABLE_H
#include <stdint.h>
#include "planner/model.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace intent {

// Where Kilo is, as far as the mind can tell (the numbers are recorded: spec enum state).
enum class State : uint8_t {
  Unknown = 0,      // settled, but in no pose the model knows (leaning on something, held at an angle)
  Moving = 1,       // not settled, in a hand, or a move, a walk or a trick under way
  Standing = 2,
  Sitting = 3,
  Resting = 4,      // lying on his belly, legs folded (REST), or limp there
  OnLeftSide = 5,
  OnRightSide = 6,
  OnBack = 7,
  OnEnd = 8,        // the nose or the tail down, near vertical
};
constexpr int kStates = 9;
const char* state_name(State s);  // "STANDING", "ON_LEFT_SIDE"
inline bool fallen(State s) { return s >= State::OnLeftSide; }
inline bool upright(State s) { return s == State::Standing || s == State::Sitting || s == State::Resting; }

// What the mind last asked the body for, as far as the attitude goes.
enum class Cmd : uint8_t {
  None = 0,   // nothing with a known resting attitude (a trick's pose, CALIB, nothing yet)
  Stand = 1,  // STAND or STANCE (also after a walk: the body ends in STANCE)
  Sit = 2,
  Rest = 3,
  Limp = 4,   // the servos off: he lies as he lay
};
const char* cmd_name(Cmd c);  // "stand", "none"
// The prior a SET_POSTURE code gives.
Cmd cmd_of_posture(uint8_t posture);

// The upright states: the ones an intent can be asked for, and the ones the body model gives an attitude.
constexpr int kGoals = 3;
constexpr State kGoalStates[kGoals] = {State::Standing, State::Sitting, State::Resting};
inline int goal_index(State s) { return s == State::Standing ? 0 : s == State::Sitting ? 1 : s == State::Resting ? 2 : -1; }
uint8_t posture_of(State s);  // KILO_POSTURE_STAND, _SIT or _REST for the three (STAND for any other)

// One upright state's attitude in the model, as TELEMETRY reports it (a16), and its tolerance.
struct Row {
  State state;
  int16_t pitch, roll;
  int16_t tol;     // each way, pitch and roll alike: a reading this near may be the state (fit_deg)
  int16_t varies;  // ... and this near it is as he holds it by himself (varies_deg)
};

// How far a reading may be from the model's attitude and still fit the state (spec [loops.posture]): the
// largest difference between the model's attitude and the mean of what Kilo's recordings show for a posture he
// was told to hold (`python -m kilo.logs states` tabulates it: REST's roll, where the left front knee stops
// short of its angle, is the worst), and spreads times how much one posture's reading varies from one time to
// the next. When a self-measurement has put the IMU's offsets and the legs' give into the model, model_error_deg
// is the number to bring down.
// varies_deg alone: how far one posture's reading goes from one time to the next while nobody touches him.
inline double varies_deg(const ModelNumbers::Loops::Posture& n) { return n.spreads * n.spread_deg; }
inline double fit_deg(const ModelNumbers::Loops::Posture& n) { return n.model_error_deg + varies_deg(n); }

// The upright states as the body model predicts them: each posture's joints on the rest finder
// (engine/rest.h), as the IMU would read them. Worked out once, when the mind builds what he is.
struct Table {
  Row rows[kGoals];  // kGoalStates' order
  Table(const planner::BodyModel& m, const ModelNumbers::Loops::Posture& n);
};

// One step toward a goal.
enum class StepKind : uint8_t {
  None,     // there already, moving, or no way (nose or tail down: the intent gives up)
  Engine,   // between standing, sitting and resting: the move the engine makes from the model when asked
            // (engine/posture.h)
  Posture,  // the body's own posture change (SET_POSTURE): from UNKNOWN, no joints to plan a move from
  Right,    // from a side or his back, to standing whatever the goal: the engine's get-up (engine/pop.h),
            // a FALL_OK trick; which side and how hard is the engine's choice per try
};
struct Step {
  StepKind kind;
  State to;
};
// The first step from a state toward a goal (one of kGoalStates).
Step next_step(State from, State goal);

}  // namespace intent
}  // namespace kilo

#endif
