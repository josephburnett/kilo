#include "intent/table.h"
#include "engine/posture.h"
#include "engine/rest.h"
#include "link/consts.h"
#include "proto/kilo_protocol.h"
#include "util/dmath.h"

namespace kilo {
namespace intent {

const char* state_name(State s) {
  static const char* const kNames[kStates] = {"UNKNOWN",      "MOVING",        "STANDING", "SITTING", "RESTING",
                                              "ON_LEFT_SIDE", "ON_RIGHT_SIDE", "ON_BACK",  "ON_END"};
  return (int)s < kStates ? kNames[(int)s] : "?";
}

const char* cmd_name(Cmd c) {
  static const char* const kNames[5] = {"none", "stand", "sit", "rest", "limp"};
  return (int)c < 5 ? kNames[(int)c] : "?";
}

Cmd cmd_of_posture(uint8_t posture) {
  switch (posture) {
    case KILO_POSTURE_STAND:
    case KILO_POSTURE_STANCE:
      return Cmd::Stand;
    case KILO_POSTURE_SIT:
      return Cmd::Sit;
    case KILO_POSTURE_REST:
      return Cmd::Rest;
    case KILO_POSTURE_LIMP:
      return Cmd::Limp;
    default:
      return Cmd::None;
  }
}

uint8_t posture_of(State s) {
  switch (s) {
    case State::Sitting:
      return KILO_POSTURE_SIT;
    case State::Resting:
      return KILO_POSTURE_REST;
    default:
      return KILO_POSTURE_STAND;
  }
}

Table::Table(const planner::BodyModel& m, const ModelNumbers::Loops::Posture& n) {
  const int16_t tol = (int16_t)d_iround(to_a16(fit_deg(n))), varies = (int16_t)d_iround(to_a16(varies_deg(n)));
  for (int i = 0; i < kGoals; i++) {
    engine::Joints j;
    engine::posture_joints(posture_of(kGoalStates[i]), &j);
    engine::Rest r = engine::rest(m, engine::Servos::Calibrated, j);
    rows[i] = {kGoalStates[i], (int16_t)planner::round_i(engine::telemetry_pitch(m, r) * 16),
               (int16_t)planner::round_i(engine::telemetry_roll(m, r) * 16), tol, varies};
  }
}

Step next_step(State from, State goal) {
  if (from == goal || goal_index(goal) < 0) return {StepKind::None, from};
  switch (from) {
    case State::Standing:
    case State::Sitting:
    case State::Resting:
      return {StepKind::Engine, goal};
    case State::Unknown:
      return {StepKind::Posture, goal};
    case State::OnLeftSide:
    case State::OnRightSide:
    case State::OnBack:
      return {StepKind::Right, State::Standing};
    default:  // moving, or on his end
      return {StepKind::None, from};
  }
}

}  // namespace intent
}  // namespace kilo
