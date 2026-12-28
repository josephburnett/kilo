// rigid: a move of joint angles on the rigid, quasi-static model (engine/rest.h follow()), and how near the head
// comes to the front legs on the way: what the tests hold the engine's tricks to, beside the dynamics
// (sim/dynamics.h). The laptop's library only.
#ifndef KILO_MIND_SIM_RIGID_H
#define KILO_MIND_SIM_RIGID_H
#include <vector>
#include "engine/rest.h"

namespace kilo {
namespace sim {

struct RigidCheck {
  // margin, drop, contacts, roll and pitch over every sample, the start's rest among them. A tilt that is only
  // quick (the body turning steadily as a leg straightens) shows as a long topple between two samples; a real
  // topple stays as long however finely the move is sampled: past kDropMm the drop is the one found between those
  // two samples, kFiner times as finely.
  engine::Along along;
  planner::real head_mm = (planner::real)1e9;  // the least gap between the head and a front leg
};
constexpr planner::real kDropMm = planner::kBuilt.loops.change.drop_max_mm;  // (the posture moves' largest topple)
constexpr int kFiner = 8;

// From rest in poses[0], straight from each pose to the next.
RigidCheck rigid_check(const engine::BodyModel& m, engine::Servos s, const std::vector<engine::Joints>& poses);

// The least gap between the head and the front legs at joints j, either way a positive pan may turn it. The head
// ([model.head]) as round parts: the skull a ball as wide as the head, the muzzle a rod to the muzzle's end, each
// ear a thin rod. Each front leg: the knee servo a ball ([model.outline] knee_r_mm), the lower leg a rod as thick
// as the foot. (engine/pop.h's head_clear_mm() is the get-up's quicker measure, sideways only.)
planner::real head_gap(const engine::BodyModel& m, engine::Servos s, const engine::Joints& j);

}  // namespace sim
}  // namespace kilo
#endif
