// kilo: what Kilo is and what he is now, in one structure. The mind keeps one (Mind::kilo()); every part
// that asks about him reads it, and nothing keeps its own copy of a field here.
//
//   Body  what he is: the one body model (planner/model.h BodyModel: geometry, masses, servo response and
//         limits, travel, the board's balance and fall reflex, the corrections for this robot; built from
//         the generated model, the live one on Kilo and the frozen one in the unit tests) and the pack's
//         marks (spec [battery], in mV). The mind builds one; every planner, the predictor, the watch, the
//         walker, the guard and the balance judge are given it (as the BodyModel it is) and read no model
//         constant of their own.
//   Now   what he is now, each part filled in one place and recorded as a typed record whenever it changes
//         (spec now_*):
//           battery   power/battery.h Battery: the last reading, the pack at rest, the level judged against
//                     the marks, the tired latch (from the board's stream);
//           still     perception/stillness.h Stillness: how still he is and since when, by each bound anyone
//                     asks with (from the board's stream; no record of its own: it follows from TELEMETRY);
//           range     perception/range.h Range: how far off what is ahead of him is, and in which zone (from
//                     the board's stream, the floor and the walk's need as the guard knows them; likewise);
//           posture   state/posture.h Posture: what was asked and by whom, what he is (the state estimate
//                     from the board's stream), down, lying, standing ... each defined there once;
//           activity  state/activity.h Activity: who has the body this pass (a trick, a walk, a posture
//                     move, the get-up, the self-measurement, the laptop, ...), which every gate reads;
//           pose      state/pose.h Pose: the body as a kinematic state, from the stream both ways: the last
//                     TELEMETRY's attitude, rates, the board's reference and correction and the feet it
//                     balances through; the last POSE key sent (the joints or feet commanded, the attitude
//                     the model expects there, what the model has him stand on); no record of its own (both
//                     are recorded frames);
//           camera    camera/camera.h State: whether there is a camera, what it sends, whether frames
//                     arrive, or why not;
//           want      state/want.h Want: the wish, what a key or the laptop asked him to end up doing, on
//                     its way there (the newest key wins), recorded on every change.
#ifndef KILO_MIND_STATE_KILO_H
#define KILO_MIND_STATE_KILO_H
#include "camera/camera.h"
#include "perception/range.h"
#include "perception/stillness.h"
#include "planner/model.h"
#include "power/battery.h"
#include "state/activity.h"
#include "state/pose.h"
#include "state/posture.h"
#include "state/want.h"

namespace kilo {
namespace state {

struct Body : planner::BodyModel {
  power::BatteryMarks battery;
  explicit Body(const power::MoveTable& moves) : battery(power::battery_marks(moves)) {}
  Body(const Body&) = delete;  // one body: everything holds a reference to it
  Body& operator=(const Body&) = delete;
};

struct Now {
  power::Battery battery;
  perception::Stillness still;
  perception::Range range;
  Posture posture;
  Pose pose;
  Activity activity;
  camera::State camera;
  Want want;
};

struct Kilo {
  Body body;
  Now now;
  // The pack's marks from the move table the mind judges by (MindConfig::battery_moves).
  explicit Kilo(const power::MoveTable& moves) : body(moves), now{power::Battery(body.battery), perception::Stillness(body), perception::Range(), Posture(body), Pose(), Activity(), camera::State(), Want()} {}
  Kilo(const Kilo&) = delete;  // Now refers to Body
  Kilo& operator=(const Kilo&) = delete;
};

}  // namespace state
}  // namespace kilo

#endif
