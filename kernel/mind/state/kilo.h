// kilo: what Kilo is and what he is now, in one structure. The mind keeps one (Mind::kilo()); every part
// that asks about him reads it, and nothing keeps its own copy of a field here.
//
//   Body  what he is: the facts the mind judges by. Today the pack's marks (spec [battery], in mV).
//   Now   what he is now, each part filled in one place and recorded as a typed record whenever it changes
//         (spec now_*):
//           battery   power/battery.h Battery: the last reading, the pack at rest, the level judged against
//                     the marks, the tired latch (from the board's stream);
//           posture   state/posture.h Posture: what was asked and by whom, what he is (the state estimate
//                     from the board's stream), down, lying, standing ... each defined there once;
//           activity  state/activity.h Activity: who has the body this pass (a trick, a walk, a posture
//                     move, the get-up, the self-measurement, the laptop, ...), which every gate reads.
#ifndef KILO_MIND_STATE_KILO_H
#define KILO_MIND_STATE_KILO_H
#include "power/battery.h"
#include "state/activity.h"
#include "state/posture.h"

namespace kilo {
namespace state {

struct Body {
  power::BatteryMarks battery;
};

struct Now {
  power::Battery battery;
  Posture posture;
  Activity activity;
};

struct Kilo {
  Body body;
  Now now;
  // The pack's marks from the move table the mind judges by (MindConfig::battery_moves).
  explicit Kilo(const power::MoveTable& moves) : body{power::battery_marks(moves)}, now{power::Battery(body.battery), Posture(), Activity()} {}
  Kilo(const Kilo&) = delete;  // Now refers to Body
  Kilo& operator=(const Kilo&) = delete;
};

}  // namespace state
}  // namespace kilo

#endif
