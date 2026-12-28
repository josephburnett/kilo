// work: what the engine computes, counted rather than timed, so that a plan
// can be worked out a slice at a time and a test can hold every pass of the
// mind's loop to a budget on any machine, however busy
// (kernel/host/tests/mind_rig.h: every pass of every Mind test).
//
// The units:
//   rest_steps    one pass of the rest finder's loop (engine/rest.h rest():
//                 the body set down on its lowest point, or one topple), what
//                 the posture planner and the stretch spend their time on:
//                 about 45 us on the Pi 2 B (standing.toml, loops.mind.slice_steps).
//   solver_ticks  one Solver::next() (engine/solve.h): a tick of a walk with
//                 its 0.8 s look-ahead.
//
// The slice: the mind's loop calls begin_pass() at the start of every pass with [loops.mind] slice_steps; a planner
// spends at most slice_left() rest steps (plus the end of the rest() call under way, at most kRestCallSteps) and goes on
// in the next pass. What a slice costs on the Pi, and the budgets of move_make and move_predict that hold it, are in
// protocol/standing.toml: the POSE stream's look-ahead is 60 ms, the board's link watchdog 500 ms.
//
// One core, no threads: plain counters that only grow (differences are taken unsigned, so they may wrap).
#ifndef KILO_MIND_ENGINE_WORK_H
#define KILO_MIND_ENGINE_WORK_H
#include <stdint.h>

namespace kilo {
namespace engine {

constexpr uint32_t kRestCallSteps = 41;   // the most one rest() call takes (it gives up after 40 topples)
constexpr uint32_t kAllSteps = 0xFFFFFFFFu;  // no limit: the laptop's tools and tests, never the mind

struct WorkCount {
  uint32_t rest_steps = 0;
  uint32_t solver_ticks = 0;
  uint32_t pass_start = 0;  // rest_steps when this pass began
  uint32_t slice = 0;       // the most this pass may add
};

inline WorkCount& work() {
  static WorkCount w;
  return w;
}

// A plan worked out a slice at a time: not asked, under way, ready, or no plan to be had.
enum class PlanState : uint8_t { None, Planning, Ready, Failed };

inline void begin_pass(uint32_t slice) {
  work().pass_start = work().rest_steps;
  work().slice = slice;
}
inline uint32_t slice_left() {
  uint32_t used = work().rest_steps - work().pass_start;
  return used >= work().slice ? 0 : work().slice - used;
}

// A planner's allowance from the moment it is made: `steps` rest steps more.
struct Budget {
  uint32_t start, steps;
  explicit Budget(uint32_t n) : start(work().rest_steps), steps(n) {}
  uint32_t spent() const { return work().rest_steps - start; }
  bool left() const { return spent() < steps; }
  uint32_t remaining() const { return left() ? steps - spent() : 0; }
};

}  // namespace engine
}  // namespace kilo

#endif
