// swaying: a walk's ticks with how the model has him sway on them, as the walker makes them (engine/walker.cpp).
#ifndef KILO_HOST_TESTS_SWAYING_H
#define KILO_HOST_TESTS_SWAYING_H
#include "engine/sway.h"

namespace kilo {
namespace test {

struct Swaying {
  engine::Solver& s;
  engine::Sway now;
  explicit Swaying(engine::Solver& solver) : s(solver) {}
  const engine::TickPlan& plan() {
    const engine::Sway before = now;
    s.next(&before);
    engine::sway(s, before, &now);
    return s.last();
  }
  const engine::Sway& next() {
    plan();
    return now;
  }
};

}  // namespace test
}  // namespace kilo

#endif
