// moves: engine-made tricks for the tests that need one to play (the player, the guard, the remote, the
// recorder): one of the original firmware's tricks (engine/skill.h) made from a posture, kept for the run.
#ifndef KILO_HOST_TESTS_MOVES_H
#define KILO_HOST_TESTS_MOVES_H
#include <cstring>
#include "engine/skill.h"
#include "planner/model.h"

namespace kilo {
namespace test {

// The skill `name` made for the laptop from `at` (SIT by default), the same object for the same pair.
inline const tricks::Trick& skill(const char* name, uint8_t at = KILO_POSTURE_SIT) {
  struct Made {
    const char* name;
    uint8_t at;
    engine::Skills* s;
  };
  static Made made[8] = {};
  for (Made& m : made)
    if (m.s != nullptr && m.at == at && std::strcmp(m.name, name) == 0) return m.s->trick();
  for (Made& m : made)
    if (m.s == nullptr) {
      m = {name, at, new engine::Skills()};
      m.s->build(planner::BodyModel(), name, engine::Use::Laptop, at);
      return m.s->trick();
    }
  static engine::Skills spare;  // (more than eight: the last made again)
  spare.build(planner::BodyModel(), name, engine::Use::Laptop, at);
  return spare.trick();
}

}  // namespace test
}  // namespace kilo

#endif
