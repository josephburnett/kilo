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

// The random mode's pee as a recorded library once played it (kilo.tricks.alive_set from the original
// Nybble's `pee`: alive_pee_sit, crc 3d86), which tipped him over at every play: the player refuses it
// (the model says he tips) before a key goes out.
inline const tricks::Keyframe kOldPee[] = {
    {25, 0, 1, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
    {29, 0, 1, {30, 20, 0, 40, 40, 85, -45, 10, 60, 15, -45}},
    {34, 25, 1, {45, 20, -45, 60, 53, 75, -60, -30, 40, 0, -21}},
    {8, 0, 1, {30, 20, -55, 40, 40, 85, -45, 10, 50, 0, -45}},
    {6, 0, 1, {40, 25, -30, 40, 40, 70, -45, 10, 50, -30, -45}},
    {6, 0, 1, {30, 20, -55, 40, 40, 85, -45, 10, 50, 0, -45}},
    {6, 0, 1, {40, 25, -30, 40, 40, 70, -45, 10, 50, -30, -45}},
    {19, 0, 1, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
    {25, 0, 1, {10, -20, -60, 30, 30, -80, -80, 60, 60, 45, 45}},
};

inline tricks::Trick old_pee() {
  tricks::Trick t = {};
  t.name = "alive_pee_sit";
  t.legacy = "";
  t.n_frames = 9;
  t.joint_mask = 0xFF07;
  t.end_posture = KILO_POSTURE_SIT;
  t.frames = kOldPee;
  t.stop_ticks = 25;
  return t;
}

}  // namespace test
}  // namespace kilo

#endif
