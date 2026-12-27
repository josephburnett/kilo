// servo_load: what a move asks of his leg servos: how long each group of them (enum servo_group) carries more than
// each of a few loads ([model.servo] load_levels_kgcm). The same is worked out of every recorded play
// (kilo.logs.limits), so that a move is judged by what his servos have been shown to do (limits/limits.h).
#ifndef KILO_MIND_ENGINE_SERVO_LOAD_H
#define KILO_MIND_ENGINE_SERVO_LOAD_H
#include "planner/fmath.h"
#include "planner/model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace engine {

using planner::real;

constexpr int kServoGroups = KILO_SERVO_GROUP_HIND_KNEE + 1;
using planner::kLoadLevels;
using planner::kLoadLevelsKgcm;

// The load at one moment: the most any leg servo carries (kg cm), which joint (canonical index: shoulders 3..6,
// knees 7..10), and the most in each group (of its two sides).
struct WorstLoad {
  real kgcm = 0;
  int joint = 0;
  real of[kServoGroups] = {};
};

struct ServoLoad {
  real past_s[kServoGroups][kLoadLevels] = {};
  // w carried for s
  void add(const WorstLoad& w, real s) {
    for (int g = 0; g < kServoGroups; g++)
      for (int l = 0; l < kLoadLevels && w.of[g] > kLoadLevelsKgcm[l]; l++) past_s[g][l] += s;
  }
  // o, `times` over
  void add(const ServoLoad& o, real times) {
    for (int g = 0; g < kServoGroups; g++)
      for (int l = 0; l < kLoadLevels; l++) past_s[g][l] += o.past_s[g][l] * times;
  }
  // The longest any group carries more than kgcm (one of the levels).
  real past(real kgcm) const {
    int l = 0;
    while (l + 1 < kLoadLevels && kLoadLevelsKgcm[l] < kgcm - (real)0.001) l++;
    real most = 0;
    for (int g = 0; g < kServoGroups; g++) most = planner::m_max(most, past_s[g][l]);
    return most;
  }
};

}  // namespace engine
}  // namespace kilo

#endif
