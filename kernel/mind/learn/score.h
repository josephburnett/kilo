// score: a gain, a wait or a number of the model scored by what its loop's residual would have been with another value: the
// stage run again over the recordings with each of a row of values (kernel/host/core/learn_score.cpp; the dynamics' numbers,
// learn/fit.h), what is left of each boot added up here.
//
// Two kinds. Of a gain that follows something the best value is the one that leaves least: its residual is what the stage said
// before the reading came, so that following faster is not better by itself. A wait is meant to be short: the best is the
// shortest that leaves no more than the longest tried, within that one's spread.
//
// A best value at either end of the row is no answer (`edge`): it may lie beyond. And a value is only another than the model's
// (`prefers`) when, chosen without a boot, it leaves less of that boot than the model's does, by more than their spread.
// Reported: nothing is written from it. A gain that acts on him (the heading hold's speed, the board's) cannot be scored so:
// with another one he would have gone another way, and the recording is of the way he went.
#ifndef KILO_MIND_LEARN_SCORE_H
#define KILO_MIND_LEARN_SCORE_H
#include "learn/held_out.h"

namespace kilo {
namespace learn {

enum class Wants : uint8_t { Least, Shortest };

struct Scored {
  int boots = 0, best = -1;      // best: the place of the value all the boots prefer; -1: none
  double n = 0;                  // readings, with the model's value
  double told = NAN, left = NAN; // the rms over the boots with the model's value, with the best one
  bool few = false;              // too few boots to tell one value from another
  bool edge = false, prefers = false;
  HeldOut held;                  // left_out: each boot by the value the others prefer; told: by the model's; nothing: not known
};
// boots: what each value leaves of each boot, by the value's place; model: the place of the model's.
Scored scored(const std::vector<std::vector<LeftOver>>& boots, size_t model, Wants wants);

}  // namespace learn
}  // namespace kilo

#endif
