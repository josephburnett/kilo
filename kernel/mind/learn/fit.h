// fit: the body model judged by prediction, and its numbers found by it: what Kilo's servos were sent, played on the
// dynamics (sim/) with a body model, against what his tilt sensor read.
//
// Reads a run of poses as learn/segment.h takes it from a recording (POSE, TELEMETRY's attitude and correction), after
// the board's own code has said what each servo was sent at every tick (the laptop asks it: body/test/virtual_board.h).
// The model predicts what TELEMETRY would have read; measured less predicted is the residual; the score is its rms.
// The numbers that may change have their step and their bounds in [loops.fit], with everything else here.
//
// The laptop's only, in double precision: compiled with the dynamics (kernel/host/Makefile, DBL).
#ifndef KILO_MIND_LEARN_FIT_H
#define KILO_MIND_LEARN_FIT_H
#include <functional>
#include <vector>
#include "learn/numbers.h"
#include "learn/stats.h"
#include "sim/dynamics.h"

namespace kilo {
namespace learn {

using planner::BodyModel;
using planner::real;

// TELEMETRY's pitch and roll (deg); NAN: not read, or he had fallen.
struct Attitude {
  double pitch, roll;
  bool any() const { return isfinite(pitch) && isfinite(roll); }
};
using Attitudes = std::vector<Attitude>;

struct Played {
  uint32_t boot;
  state::Moment start;          // him before it, at rest: his joints; lying (a get-up), the attitude he lies in too
  bool lying = false;           // (sim/dynamics.h Params)
  std::vector<sim::Row> sent;   // ... and those sent at each tick
  Attitudes read;               // what he read at each
};
// What he would have read. A run is taken to start at rest with its first joints.
Attitudes replay(const Played& p, const BodyModel& m);

// Read less predicted at the ticks that count: past the replay's own settling, and at an attitude the model is for. A
// prediction lost to a fall that was none counts as far off.
// most_deg: past this an attitude read is not one the model is for ([loops.fit] tilt_max_deg: a walk's; a play goes anywhere).
Attitudes residuals(const Attitudes& read, const Attitudes& predicted, double most_deg = numbers().loops.fit.tilt_max_deg);
struct Score {
  int n = 0;
  double rms[2] = {}, bias[2] = {}, shape[2] = {};  // pitch, roll; shape: the rms about the bias
  // How far what he read went from its own mean over the run (rms): what is left of it by whoever knows that mean alone.
  double swing[2] = {};
  // The share of that the prediction tells: 1 all of it, 0 no more than his mean would, below 0 less. NAN: it did not move.
  double told(int axis) const { return swing[axis] > 0 ? 1 - rms[axis] * rms[axis] / (swing[axis] * swing[axis]) : NAN; }
};
Score score(const Attitudes& residual);
Score score(const Attitudes& read, const Attitudes& predicted, double most_deg);  // ... with its swing
Score total(const std::vector<Score>& runs);  // over every tick of them

// What a run is to a fit ([loops.fit] held_out_*, left_out_boots): it looks at Fit alone; HeldOut says whether what it found
// predicts what it never saw; Neither says nothing of the floor.
enum class Part : uint8_t { Fit, HeldOut, Neither };
Part part_of(uint32_t boot, uint32_t run);

// ---- the model's numbers by name ----------------------------------------------------------------------------
struct Param {
  const char* name;
  const char* what;
  double step;          // its slope is taken over this either side
  double least, most;   // outside: not plausible for Kilo, or the dynamics would not run
};
int params(const Param** out);  // in an order in which one may set another's part (the twist, then a leg)
double value_of(const BodyModel& m, int param);
void set_value(BodyModel* m, int param, double v);

// ---- the fit ------------------------------------------------------------------------------------------------
// Replays the same runs for many models, some at once.
class Evaluator {
 public:
  explicit Evaluator(int threads) : threads_(threads) {}
  std::vector<Played> runs;
  // Per model, per run.
  std::vector<std::vector<Attitudes>> predict(const std::vector<BodyModel>& models) const;

 private:
  int threads_;
};

struct Fitted {
  Values start, values;           // each number's
  double cost0 = 0, cost = 0;     // the residuals' squares, a run counting as [loops.fit] run_max_ticks at most
};
// The numbers (params() places) that predict the runs best, all together: Gauss-Newton on the readings, each slope taken
// over its step either side, wide enough to see past a tip that comes a tick earlier or later; of the way it points,
// the part (all, a half ...) that predicts best. Where no part does, the slopes are taken again over half the step:
// close to the best values the wide ones point past it. say: after each round that got better.
using Say = std::function<void(int round, double cost, double cost0, const Values& values)>;
Fitted fit(const Evaluator& e, const BodyModel& m, const std::vector<int>& numbers, int rounds, const Say& say);

// How well a number is known: each part's own best value (a parabola through its cost at a few values), their middle and
// their spread over the root of their number. The readings of a run are far from independent tick to tick, so the cost's
// own curvature would claim much too much. The parts are the boots, or blocks of [loops.fit] block_ticks of each run.
struct Known {
  double middle = NAN, pm = NAN;
  struct Best {
    uint32_t part;  // the boot; the block's place
    double value;
  };
  std::vector<Best> parts;
};
Known by_boots(const Evaluator& e, const BodyModel& m, int param, const Values& at);
// (the blocks of one run are not independent either: their +- is widened by [loops.fit] block_pm_scale)
Known by_blocks(const Evaluator& e, const BodyModel& m, int param);
// A number found is another than the model's: further from it than its +- allows.
bool differs(double was, double found, double pm);
// The legs' give split one way, for the readings only have the product: what the four share is the sag, and each leg's
// own is about 1.
void share_give(double* sag, double give[4]);

// ---- the head and the tail ----------------------------------------------------------------------------------
// Which way a turn moves the mass: standing on four feet, the head turned to one side and the other in turn. A mass
// moved to his left loads his left legs, which give: the left side sinks and the roll reads + (right side up). side: +1
// or -1 at the ticks it is held there, else 0; diff: the roll at + less the roll at -; pm from the pairs; sign 0: not told.
struct Swing {
  int pairs = 0, sign = 0;
  double diff = NAN, pm = NAN;
};
Swing swing(const std::vector<int>& side, const Values& roll);

}  // namespace learn
}  // namespace kilo

#endif
