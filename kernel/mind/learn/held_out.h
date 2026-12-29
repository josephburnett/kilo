// held_out: how well a learned number tells what it was not learned from. A number is fitted again without each boot in
// turn and put to that boot: what is left there is the number's residual, one definition for everything that is learned.
// Beside it stand what the number the model has now leaves over the same boots (some of which it was learned from), and
// what is left with no number at all: a number that tells the boot left out no better than nothing is not known.
// Its numbers are [loops.evidence]'s.
#ifndef KILO_MIND_LEARN_HELD_OUT_H
#define KILO_MIND_LEARN_HELD_OUT_H
#include <stdint.h>
#include <array>
#include <string>
#include <vector>
#include "engine/servo_load.h"
#include "learn/pack.h"
#include "learn/play.h"
#include "learn/stats.h"
#include "limits/limits.h"

namespace kilo {
namespace learn {

// Rms, in the number's unit. NAN: under two boots (nothing is left to learn from without one).
struct HeldOut {
  int boots = 0;
  double left_out = NAN;     // each boot by the number of the others ...
  double left_out_sd = NAN;  // ... its spread over the boots drawn again
  double told = NAN;         // by the model's number
  double nothing = NAN;      // by 0
};

// What a number leaves of a boot: the sum of the squares, and of how much.
struct LeftOver {
  double square = 0, n = 0;
};
double rms_of(const std::vector<LeftOver>& boots);
double sd_of(const std::vector<LeftOver>& boots);  // over the boots drawn again

// Of n boots, for any number V: fit(k) is it without boot k, miss(value, k) what it leaves of boot k (n 0: it cannot say).
template <class V, class Fit, class Leaves>
HeldOut each_left_out(size_t n, const V& told, const V& nothing, Fit fit, Leaves miss) {
  HeldOut o;
  o.boots = (int)n;
  std::vector<LeftOver> left, as_told, none;
  for (size_t k = 0; k < n; k++) {
    if (n > 1) left.push_back(miss(fit(k), k));
    as_told.push_back(miss(told, k)), none.push_back(miss(nothing, k));
  }
  o.left_out = rms_of(left), o.left_out_sd = sd_of(left), o.told = rms_of(as_told), o.nothing = rms_of(none);
  return o;
}

// A number that is the middle of the boots' own.
enum class Middle : uint8_t { Mean, Median };
HeldOut held_out(const Values& boots, Middle by, double told);
// What each state draws the reading down (learn/pack.h), told: the model's.
HeldOut held_out(const std::vector<SagSums>& boots, const std::array<double, kLoads>& told);
// How fast each state empties the pack: a boot's rested readings less what the others' falls make of the work he did, mV
// (told: not known; nothing: a pack that does not fall).
HeldOut charge_held_out(const std::vector<BootCharge>& boots);
// What was already told before it came, each by itself: a play's dip less what the plays before it made of the move.
struct Miss {
  uint32_t boot;
  double off;
  double nothing;  // with no number
};
HeldOut held_out(const std::vector<Miss>& misses);

// ---- what he may be asked (limits/limits.h) --------------------------------------------------------------------------
// Each recorded play put to the evidence of the other boots, as the mind would have judged it.
struct Shown {
  std::string move;
  uint16_t design = 0;  // 0: a move with none (tricks/model.h move_of)
  uint8_t from = KILO_POSTURE_LIMP;  // enum posture he began it in; LIMP: a get-up, from where he lay
  uint32_t boot = 0;
  uint8_t body = 0;     // [[bodies]]
  Outcome outcome = Outcome::Stopped;
  Legs legs = Legs::None;
  int gave_group = -1;                                          // the servos that gave way
  engine::real past_s[engine::kServoGroups][engine::kLoadLevels] = {};  // asked of them (none: all 0)
  double off_deg = 0;   // the most he was off the model; 0: not known
  bool tells_loads() const;  // it is known what it asked of his servos, and they held or gave way
};
// The plays as the evidence the mind judges by (spec [limits]): those that asked the same of a group of servos are one row,
// and those of a move on one body, of one design, from one posture.
struct LoadTally {
  std::string move;
  int group = 0;
  bool gave = false;
  std::array<engine::real, engine::kLoadLevels> past_s{};
  std::vector<uint32_t> boots;  // of each play
};
struct BalanceTally {
  std::string move;
  uint8_t body = 0;
  uint16_t design = 0;
  uint8_t from = KILO_POSTURE_LIMP;
  int held = 0, off = 0, fell = 0, gave = 0;  // off: lurched too; gave: his legs gave way
  double off_deg = 0;                         // the most he was off the model in one that held
  std::vector<uint32_t> boots;
};
struct Tally {
  std::vector<LoadTally> loads;      // by group, what they asked, move
  std::vector<BalanceTally> balance;  // by move, body, design, posture
};
Tally tally(const std::vector<Shown>& plays);

// Each by the plays of its own body: what the others' evidence said of it, and on how many plays. None: the play shows nothing
// to judge it by.
struct Judged {
  bool any = false;
  limits::Verdict says;
  bool held = false;  // what he did
  // The evidence was wrong of it: it expected one that failed to hold, or one that held to fail.
  bool failed_allowed() const { return any && !held && says.says == KILO_LIMIT_SAYS_HELD; }
  bool held_refused() const { return any && held && says.expects() == KILO_MOVE_EXPECTS_FAILS; }
};
std::vector<Judged> loads_judged(const std::vector<Shown>& plays, engine::real step_s);  // his servos: held or gave way
std::vector<Judged> balance_judged(const std::vector<Shown>& plays);                     // his balance: held or failed

}  // namespace learn
}  // namespace kilo

#endif
