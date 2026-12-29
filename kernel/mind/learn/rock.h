// rock: how a straight trot rocks him against how the model has him sway (engine/sway.h, by which the trot lands its feet):
// every diagonal of the walks, and the tip a group of like ones ends with, as he read it and as the model had it. Its
// numbers are [loops.rock]'s.
//
// Reads, of the walk's span (learn/walk.h): the plan's support; the feet as sent, the key that played for each tick;
// TELEMETRY's roll and mode; WALK_TIMING, WALK_STOP, WALK_BEGIN (the mind's build).
#ifndef KILO_MIND_LEARN_ROCK_H
#define KILO_MIND_LEARN_ROCK_H
#include <stdint.h>
#include <math.h>
#include <string>
#include <vector>
#include "learn/stats.h"
#include "learn/walk.h"
#include "planner/model.h"

namespace kilo {
namespace learn {

// The plan's two-foot ticks of one pair of a straight, unsteered trot, from a four-foot tick to the next, settle_ticks or
// more after its speed was set, whole and streamed.
struct Diagonal {
  uint32_t boot = 0;      // the caller's
  uint32_t build = 0;     // the mind that walked him; 0: not said
  int64_t tick = 0;
  uint8_t direction = 0;  // enum walk_direction
  double speed = 0, stride = 0;
  int swing_ticks = 0;    // the two-foot ticks and the touchdown
  double lift = 0, land = 0;  // mm: how high the pair in the air went; where the standing pair had landed
  int sign = 0;           // + the front foot in the air is the left
  Values roll;            // measured, from the tick before it to two after its pair's touchdown (swing_ticks + 4)
  Values sway;            // ... and by the model, at the same ticks
};
std::vector<Diagonal> diagonals_of(const Walk& w, const planner::BodyModel& m);

// The tip like diagonals end with (deg, + toward the front foot in the air): each one's roll (or sway), its mean taken out
// and signed by which pair is in the air, averaged tick by tick; half that average's swing, signed by where it is two ticks
// after the touchdown against where it started.
double tip_of(const std::vector<const Diagonal*>& like, Values Diagonal::*of = &Diagonal::roll);

struct RockGroup {  // like ones: of one build, direction, speed, stride, swing and lift
  Diagonal like;    // (its rolls: none)
  int lift = 0, diagonals = 0;
  std::vector<uint32_t> boots;
  double land = 0, tip = 0, tip_sd = 0;  // sd: over its diagonals drawn again
  double model = 0;                      // the sway's tip
};
struct RockSays {
  std::vector<RockGroup> groups;
  int few = 0;       // diagonals in groups of fewer than least
  double rms = NAN;  // of the groups less the model
};
RockSays rocking(const std::vector<Diagonal>& all);

}  // namespace learn
}  // namespace kilo

#endif
