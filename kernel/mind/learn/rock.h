// rock: how a straight trot rocks him against the model's pendulum (engine/gait.h trot_pendulum, whose extra time is
// [model.travel] trot_rock_extra_ms): every diagonal of the walks, the tip a group of like ones ends with, and the extra
// time that fits the groups best. Its numbers are [loops.rock]'s.
//
// Reads, of the walk's span (learn/walk.h): the plan's support; the feet as sent, the key that played for each tick;
// TELEMETRY's roll and mode; WALK_TIMING, WALK_STOP, WALK_BEGIN (the mind's build).
#ifndef KILO_MIND_LEARN_ROCK_H
#define KILO_MIND_LEARN_ROCK_H
#include <stdint.h>
#include <string>
#include <vector>
#include "learn/held_out.h"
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
};
std::vector<Diagonal> diagonals_of(const Walk& w);

// The tip like diagonals end with (deg, + toward the front foot in the air): each one's roll, its mean taken out and
// signed by which pair is in the air, averaged tick by tick; half that average's swing, signed by where it is two ticks
// after the touchdown against where it started.
double tip_of(const std::vector<const Diagonal*>& like);

struct RockGroup {  // like ones: of one build, direction, speed, stride, swing and lift
  Diagonal like;    // (its roll: none)
  int lift = 0, diagonals = 0;
  std::vector<uint32_t> boots;
  double land = 0, tip = 0, tip_sd = 0;  // sd: over its diagonals drawn again
  double model = 0;                      // the pendulum's tip, held softly at the catch
};
struct RockSays {
  std::vector<RockGroup> groups;
  int few = 0;             // diagonals in groups of fewer than least
  double catch_deg = 0, rms = NAN;       // of the groups less the model
  double fitted_rms = NAN;               // ... of those the number is fitted to (fitted_swing_ticks, fitted_lift_mm)
  int fitted = 0;
  double best_extra_ms = NAN, best_rms = NAN;  // the number that fits those best; NAN: under fit_groups of them
  double longer_off = NAN;               // the longer swings' mean, measured less the model
};
RockSays rocking(const std::vector<Diagonal>& all, const planner::BodyModel& m);

// How well the number that fits the others' trots best tells a boot's tips (deg), over the trots it is fitted to; nothing: no
// extra time. sd: the number's own spread, by its fits without each boot (the jackknife's: they are of nearly the same boots).
HeldOut rock_held_out(const std::vector<Diagonal>& all, const planner::BodyModel& m, double* sd_ms);

// The pendulum's tips at extra_ms against the groups', held softly at the catch that fits them best, where the lifted
// feet catch him (catch x tanh(tip / catch)): the rms and that catch.
struct Catch {
  double rms = INFINITY, deg = 0;
};
Catch caught(const std::vector<RockGroup>& groups, const planner::BodyModel& m, double extra_ms);

}  // namespace learn
}  // namespace kilo

#endif
