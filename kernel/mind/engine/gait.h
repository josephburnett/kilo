// gait: what a gait is to the engine: where in
// one cycle of the step clock each leg lifts, how long a swing lasts, the feet's
// lift, the body's height and the weight target the solver keeps. A gait is a
// table row, not a program: the step clock (engine/clock.h) turns it into lifts
// and the solver (engine/solve.h) into feet.
//
// The three gaits:
// - walk: one leg at a time in the lateral sequence LB LF RB RF (backward
//   the same cycle played back in time: RF RB LF LB), a 10-tick swing (11 and
//   12 for the longer strides above 1 x, side_cap()), a 48-tick (960 ms)
//   cycle at its own cadence, three shares of the four-foot time before a
//   hind leg's lift and one before a fore leg's (the weight crosses a
//   diagonal there); the weight kept 3.5 mm inside the three feet that stay
//   down.
// - trot: the diagonal pairs LF+RB, RF+LB, one tick on four feet between
//   them; the swing grows with the speed (8 ticks to 150 mm/s, a tick more
//   every 18 mm/s, at most 11), each pair lands where the body, falling about
//   the line between its two feet as an inverted pendulum, ends the diagonal
//   upright (pendulum_land_x(): the body model's centre of mass and its trot rock).
//   No weight target: two feet carry him, the landing balances him.
// - crawl: one leg at a time (backward reversed, as the walk), a 15-tick
//   swing, the stance from the speed (the longer side's stride up to 60 mm,
//   the cycle 108 to 200 ticks), the weight 8 mm inside.
//
// Speed is stride x cadence. Each gait has its own cadence; a goal may ask for
// another (Timing's cadence, 0.6 to 1.6 of the gait's): the stride follows
// from the speed and the cadence, and a stride past the gait's longest raises
// the cadence instead, as far as the swing allows. The longest is the longer
// side's: the heading hold's trim lengthens one side's stride and shortens the
// other's (-0.23, the left 1.23 x the mean), so the mean stride is at
// most the longest / (1 + |trim|). (Cutting the trim's longer side at the
// longest instead shortens both sides with it: the walk's feet then push
// 60 mm/s at a 72.5 setting.)
#ifndef KILO_MIND_ENGINE_GAIT_H
#define KILO_MIND_ENGINE_GAIT_H
#include <stdint.h>
#include "link/consts.h"
#include "planner/fmath.h"
#include "planner/model.h"

namespace kilo {
namespace engine {

using planner::kBuilt;
using planner::real;
using planner::kLegs;
using planner::LF;
using planner::RF;
using planner::RB;
using planner::LB;

constexpr real kTickMs = (real)KILO_TICK_MS;
constexpr real kTickS = kTickMs / (real)1000.0;

// A way of walking: which legs lift together, in what order, and by which rules. Its numbers are the model's.
struct Gait {
  const char* name;
  uint8_t n_groups;     // the legs that lift together, in the order they lift
  uint8_t group_size;
  uint8_t groups[4][2];
  bool centre_com;      // the strides centred under the model's centre of mass
  bool pendulum;        // the trot: its swing by the speed, its landing by the pendulum
  bool stance_from_speed;  // the crawl: the speed sets the cycle (slower: a longer stance), not the stride
};

constexpr int kGaits = 3;
extern const Gait kGaitTable[kGaits];  // walk, trot, crawl
inline bool is_trot(const Gait& g) { return g.pendulum; }
const Gait& default_gait();             // the trot
int gait_index(const Gait& g);         // its place in the table; 0: none of it
const Gait* find_gait(const char* name);  // by name, ignoring case; null if unknown

// A gait's numbers, from the model (spec [loops.gaits], which says what each is; planner/model.h BodyModel::gaits).
struct GaitNumbers {
  real gap_share[4];
  int swing_ticks;      // (the trot's at its slowest: it grows with the speed)
  real cycle_ticks;     // (the trot's: 2 x (swing + 1))
  real stride_mm;
  real step_h_mm;
  int body_h_256;
  real margin_mm;
  real default_mm_s;
  real stride_slew_mm;
  real cycle_max_ticks;
  real roll_max_deg;
  real roll_cost;
};
GaitNumbers numbers_of(const planner::BodyModel& m, const Gait& g);

enum class Direction : uint8_t { Forward, Back, Left, Right, March };
// By name, ignoring case ("backward", "backwards" = back); false if unknown.
bool find_direction(const char* name, Direction* out);
const char* direction_name(Direction d);

// What a gait does at a speed and cadence.
struct Timing {
  real stride_mm;    // magnitude
  int swing_ticks;
  real cycle_ticks;  // one cycle of the clock
  real stance_ticks;  // a foot's time on the ground: cycle - swing (the trot's: swing + trot_stance_plus_ticks)
  real period_ms;    // the cycle, ms
  real speed_mm_s;   // what it walks at
  real cadence;      // the cycle against the gait's own (1 = its own; > 1 faster)
};

// Where in the cycle (0..1) each leg lifts, for a w-tick swing in a cycle of `cycle` ticks: each
// group after its share of the four-foot time, then its swing. reverse: the cycle played backward in
// time (the walk and the crawl backward: RF RB LF LB, the weight crossing where it crosses forward;
// in the forward order the walk backward waited for its weight a fifth to a third of the time and
// pushed 0.69-0.88 of its speed, the crawl 0.76-0.84, the body model's simulation).
void offsets(const planner::BodyModel& m, const Gait& g, int w, real cycle, real out[kLegs], bool reverse = false);

// The trot's swing at |speed| (the build-up's target).
int trot_swing_for(const planner::BodyModel& m, real speed_mm_s);
// The trot's pendulum: on a diagonal pair the body falls sideways about the line between the two feet
// down, an inverted pendulum from upright at the diagonal's start. Its mass is the body model's centre
// of mass standing at the gait's height (mm ahead of the shoulders' middle, mm above the floor), and it
// rocks as if each diagonal lasted the model's trot_rock_extra_ms longer than the plan's two-foot
// ticks (the rotation runs on through the touchdown).
struct Pendulum {
  real com_x_mm, com_h_mm, extra_ms;
};
Pendulum trot_pendulum(const planner::BodyModel& m, const Gait& g);
// Its gain for a w-tick swing, and where a pair walking at v (+ forward) lands for no tip (mm ahead
// of its shoulder): com_x + k v tau.
real pendulum_k(const Pendulum& p, int swing_ticks);
real pendulum_land_x(const Pendulum& p, int swing_ticks, real speed_mm_s);
// The tip a diagonal ends with (degrees of roll, + toward the front foot in the air) for a pair that landed
// land_mm ahead of its shoulders: 0 at pendulum_land_x. The mass starts the diagonal (com_x - land) from the line
// between the feet down, crosses it with the walk and falls about it.
real pendulum_tip_deg(const planner::BodyModel& m, const Pendulum& p, int swing_ticks, real speed_mm_s, real land_mm);

real default_speed(const planner::BodyModel& m, const Gait& g);
// The longest stride a side may take in a w-tick swing: the gait's longest, at most swing_mm_per_tick
// of swing (the walk and the crawl, forward and backward; the trot's swing has its own rule).
real side_cap(const planner::BodyModel& m, const Gait& g, int swing_ticks);
// The slowest and fastest speed timing() gives at the gait's own cadence.
void speed_range(const planner::BodyModel& m, const Gait& g, real* lo, real* hi);
// The timing for |speed|, clamped to what the gait can do; cadence 0: the gait's own. bend: the
// strides' standing left-right difference walking forward or back (the heading hold's trim,
// side_strides()): the walk and the crawl keep the longer side's stride within the gait's longest by
// a quicker cadence, so the feet still push at the speed asked (until the cadence reaches its
// shortest cycle: then slower, and speed_mm_s says how fast).
Timing timing(const planner::BodyModel& m, const Gait& g, real speed_mm_s, Direction d = Direction::Forward, real cadence = 0, real bend = 0);
// (left, right) stride, + = the feet push the body forward: forward and back
// both sides, bent by steer (-1..1, + left: the left side's stride less steer
// x its size, the right's plus it, both scaled down together when the longer
// passes cap > 0); left and right turn in place ([loops.heading] turn_stride_frac of the stride, the
// left side back and the right forward turning left), bent the same way (the
// heading hold's trim: + turns left more, right less); march in place (steer
// ignored).
void side_strides(const planner::BodyModel& m, Direction d, real stride, real out[2], real steer = 0, real cap = 0);

}  // namespace engine
}  // namespace kilo

#endif
