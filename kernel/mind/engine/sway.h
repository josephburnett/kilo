// sway: what a walk's plan has him do that a sensor sees, and how far off it he is. Two stages (protocol/streams.toml).
//
//   walk_sway   predict   for each tick of the plan (engine/solve.h): the attitude TELEMETRY should read then, the turn
//                         and the way. The watch compares him with it (watch/watch.h, the same three stages as for a
//                         trick), the heading hold with its turn (engine/heading.h), the odometry adds up its way.
//   walk_lean   residual  a reading less the attitude of the plan's feet alone (the sway's, with its swing put back), less
//                         its running mean: what holds a lift back and lands a foot early (the solver's gate and catch).
//                         It asks nothing of the watch: a watch that ended leaves no old lean for them to go by.
//
// The sway. The attitude the plan's feet give (planner::fit_attitude) is not his: with two feet down, or three and the
// weight near their edge, he falls about them until the next foot takes him. So he is a body on four legs, each a spring
// and a damper that pushes and never pulls ([model.sway]); the mass, where it is and how it is spread are the model's.
// The feet are the ones sent, as the servos answer them ([model] servo_lag_ms dead, then servo_tau_ms). Nothing says
// which feet are down: a lifted foot carries nothing because it is short, and one that comes down carries as it
// arrives. Height, pitch and roll move, small angles; he turns over his feet, which do not slip, so the mass's height
// counts in the inertia and pulls him further over: the trot lands by it (engine/solve.h).
// A plan that tips the model over (past the attitude a POSE may carry; the small angles hold no further) says nothing
// of him: it stands up again and goes on, and the step is counted (overs). If he does go over, he is off it by all of it.
// Not in it: the board's correction, that the feet slip, that the legs differ.
//
// The turn is what his strides ask: the two sides' push as two wheels under his feet would turn, times the model's
// share ([model.travel] *_steer_frac, *_turn_frac). The gait's own turn is the heading hold's to know. The way is the
// feet's push, times *_ground_frac. Both as the servos answer them.
//
// Attitudes as TELEMETRY's: pitch nose down +, roll right side up +, on what the sensor reads level.
#ifndef KILO_MIND_ENGINE_SWAY_H
#define KILO_MIND_ENGINE_SWAY_H
#include <stdint.h>
#include "engine/solve.h"
#include "state/reading.h"

namespace kilo {
namespace watch {
struct Path;
struct Residual;
}
namespace engine {

constexpr int kRollAxis = 0, kPitchAxis = 1;  // watch/stages.h kRoll, kPitch

// How far the feet that are on the ground at both ends of a tick went back under the hips in it (mm; his body
// ahead by as much). The one definition of a walk's push: the odometry's, the turn's.
struct Push {
  bool any = false, both = false;  // a foot was down through it; one on each side
  real mean = 0;                   // over the feet
  real side[2] = {};               // over each side's: left, right
};
Push push_of(const int16_t before_xq[kLegs], uint8_t before_support, const int16_t xq[kLegs], uint8_t support);

struct Sway {
  bool any = false;
  uint32_t tick = 0;
  int16_t at[2] = {};       // what TELEMETRY should read at this tick, a16
  Attitude plane = {0, 0};  // the attitude of the plan's feet alone, the servos' answer in it (TickPlan pitch, roll)
  real turn_dps = 0;        // the yaw rate the strides ask, the model's share of it (+ left)
  real push_mm = 0, travel_mm = 0;  // ahead in this tick, by the feet and over the ground (as sent, not as answered)
  // How much of at[] is his sway: less the plan's feet and what the sensor reads level (level: [model.correction] imu_*).
  real level[2] = {};
  real swing_deg(int axis) const { return (real)at[axis] / 16 - level[axis] - (axis == kRollAxis ? plane.roll : plane.pitch); }
  uint8_t carries = 0;      // bit i: foot i carries him
  real room_deg[2] = {};    // he tips so far to a side, to an end, all feet down, before his weight is over the edge

  // carried from tick to tick
  static constexpr int kMostAhead = 64;  // ticks it is followed ahead at most (engine/solve.h trot_shift()): two of the longest steps and the servos' answer
  static constexpr int kSent = 8;  // the feet sent last, the newest first: more than the servos' dead time
  int n = 0;
  real sent_x[kSent][kLegs] = {}, sent_z[kSent][kLegs] = {};
  real wheels[kSent] = {};          // the sides' push as wheels, deg/s
  real x[kLegs] = {}, z[kLegs] = {};  // where the servos have the feet
  real h = 0, vh = 0;               // the height of the hips' plane above the floor at the centre of mass, mm
  real tilt[2] = {}, vt[2] = {};    // the plane's slopes: tan roll, tan pitch (planner/model.h plane_coeffs)
  real answered_dps = 0;
  uint32_t overs = 0;               // how often the model went over in this walk
  int16_t xq[kLegs] = {};
  uint8_t support = 0;
};

// One tick more: the plan's, in this gait (the table's index) and motion; or the solver's last, on its own model (walk_sway()
// is that).
void sway(const BodyModel& m, const TickPlan& plan, int gait, bool turning, const Sway& before, Sway* out);
void sway(const Solver& plan, const Sway& before, Sway* out);
void walk_sway(const state::Body& body, const Solver& plan, const Sway& before, Sway* out);

// The watch's path of a walk (watch/stages.h): one way, whose end is the sway of the reading's tick.
void walk_path(watch::Path* path);
void walk_on(const Sway& s, watch::Path* path);

// Degrees. err: off the plan's feet, less offset, the running mean of that.
struct Lean {
  uint16_t tick = 0;
  uint32_t n = 0;
  real err[2] = {}, offset[2] = {};
};
void walk_lean(const state::Body& body, const state::Reading& reading, const Sway& sway, const Lean& before, Lean* out);

}  // namespace engine
}  // namespace kilo

#endif
