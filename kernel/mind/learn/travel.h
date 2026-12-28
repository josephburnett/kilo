// travel: how he turns, goes and rocks in a walk, against the model's travel ([model.travel]): a row per stretch of a
// walk at one setting, and the numbers the rows of many boots give.
//
// Reads, of the walk's span (learn/walk.h): the plan's feet, support and predicted attitude; TELEMETRY's yaw rate,
// attitude, correction and battery; WALK_TIMING, WALK_STOP, WALK_HEADING. Its numbers are [loops.travel]'s.
//
// What the feet ask is read as wheels: the feet on the floor travel back under the hips, each side's mean tick by tick,
// and the right side's less the left's over the track is what two wheels his feet apart would turn. That reads the
// steer, the heading hold's trim and a turn in place alike, in every build, from what was streamed. The model's turn is
// its share of the wheels and the gait's own turn (engine/heading.h). The residual is what he turned less that; the
// gait's own turn is what is left with the model's share taken off.
#ifndef KILO_MIND_LEARN_TRAVEL_H
#define KILO_MIND_LEARN_TRAVEL_H
#include <string>
#include <vector>
#include "engine/heading.h"
#include "learn/held_out.h"
#include "learn/stats.h"
#include "learn/wall.h"
#include "learn/walk.h"

namespace kilo {
namespace learn {

using engine::Motion;

// A stretch of a walk at one setting, from settle_ticks after it was set. NAN: not known.
struct Stretch {
  uint32_t boot = 0;          // the caller's: which boot, and
  double rested_mv = NAN;     // the pack at rest before the walk
  bool clocked = false;       // made by the step clock (its timing has a cadence): the gaits the model is for
  std::string gait;
  uint8_t direction = 0;      // enum walk_direction
  double speed = 0, steer = 0, period_ms = 0;
  int swing_ticks = 0;
  double from_s = 0;          // since the walk's first setting
  double seconds = 0;         // measured
  double low_mv = NAN;        // the pack's lowest reading in it
  double offset = NAN;        // the gyro's, taken off the yaw
  double yaw = NAN;           // deg/s, + left
  double wheels = NAN;        // ... what the feet ask of two wheels
  double roll_swing = NAN, roll_swing_plan = NAN;      // deg a step cycle, the most less the least: measured, as planned
  double nose_swing = NAN, nose_swing_plan = NAN;
  double corr_roll = NAN, corr_nose = NAN;  // the board's mean correction, deg (nose: TELEMETRY's pitch)
};
// offset: the gyro's as the walk begins, deg/s (GYRO_OFFSET); NAN: not known.
std::vector<Stretch> stretches_of(const Walk& w, double offset, const planner::BodyModel& m);

inline Motion motion_of(uint8_t direction) {
  return direction == KILO_WALK_DIRECTION_LEFT || direction == KILO_WALK_DIRECTION_RIGHT ? Motion::Turn : Motion::Straight;
}
// The model's turn (deg/s, + left) for what the feet ask, and the gait's own turn a stretch shows. NAN: not a gait.
double model_yaw(const planner::BodyModel& m, const std::string& gait, Motion mo, double wheels);
double own_yaw(const planner::BodyModel& m, const Stretch& s);

// What the stretches of a gait and motion say of its turn, over the boots they are from.
struct Trend {
  Weighted line;             // y = slope x + at0
  double slope_sd = NAN, at0_sd = NAN;  // over the boots drawn again; NAN: too few, or draws that lose the spread
};
struct Turning {
  int gait = 0;              // engine/gait.h kGaitTable
  Motion motion = Motion::Straight;
  int stretches = 0, unclocked = 0;  // counted: the step clock's; the planner's before it, whose gaits were others
  double seconds = 0, wheels_least = NAN, wheels_most = NAN;
  Trend by_wheels;           // yaw by wheels: the share he turns, and what he turns that nobody asked
  Trend by_speed, by_pack;   // his own turn by speed (mm/s) and by the pack at rest (V)
  struct Boot {
    uint32_t boot;
    double own;
  };
  std::vector<Boot> boots;   // his own turn, each boot's mean by seconds
  double own = NAN, own_sd = NAN;            // the mean and spread of the boots'
  // so close is the same: [loops.evidence] own_turn_tol_dps; share_tol, or two spreads of the share where that is more
  double own_tol = 0, share_tol = 0;
  double off = NAN, off_rms = NAN;           // measured less the model's
};
std::vector<Turning> turning(const std::vector<Stretch>& all, const planner::BodyModel& m);
// The share and the own turn together (Turning::by_wheels) put to the boots they were not learned from, deg/s; nothing: the feet
// turn him not at all. A boot without which the others' wheels spread too little for a line says nothing.
HeldOut turning_held_out(const std::vector<Stretch>& all, const planner::BodyModel& m, int gait, Motion mo);

// How far a gait goes of what its feet push, over the walks toward a wall that count.
bool ground_counts(double commanded_mm, double ground_err);
struct Ground {
  int n = 0;
  double mean = NAN, sd = NAN;
};
Ground ground(const Values& counted);

// The swing a step cycle, by who walked, the gait and the speed, walking straight.
struct Rock {
  bool clocked;
  std::string gait;
  double speed;
  int stretches = 0;
  double seconds = 0;
  double roll = 0, roll_plan = 0, nose = 0, nose_plan = 0;  // means by seconds
  std::vector<uint32_t> boots;
};
std::vector<Rock> rocks(const std::vector<Stretch>& all);

}  // namespace learn
}  // namespace kilo

#endif
