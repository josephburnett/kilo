// heading: the heading hold (docs/walking-and-balance.md §17). Walking with no
// steer asked, the mind keeps the heading he started with; turning in place, it
// turns him at the rate the plan says. One loop for both: the gyro's yaw rate
// (TELEMETRY rate_yaw, less the gyro's resting offset) adds up to how far he
// has turned, the held heading moves at the plan's rate (0 walking straight),
// and a trim bends the left and right strides against the difference, the same
// way a steer does (Solver::set_trim, gait.h side_strides()).
//
// - The gyro's offset (GyroBias): the gyro reads a small rate when nothing
//   turns, and it wanders (boot 19: -0.75 deg/s just after power-on, +0.19
//   four minutes later). It is learned whenever he is still between walks
//   (the pitch and roll rates under kStillDps), the latest seconds counting
//   most, and taken off every reading.
// - The plan's rate (hold_plan()): walking straight 0; turning in place the
//   model's: [model.travel] *_turn_frac of what two wheels LEG_W_MM apart turn
//   for the sides' push (each side kTurnFrac of the gait's stride, one forward,
//   one back: 2 kTurnFrac v / LEG_W_MM), + left, as far as the solver's strides
//   have come to it (the turn's first steps, a turn the other way).
// - The hold: a proportional and integral loop on the heading error, slow
//   (settling over about two of the walk's cycles, 2 s) so that it bends the
//   step, never the board's balance correction, which acts within 0.1 s. Its
//   gain follows from the model: a trim u at speed v turns him, walking
//   straight, steer_turn_frac x 2 u v / LEG_W_MM, turning in place
//   *_turn_frac x 2 kTurnFrac u v / LEG_W_MM more to the left. The error is
//   smoothed over half a cycle (each foot turns him a little and the next
//   turns him back). The trim is bounded (kTrimMax, inside the remote's own
//   steering range), and so is the error it answers (a heading pushed further
//   off than kErrMaxDeg, by a hand or a bump, is followed, not fought).
// - Its integral part is the gait's own turn (deg/s, + left): what he turns
//   that the strides do not ask for, a measurement of the robot's own
//   left-right difference, which the trim steers off (-own / gain). It is
//   learned in deg/s, not as a trim, because the floor says it is the same
//   deg/s at every speed (the walk: +3.4 at 23.2 mm/s, +3.0 at 58, +3.4 at 72.5;
//   [model.travel] walk_yaw_dps), so it carries over a speed change. A walk
//   starts from the last walk's in that gait and motion (straight, turning in
//   place: the Walker keeps them, starting from the model's *_yaw_dps and
//   *_turn_yaw_dps), and the walk's end logs it with the rate planned and the
//   rate he turned. At its bound the trim stops learning further that way.
// - A steer asked (A6, C6 walking), marching or a stop: no hold; the learned
//   turn stays steered off, and when the walk is straight again the heading
//   he has then is the one he holds. So a steering key changes the heading
//   he holds.
#ifndef KILO_MIND_ENGINE_HEADING_H
#define KILO_MIND_ENGINE_HEADING_H
#include <stdint.h>
#include "engine/solve.h"

namespace kilo {
namespace engine {

constexpr real kStillDps = 2;         // pitch and roll rates under this (deg/s): he is still
constexpr real kBiasStep = (real)0.02;  // a still reading's weight in the offset (25 a second: about 2 s)
constexpr real kBiasClip = 1;         // a reading counts at most this far (deg/s) from the offset
constexpr uint32_t kBiasKnown = 25;   // still readings before the offset is taken as known
constexpr real kTrimMax = (real)0.6;  // the trim's bound (a steer: the remote's own go to 1)
constexpr real kErrMaxDeg = 20;       // further off than this, the held heading follows him
constexpr real kHoldWn = (real)0.5;   // rad/s: the loop's speed (at most; slower for a slow cycle)
constexpr real kHoldZeta = 1;
constexpr real kHoldMinSpeed = 5;     // mm/s: slower, no hold
constexpr real kSettleS = 3;          // the walk's end reports the turn after this much of the hold

// The gyro's resting offset about the up axis (deg/s), learned while he is still.
// The offset is seeded from the mean of kBiasKnown still readings in a row taken while the board runs
// normally (mode IDLE: not booting, not being flashed), never from one; once known, a reading more than
// 3 kBiasClip from it is a turn and does not count, but kBiasReseed still readings in a row that agree with
// each other (within 2 kBiasClip) and not with the offset replace it: a bad seed does not stick (boot 22: one
// reading at 2.4 s during the board's flash, then 208 true still readings refused; the first trot turned 26
// deg left while the hold said -1.6).
constexpr uint32_t kBiasReseed = 50;
class GyroBias {
 public:
  // One TELEMETRY's rates (deg/s), outside a walk; normal: the board in its normal running (mode IDLE).
  void add(real yaw, real pitch_rate, real roll_rate, bool normal = true);
  bool known() const { return n_ >= kBiasKnown; }
  real bias() const { return bias_; }
  uint32_t reseeds() const { return reseeds_; }

 private:
  real bias_ = 0;
  uint32_t n_ = 0;
  real run_sum_ = 0, run_lo_ = 0, run_hi_ = 0;  // still readings in a row: the seed's, or those refused
  uint32_t run_n_ = 0;
  uint32_t reseeds_ = 0;
};

// What the walk asks of the heading now (hold_plan()).
enum class Motion : uint8_t { Straight, Turn };
struct HoldPlan {
  bool hold = false;     // held now: straight with no steer asked, or turning in place; not stopping, not
                         // changing gait, not marching, at kHoldMinSpeed or more
  Motion motion = Motion::Straight;  // which own turn the walk's direction has (forward, back: straight)
  real rate_dps = 0;     // the turn the plan asks now (+ left)
  real gain_dps = 0;     // deg/s more to the left for a trim of +1 (0: none, marching)
  real cycle_s = 1;
};
// The plan for the solver's walk as it is now, from its model ([model.travel]).
HoldPlan hold_plan(const Solver& s);
// The motion a direction walks: left and right turn in place, the rest straight.
inline Motion motion_of(Direction d) {
  return d == Direction::Left || d == Direction::Right ? Motion::Turn : Motion::Straight;
}
// The gait's own turn in the model ([model.travel] *_yaw_dps, *_turn_yaw_dps), gait the kGaitTable index.
real model_own_dps(const planner::BodyModel& m, int gait, Motion mo);
// The trim that steers off an own turn at this gain, within kTrimMax (0 for no gain).
real trim_for(real own_dps, real gain_dps);
// The gain walking straight in gait g at speed v: what hold_plan() says of a straight walk.
real straight_gain_dps(const planner::BodyModel& m, const Gait& g, real speed_mm_s);

class HeadingHold {
 public:
  static constexpr real kOwnMaxDps = 30;  // the own turn learned at most this (deg/s)
  // A walk starts: no heading turned yet, the gait's own turn from the last walk (or the model).
  void start(real own_dps);
  // Another gait or motion within the walk: its own turn; the heading turned so far is kept, the hold's
  // time and its settled rate start again.
  void relearn(real own_dps);
  // One reading of the gyro, less its offset (deg/s, + = the nose turning left), for dt_s seconds.
  void add(real yaw_dps, real dt_s);
  // Before each wake's planned ticks: the trim the solver's strides take (Solver::set_trim), from the
  // walk as the solver has it now (hold_plan()).
  void apply(Solver& s);

  bool holding() const { return holding_; }
  Motion motion() const { return motion_; }        // the motion of the walk's direction, as last applied
  real heading() const { return heading_; }        // degrees turned since the walk began (+ left)
  real error() const { return heading_ - target_; }  // ...from the heading held
  real trim() const { return trim_; }              // the steer added now
  real learned() const { return learned_; }        // its integral part: the gait's own turn, deg/s (+ left)
  real plan_dps() const { return rate_; }          // the turn the plan asks now
  real held_s() const { return held_s_; }          // seconds held
  // The mean yaw rate while held, after the first kSettleS of it, and the plan's over the same time
  // (deg/s); false if too short.
  bool settled_rate(real* dps, real* plan_dps = nullptr) const;
  bool at_bound() const { return bound_; }         // the trim reached kTrimMax this walk

 private:
  real heading_ = 0, target_ = 0, ef_ = 0;
  real learned_ = 0, trim_ = 0;
  real rate_ = 0;       // the plan's turn now (deg/s)
  real gain_ = 0;       // deg/s of turn per unit of trim
  real filter_s_ = 1;   // the error's smoothing
  real wn_ = kHoldWn;
  Motion motion_ = Motion::Straight;
  bool holding_ = false, bound_ = false;
  real held_s_ = 0, settled_s_ = 0, settled_deg_ = 0, settled_plan_deg_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
