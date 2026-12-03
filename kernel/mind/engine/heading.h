// heading: the heading hold (docs/walking-and-balance.md §17). Walking with no
// steer asked, the mind keeps the heading he started with: the gyro's yaw rate
// (TELEMETRY rate_yaw, less the gyro's resting offset) adds up to how far he
// has turned, and a trim bends the left and right strides against it, the
// same way a steer does (Solver::set_trim, gait.h side_strides()).
//
// - The gyro's offset (GyroBias): the gyro reads a small rate when nothing
//   turns, and it wanders (boot 19: -0.75 deg/s just after power-on, +0.19
//   four minutes later). It is learned whenever he is still between walks
//   (the pitch and roll rates under kStillDps), the latest seconds counting
//   most, and taken off every reading.
// - The hold: a proportional and integral loop on the heading error, slow
//   (settling over about two of the walk's cycles, 2 s) so that it bends the
//   step, never the board's balance correction, which acts within 0.1 s. Its
//   gain follows from the model: a steer s at speed v turns him
//   steer_turn_frac x 2 s v / LEG_W_MM ([model.travel]). The error is
//   smoothed over half a cycle (each foot turns him a little and the next
//   turns him back). The trim is bounded (kTrimMax, inside the remote's own
//   steering range), and so is the error it answers (a heading pushed further
//   off than kErrMaxDeg, by a hand or a bump, is followed, not fought).
// - Its integral part is the learned trim: the steer that walks him straight,
//   a measurement of the robot's own left-right difference. A walk starts
//   from the last walk's in that gait (the Walker keeps them, starting from the
//   model's [model.travel] *_steer_trim), and the walk's end logs it.
// - A steer asked (A6, C6), a turn in place, marching or a stop: no hold; the
//   learned trim stays on the strides, and when the walk is straight again
//   the heading he has then is the one he holds. So a steering key changes
//   the heading he holds.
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

class HeadingHold {
 public:
  // A walk (or the next gait in it) starting from this learned trim.
  void start(real learned);
  // One reading of the gyro, less its offset (deg/s, + = the nose turning left), for dt_s seconds.
  void add(real yaw_dps, real dt_s);
  // Before each wake's planned ticks: the trim the solver's strides take (Solver::set_trim), from the
  // walk as the solver has it now (direction, steer asked, speed, stopping) and the model's turn.
  void apply(Solver& s, real track_mm, real turn_frac);

  bool holding() const { return holding_; }
  real heading() const { return heading_; }        // degrees turned since the walk began (+ left)
  real error() const { return heading_ - target_; }  // ...from the heading held
  real trim() const { return trim_; }              // the steer added now
  real learned() const { return learned_; }        // its integral part: the steer that walks him straight
  real held_s() const { return held_s_; }          // seconds held
  // The mean yaw rate while held, after the first kSettleS of it (deg/s); false if too short.
  bool settled_rate(real* dps) const;
  bool at_bound() const { return bound_; }         // the trim reached kTrimMax this walk

 private:
  real heading_ = 0, target_ = 0, ef_ = 0;
  real learned_ = 0, trim_ = 0;
  real gain_ = 0;       // deg/s of turn per unit of steer at the walk's speed
  real filter_s_ = 1;   // the error's smoothing
  real wn_ = kHoldWn;
  bool holding_ = false, bound_ = false;
  real held_s_ = 0, settled_s_ = 0, settled_deg_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
