// heading: the heading hold. Walking with no
// steer asked, the mind keeps the heading he started with; turning in place, it
// turns him at the rate the plan says. One loop for both: the gyro's yaw rate
// (TELEMETRY rate_yaw, less the gyro's resting offset) adds up to how far he
// has turned, the held heading moves at the plan's rate (0 walking straight),
// and a trim bends the left and right strides against the difference, the same
// way a steer does (Solver::set_trim, gait.h side_strides()).
//
// - The gyro's offset (GyroBias): the gyro reads a small rate when nothing
//   turns, and it wanders (-0.75 deg/s just after power-on, +0.19
//   four minutes later). It is learned whenever he is still between walks
//   (perception/stillness.h Level), the latest seconds counting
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
//   straight, the gait's *_steer_frac x 2 u v / LEG_W_MM, turning in place
//   *_turn_frac x 2 kTurnFrac u v / LEG_W_MM more to the left. The error is
//   smoothed over half a cycle (each foot turns him a little and the next
//   turns him back). The trim is bounded (kTrimMax, inside the remote's own
//   steering range), and so is the error it answers (a heading pushed further
//   off than kErrMaxDeg, by a hand or a bump, is followed, not fought).
// - Its integral part is the gait's own turn (deg/s, + left): what he turns
//   that the strides do not ask for, a measurement of the robot's own
//   left-right difference, which the trim steers off (-own / gain). It is
//   learned in deg/s, not as a trim, because the floor says it is the same
//   deg/s at every speed (the walk's shows no trend from 23 to 64 mm/s;
//   [model.travel] walk_yaw_dps), so it carries over a speed change. A walk
//   starts from the last walk's in that gait and motion (straight, turning in
//   place: it keeps them, starting from the model's *_yaw_dps and
//   *_turn_yaw_dps), and the walk's end logs it with the rate planned and the
//   rate he turned. At its bound the trim stops learning further that way.
// - A steer asked (A6, C6 walking), marching or a stop: no hold; the learned
//   turn stays steered off, and when the walk is straight again the heading
//   he has then is the one he holds. So a steering key changes the heading
//   he holds.
// As stages (protocol/streams.toml). gyro_offset runs on every reading between walks. walk_hold runs on every reading of
// a walk, and before a tick is planned with none come (so a change asked is answered at once): it predicts the turn (the
// model's share of what the strides ask, engine/sway.h, and the own turn as learned), takes the gyro's less it, and
// makes the trim. What the model has wrong shows in that residual by gait and speed: `kilo log walks`.
#ifndef KILO_MIND_ENGINE_HEADING_H
#define KILO_MIND_ENGINE_HEADING_H
#include <stdint.h>
#include "engine/solve.h"

namespace kilo {
namespace state {
struct Reading;
struct Sensed;
}
namespace engine {

// The loop's numbers (spec [loops.heading], which says what each is).
constexpr real kBiasStep = (real)KILO_LOOP_HEADING_OFFSET_STEP;
constexpr real kBiasClip = (real)KILO_LOOP_HEADING_OFFSET_CLIP_DPS;
constexpr real kBiasTurn = (real)KILO_LOOP_HEADING_OFFSET_TURN_DPS;
constexpr real kBiasAgree = (real)KILO_LOOP_HEADING_OFFSET_AGREE_DPS;
constexpr uint32_t kBiasKnown = KILO_LOOP_HEADING_OFFSET_SEED_READINGS;
constexpr uint32_t kBiasReseed = KILO_LOOP_HEADING_OFFSET_RESEED_READINGS;
constexpr real kTrimMax = (real)KILO_LOOP_HEADING_TRIM_MAX;
constexpr real kErrMaxDeg = (real)KILO_LOOP_HEADING_ERROR_MAX_DEG;
constexpr real kErrFilterCycles = (real)KILO_LOOP_HEADING_ERROR_FILTER_CYCLES;
constexpr real kErrFilterMinS = (real)KILO_LOOP_HEADING_ERROR_FILTER_MIN_S;
constexpr real kHoldWn = (real)KILO_LOOP_HEADING_SPEED_RAD_S;
constexpr real kHoldWnPerCycle = (real)KILO_LOOP_HEADING_SPEED_RAD_PER_CYCLE;
constexpr real kHoldZeta = (real)KILO_LOOP_HEADING_DAMPING;
constexpr real kHoldMinSpeed = (real)KILO_LOOP_HEADING_WALK_MIN_MM_S;
constexpr real kOwnMaxDps = (real)KILO_LOOP_HEADING_OWN_MAX_DPS;
constexpr int64_t kLostTicksMax = KILO_LOOP_HEADING_LOST_TICKS_MAX;
constexpr real kSettleS = (real)KILO_LOOP_HEADING_SETTLE_S;
constexpr real kSettledMinS = (real)KILO_LOOP_HEADING_SETTLED_MIN_S;

// The gyro's resting offset about the up axis (deg/s), learned while he is still.
// The offset is seeded from the mean of kBiasKnown still readings in a row taken while the board runs
// normally (mode IDLE: not booting, not being flashed), never from one; once known, a reading more than
// kBiasTurn from it is a turn and does not count, but kBiasReseed still readings in a row that agree with
// each other (within kBiasAgree) and not with the offset replace it: a bad seed does not stick (one
// reading at 2.4 s during the board's flash, then 208 true still readings refused; the first trot turned 26
// deg left while the hold said -1.6).
class GyroBias {
 public:
  // One TELEMETRY's yaw rate (deg/s), outside a walk; still: he is still (Kilo::now.sensed.still, Still::Level) with
  // the board in its normal running (mode IDLE).
  void add(real yaw, bool still);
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
// The share he turns of what two wheels under his feet would, walking straight with a steer or turning in place; and what
// those wheels turn, the sides at -v and v mm/s (deg/s, + left).
real model_wheel_share(const planner::BodyModel& m, int gait, Motion mo);
real wheels_dps(const planner::BodyModel& m, real v);
// The trim that steers off an own turn at this gain, within kTrimMax (0 for no gain).
real trim_for(real own_dps, real gain_dps);
// The gain walking straight in gait g at speed v: what hold_plan() says of a straight walk.
real straight_gain_dps(const planner::BodyModel& m, const Gait& g, real speed_mm_s);

struct Sway;

class HeadingHold {
 public:
  // model: what each gait's own turns are until a walk has shown them.
  explicit HeadingHold(const planner::BodyModel& model);
  // A walk starts: no heading turned yet. (The first apply() takes up its gait's own turn.)
  void start();
  // One reading of the gyro, less its offset (deg/s, + = the nose turning left), for dt_s seconds.
  void add(real yaw_dps, real dt_s);
  // Before a tick is planned: the trim the solver's strides are to take (Solver::set_trim), from the walk as the
  // solver has it now (hold_plan()). Another gait or motion within the walk takes up its own turn: the heading
  // turned so far is kept, the hold's time and its settled rate start again.
  void apply(const Solver& s);

  bool holding() const { return holding_; }
  Motion motion() const { return motion_; }        // the motion of the walk's direction, as last applied
  real heading() const { return heading_; }        // degrees turned since the walk began (+ left)
  real error() const { return heading_ - target_; }  // ...from the heading held
  real trim() const { return trim_; }              // the steer added now
  real learned() const { return learned_; }        // its integral part: the gait's own turn, deg/s (+ left)
  // The own turn of a gait (kGaitTable's index) and motion, as learned so far: walks before, this one.
  real own(int gait, Motion mo) const { return key_ == gait * 2 + (int)mo ? learned_ : own_[gait][(int)mo]; }
  int key() const { return key_; }                 // whose own turn it learns: gait x 2 + motion; -1: no walk yet
  real gain_dps() const { return gain_; }          // deg/s the model has a trim of 1 turn him
  // The last reading's yaw rate as the model has it, and the gyro's less that (deg/s); read: this run had a new one.
  bool read() const { return read_; }
  uint16_t tick() const { return tick_; }
  real expected_dps() const { return expected_; }
  real off_dps() const { return off_; }
  real plan_dps() const { return rate_; }          // the turn the plan asks now
  real held_s() const { return held_s_; }          // seconds held
  // The mean yaw rate while held, after the first kSettleS of it, and the plan's over the same time
  // (deg/s); false if too short.
  bool settled_rate(real* dps, real* plan_dps = nullptr) const;
  bool at_bound() const { return bound_; }         // the trim reached kTrimMax this walk

 private:
  friend void walk_hold(const state::Body&, const state::Reading&, const GyroBias&, const Solver&, const Sway&, const HeadingHold&,
                        HeadingHold*);
  real own_[kGaits][2] = {};
  int key_ = -1;
  bool read_ = false, has_tick_ = false;
  uint16_t tick_ = 0, counted_ = 0;  // the last run's reading; the last one that counted, when has_tick_
  real expected_ = 0, off_ = 0;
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

void gyro_offset(const state::Body& body, const state::Reading& reading, const state::Sensed& still, const GyroBias& before,
                 GyroBias* out);
void walk_hold(const state::Body& body, const state::Reading& reading, const GyroBias& offset, const Solver& plan,
               const Sway& sway, const HeadingHold& before, HeadingHold* out);

}  // namespace engine
}  // namespace kilo

#endif
