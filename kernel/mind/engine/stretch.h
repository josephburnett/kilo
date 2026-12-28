// stretch: the random mode's stretch as a goal.
//
// The original Nybble's "str" posture, as wishes on the body model, made each
// time it is asked for at the tempo and depth asked: from STAND (or from SIT,
// through the engine's own posture moves, engine/posture.h, up and back down)
// 1. down into the stretch: the front feet forward along the floor until the
//    legs are straight out in front (kFrontReachMm ahead of the shoulders,
//    kFrontDropMm below them: the chest low), the hind legs at their standing
//    depth with the feet kHindDx forward under him (the rear stays high),
//    the head up (kStretchTilt), the tail low; `depth` < 1 goes only that
//    share of the way (the front feet stop on the straight line there);
// 2. held, the last part of the hold the shake: an overlay on the held pose
//    (Shake): both hind feet amp_mm forward and back together, the tail with
//    them, `cycles` swings: a little shake
//    before he comes back up;
// 3. back to STAND (or SIT) no quicker than the body's own posture change.
// The joints come from the model's leg (IK, BodyModel::ik); the rest finder
// (engine/rest.h) follows the whole trick and refuses it when the centre of
// mass comes within kStretchMarginMm of the edge of what carries him or
// something but the feet, knees, haunches and tail touches the floor.
// The head's clearance from the front legs (at least 10 mm) and the
// dynamics are checked on the laptop (mind/tests/test_engine_tricks.py).
#ifndef KILO_MIND_ENGINE_STRETCH_H
#define KILO_MIND_ENGINE_STRETCH_H
#include <stdint.h>
#include "engine/not_made.h"
#include "engine/posture.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

// A small oscillation put on a held pose: both hind feet amp_mm forward and back (the rear back and
// forth over them), the tail tail_deg to each side in step; cycles full swings of 2 x half_ticks
// ticks, eased in and out over half a swing (kilo.tricks.alive_set's shake before step 4).
struct Shake {
  real amp_mm = 4;
  int half_ticks = 5;   // 100 ms: the servos (120 ms late, 70 ms to close 63 %) move the feet about half of it
  int cycles = 3;
  real tail_deg = 20;
};
// The shake's keyframes on `pose` (its hind feet moved by IK), ending on it: 2 x cycles + 1 frames into
// out (room for them), the count returned; 0 when a foot falls outside the leg's reach.
int shake_frames(const BodyModel& m, const tricks::Keyframe& pose, const Shake& s, real tempo,
                 tricks::Keyframe* out);

constexpr real kFrontReachMm = kBuilt.loops.stretch.front_reach_mm;    // the front feet this far ahead of their shoulders (straight out: "str")
constexpr real kFrontDropMm = kBuilt.loops.stretch.front_drop_mm;      // ...and this far below them
constexpr real kHindDxMm = kBuilt.loops.stretch.hind_ahead_mm;        // the hind feet this far forward of their shoulders, at standing depth
constexpr int kStretchPan = kSpec.loops.stretch.pan_deg, kStretchTilt = kSpec.loops.stretch.tilt_deg, kStretchTail = kSpec.loops.stretch.tail_deg;  // the head up (the original's)
constexpr real kStretchMarginMm = kBuilt.loops.stretch.margin_mm; // the centre of mass at least this far inside the feet all along
constexpr int kStretchDownTicks = kSpec.loops.stretch.down_ticks; // the original's posture rate from STAND
constexpr int kStretchHoldTicks = kSpec.loops.stretch.hold_ticks; // the original holds a posture skill this long (the shake its end)
constexpr int kStretchBackTicks = kSpec.params.posture_ticks; // back, the body's own posture change
constexpr real kStretchTempoMin = kBuilt.loops.stretch.tempo_min, kStretchTempoMax = kBuilt.loops.stretch.tempo_max;
constexpr real kStretchDepthMin = kBuilt.loops.stretch.depth_min;

struct StretchGoal {
  Start from;                         // STAND or SIT: where it starts and ends
  real tempo = 1;                     // kStretchTempoMin..Max
  real depth = 1;                     // kStretchDepthMin..1: how far down the front goes
  Shake shake;
};

// Made a slice at a time, as the posture moves are (engine/posture.h, engine/work.h): ask(), then plan()
// once a loop pass until it is Ready, then ask() again for trick(). The last stretch made from each of
// STAND and SIT is kept, so the same goal again costs nothing; warm() makes a goal's ahead of time.
class Stretch {
 public:
  // Ready (trick()) when this goal's stretch is made; Planning while it is made (asked again for the same
  // goal, it goes on); Failed (why()).
  PlanState ask(const BodyModel& m, const StretchGoal& g);
  // Make the one asked for, at most `steps` rest steps more: Ready (made: ask() again), Planning or Failed.
  PlanState plan(const BodyModel& m, uint32_t steps);
  PlanState state() const { return state_; }
  // Ahead of time, while none is being made: the stretch of g from STAND, then from SIT. True once both
  // are kept.
  bool warm(const BodyModel& m, const StretchGoal& g, uint32_t steps);
  bool warmed(const StretchGoal& g) const;  // ... both are
  // All at once (the laptop's tools and tests; never in the mind's loop).
  bool build(const BodyModel& m, const StretchGoal& g);

  const tricks::Trick& trick() const { return trick_; }
  const NotMade& not_made() const { return why_; }
  const char* why() const { return why_.words; }
  real margin() const { return margin_; }       // the least margin along it, mm (the rest finder)
  real pitch() const { return pitch_; }         // the stretch's nose-down pitch, degrees
  int shake_from() const { return shake_from_; }  // the frame the shake starts at

 private:
  enum class Step : uint8_t { Down, Back, Check };
  struct Made {  // the last made from a posture: its trick, or why there is none
    StretchGoal g;
    tricks::Keyframe frames[tricks::kMaxFrames];
    tricks::Trick trick;
    real margin, pitch;
    int shake_from;
    NotMade why;
    bool valid = false;
  };
  static StretchGoal clamped(const StretchGoal& g);
  static bool same_goal(const StretchGoal& a, const StretchGoal& b);
  const Made* made_for(const StretchGoal& g) const;
  void remember(const NotMade& why, const tricks::Trick* t, real margin, real pitch);
  PlanState fail(const NotMade& why);
  PlanState finish();

  // what ask() gave (only ask() sets it, so making another never touches a stretch that plays)
  tricks::Keyframe out_[tricks::kMaxFrames] = {};
  tricks::Trick trick_ = {};
  NotMade why_;
  real margin_ = 0, pitch_ = 0;
  int shake_from_ = 0;
  // the one being made
  PostureMove posture_;
  PlanState state_ = PlanState::None;
  Step step_ = Step::Down;
  StretchGoal g_;
  Joints base_ = {}, pose_ = {};
  PostureGoal pg_;
  tricks::Keyframe frames_[tricks::kMaxFrames] = {};
  int n_ = 0, shake_at_ = 0;
  Joints check_[tricks::kMaxFrames] = {};
  Trace trace_;
  Made made_[2];  // from STAND, from SIT
};

}  // namespace engine
}  // namespace kilo

#endif
