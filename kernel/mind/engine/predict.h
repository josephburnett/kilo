// predict: what the body model says a move will do to his attitude, for EVERY move the mind plays
// (the library's recorded keyframes, the engine's goals, the posture moves): the one predictor behind the
// watch on every trick (tricks/model.h GuardWatch) and behind the attitude every POSE carries, which is the
// board's balance reference and the zero of the error it reports (docs/movement-engine.md, "Every move is
// watched").
//
// Why (boot 21, 2026-12-01): the recorded pee was played twice; both times he went over to his right
// (roll -23 deg, nose up 23) while the model's quasi-static rest had him leaning the other way (roll +6 to
// +15), and nothing compared the two: the player sent the trick's one fixed attitude (0, 0) with the
// board's balance off, the board reported reference 0 and correction 0, and the log said DONE.
//
// What it does, a slice at a time (engine/work.h): the trick's frames in order (mirrored if it plays
// mirrored), each move followed by the rest finder (engine/rest.h: rigid, quasi-static, the servos as
// re-seated) from the pose before it, sampled every 2 degrees of the largest joint change, and the same
// again in kCorners more models whose centre of mass sits kComUncertainMm off the nominal (left, right,
// forward, back: what the recordings leave open, kilo.tricks.dynamics bands()). Out of it:
//   per frame, the TELEMETRY pitch and roll at the end of its move (the nominal model's);
//   per frame, how much wider the watch's band must be there: the most the corners' attitude (those that
//   do not go over) or the nominal path between two frames departs from the straight line between the
//   frames' predictions;
//   per frame, whether the nominal model has him on his four feet and nothing else (the board may
//   correct there: its joint-space balance is made for four feet);
//   the servo load (engine/rest.h worst_load, the nominal model): the most any leg servo carries along the
//   whole move, which joint and frame, and how long, at the move's own pace, it carries more than
//   [model.servo] hold_kgcm (moves and holds, a loop counted as often as it plays). The player logs it at
//   the start and refuses a move past hold_over_s there (the model's servo gives way), docs/movement-engine.md
//   "The servo load of every move";
//   the verdict: he TIPS (the trick is refused before it is played) when, in any of the models, something
//   but his feet, knees, haunches, belly and tail touches, a topple drops a point more than kTipDropMm,
//   or a corner's attitude leaves the nominal by more than kTipDeg (within what the model does not know,
//   he goes over: the boot-21 pee, at the lift, with the centre of mass 3 mm to the right: roll -24, nose
//   up 16..24 while the nominal says +1..+7; the recording: -23 and 23).
#ifndef KILO_MIND_ENGINE_PREDICT_H
#define KILO_MIND_ENGINE_PREDICT_H
#include <stdint.h>
#include "engine/posture.h"
#include "engine/rest.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr real kComUncertainMm = 3;  // the centre of mass's uncertainty each way (the dynamics' bands: com_dy +-3)
constexpr int kCorners = 4;          // left, right, forward, back
constexpr real kTipDeg = 10;         // a corner this far off the nominal: he goes over
constexpr real kTipDropMm = 6;       // a topple this far at once is not a rock onto another foot (alive_set)
constexpr real kWatchBandDeg = 8;    // the watch's band about the prediction (trickrec's tip-over threshold)
constexpr real kBalanceMarginMm = 10;  // the board corrects a frame he stands on all four feet this far inside

struct Prediction {
  uint8_t n = 0;                                 // frames predicted (0: none)
  int16_t pitch[tricks::kMaxFrames] = {};        // TELEMETRY pitch (nose down +), a16, at each frame's end
  int16_t roll[tricks::kMaxFrames] = {};         // TELEMETRY roll (right side up +), a16
  int16_t wide[tricks::kMaxFrames] = {};         // the band's widening along the move to frame f, a16
  bool four_feet[tricks::kMaxFrames] = {};       // on his four feet only, kBalanceMarginMm inside them
  bool tips = false;                             // the model says he goes over: refuse it
  int tip_frame = -1;
  const char* why = nullptr;                     // tips: why, in words
  real margin = 0;                               // the nominal's least margin along the whole trick, mm
  int margin_frame = 0;
  real spread = 0;                               // the corners' largest departure from the nominal, deg
  int spread_frame = 0;
  real load_kgcm = 0;                            // the most any leg servo carries along it (nominal), kg cm
  int load_joint = 0;                            // ...which (canonical: shoulders 3..6, knees 7..10)
  int load_frame = 0;                            // ...in the move into this frame
  real over_s = 0;                               // seconds past hold_kgcm at the trick's own pace (1x)
};

class Predictor {
 public:
  // Begin predicting trick t (mirrored as it will play) from the pose `from` he is in (null: not known,
  // frame 0's own rest from level); then plan() a slice at a time until Ready.
  // corners = false: the nominal model alone (a move planned on the model with its own checks, the
  // rear-up: its attitude path only, a fifth of the work; no verdict from the corners).
  PlanState ask(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from = nullptr,
                bool corners = true);
  PlanState plan(uint32_t steps);
  PlanState state() const { return state_; }
  bool build(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from = nullptr);  // all at once
  const Prediction& result() const { return p_; }
  // Which trick the result is of (a cache key: the frames' CRC and the mirror).
  bool is_of(const tricks::Trick& t, bool mirror) const;

 private:
  static constexpr int kModels = 1 + kCorners;
  int n_models_ = kModels;
  void pose(int f, Joints* j) const;
  void finish(int f, bool back);
  void tip(const char* what, int f, real a, real b);

  PlanState state_ = PlanState::None;
  const tricks::Trick* t_ = nullptr;
  bool mirror_ = false;
  uint16_t crc_ = 0;
  uint8_t n_frames_ = 0;
  BodyModel m_[kModels];
  Prediction p_;
  // the moves: 0 frame 0's rest from level, i the move into frame i, n_frames the loop's way back
  // (loop_end -> loop_start, from where loop_end rested); sample si_ of sn_ of the move under way
  int mi_ = 0, n_moves_ = 0, si_ = 0, sn_ = 0;
  Joints from_ = {}, to_ = {};
  Joints start_ = {};
  bool have_start_ = false, started_ = false;
  Rest cur_[kModels] = {};
  Rest at_end_[kModels] = {};  // each model's rest at the loop's end frame
  Along along_[kModels];
  real a0p_ = 0, a0r_ = 0;   // the nominal's prediction at the move's start (TELEMETRY, deg)
  real lo_p_ = 0, hi_p_ = 0, lo_r_ = 0, hi_r_ = 0;  // ...and its range along the move
  real wide_ = 0;            // this move's widening so far
  void add_load(int f, bool back);  // the move into frame f just followed: its load into p_
  char why_buf_[112] = {};
};

}  // namespace engine
}  // namespace kilo

#endif
