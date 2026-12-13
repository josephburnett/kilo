// predict: what the body model says a move will do to his attitude, for EVERY move the mind plays
// (the original's tricks, the engine's goals, the posture moves): the one predictor behind the
// watch on every trick (tricks/model.h GuardWatch), behind the attitude every POSE carries, which is the
// board's balance reference and the zero of the error it reports, and behind the posture planner's choice of
// way (engine/posture.h: a way it tips is set aside before it is taken).
//
// Why: the recorded pee was played twice; both times he went over to his right
// (roll -23 deg, nose up 23) while the model's quasi-static rest had him leaning the other way (roll +6 to
// +15), and nothing compared the two: the player sent the trick's one fixed attitude (0, 0) with the
// board's balance off, the board reported reference 0 and correction 0, and the log said DONE.
//
// What it does, a slice at a time (engine/work.h): the trick's frames in order (mirrored if it plays
// mirrored), each move followed by the rest finder (engine/rest.h: rigid, quasi-static, the servos as
// re-seated) from the pose before it, sampled every 2 degrees of the largest joint change, and the same
// again in kCorners more models whose centre of mass sits kComUncertainMm off the nominal (left, right,
// forward, back: what the recordings leave open, kilo.tricks.dynamics bands()). From a pose he is in, every
// corner starts in the stance the nominal has him in: a pose may rest on more than one (REST: rolled right
// onto the right front foot, or nearly level on the left front and both hind feet; Kilo's recordings have
// him lying both ways), and a corner set down from level could start in the other one and rock across
// between them on the first move, which is not the move's doing. Out of it:
//   per frame, the TELEMETRY pitch and roll at the end of its move (the nominal model's);
//   per frame, the move's knot: where the nominal path into the frame departs most from the straight line
//   between the two frames' predictions, when that is kKnotDeg or more (how far along the move, and the
//   TELEMETRY pitch and roll there). The watch goes through it. Why: lying down, the
//   left front knee reaches the end of its servo's travel (the j12 cut, in the model's pose) five sixths of
//   the way through the first move, and only then does he roll 7 degrees onto his right; the model's path
//   has that, the straight line between the frame ends had him rolling from the start: +5 to +6 degrees
//   "off the model" on every lie-down and stand-up;
//   per frame, how much wider the watch's band must be there: the most the corners' attitude (those that
//   do not go over) or the nominal path departs from the line the watch draws (through the knot);
//   per frame, whether the nominal model has him on his four feet and nothing else (the board may
//   correct there: its joint-space balance is made for four feet), or on the two hind feet and the tail's
//   tip and nothing else (the tripod: the board corrects the roll there through the hind legs);
//   the servo load (engine/rest.h worst_load, the nominal model): the most any leg servo carries along the
//   whole move, which joint and frame, and how long, at the move's own pace, it carries more than
//   [model.servo] hold_kgcm (moves and holds, a loop counted as often as it plays). The player logs it at
//   the start and refuses a move past hold_over_s there (the model's servo gives way);
//   the verdict: he TIPS (a move without its own path is refused before it is played) when, in any of the
//   models, he comes to rest on something he does not rest on without having gone over (engine/rest.h
//   kNotOver: anything but his feet, knees, haunches, belly, tail and the hind shoulders' housings). Within
//   what the model does not know he goes over: the recorded pee, at the lift, with the centre of mass 3 mm to
//   the right, rolls onto his right knee (roll -24, nose up 16..24 while the nominal says +1..+7; the
//   recording: -23 and 23) and on over onto his right shoulders. The trick dynamics (kilo.tricks.dynamics
//   goes_over, the same corners of the centre of mass) give the same verdict on every one of the original's
//   tricks (mind/tests/test_engine_tricks.py);
//   he ROCKS (reported, not refused) when a topple drops a point more than kDropMaxMm or a corner stands more
//   than kStanceDeg off the nominal. The rigid finder has no time in it: a topple happens at once and lands
//   the next point down however far it is, and a corner whose centre of mass is on the other side of an edge
//   takes the other stance. On the floor such a rock is caught by the foot that comes down: scratch's topple
//   onto the right front foot drops it 12.4 mm in the model, and Kilo made it and held in every play; come
//   here's corner stands 10.7 deg off the nominal, and Kilo, 6.4 deg off it in roll, held in every play. So a
//   rock is what a small move keeps clear of (behaviour/alive.cpp), as the planners keep kDropMaxMm, not a tip;
//   the edge: how near the nominal takes him, while it holds him, to the edge of what carries him
//   (Along::share_margin: the points within a few mm of the floor counted as carrying, as the load does),
//   reported, not a verdict. The corners do not see it: a corner past the edge topples onto the next point
//   down by the rigid finder (a haunch, a knee), a small turn, while on the trick dynamics (the servos' lag,
//   the legs' give, his momentum) he may go on over: a gather with the tail swinging
//   in under him on the hind feet, 1.2 mm on the nominal, the corners within 8 deg of it, rolls him over
//   his left hind foot onto his back in every band of the trick dynamics. As a verdict it would also refuse
//   dig (1.2 mm), kick (2.2) and sniff (0.0 standing), which hold in every band of the dynamics; so the
//   planners that make moves (engine/rear.h) keep kEdgeMm, and the tricks on the keys are told by it.
#ifndef KILO_MIND_ENGINE_PREDICT_H
#define KILO_MIND_ENGINE_PREDICT_H
#include <stdint.h>
#include "engine/rest.h"
#include "engine/work.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr real kComUncertainMm = 3;  // the centre of mass's uncertainty each way (the dynamics' bands: com_dy +-3)
constexpr int kCorners = 4;          // left, right, forward, back
constexpr real kStanceDeg = 10;      // a corner this far off the nominal stands in another stance: a rock
static_assert(kEdgeMm == kComUncertainMm, "the edge is the centre of mass's uncertainty (engine/rest.h)");
constexpr real kBalanceMarginMm = 10;  // the board corrects a frame he stands on all four feet this far inside
constexpr real kKnotDeg = 1;         // a move's path this far off the straight line between its ends: a knot
constexpr real kRoomMostDeg = 90;  // Prediction::room at most (a way with no edge in it)

struct Prediction {
  uint8_t n = 0;                                 // frames predicted (0: none)
  int16_t pitch[tricks::kMaxFrames] = {};        // TELEMETRY pitch (nose down +), a16, at each frame's end
  int16_t roll[tricks::kMaxFrames] = {};         // TELEMETRY roll (right side up +), a16
  int16_t wide[tricks::kMaxFrames] = {};         // the band's widening along the move to frame f, a16
  bool four_feet[tricks::kMaxFrames] = {};       // on his four feet only, kBalanceMarginMm inside them
  bool tripod[tricks::kMaxFrames] = {};          // on the hind feet and the tail's tip only
  // what can push on the floor at frame f's end, by the model (engine/rest.h support_at: the feet and the
  // tail's tip among the rest's contacts, kNothingPushes where the key cannot carry his attitude): what the
  // key declares and the board balances through
  uint8_t support[tricks::kMaxFrames] = {};
  // how far he can be tipped each way, along the move into frame f and its hold, before his centre of mass is
  // over the edge of what carries him (engine/rest.h tilt_room, the nominal model; the least along the move,
  // where no topple moves him): TELEMETRY a16, [0] the roll growing, [1] falling, [2] the pitch (nose down)
  // growing, [3] falling. A way over whose edge he lands on what he may rest on (engine/rest.h landed_room:
  // off the hind feet onto the front ones, three feet onto the fourth) runs on to the landing's own edge. The watch stops a move whose error against the model,
  // as it will be when anything can act, is past it (tricks/model.h GuardWatch)
  int16_t room[tricks::kMaxFrames][4] = {};
  // the knot of the move into frame f (from the frame before it, or for frame 0 from the pose he started
  // in): knot_u[f] / 255 of the way along the move in joint space (0: none), the TELEMETRY pitch and roll
  // there (a16)
  uint8_t knot_u[tricks::kMaxFrames] = {};
  int16_t knot_pitch[tricks::kMaxFrames] = {};
  int16_t knot_roll[tricks::kMaxFrames] = {};
  bool tips = false;                             // the model says he goes over: refuse it
  int tip_frame = -1;
  int tip_model = -1;                            // ...in which model, the first that does (0: the nominal;
                                                 // the centre of mass 1 left, 2 right, 3 forward, 4 back)
  const char* why = nullptr;                     // tips: why, in words
  // he rocks (reported, not refused): a topple drops a point more than kDropMaxMm, or a corner stands more than
  // kStanceDeg off the nominal; what the planners of small and designed moves keep clear of
  bool rocks = false;
  int rock_frame = -1;
  const char* rock_why = nullptr;
  real drop = 0;                                 // the largest topple in any of the models, mm
  real margin = 0;                               // the nominal's least margin along the whole trick, mm
  int margin_frame = 0;
  real edge = 0;                                 // the nominal's least Along::share_margin, mm (kEdgeMm)
  int edge_frame = 0;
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
  // rear-up: its attitude path only, a fifth of the work; no verdict from the corners). off_mm: how far off
  // the corners' centre of mass is (the tests' wider uncertainty; every move on Kilo kComUncertainMm).
  PlanState ask(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from = nullptr,
                bool corners = true, real off_mm = kComUncertainMm);
  PlanState plan(uint32_t steps);
  PlanState state() const { return state_; }
  bool build(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from = nullptr);  // all at once
  const Prediction& result() const { return p_; }
  // Which trick the result is of (a cache key: the frames' CRC and the mirror).
  bool is_of(const tricks::Trick& t, bool mirror) const;

 private:
  static constexpr int kModels = 1 + kCorners;
  int n_models_ = kModels;
  real off_mm_ = kComUncertainMm;
  void pose(int f, Joints* j) const;
  void finish(int f, bool back);
  void rock(const char* what, int f, real a, real b);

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
  // the nominal's path along the move under way (every stride_-th sample, at most kPathSamples): how far
  // along, the TELEMETRY pitch and roll (deg); the knot and the widening are read from it at the move's end
  static constexpr int kPathSamples = 64;
  real path_u_[kPathSamples] = {}, path_p_[kPathSamples] = {}, path_r_[kPathSamples] = {};
  int n_path_ = 0, stride_ = 1;
  real wide_ = 0;            // this move's widening so far
  // this move's least room each way so far (the nominal's, TELEMETRY degrees), and the pose and rest where it is
  real room_[4] = {};
  Room room_at_[4];
  Joints room_j_[4] = {};
  Rest room_r_[4] = {};
  void add_room(const Joints& j, const Rest& r);
  void knot(int f, bool back, real end_p, real end_r);  // the move into frame f is followed: its knot, its widening
  void add_load(int f, bool back);  // the move into frame f just followed: its load into p_
  char why_buf_[128] = {};
  char rock_buf_[128] = {};
};

}  // namespace engine
}  // namespace kilo

#endif
