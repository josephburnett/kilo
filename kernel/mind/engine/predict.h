// predict: what the body model says a move will do to his attitude, for EVERY move the mind plays
// (the original's tricks, the engine's goals, the posture moves): the one predictor behind the
// watch on every trick (watch/watch.h), behind the attitude every POSE carries, which is the
// board's balance reference and the zero of the error it reports, and behind the posture planner's choice of
// way (engine/posture.h: a way it tips is set aside before it is taken).
//
// Why: without a prediction there is nothing to compare what he does with. A move that tips him would
// play to the end and be logged DONE, with the board balancing toward a fixed attitude of (0, 0).
//
// What it does, a slice at a time (engine/work.h): the trick's frames in order (mirrored if it plays
// mirrored), each move followed by the rest finder (engine/rest.h: rigid, quasi-static, the servos as
// calibrated) from the pose before it, sampled every 2 degrees of the largest joint change, and the same
// again in kCorners more models whose centre of mass sits watch.com_uncertain_mm off the nominal (left, right,
// forward, back: what the recordings leave open, kilo.tricks.dynamics bands()). From a pose he is in, every
// corner starts in the stance the nominal has him in: a pose may rest on more than one (with a foot that does not reach: rolled
// onto the one across from it, or nearly level on the other three), and a corner set down
// from level could start in the other one and rock across between them on the first move, which is not
// the move's doing. Out of it:
//   per frame, the TELEMETRY pitch and roll at the end of its move (the nominal model's);
//   per frame, the move's knot: where the nominal path into the frame departs most from the straight line
//   between the two frames' predictions, when that is watch.knot_deg or more (how far along the move, and the
//   TELEMETRY pitch and roll there). The watch goes through it. Why: a move can stay level most of the
//   way and turn late, as lying down does when the left front knee reaches the end of its servo's travel
//   five sixths of the way through and he rolls onto his right; a straight line between the frame ends
//   would put him off the model all through the move;
//   per frame, how much wider the watch's band must be there: the most the corners' attitude (those that
//   do not go over; not for a move whose band is the nominal's: tricks/model.h nominal_band) or the nominal path departs from
//   the line the watch draws (through the knot);
//   per frame, whether the nominal model has him on his four feet and nothing else (the board may
//   correct there: its joint-space balance is made for four feet), or on the two hind feet and the tail's
//   tip and nothing else (the tripod: the board corrects the roll there through the hind legs);
//   the servo load (engine/rest.h worst_load, the nominal model): the most any leg servo carries along the
//   whole move, which joint and frame, and how long, at the move's own pace, each group of servos carries more
//   than each level (moves and holds, a loop counted as often as it plays): what the player holds against
//   the recorded plays before the move starts (limits/limits.h);
//   he TIPS (what the one check then expects of it: engine/check.h) when, in any of the models, he comes to rest on something he does not rest on without having gone over (engine/rest.h
//   kNotOver: anything but his feet, knees, haunches, belly, tail and the hind shoulders' housings). The
//   corners are there because what the model does not know can tip him: with the centre of mass 3 mm to
//   the right, the pee's lift rolls him onto his right knee and on over onto his right shoulders. The trick
//   dynamics (sim/dynamics.h Played::over_t, the same corners of the centre of mass) give the same verdict
//   on every one of the original's tricks (mind/tests/test_engine_tricks.py);
//   he ROCKS (reported, not refused) when a topple drops a point more than change.drop_max_mm or a corner stands more
//   than foresee.stance_deg off the nominal. The rigid finder has no time in it: a topple happens at once and lands
//   the next point down however far it is, and a corner whose centre of mass is on the other side of an edge
//   takes the other stance. On the floor such a rock is caught by the foot that comes down, so a rock is
//   what a small move keeps clear of (behaviour/alive.cpp), as the planners keep change.drop_max_mm, not a tip;
//   the edge: how near the nominal takes him, while it holds him, to the edge of what carries him
//   (Along::share_margin: the points within a few mm of the floor counted as carrying, as the load does),
//   reported, not a verdict. The corners do not see it: a corner past the edge topples onto the next point
//   down by the rigid finder (a haunch, a knee), a small turn, while on the trick dynamics (the servos' lag,
//   the legs' give, his momentum) he may go on over. As a verdict it would also refuse moves that hold in
//   every band of the dynamics (dig, kick, sniff standing); so the maker of the rear-up
//   (engine/rear.h) chooses ways that keep watch.com_uncertain_mm where there are any, and the one check finds it (EDGE).
#ifndef KILO_MIND_ENGINE_PREDICT_H
#define KILO_MIND_ENGINE_PREDICT_H
#include <stdint.h>
#include "engine/rest.h"
#include "engine/work.h"
#include "state/moment.h"
#include "tricks/model.h"

namespace kilo {
namespace state {
struct Body;
}
namespace engine {

// What is counted as what: [loops.foresee] and [loops.watch]. The corners' centre of mass is off by the uncertainty of the
// one weighed or fitted, com_uncertain_mm, which is also the edge every move keeps clear of.
constexpr real kOffByModel = -1;  // ask()'s off_mm: that
constexpr int kCorners = 4;          // left, right, forward, back
constexpr real kRoomMostDeg = 90;  // Prediction::room at most (a way with no edge in it)

// Where and with which centre of mass a move tips him: the first of the models it is followed on that does.
struct Tip {
  int frame = -1;   // in the move into it; -1: it does not tip him
  int model = -1;   // enum com_shift: the nominal, or the centre of mass off_mm to a side
  int point = -1;   // what of him comes on the floor (engine/rest.h point_name)
  real off_mm = 0;
};
// "his nose_l on the floor in frame 1", with the shift before it.
void tip_text(const Tip& t, char* out, size_t n);

struct Prediction {
  uint8_t n = 0;                                 // frames predicted (0: none)
  // Kilo at each frame's end: its joints as they are sent, TELEMETRY's attitude there, what can push on the floor by
  // the model (engine/rest.h support_at: the feet and the tail's tip among the rest's contacts, kNothingPushes where
  // the key cannot carry his attitude), and his room: how far he can be tipped each way, along the move into the frame
  // and its hold, before his centre of mass is over the edge of what carries him (engine/rest.h tilt_room, the nominal
  // model; the least along the move, where no topple moves him). A way over whose edge he lands on what he may rest on
  // (engine/rest.h landed_room: off the hind feet onto the front ones, three feet onto the fourth) runs on to the
  // landing's own edge. The watch stops a move whose error against the model, as it will be when anything can act, is
  // past it (watch/watch.h).
  state::Moment at[tricks::kMaxFrames];
  int16_t wide[tricks::kMaxFrames] = {};         // the band's widening along the move to frame f, a16
  bool four_feet[tricks::kMaxFrames] = {};       // on his four feet only, foresee.balance_margin_mm inside them
  bool tripod[tricks::kMaxFrames] = {};          // on the hind feet and the tail's tip only
  // the knot of the move into frame f (from the frame before it, or for frame 0 from the pose he started
  // in): knot_u[f] / 255 of the way along the move in joint space (0: none), the TELEMETRY pitch and roll
  // there (a16)
  uint8_t knot_u[tricks::kMaxFrames] = {};
  int16_t knot_pitch[tricks::kMaxFrames] = {};
  int16_t knot_roll[tricks::kMaxFrames] = {};
  bool tips = false;                             // the model says he goes over
  Tip tip;                                       // ...where, and in which model
  const char* why = nullptr;                     // tips: why, in words
  // he rocks (reported, not refused): a topple drops a point more than change.drop_max_mm, or a corner stands more than
  // foresee.stance_deg off the nominal; what the planners of small and designed moves keep clear of
  bool rocks = false;
  int rock_frame = -1;
  const char* rock_why = nullptr;
  real drop = 0;                                 // the largest topple in any of the models, mm
  real margin = 0;                               // the nominal's least margin along the whole trick, mm
  int margin_frame = 0;
  real edge = 0;                                 // the nominal's least Along::share_margin, mm (watch.com_uncertain_mm)
  int edge_frame = 0;
  real spread = 0;                               // the corners' largest departure from the nominal, deg
  int spread_frame = 0;
  real load_kgcm = 0;                            // the most any leg servo carries along it (nominal), kg cm
  int load_joint = 0;                            // ...which (canonical: shoulders 3..6, knees 7..10)
  int load_frame = 0;                            // ...in the move into this frame
  real over_s = 0;                               // the longest any group carries more than hold_kgcm (of `load`)
  ServoLoad load;                                // how long each group of servos carries how much, at its own pace (1x)
  // How far the nominal takes him along it (how he was set down before it is not in it): the body's nose up at the
  // start, at the least and the most, degrees; the largest roll, either side; the largest topple, mm; and all that
  // touched the floor (engine/rest.h Point bits).
  real nose_start = 0, nose_lo = 1e9f, nose_hi = -1e9f, roll_most = 0, topple = 0;
  uint32_t touched = 0;
  // A get-up's (engine/pop.h, which works its own out): the measured attitude more than this off `at` stops it (a16,
  // watch/stages.h GET_UP_BAND); it lies, and has no feet and no room.
  int16_t band = 0;
  // Whether he tips or rocks in it (flags move_found).
  uint8_t found() const {
    return (uint8_t)((tips ? KILO_MOVE_FOUND_TIPS : 0) | (tips && tip.model > 0 ? KILO_MOVE_FOUND_CORNER : 0) | (rocks ? KILO_MOVE_FOUND_ROCKS : 0));
  }
};
// The same played mirrored: every moment's sides swapped, the roll and the servo loaded most with them.
void mirrored(const Prediction& p, Prediction* out);

// What a prediction is asked of: a move, and Kilo as it starts from him. The input of the stage move_predict.
struct Foresee {
  uint32_t id = 0;  // the asker's, another for every new ask: the same one goes on where it was
  const tricks::Trick* trick = nullptr;
  bool mirror = false;
  bool known = false;    // from: he starts there; else frame 0's own rest from level
  bool settled = false;  // ... and in its attitude, a move under way; else as those joints come to rest from level
  bool corners = true;
  state::Moment from;
  uint32_t steps = kAllSteps;  // how much of the pass this slice may take (engine/work.h)
};

class Predictor {
 public:
  // Go on with what is asked, a slice (the stage move_predict); a new id begins it.
  void take(const BodyModel& m, const Foresee& a);
  // A prediction worked out elsewhere (kept from before; a get-up's own), held as this one's result.
  void hold(const Prediction& p);
  uint32_t steps() const { return steps_; }  // the rest finder's, and the slices, it took (0: held)
  uint16_t slices() const { return slices_; }
  // Begin predicting trick t (mirrored as it will play) from where he is, `from` (null: not known, frame 0's own rest
  // from level); then plan() a slice at a time until Ready.
  // corners = false: the nominal model alone (a maker's own path: a fifth of the work; nothing said of the corners). off_mm: how far off
  // the corners' centre of mass is (the tests' wider uncertainty; every move on Kilo watch.com_uncertain_mm). poses: the
  // frames' joints in place of the trick's own (as its maker worked them out, before whole degrees), and no rooms, which only the watch
  // of the move as it plays asks for; the caller keeps them.
  PlanState ask(const BodyModel& m, const tricks::Trick& t, bool mirror, const state::Moment* from = nullptr,
                bool corners = true, real off_mm = kOffByModel, const Joints* poses = nullptr, bool settled = false);
  PlanState plan(uint32_t steps);
  PlanState state() const { return state_; }
  // All at once.
  bool build(const BodyModel& m, const tricks::Trick& t, bool mirror, const state::Moment* from = nullptr, bool corners = true);
  const Prediction& result() const { return p_; }
  const Rest& end(int f) const { return ends_[f]; }  // where the nominal has him at frame f's end
  // Which trick the result is of (a cache key: the frames' CRC and the mirror).
  bool is_of(const tricks::Trick& t, bool mirror) const;

 private:
  static constexpr int kModels = 1 + kCorners;
  int n_models_ = kModels;
  real off_mm_ = 0;
  void pose(int f, Joints* j) const;
  void finish(int f, bool back);
  void rock(const char* what, int f, real a, real b);

  uint32_t asked_ = 0, steps_ = 0;
  uint16_t slices_ = 0;
  bool settled_ = false;
  Rest lying_ = {};  // settled: his attitude at the start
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
  const Joints* poses_ = nullptr;
  Rest ends_[tricks::kMaxFrames] = {};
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

// The stage: a slice of the prediction asked for. out goes on from its own last slice.
void move_predict(const state::Body& body, const Foresee& ask, Predictor* out);

}  // namespace engine
}  // namespace kilo

#endif
