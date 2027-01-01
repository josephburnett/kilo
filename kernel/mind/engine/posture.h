// posture: stand, sit and rest as goals.
//
// Asked for a posture, the engine works out the way there from the joints he
// is in, from the body model, each time: no stored move. The eight leg joints
// are four groups (the front shoulders, the front knees, the hind shoulders,
// the hind knees). A candidate moves them all at once (the body's own way of
// changing posture) or in two or three stages (every order of the groups);
// the head and the tail go with the first stage. Each candidate is followed in
// the rest finder (engine/rest.h: the feet, knees, haunches, belly and tail may
// carry him) with Kilo's servos as they are calibrated, and the one whose centre of mass stays furthest inside what
// carries him at its worst moment is the move (each stage it adds must keep
// change.tie_mm more, so all at once wins a tie). Nothing else may touch the floor
// (his back, the Pi, the nose, a shoulder), and no topple may drop a point
// more than change.drop_max_mm. When no direct way keeps change.margin_mm, the way
// through each other posture is tried (sitting from lying: up to standing
// first, then down), and the better is taken.
//
// The way taken must also hold where the model is unsure: the best way found is
// followed again by the predictor (engine/predict.h, the same code and the same
// five models the trick player judges every move with: the nominal and the
// centre of mass watch.com_uncertain_mm off each way). If it tips him in any of them,
// that way is set aside and the search goes on to the next best (the ways are
// each staging straight there and the way through each other posture). When
// none that keeps change.margin_mm holds, the move is the least bad of them
// (PostureWay::least_bad): one that holds before one that tips him with his
// weight off to a side, that before one that tips him as he is, and of those
// alike the one whose weight stays furthest inside. The one check of a move
// (engine/check.h) then says what is expected of it, as of every move. The
// verdict does not depend on the tempo (the predictor follows the joints, not
// the time), so a kept way stays judged.
//
// Tempo: at 1 a stage takes as long as the body's own posture change for its
// largest joint (POSTURE_TICKS for the 75 degrees of STAND to SIT or REST: a
// joint turns at most change.rate_deg_per_tick a tick on average), never under
// change.stage_min_ticks; tempo t divides that (change.tempo_min..tempo_max). Each stage
// moves along the body's cosine ease, and stages change.stage_hold_ticks apart.
//
// The move is a trick for the player (tricks/player.h): joint angles, no
// balance flag (the board's joint-space balance takes over once the end
// posture is latched, if the goal asks for it: the board is not driven
// through its balance), the end posture the goal's, so the board holds the
// posture from where the move left the joints (the same angles: no move).
// Stopped (a key, the watch), it ends in that posture over change.stop_ticks.
//
// Working a way out follows some 50 candidates through the rest finder and
// the one taken through the predictor's five models,
// thousands of rest steps (engine/work.h): 0.13 to 0.57 s on the Pi, which in
// one go held the mind's loop long enough to trip the board's link watchdog.
// So it is done a slice at a time: ask() for the move, then plan()
// once a loop pass with the steps the pass may spend, until it is Ready (the
// caller holds still meanwhile; the link stays alive). A candidate is dropped
// as soon as its least margin so far shows it cannot beat the best one found:
// the same way, with less work. Ways are kept by the joints from and to
// (kKept of them; the least recently used goes), so a move asked again costs
// nothing, and warm() works the six moves between the postures out ahead of
// time, a slice at a time, while nothing else is asked.
#ifndef KILO_MIND_ENGINE_POSTURE_H
#define KILO_MIND_ENGINE_POSTURE_H
#include <stdint.h>
#include "engine/predict.h"
#include "engine/rest.h"
#include "engine/work.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

// The numbers of these moves: [loops.change] (m.change). Its margin, the centre of mass inside what carries him, all along: the floor holds him on three feet with the weight
// 0-3 mm inside them; the best way up from REST keeps 8.0 at its worst moment (sampled every 2 degrees).
constexpr int kMaxStages = 6;                 // two moves (through another posture) of three stages
constexpr int kWays = 81;                     // stagings of the four leg groups in up to three stages (3^4 codes)
constexpr int kVias = 3;                      // the postures a way may go through: STAND, SIT, REST

// The body's postures as the spec's [[postures]] gives them (KILO_POSTURE_TABLE_INIT), by row
// (KILO_POSTURE_ROW_REST, _SIT, _STAND, _CALIB): whole degrees, canonical order, and the attitude the
// model predicts there (a16).
struct PostureRow {
  int8_t ang[kJoints];
  int16_t roll, pitch;  // a16
};
extern const PostureRow kPostureRows[KILO_POSTURE_ROWS];

// The joints of a body posture (KILO_POSTURE_STAND, _SIT, _REST, _CALIB, _ZERO): the body's table, the
// spec's [[postures]] (KILO_POSTURE_TABLE_INIT, body/src/core/posture.cpp). False for another posture.
bool posture_joints(uint8_t posture, Joints* j);
// Kilo in a body posture: its joints (STANCE: STAND's legs, which a move starts from there), its attitude, all four feet
// to balance through (STAND and SIT stand on them by the model, tools/tests/test_one_model.py). False: LIMP, or none.
bool posture_moment(uint8_t posture, state::Moment* m);
// Where a move starts, and for all but a way the posture it comes back to and the board then holds: Kilo as he is
// there. From a posture's code: Kilo in it by the model (known false: none it has).
struct Start {
  uint8_t posture;
  state::Moment at;
  bool known;  // (after at, which it fills)
  Start(uint8_t p = KILO_POSTURE_STAND) : posture(p), known(posture_moment(p, &at)) {}  // NOLINT: a posture is one
  Joints joints() const { return joints_of(at); }
  bool in(uint8_t p) const { return known && posture == p; }
};
bool same(const Start& a, const Start& b);
inline bool stands_or_sits(const Start& s) { return s.in(KILO_POSTURE_STAND) || s.in(KILO_POSTURE_SIT); }
// The posture he is in, or nearest to, by his legs' joints: STAND, SIT or REST. What a move's evidence is told apart by
// (limits/limits.h): he may hold it from one and not from another.
uint8_t posture_of(const state::Moment& m);
// The attitude the one model predicts TELEMETRY reads there (spec [[postures]], STANCE's too), degrees:
// pitch nose down +, roll right side up +. The body's reference while it holds the posture. False for LIMP.
bool posture_attitude(uint8_t posture, real* pitch, real* roll);
int posture_row(uint8_t posture);  // its row in kPostureRows; -1: none
// A posture the board carries out by its own change (the calibration's, STANCE, REST or STAND asked of it outright): every
// joint at once along the cosine, over `ticks` (0: its own). As a trick of the one frame `f`, for the predictor to follow
// as it follows any move. False: LIMP, or none.
bool board_change(const BodyModel& m, uint8_t posture, int ticks, tricks::Keyframe* f, tricks::Trick* t);
// A trick's frame into a body posture, every joint (cosine, `dur` ticks, no hold): the way a move made
// on STAND starts from SIT and comes back to it (the pee, the paw wash). False for another posture.
bool posture_frame(uint8_t posture, int dur, tricks::Keyframe* f);
// The way to a posture as a move by name, as it plays ("be_standing"); null: none is made to it.
const char* posture_move(uint8_t posture);
const char* posture_word(uint8_t posture);  // "stand", "sit", "rest"

struct PostureGoal {
  uint8_t posture = KILO_POSTURE_STAND;  // STAND, SIT or REST
  real tempo = 1;                        // change.tempo_min..tempo_max
  real rate = 0;                         // tempo 1's pace: the largest joint's degrees a tick, on average (0: the model's, change.rate_deg_per_tick)
};

// The way a move goes (whatever its tempo): the joints after each stage, and what the model says of it.
struct PostureWay {
  int n = 0;                       // stages (0: no way)
  Joints at[kMaxStages];
  real margin = 0;                 // the least margin along it, mm
  real direct = 0;                 // ...of all at once, straight there (the body's own way)
  uint8_t via = 0;                 // the posture it goes through (0: straight there)
  char text[176] = {};             // the stages, for the log ("hind shoulders+hind knees, then ...")
  int refused = 0;                 // ways the predictor says tip him; all set aside, but for the one that is least bad
  Tip tip;                         // the best one's
  bool least_bad = false;          // none keeps change.margin_mm and holds: this is the one that goes least wrong
};

// A way followed through the rest finder a sample at a time (what judging a candidate takes): from `from`
// through at[0..n-1] (the caller keeps them), each rest from the one before. It stops early once something
// outside `allowed` touches the floor or a topple drops a point more than change.drop_max_mm (margin -1e9), or once
// the least margin falls below `cut` (lost(): it cannot be the best).
class Trace {
 public:
  void begin(const Joints& from, const Joints* at, int n, real cut = -1e18f, uint32_t allowed = kMayCarry);
  // Samples until done or the budget is spent: true when done.
  bool step(const BodyModel& m, const Budget& b);
  bool done() const { return done_; }
  bool lost() const { return lost_; }
  real margin() const { return margin_; }  // the least margin along it (-1e9: something else touched)
  const Along& along() const { return al_; }
  void mark(int stage) { mark_ = stage; }  // keep the rest at the end of this stage: marked()
  const Rest& marked() const { return marked_; }

 private:
  Joints from_ = {}, prev_ = {};
  const Joints* at_ = nullptr;
  int n_ = 0, i_ = -1, k_ = 0, ns_ = 0, mark_ = -1;
  Rest cur_ = {}, marked_ = {};
  Along al_;
  real cut_ = 0, margin_ = 0;
  uint32_t allowed_ = kMayCarry;
  bool done_ = true, lost_ = false;
};

// The search for the best way from joints `from` to joints `to` (a posture's or a trick's pose), resumable.
class WaySearch {
 public:
  void begin(const Joints& from, uint8_t to_posture, const Joints& to);
  bool run(const BodyModel& m, const Budget& b);  // true when done: way()
  bool busy() const { return job_ != Job::Idle && job_ != Job::Done; }
  bool done() const { return job_ == Job::Done; }
  bool is_for(const Joints& from, const Joints& to) const;
  const PostureWay& way() const { return way_; }
  const Joints& from() const { return from_; }
  const Joints& to() const { return to_; }
  uint32_t steps() const { return steps_; }  // rest steps spent on it so far

  struct Plan {
    Joints at[kMaxStages];
    uint8_t way[2] = {0, 0};  // per move (two through another posture), how it is staged
    int n = 0;
    real margin = -1e9f;
  };

 private:
  enum class Job : uint8_t { Idle, Direct, Seg0, Seg1, Whole, Judge, Done };
  void search();  // (again) from the start, without the ways set aside
  void seg_begin(const Joints& a, const Joints& b);
  bool seg_run(const BodyModel& m, const Budget& b);  // true when the segment's best is found
  void next_via(const BodyModel& m);
  void whole_begin(const BodyModel& m, const Plan& p1);
  void finish(const BodyModel& m);
  void judged(const BodyModel& m, const Prediction* p);  // the predictor's verdict on best_: Done, or the next best searched for
  void take(const Plan& p, uint8_t via);  // into way_

  Job job_ = Job::Idle;
  Joints from_ = {}, to_ = {}, mid_ = {};
  uint8_t to_posture_ = 0;
  int vi_ = 0;
  uint32_t steps_ = 0;
  // the segment under way: the best staging straight from seg_a_ to seg_b_
  Joints seg_a_ = {}, seg_b_ = {};
  int w_ = 0;
  bool judging_ = false;
  Plan cand_, seg_best_;
  real seg_score_ = 0, seg_direct_ = 0;
  // the way so far
  Plan best_, direct_best_, p0_, whole_;
  uint8_t via_ = 0;
  int best_vi_ = 0;
  // the least bad of the ways judged so far that he should rather not go, and how bad (kFine: none was judged so)
  enum : uint8_t { kFine, kNear, kTipsOff, kTips };
  Plan least_;
  uint8_t least_via_ = 0, least_is_ = kFine;
  Trace trace_;
  PostureWay way_;
  // What the search already knows, for the next best once a way is set aside: each straight staging's least
  // margin (exact, or at most this: dropped as it fell below what it needed), each other posture's best
  // stagings to it and on from it; and the ways set aside (straight stagings, postures gone through).
  enum : uint8_t { kUnknown, kExact, kAtMost };
  real tried_[kWays] = {};
  uint8_t tried_kind_[kWays] = {};
  bool out_[kWays] = {};
  Plan via_p0_[kVias], via_p1_[kVias];
  bool via_known_[kVias] = {};
  bool via_out_[kVias] = {};
  // the judge: best_ as the trick it plays (its angles; the time does not change the verdict)
  Predictor judge_;
  tricks::Keyframe judge_frames_[kMaxStages] = {};
  tricks::Trick judge_trick_ = {};
  bool judge_asked_ = false;
  real uncertain_mm_ = kOffByModel;
  friend class PostureMove;
};

class PostureMove {
 public:
  static constexpr int kKept = 8;

  // Ask for the move from joints `from` to the goal's posture (ask), from where he starts (ask_from), or from joints to joints (ask_to: a trick's pose; g.posture is the posture the board
  // takes at its end). Ready at once when the way is kept; Failed (why()) when the goal is not a posture.
  PlanState ask(const BodyModel& m, const Joints& from, const PostureGoal& g);
  PlanState ask_from(const BodyModel& m, const Start& from, const PostureGoal& g);
  PlanState ask_to(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g);
  // Work on the move asked for, at most `steps` rest steps more (and the rest() call under way): Ready (the
  // trick), Planning (again next pass) or Failed (why(): what was made is no trick the player takes).
  PlanState plan(const BodyModel& m, uint32_t steps);
  PlanState state() const { return state_; }
  uint32_t plan_steps() const { return plan_steps_; }  // rest steps the move asked for took (0: kept)
  // Ahead of time, while no move is being worked out: the six moves between STAND, SIT and REST, a slice
  // at a time. True once all are kept.
  bool warm(const BodyModel& m, uint32_t steps);
  bool warmed() const;  // all are
  void forget() {  // (for the tests) no way kept
    for (Kept& k : kept_) k.valid = false;
  }
  // (for the tests) the predictor's corners this far off: a wider uncertainty than Kilo's, so that a way the
  // nominal model keeps change.margin_mm inside tips in a corner (with watch.com_uncertain_mm none was found to)
  void judge_uncertainty(real mm) {
    search_.uncertain_mm_ = mm;
    forget();
  }

  // All at once (the laptop's tools and tests; never in the mind's loop): ask, then plan with no limit.
  bool build(const BodyModel& m, const Joints& from, const PostureGoal& g);
  bool build_from(const BodyModel& m, const Start& from, const PostureGoal& g);
  bool build_to(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g);

  const tricks::Trick& trick() const { return trick_; }
  const char* why() const { return why_; }
  const PostureWay& way() const { return way_; }
  real margin() const { return way_.margin; }
  real direct_margin() const { return way_.direct; }
  uint8_t via() const { return way_.via; }
  int stages() const { return trick_.n_frames; }
  const char* plan_text() const { return way_.text; }

 private:
  PlanState start(const BodyModel& m, const Joints& from, uint8_t to_posture, const Joints& to,
                  const PostureGoal& g);
  PlanState ready(const BodyModel& m);
  bool timed(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g);
  bool has(const Joints& from, const Joints& to) const;
  const PostureWay* kept(const Joints& from, const Joints& to);
  void keep(const WaySearch& s);

  tricks::Keyframe frames_[kMaxStages] = {};
  tricks::Trick trick_ = {};
  const char* why_ = nullptr;
  PostureWay way_;
  PlanState state_ = PlanState::None;
  Joints from_ = {}, to_ = {};
  uint8_t to_posture_ = 0;
  PostureGoal goal_;
  uint32_t plan_steps_ = 0;
  WaySearch search_;
  struct Kept {
    Joints from, to;
    PostureWay way;
    uint32_t used = 0;
    bool valid = false;
  };
  Kept kept_[kKept];
  uint32_t uses_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
