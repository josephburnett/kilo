// skill: the original Nybble firmware's tricks ("skills") as engine moves.
// One mechanism for all of them:
//
// 1. The poses are the original's own keyframes, read from
//    legacy/InstinctNybble.h itself (skill_table.cpp includes the file), each
//    row converted to this body: the original's joint slots are Kilo's joint
//    ids (the same numbering, the same signs and zeros: the board turns an
//    angle into a pulse with Kilo's calibration, as it does for the postures,
//    which are the original's too), the angles times the skill's angle ratio,
//    each clamped to the joint's limits (the original clamped the same way).
//    The rows are played in the order the original played them: a finite loop
//    written out in full.
// 2. The timing is the original's, at the pace: a row's move takes as long as
//    the original firmware's transform() took for it (round(largest joint
//    change / (speed / 4)) + 1 steps of about 7.4 ms, the largest change over
//    all 16 slots from where the row before left them) and its hold is its
//    delay (x 50 ms), both over kPacePct ([host] trick_pace_pct: 50, twice as
//    long: the original's pace is too fast for him).
//    No move is quicker than the board's safety slew lets its largest joint
//    change go along its ease (the original's fastest rows asked up to 45 deg
//    a tick, which the board cut to 10: the body fell behind the prediction).
//    A speed of 0 is a jump, as long as the slew takes it.
// 3. It starts from a known posture and returns to it: STAND or SIT, the one
//    nearer the first row by the legs. The way from the posture to the first
//    row and from the last row back are the engine's posture moves
//    (engine/posture.h), made from the model; where no way keeps the posture
//    margin, the straight line at the posture pace. The original's last rows are mostly its own way back to
//    its posture (hi's stand-up from its three-legged sit): where the straight move into the last row keeps
//    less than the posture margin in the model and the engine's way back from the row before keeps it, the
//    row is left out and the engine's way taken (the trim: hi's own stand-up keeps 0.1 mm and tips him
//    onto his left side). A stop while a row plays lands through the last row (Trick.land_to: the keys go on
//    from there, the planned way back) when the straight move there keeps more margin than the straight line
//    to the posture (the player's stop without a landing): hi's raised paw is put down first.
// 4. The model predicts it: the rest finder (engine/rest.h) follows the whole
//    trick, and each frame carries what TELEMETRY should read at its end
//    (pitch and roll, Trick.track_a16 and track_roll_a16): the player streams
//    it as each pose's expected attitude, logs it against the reading, and
//    the flight recorder keeps it (`kilo log trick`), so every run is
//    predicted-against-measured data for the model.
// 5. Before anything plays, the same prediction screens each skill (screen()):
//    one predicted to put him on his side or back, on his nose, or to tip
//    over (kRiskRollDeg, kRiskNoseDownDeg, kRiskNoseUpDeg, kRiskDropMm, or
//    anything but his feet, knees, haunches, belly and tail on the floor) is
//    "risky": played only when the laptop asks (Use::Laptop), never from a key
//    or the random mode. The screen is the nominal model's alone, with these
//    limits of its own; it is not the predictor's verdict (engine/predict.h:
//    the corners, and only what he rests on once he has gone over), which
//    passes boxing, high five and hands up and refuses scratch (a corner
//    puts him on his back). One the model says loads a servo past [model.servo]
//    hold_kgcm for longer than hold_over_s plays, with a warning and counted
//    (tricks::kTrickLoadWarn: the player's OVERLOAD line, the session's
//    overload=): the recording of such a play is wanted.
//
// Nothing here is tuned per skill: what the original wrote is played, and the
// model's prediction says how it should go. Made a slice at a time
// (engine/work.h): ask(), then plan() once a loop pass until it is Ready.
#ifndef KILO_MIND_ENGINE_SKILL_H
#define KILO_MIND_ENGINE_SKILL_H
#include <stdint.h>
#include "engine/posture.h"
#include "engine/rest.h"
#include "tricks/model.h"
#include "util/log.h"

namespace kilo {
namespace engine {

// One of the original's skills.
struct SkillInfo {
  const char* name;    // Kilo's name ("push_up"): the key table's, the laptop's, the log's
  const char* token;   // the original's ("pu")
  const char* words;   // what a cat owner would call it ("push-ups")
  const int8_t* data;  // the original's array, as written in legacy/InstinctNybble.h
};
constexpr int kSkillCount = 22;
extern const SkillInfo kSkills[kSkillCount];  // in the original's order
// By Kilo's name or the original's token; -1 when none.
int find_skill(const char* name);

constexpr int kSkillRows = 32;           // the most rows a skill plays (unrolled); more keeps its loop
constexpr int kSkillPostureHold = 100;   // a posture skill (buttUp) is held 2 s (the original held it until the next command)
// The original firmware's pace.
constexpr int kLegacyStepUs = 7400;      // one transform() pass
constexpr int kLegacyDelayMs = 50;       // the delay byte's unit
constexpr int kPacePct = KILO_HOST_TRICK_PACE_PCT;  // the share of the original's speed the tricks play at

// A skill converted to this body: its rows in play order.
struct Converted {
  int rows = 0;
  Joints pose[kSkillRows];
  uint8_t dur[kSkillRows];   // ticks of the move to this row (from the one before; row 0 from `from`)
  uint8_t hold[kSkillRows];  // ticks held there
  uint8_t ease[kSkillRows];  // tricks::kCosine, or kStep for a jump (speed 0)
  uint8_t loop_start = 0, loop_end = 0, repeats = 0;  // a loop kept (too many rows to write out): frames' indices
  uint8_t from = KILO_POSTURE_STAND;  // the posture it starts from and returns to
  int clamped = 0;           // angles clamped to their joint's limits
  bool posture = false;      // a posture skill (one row, held)
  int8_t exp_roll = 0, exp_pitch = 0;  // the original's expected attitude (its header), for the record
};
// The conversion (no model): false when the array is not one this reads (a gait).
bool convert(const SkillInfo& s, Converted* c);
// A row of the original as Kilo's joints (canonical order), before any clamp: for the tests.
void original_row(const SkillInfo& s, int row, Joints* j);

// What the model says of a skill played from its posture and back (the rest finder, rigid).
constexpr real kRiskRollDeg = 30;       // rolled further: on his side
constexpr real kRiskNoseDownDeg = 45;   // nose down further: on his nose
constexpr real kRiskNoseUpDeg = 60;     // nose up further: over backward (the body's fall detector: 75)
constexpr real kRiskDropMm = 15;        // a topple dropping a point further: he falls over on the way
struct Screen {
  bool done = false;
  bool risky = false;
  const char* why = "";      // risky: why ("on his side", ...); else ""
  real nose_up_lo = 0, nose_up_hi = 0;  // the body's pitch along it, degrees, nose up +
  real roll_most = 0;        // the largest roll, degrees (either side)
  real margin = 0;           // the least margin of the centre of mass inside what carries him, mm
  real drop = 0;             // the largest topple, mm
  real load = 0;             // the most a leg servo holds along it, kg cm (worst_load)
  real over_s = 0;           // ...and about how long past [model.servo] hold_kgcm (its share of the samples x
                             // the trick's length at the original's pace: the player's check is the exact one)
  uint32_t contacts = 0;     // everything that touched the floor
  uint8_t from = KILO_POSTURE_STAND;
  real start_pitch = 0;      // nose up in the posture it starts from (sitting: about 28)
  // The way back to his posture, as made (Skills::finish; the screen of every skill before it is made: the
  // straight line): the least margin along it (from the last row on), and along the way a stop takes from
  // each row (a landing, else the straight line to the posture), the least of them.
  real back_margin = 1e9f;
  real stop_margin = 1e9f;
  // The worst lean, one number: how far the body tips away from how it sits or stands in its posture,
  // nose up or down or to a side (degrees), the larger.
  real worst() const {
    real up = nose_up_hi - start_pitch, down = start_pitch - nose_up_lo;
    real p = up > down ? up : down;
    return p > roll_most ? p : roll_most;
  }
};

// Who asks: a key and the random mode get only what the screen passes; the laptop gets all.
enum class Use : uint8_t { Key, Random, Laptop };
constexpr uint8_t kOwnPosture = 0xFF;

// The rest finder along a list of poses, a sample at a time.
class PathFollow {
 public:
  void begin(const Joints& from, const Joints* at, int n);
  bool step(const BodyModel& m, const Budget& b);  // true when done
  bool done() const { return i_ >= n_; }
  const Rest& end(int i) const { return ends_[i]; }  // the rest at pose i
  const Along& along() const { return al_; }
  const Rest& start() const { return start_; }

 private:
  Joints from_ = {};
  const Joints* at_ = nullptr;
  int n_ = 0, i_ = 0, si_ = 0, sn_ = 0;
  bool started_ = false;
  Rest cur_ = {}, start_ = {};
  Along al_;
  Rest ends_[tricks::kMaxFrames];
};

// A straight move in joint space followed through the rest finder a sample at a time, its least
// support_margin() (engine/rest.h: what is within kShareMm of the floor carries too): -1e9 when something
// but his feet, knees, haunches, belly or tail touches, or a topple drops a point more than kDropMaxMm.
class Straight {
 public:
  // From a, at rest `at` (the orientation the trick's path has him in there; null: a's rest from level), to b.
  void begin(const Joints& a, const Joints& b, const Rest* at = nullptr);
  bool step(const BodyModel& m, const Budget& bud);  // true when done
  real margin() const { return margin_; }

 private:
  Joints a_ = {}, b_ = {};
  bool have_at_ = false;
  int i_ = -1, n_ = 0;
  Rest cur_ = {};
  real margin_ = 0;
};

class Skills {
 public:
  // Screen skill i (or every skill: screen_all), at most `steps` rest steps; true when done.
  bool screen_all(const BodyModel& m, uint32_t steps);
  bool screened(int i) const { return i >= 0 && i < kSkillCount && screens_[i].done; }
  const Screen& screen(int i) const { return screens_[i]; }
  // A skill a key or the random mode may play: screened and not risky.
  bool allowed(int i) const { return screened(i) && !screens_[i].risky; }

  // Ask for skill `name` for `use`: Ready (trick()), Planning (plan() each pass), Failed (why(): no such
  // skill, risky for a key or the random mode, no way made). Asked again for the same, it goes on.
  // at: the posture he is in (STAND, SIT or REST: the trick starts there and comes back to it; another,
  // kOwnPosture: the skill's own, the one nearer its first row).
  PlanState ask(const BodyModel& m, const char* name, Use use, uint8_t at = kOwnPosture);
  PlanState plan(const BodyModel& m, uint32_t steps);
  PlanState state() const { return state_; }
  bool build(const BodyModel& m, const char* name, Use use = Use::Laptop, uint8_t at = kOwnPosture);  // tests, tools

  const tricks::Trick& trick() const { return made_[cur_].trick; }
  const char* why() const { return why_; }
  int skill() const { return made_[cur_].skill; }  // the skill trick() is (-1: none)
  int first_row() const { return row0_; }  // the frame the original's first row is (after the way in)
  int trimmed() const { return trimmed_; }  // the original's last rows left out for the engine's way back
  int rows_end() const { return row_end_; }  // ...and the frame after its last row (the way back starts)
  const Screen& made_screen() const { return made_[cur_].screen; }  // the prediction of the trick as made
  // The trick a make must not write: the one the player last started (null: none), playing or ended (the
  // mind reads its end posture after). The tricks made are kept in two places, so a make goes on while one
  // of them plays (engine/maker.h: one Skills for every asker).
  void keep(const tricks::Trick* t) { keep_ = t; }
  // Where the log line goes that says a skill's rows asked joints past what they reach (once a skill).
  void set_log(Log* l) { log_ = l; }
  int reach_cuts() const { return reach_cuts_; }  // angles the trick as made asked past its servo's travel

  // The seam for the path watch: how far the reading may leave the prediction before the
  // trick stops. None yet (0): a skill plays to its end, its prediction logged against the reading; the
  // roll's limit is the screen's, kept. The one place a band (a pitch band, a roll band) is set.
  static void watch(tricks::Trick* t, const Screen& s);

 private:
  enum class Step : uint8_t { In, Trim, Out, Path, Land, Ready };
  PlanState fail(const char* why);
  void go_out(const BodyModel& m);
  bool land_step(const BodyModel& m, const Budget& b);  // the landings and the way back's margin: true when done
  void finish(const BodyModel& m);
  void add(const char* label, const Joints& j, uint8_t dur, uint8_t hold, uint8_t ease);
  static void judge(Screen* s, const BodyModel& m);

  // the screen, a skill at a time
  Screen screens_[kSkillCount];
  int si_ = 0;
  PathFollow screen_path_;
  Joints screen_at_[kSkillRows + 2] = {};
  bool screen_busy_ = false;

  // the trick being made
  PlanState state_ = PlanState::None;
  Step step_ = Step::In;
  int want_ = -1;
  uint8_t want_at_ = 0, home_ = KILO_POSTURE_STAND;  // asked from; the posture it starts from and returns to
  Use use_ = Use::Laptop;
  Converted c_;
  Joints base_ = {};
  PostureMove posture_;
  PostureGoal pg_;
  int n_ = 0, row0_ = 0, row_end_ = 0;
  // The trim (Step::Trim): where the straight move into the original's last row keeps less than
  // kPostureMarginMm and the engine's way back to the posture from the row before keeps that margin, the
  // row is left out and the engine's way back taken from the row before (again for the row before, while
  // that holds). The original's last rows are mostly its own way back to its posture (hi's stand-up).
  int last_ = 0, trimmed_ = 0;
  bool trim_traced_ = false, trim_asked_ = false;
  real trim_margin_ = 0;
  uint32_t trim_logged_ = 0, thin_logged_ = 0;
  bool back_planned_ = false;
  // The landings (Step::Land): a stop while a row plays goes on from the last row (the way back's start)
  // when the straight move there keeps more margin than the straight line to the posture; from the last
  // row on, the way back goes on. Traced a frame at a time: lf_ the frame, lphase_ 0 to the last row, 1 to
  // the posture, 2 the way back's straight line (no planned way).
  Straight trace_;
  int lf_ = 0, lphase_ = 0;
  bool ltraced_ = false;
  real lm_to_row_ = 0, lm_straight_ = 0, back_margin_ = 1e9f, stop_margin_ = 1e9f;
  real lmargin_[tricks::kMaxFrames] = {};
  uint8_t land_[tricks::kMaxFrames] = {};
  Joints poses_[tricks::kMaxFrames] = {};
  tricks::Keyframe frames_[tricks::kMaxFrames] = {};
  const char* label_[tricks::kMaxFrames] = {};  // "in", "r3" (the original's row 3), "back": the log's frame names
  PathFollow path_;
  // the tricks made, the last two (only finish() writes one, never the one keep() names: a trick that plays
  // is never written); trick() is made_[cur_]
  struct Made {
    int skill = -1;
    uint8_t at = 0;
    tricks::Keyframe frames[tricks::kMaxFrames] = {};
    int16_t track[tricks::kMaxFrames] = {}, track_roll[tricks::kMaxFrames] = {};
    const char* names[tricks::kMaxFrames] = {};
    uint8_t land[tricks::kMaxFrames] = {};
    tricks::Trick trick = {};
    Screen screen;
  };
  Made made_[2];
  int cur_ = 0;
  const tricks::Trick* keep_ = nullptr;
  const char* why_ = nullptr;
  char why_buf_[96] = {};
  // the rows' angles past what each joint reaches (its servo's travel, Kilo's calibration): clamped there
  // when made (butt_up asked the left front leg 17.5 and 27.75 deg past it), logged once a skill
  Log* log_ = nullptr;
  uint32_t reach_logged_ = 0;
  int reach_cuts_ = 0;
  real reach_worst_ = 0;
  int reach_joint_ = -1;
};

}  // namespace engine
}  // namespace kilo

#endif
