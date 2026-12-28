// remote: what the IR remote's keys do, as a cooperative state machine.
// Keys by grid (keys.h): columns A-C left to right, rows 1-7
// from the bottom.
//
// The wish (state/want.h, Kilo::now.want): a key press sets what he should end up doing, and the newest
// press wins. A key that comes while an earlier one is still on its way replaces it (that one's outcome
// REPLACED, "replaced by <grid>"); there is no queue of keys. The same key again while its own move is on its
// way or playing changes nothing ("already on its way", "playing already"): it is the wish already. C7 clears
// the wish. A turn or speed key (A6 C6 B7 B5) while a walk is on its way is no new wish: it changes that walk as it
// would if he walked already, and he starts as changed. From where he is, the way to the wish, each step a phase of poll() and asked of the request path:
//   1. what moves him now ends the safe way: the self-measurement (into STAND), a walk's planned stop, a
//      trick's landing or way back to its end posture (recorded as replaced by a key: stop cause REPLACED);
//      the get-up is never stopped for a key (it is waited for);
//   2. down (Kilo::now.sensed down()) and the key is a move (B6 A7, a trick, a walk, B1): the checked get-up
//      first (Phase::GetUp: RightingHook; it waits up to kGetUpWaitUs for him to lie still and the estimate
//      to be sure; the battery is judged per try). On his end there is no get-up: refused (FALLEN). The
//      get-up that does not get him up: refused, and why;
//   3. sitting or resting and the move starts from standing (a walk; a named move the maker makes only from
//      standing: engine::Maker::starts_from): the planned stand first (Phase::StandFirst, the posture intent);
//   4. the key's own action (act()).
// A step refused or failed drops the wish: the refused signal, and the log and the KEY, WANT and REQUEST
// records say why.
//
// The remote's state: the gait (the walk at start, then the last used), a signed speed level, the
// heading (straight, or left / right: turning in place) and the steer
// (-3..+3, + left, while walking straight). Levels +1..+5 walk forward, -1..-5
// backward, at speed_factor() x the gait's default speed; there is no level 0.
// The trot +1..+5 at 0.4, 0.7, 1, 1.25, 1.4 x 144 (57.6 to 201.6 mm/s),
// backward only to -3 at the same factors. The walk and the crawl:
// the walk 0.4, 0.6, 0.8, 1, 1.1 x 58 (23.2 to 63.8 mm/s), the crawl 0.4,
// 0.6, 0.8, 1, 1.15 x 22.2 (8.9 to 25.6), both ways. Each level's feet push
// faster than the one below's with the heading trim Kilo walks straight with,
// and no joint turns faster than the body's slew (engine::timing(),
// side_cap(); kernel/host/tests/test_engine.cpp test_the_levels_are_honest,
// test_requirements.cpp on Kilo's own model).
// Above 1 x the walk takes longer strides in a longer swing, not quicker
// ones: at 58 mm/s its swing already turns a joint as fast as the body's slew
// lets it, so a quicker swing would have to be a shorter one, and no faster.
// Every stop (B6, A7, C5, C7, a walk that ended by itself) puts the level back
// to the gait's 1 x (default_level(): the trot's +3, the walk's and the
// crawl's +4), the heading straight and the steer to 0.
//
// The trot (planner/trot.h) swings a leg
// 8 ticks up to 150 mm/s, so up to +3 it steps as the trot always did; at
// +4 (180 mm/s) and +5 (201.6) its swing is 10 and 11 ticks and its stride
// 41 and 50 mm, built up a tick a step. Its pendulum was fitted to straight
// trots, so there the steer is at most kTrotFastSteerSteps level (0.25; A6
// / C6 go no further there). Backward it stops at -3 (144 mm/s, the 8-tick
// swing): its long swing backward never walked on the floor.
//
// The driving rules: the direction (forward or
// backward) changes only through a stop (B6 or another posture), so he never
// has to count presses; B7 and B5 always set the steer back to neutral.
//
// - A4 trot, B4 crawl, C4 walk: not walking, start walking forward in that
//   gait at its 1 x. Walking in another gait: change the gait (the walk and the
//   trot directly, the crawl after every leg has stepped home), the direction
//   kept and the level the new gait's nearest in speed factor (a tie: the
//   slower; into the trot backward at most -3), the steer back to
//   neutral; turning in place, the turn goes on in it. Walking in that gait:
//   the steer back to neutral; turning in place, straight forward at the
//   level's magnitude; already straight with no steer, nothing changes.
// - A6 / C6: not walking, turn left / right in place in the gait last used
//   at 1x. Walking forward or backward: steer one step to the left / right
//   (kSteerLevels: the inner side's stride 0.25, 0.5 or 1 of it shorter,
//   the outer's longer), through neutral and out the other side, at most 3
//   each way (the trot at +4, +5 one), without stopping; the nose turns
//   that way forward and backward alike. Turning in place: the other key
//   turns the other way.
// - B7, B5 (the steer back to neutral every press, also at a clamp):
//   walking forward, B7 one level faster (up to +5), B5 one slower (down to
//   +1: never a stop, never backward). Walking backward, B5 one level
//   faster backward (to -5, the trot -3), B7 one slower (to -1: never a
//   stop, never forward). A press at the clamp is not an error: logged,
//   nothing refused. Not walking (standing,
//   sitting, lying): B7 starts walking forward, B5 backward, at the slowest
//   level (+1 / -1) in the gait last used. Turning in place: stop turning
//   and walk straight forward (B7) or backward (B5) at the slowest level,
//   without a stop first. A level the planner clamps to the same speed still
//   changes the level; WALK_TIMING has the real mm/s (engine::timing()).
// - B6 stand, A7 rest (sleep), C5 the calibration posture (CALIB): stop a
//   walk with the quick stop (planner/plan.h halt(): the feet down where
//   they are, the body stopped in about 0.2 s, the legs squared up) and wait
//   for it (up to stop_timeout), stop a playing trick, then take the posture.
// - C5 again, with no other key between and the posture still CALIB: the
//   self-measurement (MeasureHook; measure/measure.h).
//   It starts only from STAND or STANCE, level and still, so the remote
//   first takes STAND (Phase::MeasureStand), then from kMeasureSettleUs on
//   asks the routine to start every pass until it does or kMeasureWaitUs
//   have passed (the last refusal fails the key: battery, not level and
//   still). Any key meanwhile cancels it (he stands). While it runs every
//   key stops it first (into STAND, Phase::StopMeasure waits for its end):
//   C5 only that, every other key then does its own action.
//
// A key always does what it says, through this one path, whatever mode he is
// in. When it cannot (frozen, the battery, the get-up refused or failed,
// the model says the move tips him, the distance guard), the outcome is
// a refusal: done(..., failed), which the Mind shows as the refused signal,
// and its KEY record says why. Never silence. C1 has no action
// (Mind::ir_key records that).
//
// - C7 freeze: at once (the wish cleared, the action on its way cancelled,
//   logged): the quick stop of the walk (as B6; it ends in STANCE, powered),
//   stop a playing trick, the posture move or get-up under way, the behaviour
//   runner; not walking, Kilo keeps the posture he is in.
//   Then every key but B6 and A7 is refused ("frozen", the refused signal)
//   until one of them is pressed; C7 again holds on.
// - A5: start the behaviour runner (after stopping a walk and a trick as a
//   posture key does). While it runs (however it was started: the distance
//   guard starts it too), A5 again asks the hook for one of the random mode's
//   tricks (trick(): behaviour/alive.h request_trick, at once or after what
//   plays; refused while one already waits; a trick taken that then does not
//   play, the battery under its limit or the model saying it tips, is the
//   key's refusal as it comes: trick_refused()); a trick key (rows 2, 3, A1) plays
//   its trick and the random mode goes on after it (the tree and the alive
//   layer hold off while it is under way: state/owner.h asked_trick()); every other key
//   stops the runner first and then does its own action (B6 stands, a walk
//   key walks, C5 the calibration posture, B1 the get-up).
// - A1 rear up (Kind::Trick): a trick key as rows 2 and 3 (below), its move the rear-up made from the
//   model (engine/rear.h): one continuous move
//   up onto the hind feet and the tail, a hold at the top, and down to SIT.
//   The key is done once its play starts. Any key that moves him (B6, A7,
//   a walk, another trick key) and C7 stop it: on the tripod he comes down
//   the way he went up (the trick's landing, tricks/model.h land_to), before
//   that the straight line to SIT. The trick's own watch (the predicted path, the
//   roll, the nose's rate) stops it the same way. Refused on USB power
//   (NO_BATTERY; the key's own refusal, not the battery's), and, as it is asked for, below
//   its battery at rest (the maker's judge, Requests::battery_allows, the rule
//   every named move is judged by: Requests::move_min_mv("rear_up"),
//   what its recorded plays on this pack left after their dips, or the limit
//   of a move that has not run; the highest reading of the last 20 s: a walk
//   just stopped sags the reading for a moment). The keys of rows 2 and 3 the
//   same, each by its own name. A battery refusal counts in
//   battery_refusals() (the Mind's eyes: Signal::RefusedBattery).
// - Stopping a trick (A1, the posture keys, a walk from standing, C7) sends
//   its end posture over the trick's stop_ticks (or plays its landing, the
//   rear-up's way down), not the body's 0.2 s; a key that then takes a
//   posture or walks waits for that first (Phase::StopTrick, Settle).
// - Rows 2 and 3 (A3 B3 C3, A2 B2 C2; Kind::Trick, keys.cpp): the original
//   firmware's tricks (engine/skill.h). Every trick key (A1 too): not playing a
//   trick, stop a walk, then ask the request path (request/request.h) for the move made from the model
//   (Phase::Plan, a slice a pass by the maker, at most kPlanUs) and for its play: a skill from its posture (STAND
//   or SIT, taken by the engine's posture move) through the original's poses
//   and back. Refused ("<trick> refused: <why>", a log line, a REFUSED run) when the model predicts it
//   puts him on his side or back, his nose, or over (only the laptop plays
//   those: laptop_trick()), and as A1 on the battery.
// - A trick key while a trick is under way: the same trick's key again
//   changes nothing ("playing already"); another trick's key replaces it:
//   the playing one comes down by its safe landing (as a stop), then the new
//   one is made and played. B6, A7, a walk key and C7 stop a trick (B6 and C7
//   are the stop keys).
// - Any move key while he lies on a side or his back: the get-up first, then
//   the key's move (above).
// - B1 Kind::Righting: the get-up by hand (RightingHook:
//   the Mind's intent "be standing" from a side or his back by the engine's
//   get-up, which the Mind also starts by itself once he lies still), done
//   once it starts; its refusal (not lying there) fails the key.
// - C1 (and A1 unless switched on) has no action (Mind::ir_key logs it). Row 1 holds
//   experiments, one a key (A1 the rear-up; B1 the get-up by hand; C1 free).
// What became of every key is a KEY record (its outcome, the reason, the words), which `kilo log --host` shows as it is
// made.
// Which keys never reach perform() (repeats, other remotes' keys, C1, a laptop client holding the
// body, a forward key the distance guard refuses: the last two with the refused signal) is the
// caller's call (Mind::ir_key).
#ifndef KILO_MIND_REMOTE_REMOTE_H
#define KILO_MIND_REMOTE_REMOTE_H
#include <stdint.h>
#include "link/serial_link.h"
#include "record/events.h"
#include "remote/keys.h"
#include "request/request.h"
#include "state/want.h"

namespace kilo {
namespace remote {

constexpr int kSpeedSteps = 5;                       // every gait's levels forward, the walk's and the crawl's backward
inline constexpr const double (&kTrotSpeedFactors)[kSpeedSteps] = kSpec.loops.levels.trot;  // (spec [loops.levels])
inline constexpr const double (&kWalkSpeedFactors)[kSpeedSteps] = kSpec.loops.levels.walk;
inline constexpr const double (&kCrawlSpeedFactors)[kSpeedSteps] = kSpec.loops.levels.crawl;
constexpr int kTrotBackSteps = kSpec.loops.levels.trot_back;                    // the trot backward: to -3 (144 mm/s, its 8-tick swing)
constexpr int kTrotLongFrom = kSpec.loops.levels.trot_long_from;                     // the trot's long swing: from +4 (180 mm/s) ...
constexpr int kTrotFastSteerSteps = kSpec.loops.levels.trot_long_steer;               // ... where it steers at kSteerLevels' first level only
// A level's factor (level +-1..5, the sign the direction) x the gait's default speed.
double speed_factor(const engine::Gait& p, int level);
// The levels a gait has backward (the trot 3, the walk and the crawl 5), and its 1 x level.
int back_steps(const engine::Gait& p);
int default_level(const engine::Gait& p);
// The level of gait `to` nearest in factor to `level` of gait `from`, the same way (a tie: the slower).
int matching_level(const engine::Gait& from, const engine::Gait& to, int level);
constexpr int kSteerSteps = 3;
inline constexpr const double (&kSteerLevels)[kSteerSteps] = kSpec.loops.levels.steer;   // the steer's magnitudes, level 1..3
constexpr uint64_t kMeasureSettleUs = 1500000;    // the second C5: STAND, then the routine asked from this on ...
constexpr uint64_t kMeasureWaitUs = 6000000;      // ... until it starts or this has passed

enum class Heading : uint8_t { Straight, Left, Right };

// The behaviour runner, as the remote starts and stops it (the Mind's).
// Not pure: a pure virtual would need __cxa_pure_virtual (behaviour/tree.h).
class BehaviourHook {
 public:
  // Start it for who: true (and *what: "seed 3, personality kilo", or null), or
  // false and *what says why not.
  virtual bool start(request::Asker /*who*/, const char** what) {
    *what = "no behaviour runner";
    return false;
  }
  // Stop it now, leaving nothing it started running (its trick cancelled).
  virtual void stop() {}
  // A5 while it runs: one of its tricks; *what: the key's log line. False: refused.
  virtual bool trick(const char** what) {
    *what = "no tricks";
    return false;
  }
  // A trick taken by trick() that then did not play, once: why (the log line), *reason (enum key_reason). The
  // remote counts it as the key's refusal (failures(), battery_refusals()). Null: none.
  virtual const char* trick_refused(uint8_t* /*reason*/) { return nullptr; }

 protected:
  ~BehaviourHook() = default;
};

// A posture key's action, the Mind's (stand, sit and rest are intents), and where the state estimate has him.
class PostureHook {
 public:
  // The request path's answer (refused: its reason and words); balance -1: the name's.
  virtual request::Answer posture(request::Asker who, const char* name, int8_t balance, const char* words) = 0;
  // The posture the state estimate has him in now (KILO_POSTURE_STAND, _SIT, _REST), else 0 (moving, fallen,
  // not known).
  virtual uint8_t where() { return 0; }
  // The posture a trick starts from and comes back to: that; while it cannot tell, the one he was last asked into
  // (state/kilo.h posture_at).
  virtual uint8_t at() { return where(); }
  // He is down (Kilo::now.sensed down()): the words ("he is on his back"), or null.
  virtual const char* down() { return nullptr; }

 protected:
  ~PostureHook() = default;
};

// The self-measurement routine, as the remote starts and stops it (the Mind's).
class MeasureHook {
 public:
  // Start it: accepted, or why not.
  virtual request::Answer start() = 0;
  // Stop it now (into STAND); why: the key, for its log.
  virtual void stop(const char* /*why*/) {}

 protected:
  ~MeasureHook() = default;
};

// The get-up for a wish, as B1 or any move key while he is down asks it (the Mind's).
class RightingHook {
 public:
  // Start it: accepted, or why not (he is not lying on a side or his back, he is on his end) and *wait: ask again, the guards may yet let it (he is not lying still yet, the estimate is not
  // sure). then: a move follows it (the wish's outcome is the signal, not the get-up's own).
  virtual request::Answer start(request::Asker who, bool then, bool* wait) = 0;
  // After one ran: accepted when it got him up; else why not.
  virtual request::Answer ran() = 0;

 protected:
  ~RightingHook() = default;
};

// Who hears of a trick the remote refused to start (the flight recorder:
// a REFUSED trick run). Not pure, as BehaviourHook.
class TrickNotes {
 public:
  virtual void refused(const char* /*trick*/, const char* /*why*/) {}

 protected:
  ~TrickNotes() = default;
};

// How long a planned stop may take.
double stop_timeout_s(const planner::BodyModel& m, double period_ms);

class RemoteControl {
 public:
  static constexpr uint64_t kGetUpWaitUs = 10000000;     // the get-up's guards (lying still, sure) waited for this long
  static constexpr uint64_t kStandFirstUs = 20000000;    // the planned stand before a move, at most this long

  RemoteControl(SerialLink& link, request::Requests& requests, Clock& clock, Log& log);
  void set_behaviour(BehaviourHook* hook) { behaviour_ = hook; }
  void set_trick_notes(TrickNotes* notes) { notes_ = notes; }
  // Each key's outcome as a typed record (record/events.h; null: none).
  void set_events(record::EventLog* events) { events_ = events; }
  void set_measure(MeasureHook* hook) { measure_ = hook; }
  void set_righting(RightingHook* hook) { righting_ = hook; }
  // Before the first key: the posture keys' action, and where he is.
  void set_posture_hook(PostureHook* hook) { posture_hook_ = hook; }
  // The wish it keeps (Kilo::now.want; null: none kept).
  void set_want(state::Want* want) { want_ = want; }

  // A key's action: it sets the wish (replacing one still on its way; C7 clears it) and takes it there.
  void perform(const Key& key, uint16_t arg);
  // Every key the Mind hears, also those that never reach perform() (C1, a laptop holding
  // the body): any but C5 means the next C5 is a first press again.
  void key_seen(const Key& key);
  // The laptop asks for one of the original's tricks by name (host TRICK, kilo trick NAME --host): as a
  // row 2-3 key, risky ones too. False (a log line) when there is no such trick.
  bool laptop_trick(const char* name);
  // The laptop asks for a named posture (host POSTURE stand, sit, rest, calib; balance 1: with the
  // board's balance): as B6, A7 or C5, the wish the same. False when refused at once.
  bool laptop_posture(const char* name, int8_t balance);
  // The mind lays him down as A7 does, whatever moves him stopped the ordinary way first: his motion sensor failed in it.
  void lie_down();
  void poll();
  // A key's wish is on its way.
  bool busy() const { return phase_ != Phase::Idle; }
  // The second C5's stand: waiting for him to be still before the self-measurement starts (the eyes: busy).
  bool measure_pending() const { return phase_ == Phase::MeasureStand; }

  const char* pattern() const { return pattern_->name; }
  int level() const { return level_; }
  Heading heading() const { return heading_; }
  int steer() const { return steer_; }  // -3..+3, + left
  // The planner's steer for the steer level (-1..1, + left; 0 turning in place).
  double steer_value() const;
  bool frozen() const { return owner_.frozen(); }
  // The walk the remote started, or the one on its way; false when neither.
  bool direction(engine::Direction* d) const;
  // The key on its way is a walk's, not started yet.
  bool walk_coming() const;
  // The last action's outcome ("walk forward (trot) 55.6 mm/s", "posture stand") and whether it failed.
  bool last_failed() const { return last_failed_; }
  // Actions done, and failed or refused, since start (the session metrics). A trick A5 asked for that the
  // random mode then could not play is its key's refusal, counted when it comes (BehaviourHook::trick_refused).
  uint32_t actions() const { return actions_; }
  uint32_t failures() const { return failures_; }
  // ...of them, refused for the battery (a move's battery at rest, power/battery.h move_min_mv; the
  // self-measurement's): its own eye signal
  uint32_t battery_refusals() const { return battery_refusals_; }
  // The speed asked for: the level's factor of the gait's default speed (a magnitude).
  double speed_mm_s() const;

 private:
  enum class Phase : uint8_t { Idle, StopMeasure, StopWalk, StopTrick, Settle, GetUp, StandFirst, MeasureStand, Plan };
  void stop_trick(uint8_t cause);  // the end posture over its stop_ticks; settle_us_
  void replaced(const Key& by);  // the key on its way: REPLACED by a newer one
  void after_stops(uint64_t now);  // a trick stopped and settled, then arrive()
  void arrive();                   // down: the get-up; sitting or resting: the stand; then act()
  // The posture the key's move needs first (STAND, REST; 0: none) and where he is: it starts from standing and he
  // sits or rests, or the board takes no pose where it is (the servos off, the calibration pose).
  uint8_t needs_posture(uint8_t* where) const;
  void set_step(uint8_t step);     // the wish's step on its way
  void start_trick();
  bool walking();
  void reset_motion();
  engine::Direction dir() const;
  // False: maintenance lets nobody but A7 (and C7, while something still moves him) at him; the wish stays as it is.
  bool take(const Key& key, uint16_t arg, request::Asker by);  // perform()'s, the laptop's and the mind's own too
  void begin(const Key& key, uint16_t arg, request::Asker by);
  void dispatch(uint64_t now);  // the key's own action, once a lock it met (the self-measurement) is undone
  void freeze(const Key& key, uint16_t arg);
  void step();
  void act();
  void done(const char* what, bool failed);
  void new_walk(const Key& key);
  bool turn_to(const Key& key, const char** why);
  // A gait, turn or speed key on the walk he has: walking, changed now through the request path; coming, the
  // request on its way is changed and he starts as it says. what: the outcome's words. False: refused, as it was.
  uint8_t change_walk(const Key& key, bool coming, char* what, uint32_t n);
  void walk_text(char* what, uint32_t n, const char* where = "", const char* note = "") const;
  int steer_most() const;
  engine::Timing timing_now() const;
  request::Answer take_posture(const char* name);
  // ", steering left 2", or "" when straight.
  void steer_text(char* buf, uint32_t cap) const;
  engine::WalkGoal walk_goal() const;
  void stop_then_arrive(uint64_t now);
  void play_made();
  // The key's move refused (why, reason enum key_reason): "<trick> refused: <why>", the key refused (done);
  // a battery refusal counted (the maker's judge recorded it), any other why recorded here.
  void refused_trick(const char* why, uint8_t reason);
  request::Asker asker() const;  // whose wish it is: a key's, the laptop's, the mind's own

  SerialLink& link_;
  request::Requests& req_;  // every move the keys ask for (request/request.h)
  const state::Owner& owner_;  // who has the body
  const engine::Walker& walker_;
  const tricks::TrickPlayer& player_;
  const engine::Maker& maker_;
  Clock& clock_;
  Log& log_;
  BehaviourHook* behaviour_ = nullptr;

  const engine::Gait* pattern_;
  int level_ = 4;  // the walk's 1 x (default_level())
  Heading heading_ = Heading::Straight;
  int steer_ = 0;
  uint32_t walk_ = 0;  // the grant of the walk the remote started
  uint32_t ticket_ = 0;  // the maker's ticket for the trick being made or made (0: none)
  Key laptop_key_ = {0, "laptop", "", Kind::Trick, "", "trick"};
  const Key own_key_ = {0, "himself", "", Kind::Posture, "rest", "rest"};

  Phase phase_ = Phase::Idle;
  Key cur_ = {};                // the key whose wish is under way (a copy: the laptop's key is rewritten)
  const Key* key_ = nullptr;    // &cur_ once a key came
  request::Asker by_ = request::Asker::Key;  // ... whose it is
  int8_t balance_ = -1;         // ... the laptop's posture with the board's balance (1), else -1
  bool up_started_ = false;     // Phase::GetUp: the get-up started (or ran already)
  bool got_up_ = false;         // ... and got him up once for this wish
  uint8_t first_ = KILO_POSTURE_STAND;  // Phase::StandFirst: the posture on the way
  uint64_t settle_until_ = 0;   // a stopped trick's crossfade ends then (Phase::Settle)
  state::Want* want_ = nullptr;
  uint16_t arg_ = 0;
  uint64_t deadline_ = 0;
  uint64_t settle_us_ = 0;  // the stopped trick's crossfade, waited for before act()
  const char* note_ = "";  // "behaviour runner stopped, ", "unfrozen, ": put before the outcome
  char text_[48] = {};
  bool last_failed_ = false;
  uint32_t actions_ = 0, failures_ = 0, battery_refusals_ = 0;
  TrickNotes* notes_ = nullptr;
  record::EventLog* events_ = nullptr;
  uint8_t reason_ = KILO_KEY_REASON_NONE;  // why the key under way is refused (refuse(): enum key_reason)
  uint16_t asked_arg_ = 0;                 // the key that asked the random mode for its trick (A5)
  // The key's outcome into the record (outcome enum key_outcome).
  void outcome(const Key* key, uint16_t arg, uint8_t outcome, uint8_t reason, const char* detail);
  // done(what, true) with why (enum key_reason).
  void refuse(const char* what, uint8_t reason);
  MeasureHook* measure_ = nullptr;
  RightingHook* righting_ = nullptr;
  bool calib_held_ = false;    // C5's calibration posture was the last action: C5 again measures
  bool measure_next_ = false;  // this C5 is the second: stand, then the self-measurement
  uint64_t measure_from_ = 0;  // Phase::MeasureStand: when STAND went out
  PostureHook* posture_hook_ = nullptr;
  uint32_t play_ = 0;             // the player's play of the last trick a key started
  const char* play_name_ = "";    // ... and its key's trick ("hi", "rear_up")
};

}  // namespace remote
}  // namespace kilo

#endif
