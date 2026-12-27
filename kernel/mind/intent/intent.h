// intent: "be standing", "be sitting", "be resting". The
// mind is asked for a state, not for a move: it looks where Kilo is (the
// state estimate, intent/estimate.h), takes the first step toward the goal
// (intent/table.h next_step), plays it, waits until he is settled, looks again, and goes on
// from where he really is. This is how stand, sit and rest are always reached: the remote's B6 and A7,
// the behaviour, the guard.
//
// A step is one of:
//   Engine      from standing, sitting or resting to another of the three:
//               the move the engine works out from the body model when it is
//               asked (engine/posture.h: from the posture he is in, through
//               another posture if that keeps more weight inside what carries
//               him, at the tempo asked), played through the trick player
//               (tricks/player.h): predicted, watched; if the engine finds no
//               way, or the model refuses the move, the intent gives up and he
//               stays as he is (no move the model has not planned);
//   Posture     the body's own posture change (SET_POSTURE): only from UNKNOWN,
//               where the mind does not know the joints to plan from (a
//               board-owned move: the board reports the posture's predicted
//               attitude as its reference);
//   Right       from a side or his back: the engine's
//               get-up (engine/pop.h: a throw over one side,
//               the catch timed by the IMU), played as a FALL_OK trick whose
//               POSE stream takes the joints from the body's fall reflex.
//               Each try is made from where he lies (TELEMETRY: the model's
//               attitude for each pose starts there, engine/pop.h) and
//               planned from what the tries before did (engine::pop_plan:
//               try 1 over the side whose throw pushes further with the
//               servos' travel, else the side he leans to; then the other
//               side). Every move is checked against what each joint
//               reaches before it plays (travel_check: a Warn and an
//               "intent travel" mark). After each try the log says whether
//               it got him up ("intent: get-up try N ... up"). Before a
//               try the host judges the battery for the get-up
//               (IntentHost::battery_allows: the rule of every named move,
//               Requests::battery_allows, Requests::move_min_mv("pop"));
//               refused, the intent ends there, he stays as he lies.
//               At most kMaxRightings of them per intent; then, or when it
//               gives up while he is down, he is sent LIMP and the host says
//               so (the eyes). Nose or tail down (ON_END):
//               no step, given up.
// Only an intent asked as the get-up (be(..., get_up), the request path's
// get_up(): the Mind's righting once he has lain still on a side or his back
// for a moment, B1, a key's stand while he is down) takes a Right step; any
// other intent that finds him down ends there ("he is down"), not limp, and
// leaves him to the righting.
//
// be(goal):
//   Settle   wait (up to kSettleWaitUs) for the estimate to leave MOVING;
//            still moving then: given up (nothing to plan from).
//   decide   there already: the goal's posture is latched (SET_POSTURE, as
//            the remote's key does today) and it is done. The body LIMP
//            (servos off): REST first (a POSE stream is refused in LIMP), then
//            again (a board-owned wake: REST from limp servos). Else the
//            first step toward the goal starts.
//   Plan     an Engine step whose way is not kept yet: the engine works it out
//            a slice a loop pass (engine/posture.h, engine/work.h), he holds
//            still meanwhile (the link stays alive), then Move. The six moves
//            between the postures are worked out ahead of time (warm()), so
//            this is short or skipped.
//   Move / Posture   the step runs.
//   Check    wait (kCheckMinUs to kCheckWaitUs) for a settled estimate. Where the
//            step meant to end: go on. Somewhere else: a failed step; go on
//            from there all the same.
//   It gives up after kMaxFails failed steps or kMaxSteps steps in all: a
//   log line says why, and he is left as he is (fallen: LIMP).
//
// cancel(): someone else takes the body (a walk, a trick, the laptop): a
// move under way is stopped (its end posture) and the intent forgotten.
#ifndef KILO_MIND_INTENT_INTENT_H
#define KILO_MIND_INTENT_INTENT_H
#include <stdint.h>
#include "engine/pop.h"
#include "engine/posture.h"
#include "intent/estimate.h"
#include "link/serial_link.h"
#include "platform.h"
#include "request/request.h"

namespace kilo {
namespace intent {

// What the owner (the Mind) does for an intent.
class IntentHost {
 public:
  // A step begins: Kilo is about to move himself (the perception's self-motion window).
  virtual void intent_moves() {}
  // A line for the flight recorder ("intent goal=STANDING ...").
  // For the flight recorder (INTENT, INTENT_STEP, GET_UP, TRAVEL).
  virtual void intent_did(const kilo_rec_intent_t& /*i*/, const char* /*why*/) {}
  virtual void intent_step(const kilo_rec_intent_step_t& /*s*/, const char* /*move*/) {}
  virtual void get_up_tried(const kilo_rec_get_up_t& /*g*/, const char* /*still*/, const char* /*caught*/) {}
  virtual void travel_cut(const kilo_rec_travel_t& /*t*/, const char* /*move*/) {}
  // The get-up gave up and left him limp: a signal for the person beside him.
  virtual void intent_gave_up_down() {}
  // The battery for the move `move` (the rule of every named move, Requests::battery_allows): false (and why, for
  // the log) when it is too low; the host records and signals the refusal. Without a host: allowed.
  virtual bool battery_allows(const char* /*move*/, char* /*why*/, uint32_t /*n*/) {
    return true;
  }

 protected:
  ~IntentHost() = default;
};

enum class Phase : uint8_t { Idle, Settle, Wake, Move, Posture, Check, Plan };

class Intent {
 public:
  // (spec [loops.intent])
  static constexpr uint64_t kSettleWaitUs = KILO_LOOP_INTENT_SETTLE_MS * 1000u;   // Settle: this long for the estimate to leave MOVING
  static constexpr uint64_t kWakeUs = KILO_LOOP_INTENT_WAKE_MS * 1000u;         // from LIMP: REST held this long before a move
  static constexpr uint64_t kPostureMinUs = KILO_LOOP_INTENT_POSTURE_MS * 1000u;   // the body's own posture change: at least this before Check
  static constexpr uint64_t kCheckMinUs = KILO_LOOP_INTENT_CHECK_MIN_MS * 1000u;      // Check: at least this (the estimate's still + confirm times)
  static constexpr uint64_t kCheckWaitUs = KILO_LOOP_INTENT_CHECK_MAX_MS * 1000u;    // ...and at most this for a settled estimate
  static constexpr uint64_t kPlayerWaitUs = KILO_LOOP_INTENT_PLAYER_MS * 1000u;   // a move waits this long for the trick player to be free
  static constexpr int kMaxFails = KILO_LOOP_INTENT_FAILS_MAX;                  // failed steps before it gives up
  static constexpr int kMaxSteps = KILO_LOOP_INTENT_STEPS_MAX;                  // steps in all
  static constexpr int kMaxRightings = engine::kPopTries;  // get-up tries per intent

  // Its moves and the postures it latches are asked of the request path (request/request.h) as Intent's.
  Intent(SerialLink& link, Clock& clock, Log& log, request::Requests& requests, const Estimator& estimator)
      : link_(link), clock_(clock), log_(log), req_(requests), player_(requests.player()), walker_(requests.walker()),
        est_(estimator), model_(requests.body()) {}
  void set_host(IntentHost* h) { host_ = h; }
  // A righting move is playing or about to.
  bool righting_now() const { return active() && fallen(from_) && phase_ == Phase::Move; }
  // The intent is the get-up (asked as one: a try under way or the next one coming).
  bool righting() const { return active() && get_up_; }

  // Be in goal (Standing, Sitting or Resting). balance: the posture's balance flag once there (1 on, else
  // off). who: for the log ("remote B6", "behaviour"). False (and *why) when the goal is none of the three or
  // the body's protocol is not ours; nothing is sent then.
  // tempo: the engine's moves this many times their own pace (engine::kPostureTempoMin..Max). get_up: the
  // get-up (only it takes a Right step; the request path's get_up() alone asks for it).
  bool be(State goal, int8_t balance = -1, const char* who = "", const char** why = nullptr,
          planner::real tempo = 1, bool get_up = false);
  // The engine's last move (its way, margin and trick), for the tests and the log.
  const engine::PostureMove& posture_move() const { return posture_; }
  void forget_moves() { posture_.forget(); }  // (for the tests) the moves worked out ahead forgotten
  // Someone else takes the body: stop a move under way, forget the intent.
  void cancel(const char* why);
  // The intent's work. Never blocks. After the trick player's collect() and poll().
  void poll();
  // Between moves: the engine's moves between the postures worked out ahead of time, a slice a pass.
  void warm();

  bool active() const { return phase_ != Phase::Idle; }
  // A step is moving him or about to (its move worked out, played, or the servos waking): not the waits for
  // the estimate to settle, nor the board's own posture change from UNKNOWN (its 0.5 s within any settle).
  bool moving() const { return phase_ == Phase::Plan || phase_ == Phase::Move || phase_ == Phase::Wake; }
  Phase phase() const { return phase_; }
  State goal() const { return goal_; }
  // The play (tricks::TrickPlayer::start's number) of the move under way, 0 for none.
  uint32_t play() const { return phase_ == Phase::Move ? play_ : 0; }
  // The trick player's last play this intent knows of: the one before it was asked (a trick still being
  // stopped then is waited for, not a reason to drop the intent), then its own moves. Another play
  // since: someone else started a trick.
  uint32_t known_play() const { return known_play_; }
  // How the last intent ended: null while one runs or before any; reached() says whether at the goal.
  const char* ended() const { return ended_; }
  bool reached() const { return reached_; }

  struct Counters {
    uint32_t asked, reached, gave_up, cancelled;
    uint32_t moves, postures, failed_steps;
    uint32_t rightings, left_limp, battery_refused;
  };
  const Counters& counters() const { return n_; }

 private:
  void enter(Phase p, uint64_t now);
  void decide(State st, uint64_t now);
  void start_step(const Step& e, State st, uint64_t now);
  void planned(engine::PlanState ps, uint64_t now);
  // The posture goal (check: where he is already, the board's own change, or LIMP).
  bool latch(uint8_t posture, bool balance, request::Check check);
  void body_posture(State to, uint64_t now, const char* why);
  void finish(bool reached, const char* why);
  void give_up(State st, const char* why);
  void did(uint8_t event, const char* why, uint32_t took_ms = 0);  // enum intent_event
  void step_did(bool ended, State state, uint32_t play, const char* move);
  void pop_tried(const tricks::PlayResult& r);
  void pop_judged(State st);
  void travel_check();  // the move about to play against what each joint reaches (engine::travel_cut)

  SerialLink& link_;
  Clock& clock_;
  Log& log_;
  request::Requests& req_;
  const tricks::TrickPlayer& player_;
  const engine::Walker& walker_;
  const Estimator& est_;
  IntentHost* host_ = nullptr;

  Phase phase_ = Phase::Idle;
  uint64_t phase_at_ = 0;
  uint64_t asked_at_ = 0;
  State goal_ = State::Unknown;
  bool balance_ = false;
  bool get_up_ = false;             // asked as the get-up (be()): it may take a Right step
  State from_ = State::Unknown;     // the state the step under way began in
  State to_ = State::Unknown;       // ...and where it means to end
  const tricks::Trick* move_ = nullptr;
  engine::PostureMove posture_;     // the engine's move under way (an Engine step)
  const planner::BodyModel& model_;  // Kilo's body (state/kilo.h Body), the request path's
  planner::real tempo_ = 1;
  bool mirror_ = false;             // the move plays mirrored (the get-up over his left side)
  engine::Pop pop_;                 // the get-up under way (a Right step)
  engine::PopGoal pop_goal_;
  engine::PopHistory pop_history_;  // ...and what the tries before it did
  bool pop_judge_ = false;          // a try has ended: Check says whether he is up (pop_judged)
  int rightings_ = 0;               // righting moves this intent
  bool move_started_ = false;       // the trick player took the move
  uint32_t play_ = 0;
  uint32_t known_play_ = 0;
  int steps_ = 0, fails_ = 0;
  const char* ended_ = nullptr;
  bool reached_ = false;
  char ended_buf_[96] = {};
  char who_[24] = {};
  Counters n_ = {};
};

// The get-up leads from s to standing: a side or his back.
bool get_up_from(State s);

}  // namespace intent
}  // namespace kilo

#endif
