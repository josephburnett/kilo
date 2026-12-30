// request: the one path every move is asked through. The remote's keys, the laptop, the behaviour tree, its startle,
// its alive layer, the exploring mode's acts, the posture intents, the distance guard, light sleep and the self-measurement each build
// one Request (who asks, what, its parameters) and get one Answer (accepted, or refused with a reason of
// enum key_reason and the words why). Nothing else starts a move:
//   - a trick into the trick player (tricks/player.h): its start() is private, this module its friend;
//   - a walk started or changed (engine/walker.h): the same;
//   - a move made by the maker (engine/maker.h, which this module owns): its ask() is the same;
//   - the self-measurement (measure/measure.h), which streams its own poses once it has the body;
//   - a SET_POSTURE goal: send_posture() below is the only code that writes one, and only this module, the
//     walker (the STANCE a walk it started begins from) and the trick player (the end posture of a play it
//     started) call it. kernel/host/tests/test_mind.cpp test_one_path scans the sources for any other.
//
// It is who tells the arbiter (state/owner.h, the stage that decides who has the body) what is asked, what began and
// what is over, and does what comes of it: it refuses what the arbiter refuses, stops what had him when a request takes
// him (take()), and starts what was asked. The owner says when it has ended (play_ended(), walk_ended(),
// release_posture(), release()), and a mode is told on and off by the part it is of (mode()). A startle (startle())
// cuts one of his own tricks short; a posture asked over a trick waits for its end and is asked then (the newest one).
// Everything told is a TURN record as it happens, every change of who has him an ACTIVITY record, and every release a
// REQUEST record with why.
//
// The battery: every named move the maker makes, a walk as it begins (by its gait), the way to standing or sitting,
// and each try of the get-up, is judged here (battery_allows:
// the one rule, spec [battery] move_*, on Kilo's battery now, state/kilo.h) as it is asked for.
// Every request is recorded (rec_request: the asker, what, the answer, and for a posture goal what judged
// the motion it makes: request_check). A posture goal that makes the board move by its own transition (no
// prediction, no watch, no support) is UNCHECKED: the calibration pose, waking from LIMP to REST, the REST
// before a restart, the self-measurement's STANCE and its STAND at the end, the intent's own change from
// UNKNOWN. Out of LIMP the REST he lies in is HELD; out of the calibration pose the board's change to STAND is
// JUDGED, its path followed on the model first (intent/intent.h). LIMP is not a move (nothing pushes).
//
// The named postures (posture()): stand, sit and rest (balance: stand with the board's balance on) are the
// posture intents (intent/intent.h: the engine's moves from the model); a trick playing that is not an
// intent's move is waited for first (as a SET_POSTURE goal always waited for its end: the player holds it
// back), one of the alive layer's small moves is stopped for it at once. The board's own states (calib,
// zero, stance, limp) are posture goals.
//
// Down (Kilo::now.sensed down(): on a side, his back or his end, or the fall reflex holding him) the only
// move off the floor is the get-up (get_up(): the intent's Right step, engine/pop.h), which the Mind's
// righting asks for once he has lain still (its guards), and a person's wish (state/want.h: any move key,
// the laptop's stand) before the move asked. Every posture asked while he is down is refused (FALLEN, and
// why), whoever asks: never a posture move that would take the get-up's way round its guards. LIMP always
// goes (nothing pushes).
//
// What is asked of his body (state/asked.h) is told who asked each move or posture accepted and how each play ended:
// what was asked is held there, not here.
#ifndef KILO_MIND_REQUEST_REQUEST_H
#define KILO_MIND_REQUEST_REQUEST_H
#include <stdint.h>
#include "engine/maker.h"
#include "engine/walker.h"
#include "intent/table.h"
#include "link/serial_link.h"
#include "power/battery.h"
#include "record/events.h"
#include "request/ends.h"
#include "request/goal.h"
#include "state/asked.h"
#include "state/owner.h"
#include "state/sensed.h"
#include "state/want.h"
#include "stream/stage.h"
#include "tricks/player.h"
#include "util/log.h"

namespace kilo {
namespace intent {
class Intent;
}
namespace behaviour {
class Alive;
}
namespace measure {
class Measure;
}

namespace request {

// Who asks (enum request_asker).
enum class Asker : uint8_t {
  Key = KILO_REQUEST_ASKER_KEY,
  Laptop = KILO_REQUEST_ASKER_LAPTOP,
  Behaviour = KILO_REQUEST_ASKER_BEHAVIOUR,
  Idle = KILO_REQUEST_ASKER_IDLE,
  Intent = KILO_REQUEST_ASKER_INTENT,
  Guard = KILO_REQUEST_ASKER_GUARD,
  Sleep = KILO_REQUEST_ASKER_SLEEP,
  Measure = KILO_REQUEST_ASKER_MEASURE,
  Mind = KILO_REQUEST_ASKER_MIND,
  Startle = KILO_REQUEST_ASKER_STARTLE,
};
constexpr int kAskers = 10;

// What is asked (enum request_what).
enum class What : uint8_t {
  Play = KILO_REQUEST_WHAT_PLAY,
  Walk = KILO_REQUEST_WHAT_WALK,
  Posture = KILO_REQUEST_WHAT_POSTURE,
  Make = KILO_REQUEST_WHAT_MAKE,
  Release = KILO_REQUEST_WHAT_RELEASE,  // (recorded, never asked)
  Measure = KILO_REQUEST_WHAT_MEASURE,
  Sight = KILO_REQUEST_WHAT_SIGHT,      // a sight session (vision/worker.h): nothing moves him, so the arbiter is not asked
  SightUse = KILO_REQUEST_WHAT_SIGHT_USE,  // sight put to use by a mode, or no longer (state/kilo.h Sight): as little moves him
  Head = KILO_REQUEST_WHAT_HEAD,        // a look: the head held at a pan and a tilt (SET_HEAD). His legs are nobody's for it, so the
                                        // arbiter is not asked who has them; a mode that lets nobody at him refuses it
};

// What judged the motion (enum request_check).
enum class Check : uint8_t {
  Planned = KILO_REQUEST_CHECK_PLANNED,
  Held = KILO_REQUEST_CHECK_HELD,
  Unchecked = KILO_REQUEST_CHECK_UNCHECKED,
  Limp = KILO_REQUEST_CHECK_LIMP,
  Judged = KILO_REQUEST_CHECK_JUDGED,
};

struct Request {
  Asker who = Asker::Key;
  What what = What::Play;
  Check check = Check::Planned;
  // Play
  const tricks::Trick* trick = nullptr;
  bool mirror = false;
  uint8_t speed_q6 = tricks::kSpeedUnity;
  bool small = false;  // one of the alive layer's small moves
  // Walk
  engine::WalkGoal walk;
  // Posture: the code (enum posture), its transition (0: the board's default) and flags; get_up: the get-up
  uint8_t posture = 0;
  uint8_t ticks = 0;
  uint8_t flags = 0;
  bool get_up = false;
  bool by_hand = false;  // ... his own (Asker::Mind), and he has not fallen: he was turned over (enum turn_flags BY_HAND)
  // Make
  engine::MakeAsk make;

  static Request play(Asker who, const tricks::Trick& t, bool mirror = false,
                      uint8_t speed_q6 = tricks::kSpeedUnity);
  static Request walking(Asker who, const engine::WalkGoal& g);
  static Request goal(Asker who, uint8_t posture, Check check, uint8_t flags = 0, uint8_t ticks = 0);
  static Request small_move(Asker who, const tricks::Trick& t);  // the alive layer's; its lean back the guard asks
  static Request making(Asker who, const engine::MakeAsk& a);  // (its asker: who)
  static Request measuring(Asker who);
  bool on = false;  // Sight, SightUse: it begins, else it ends
  static Request looking(Asker who, bool on);  // a sight session
  static Request seeing(Asker who, bool on);   // sight in use for as long as the asker's mode lasts
  double pan = 0, tilt = 0;  // Head: degrees, + left, nose up
  double dps = 0;            // ... and how fast it goes there, deg/s; 0: at the rate of his own looks (head_rate()); never faster than [head] speed_dps
  static Request head(Asker who, double pan_deg, double tilt_deg, double dps = 0);
};

struct Answer {
  bool accepted = false;
  uint8_t reason = KILO_KEY_REASON_NONE;  // refused: enum key_reason
  const char* detail = "";                // refused: why
  uint32_t id = 0;                        // Play: the player's play (0 refused); Make: the maker's ticket; a walk, a posture
                                          // move, the self-measurement: the grant (state::Owner::holds)
};

class Requests final : public engine::BatteryJudge, public MoveEnds, public state::WishHeard {
 public:
  // reading, want, owner: Kilo::now's; the stage arbiter runs in loop, and it alone writes owner.
  Requests(SerialLink& link, engine::Walker& walker, tricks::TrickPlayer& player, const state::Reading& reading,
           state::Want& want, state::Owner& owner, stream::Runner& loop, Log& log);
  void set_events(record::EventLog* events) { events_ = events, makers_.set_events(events); }
  // Kilo's battery now (Kilo::now.battery) and the table of what each named move needs (MindConfig's).
  // Without them no move is judged for the battery.
  void set_battery(const power::Battery* battery, const power::MoveTable* moves) {
    battery_ = battery;
    moves_ = moves;
  }
  // Whether the named move `move` may start on the battery now: the one rule for every named move, whoever
  // asks (the maker judges every ask by it; the intent's get-up each try). On USB power every move may:
  // there is no pack to judge. Else the pack at rest (without that, the last reading; without TELEMETRY,
  // none: refused) at or above the move's limit (move_min_mv). Refused: why (power::battery_refusal) for the
  // asker's log line, and a REFUSED trick run in the recording. The eye signal is the asker's.
  bool battery_allows(const char* move, char* why, uint32_t n) override;
  // The battery at rest `move` needs by the table for the move's current design, and the plays it rests on
  // (power/battery.h move_min_mv); 0 without a table.
  uint16_t move_min_mv(const char* move, uint16_t* plays = nullptr) const;
  // The named postures' executors (the Mind's): the intents, and the alive layer whose small moves give way.
  void set_intent(intent::Intent* intent) { intent_ = intent; }
  void set_alive(behaviour::Alive* alive) { alive_ = alive; }
  // ... and the self-measurement, stopped when a laptop takes the body.
  void set_measure(measure::Measure* measure) { measure_ = measure; }
  // What he is (Kilo::now.sensed), for the rule while he is down; and what is asked of him (Kilo::now.asked),
  // told who asked and how each play ended; and what was sent (Kilo::now.sent), for where his head is as a move begins.
  // Without them nobody is down, nothing is told and the head is the posture's.
  void set_posture(const state::Sensed* sensed, state::Asking* asked, const state::Sent* sent = nullptr) {
    sensed_ = sensed;
    asking_ = asked;
    sent_ = sent;
  }

  // ... and who puts sight to use and ends that (the Mind's; session: a sight session, else the mode's switch): why it
  // cannot (enum key_reason, and the words), or NONE.
  using Look = uint8_t (*)(void* mind, bool on, bool session, const char** why);
  void set_look(Look look, void* mind) { look_ = look, look_ctx_ = mind; }
  // How fast a look turns the head now, deg/s (the mind's: no faster than the points sight follows live through).
  using HeadRate = double (*)(void* mind);
  void set_head_rate(HeadRate rate, void* mind) { head_rate_ = rate, head_rate_ctx_ = mind; }
  // One owner of the head at a time. A look asked (a Head request) is in force until another replaces it or its asker
  // lets go (head_release): while one is, a posture move and the way out of a stopped move leave the head where it
  // has it (their keys do not drive the pan and the tilt). With none in force the head goes to where the posture he
  // is in, or is asked into, has it, at the rate of his looks (head_rate()), by the same SET_HEAD: never with the
  // legs, in the legs' time.
  bool head_asked() const { return head_asked_; }
  uint8_t head_asker() const { return (uint8_t)head_by_; }
  // The asker's look is over (its mode ended, what it looked at is gone): the head back to the posture's own.
  void head_release(Asker who);
  double head_rate() const { return head_rate_ != nullptr ? head_rate_(head_rate_ctx_) : (double)KILO_HEAD_SPEED_DPS; }
  // The one entry: start what r asks, or refuse it; recorded either way.
  Answer ask(const Request& r);
  // The walk of a wish on its way (state/want.h), not started yet, changed: r is what it will ask once he can walk.
  // Recorded as any request; refused when no walk is on its way.
  Answer change_coming(const Request& r);
  // A posture by name: "stand", "sit", "rest", "balance" (the intents, tempo: their moves at this many times
  // their own pace), else the board's own state ("calib", "zero", "stance", "limp"). balance -1: the name's.
  // words: for the log ("remote B6", "laptop": the laptop's, which its hold does not cancel).
  Answer posture(Asker who, const char* name, int8_t balance, const char* words, double tempo = 1.0);
  // Be in a state by the intent at once (no trick to wait for); refused (FALLEN) while he is down.
  Answer be(Asker who, intent::State goal, int8_t balance, const char* words, double tempo = 1.0);
  // The get-up: from a side or his back (or moving since he lay so) to standing, the intent's Right step.
  // Asked by the Mind's righting (its guards), and for a wish (a key, the laptop) while he is down.
  Answer get_up(Asker who, const char* words, bool by_hand = false);
  // Something rushes at him in the random mode: he braces (stand, the board's balance on; sitting: the guard has had
  // him sit, and he leans back as he does for it). tree: the tree's own reason not to (its safety branch), or null.
  Answer startle(const char* tree, bool sitting);
  // The guard's and the startle's lean back (behaviour/alive.h flinch): one of the alive layer's small moves on is stopped for it, and
  // it is asked once that has ended (poll(), as a posture that waits; the newest of them goes).
  bool lean_back(Asker who);
  // The posture intent under way (a posture move, the get-up) dropped: a move under way stopped (C7).
  void cancel_intent(const char* why, uint8_t reason = KILO_KEY_REASON_STOPPED, uint8_t cause = KILO_STOP_CAUSE_ASKED);
  // Once a pass, after the player's: a posture asked while a trick played is asked once it has ended; a wish that
  // came or went is in the record of who has the body.
  void poll();
  // Once a pass, after whoever makes a move has had its share: the board's own change, a slice.
  void foresee_board();

  // ---- who has the body (Kilo::now.owner) ----
  const state::Owner& owner() const { return owner_; }
  // The board holds the calibration pose (request/goal.h).
  bool calib() const { return holds_calib(link_); }
  // Why the get-up he starts by himself would be refused now (who has him), or null.
  const char* self_get_up_held() const;
  // What refuses his own way down to lying now, whatever moves him (Owner::mode_refusal).
  state::Ruling self_lie_down_held() const;
  // A mode begins or ends, said by the part it is of (what: enum activity FLASH, UPDATE, LAPTOP, BEHAVIOUR,
  // ASLEEP, MAINTENANCE). As the laptop's side takes the body, the self-measurement, a walk and any posture move not
  // its own are stopped (a walk by its quick stop; released REPLACED).
  // asker: who switched it, where a person's hand in it counts (BEHAVIOUR: state/owner.h started()).
  void mode(uint8_t what, bool on, uint8_t asker = state::kNobody);
  // What the board says of itself (the last reading), after the link's poll.
  void board(bool connected);
  // The owner's end, said by itself: the trick player and the walker (MoveEnds), the posture move, a grant's holder.
  void play_ended(const tricks::PlayResult& r, uint8_t end_posture) override;
  void walk_ended(uint8_t reason, const char* why) override;
  void wish_changed() override;
  void release_posture(uint8_t reason, const char* why);
  void release(uint32_t grant, uint8_t reason, const char* why);
  // The self-measurement is at its end: whoever asks next may have him before it has released him.
  void leaving(uint32_t grant);
  // The posture move is between its steps (nothing moves, the estimate settles), or moves him.
  void posture_still(bool still);

  // What plays now, for a warning: "playing rear_up (1840 ms in)", "walking", "a posture move", "at rest".
  void what_plays(char* out, uint32_t n, uint64_t now) const;

  // The stops, for whoever asks.
  void halt_walk(uint8_t reason = KILO_KEY_REASON_STOPPED);          // the quick stop
  void abort_walk(const char* why = "aborted", bool asked = false);  // the stream ended now
  void stop_play(int transition_ticks = tricks::TrickPlayer::kTrickStopTicks, uint8_t cause = KILO_STOP_CAUSE_ASKED);
  void cancel_play();
  void release(uint32_t ticket) { maker_.release(ticket); }

  // What they read: the walker, the player, the maker.
  const tricks::TrickPlayer& player() const { return player_; }
  // Kilo's body (state/kilo.h Body) every move is planned and judged on: the one the player was given.
  const state::Body& body() const { return player_.model(); }
  const engine::Walker& walker() const { return walker_; }
  // The posture he was last asked into (state/asked.h into()).
  uint8_t asked_into() const { return asking_ != nullptr ? asking_->now().into() : (uint8_t)0; }
  // The last reading of the board (Kilo::now.reading).
  const state::Reading& reading() const { return reading_; }
  const engine::Maker& maker() const { return maker_; }
  stream::Runner& stages() { return loop_; }  // the control loop's
  engine::Makers& makers() { return makers_; }  // ... asked for a move to be made (engine/make.h)
  engine::Maker& maker() { return maker_; }  // its poll and warm-up (ask() is this module's alone)

  // Requests by asker since start, accepted and refused (the tests; every one is in the recording).
  uint32_t asked(Asker who) const { return asked_[(int)who]; }
  uint32_t refused(Asker who) const { return refused_[(int)who]; }
  uint32_t unchecked() const { return unchecked_; }  // posture goals the board moved by itself
  // The last answer given (the tests).
  const Answer& last() const { return last_; }

 private:
  // Why r may not move him: his attitude is not to be believed (yet), or null. lying_down: it is his planned way down to
  // lying, which goes also with a motion sensor that has failed (the board plays its keys without one).
  Answer unbelieved(bool lying_down) const;
  // The board has him, on a low pack or a lost link, and he fell (Sensed::board_has_him()): nothing is asked of it.
  bool board_has_him() const { return sensed_ != nullptr && sensed_->board_has_him(); }
  Answer start_play(const Request& r);
  Answer start_walk(const Request& r);
  Answer latch(const Request& r);
  Answer start_make(const Request& r);
  Answer start_measure(const Request& r);
  Answer look(const Request& r);
  Answer head(const Request& r);
  void head_rest(uint8_t posture);  // no look in force: the head to where this posture has it, at the rate of his looks
  // r as the arbiter is told it (event: enum turn_event).
  state::Turn turn(uint8_t event, const Request& r, const char* name) const;
  // The arbiter told: recorded, then its stage run.
  void tell(const state::Turn& t);
  // What the arbiter says of r.
  state::Ruling ruled(const Request& r);
  // r is accepted; no_grant: he is nobody's for it (a goal only latched, a posture that waits for a trick's end).
  void given(const Request& r, const char* name, bool no_grant = false, uint32_t play = 0);
  // The posture intent asked for goal by who (get_up: as the get-up), which may have him: what be() and get_up() share.
  Answer pose(const Request& r, intent::State goal, int8_t balance, const char* words, double tempo, bool get_up);
  // What has him, if it is not a trick, stopped for a request that takes his body.
  void take(const char* why);
  void released(uint8_t asker, uint32_t id, uint8_t reason, const char* name, const char* why);
  void note();  // an ACTIVITY record, when who has him changed
  const char* name_of(const Request& r) const;
  void record(const Request& r, const Answer& a, const char* name);
  Answer refuse(uint8_t reason, const char* why);
  // Down: why a posture other than LIMP is refused now (into down_why_), or null.
  const char* down_refusal();

  SerialLink& link_;
  tricks::TrickPlayer& player_;
  Log& log_;
  engine::Walker& walker_;
  engine::Makers makers_;
  engine::Maker maker_;
  record::EventLog* events_ = nullptr;
  const power::Battery* battery_ = nullptr;
  const power::MoveTable* moves_ = nullptr;
  intent::Intent* intent_ = nullptr;
  behaviour::Alive* alive_ = nullptr;
  const state::Sensed* sensed_ = nullptr;
  state::Asking* asking_ = nullptr;
  const state::Sent* sent_ = nullptr;
  measure::Measure* measure_ = nullptr;
  Look look_ = nullptr;
  void* look_ctx_ = nullptr;
  HeadRate head_rate_ = nullptr;
  void* head_rate_ctx_ = nullptr;
  bool head_asked_ = false;        // a look is in force ...
  Asker head_by_ = Asker::Mind;    // ... this asker's
  const state::Reading& reading_;
  state::Want& want_;
  state::Owner& owner_;  // the stage's output
  stream::Runner& loop_;
  uint32_t turns_ = 0;                  // what the arbiter was told, counted
  uint32_t board_count_ = 0;            // the board as it was last told it: which reading, connected
  bool board_connected_ = false;
  kilo_now_activity_t noted_ = {};      // who had him, as last recorded
  char noted_name_[24] = {};
  bool noted_once_ = false;
  char down_why_[96] = {}, battery_why_[96] = {};
  // A walk or a posture move under its battery (why: battery_why_). Before the first TELEMETRY nothing is known of
  // the battery, and both wait for the body themselves: not judged.
  bool battery_low_for(const char* move);
  struct Deferred {
    bool on;
    bool lean;  // the guard's lean back, not a posture
    Asker who;
    intent::State goal;
    int8_t balance;
    double tempo;
  } deferred_ = {false, false, Asker::Key, intent::State::Unknown, -1, 1.0};
  char deferred_words_[24] = {};
  uint32_t asked_[kAskers] = {};
  uint32_t refused_[kAskers] = {};
  uint32_t unchecked_ = 0;
  // A posture the board changes to by itself, followed on the model as it goes (engine/posture.h board_change): what the
  // one check finds of it is recorded and refuses nothing.
  void follow_board(const Request& r);
  engine::Foresee board_ask_;
  engine::Predictor board_predictor_;
  tricks::Keyframe board_frame_ = {};
  tricks::Trick board_trick_ = {};
  uint8_t board_posture_ = 0;
  bool board_on_ = false;
  Answer last_;
};

}  // namespace request
}  // namespace kilo

#endif
