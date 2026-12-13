// request: the one path every move is asked through. The remote's keys, the laptop, the behaviour tree,
// its alive layer, the posture intents, the distance guard, light sleep and the self-measurement each build
// one Request (who asks, what, its parameters) and get one Answer (accepted, or refused with a reason of
// enum key_reason and the words why). Nothing else starts a move:
//   - a trick into the trick player (tricks/player.h): its start() is private, this module its friend;
//   - a walk started or changed (engine/walker.h): the same;
//   - a move made by the maker (engine/maker.h, which this module owns): its ask() is the same;
//   - a SET_POSTURE goal: send_posture() below is the only code that writes one, and only this module, the
//     walker (the STANCE a walk it started begins from) and the trick player (the end posture of a play it
//     started) call it. kernel/host/tests/test_mind.cpp test_one_path scans the sources for any other.
// The battery: every named move the maker makes, and each try of the get-up, is judged here (battery_allows:
// the one rule, spec [battery] move_*, on Kilo's battery now, state/kilo.h) as it is asked for.
// Every request is recorded (rec_request: the asker, what, the answer, and for a posture goal what judged
// the motion it makes: request_check). A posture goal that makes the board move by its own transition (no
// prediction, no watch, no support) is UNCHECKED: the calibration pose, waking from LIMP to REST, the REST
// before a restart, the self-measurement's STANCE and its STAND at the end, the intent's own change from
// UNKNOWN. LIMP is not a move (nothing pushes).
//
// The named postures (posture()): stand, sit and rest (balance: stand with the board's balance on) are the
// posture intents (intent/intent.h: the engine's moves from the model); a trick playing that is not an
// intent's move is waited for first (as a SET_POSTURE goal always waited for its end: the player holds it
// back), one of the alive layer's small moves is stopped for it at once. The board's own states (calib,
// zero, stance, limp) are posture goals. Whoever takes the body drops an intent under way (poll()).
#ifndef KILO_MIND_REQUEST_REQUEST_H
#define KILO_MIND_REQUEST_REQUEST_H
#include <stdint.h>
#include "engine/maker.h"
#include "engine/walker.h"
#include "intent/table.h"
#include "link/serial_link.h"
#include "power/battery.h"
#include "record/events.h"
#include "request/goal.h"
#include "tricks/player.h"
#include "util/log.h"

namespace kilo {
namespace intent {
class Intent;
}
namespace behaviour {
class Alive;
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
};
constexpr int kAskers = 9;
const char* asker_name(Asker a);  // "key", "laptop", ...

// What is asked (enum request_what).
enum class What : uint8_t {
  Play = KILO_REQUEST_WHAT_PLAY,
  Walk = KILO_REQUEST_WHAT_WALK,
  Posture = KILO_REQUEST_WHAT_POSTURE,
  Make = KILO_REQUEST_WHAT_MAKE,
};

// What judged the motion (enum request_check).
enum class Check : uint8_t {
  Planned = KILO_REQUEST_CHECK_PLANNED,
  Held = KILO_REQUEST_CHECK_HELD,
  Unchecked = KILO_REQUEST_CHECK_UNCHECKED,
  Limp = KILO_REQUEST_CHECK_LIMP,
};

struct Request {
  Asker who = Asker::Key;
  What what = What::Play;
  Check check = Check::Planned;
  // Play
  const tricks::Trick* trick = nullptr;
  bool mirror = false;
  uint8_t speed_q6 = tricks::kSpeedUnity;
  // Walk
  engine::WalkGoal walk;
  // Posture: the code (enum posture), its transition (0: the board's default) and flags; end_walk: a walk
  // under way is ended first (no POSE restarts the stream under the posture)
  uint8_t posture = 0;
  uint8_t ticks = 0;
  uint8_t flags = 0;
  bool end_walk = false;
  // Make
  engine::MoveAsk make;

  static Request play(Asker who, const tricks::Trick& t, bool mirror = false,
                      uint8_t speed_q6 = tricks::kSpeedUnity);
  static Request walking(Asker who, const engine::WalkGoal& g);
  static Request goal(Asker who, uint8_t posture, Check check, uint8_t flags = 0, uint8_t ticks = 0,
                      bool end_walk = false);
  static Request making(Asker who, const engine::MoveAsk& a);
};

struct Answer {
  bool accepted = false;
  uint8_t reason = KILO_KEY_REASON_NONE;  // refused: enum key_reason
  const char* detail = "";                // refused: why
  uint32_t id = 0;                        // Play: the player's play (0 refused); Make: the maker's ticket
};

class Requests final : public engine::BatteryJudge {
 public:
  Requests(SerialLink& link, engine::Walker& walker, tricks::TrickPlayer& player, Log& log);
  void set_events(record::EventLog* events) { events_ = events; }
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
  // (power/battery.h move_min_mv); empty without a table.
  uint16_t move_min_mv(const char* move, uint16_t* plays = nullptr) const;
  // The named postures' executors (the Mind's): the intents, and the alive layer whose small moves give way.
  void set_intent(intent::Intent* intent) { intent_ = intent; }
  void set_alive(behaviour::Alive* alive) { alive_ = alive; }

  // The one entry: start what r asks, or refuse it; recorded either way.
  Answer ask(const Request& r);
  // A posture by name: "stand", "sit", "rest", "balance" (the intents, tempo: their moves at this many times
  // their own pace), else the board's own state ("calib", "zero", "stance", "limp"). balance -1: the name's.
  // words: for the log ("remote B6", "laptop": the laptop's, which its hold does not cancel).
  Answer posture(Asker who, const char* name, int8_t balance, const char* words, double tempo = 1.0);
  // Be in a state by the intent at once (the get-up: no trick to wait for).
  Answer be(Asker who, intent::State goal, int8_t balance, const char* words, double tempo = 1.0);
  // Once a pass, after the player's: a play that ended leaves its end posture as what was asked (asked());
  // whoever took the body drops an intent under way (laptop: a laptop client holds it; measuring: the
  // self-measurement runs and is not ending); then a posture asked while a trick played is asked now that it
  // has ended.
  void poll(bool laptop, bool measuring);

  // What the mind last asked the body for, as the state estimate's prior (kilo.intent.replay rebuilds it the
  // same way): the SET_POSTURE goal latched; else, after a trick that ended DONE or STOPPED, its end posture;
  // after EVENT LYING (the fall reflex laid him down) rest; nothing while a walk, a trick or the
  // self-measurement (measuring) runs, or after a fall.
  intent::Cmd asked(bool measuring) const;
  // Every TELEMETRY, before asked(): a goal latched, a walk or the self-measurement forgets the trick's end.
  void forget_end(bool measuring);
  // Every EVENT: FELL forgets what was asked, LYING is rest.
  void on_event(const kilo_event_t& e);
  // What plays now, for a warning: "playing rear_up (1840 ms in)", "walking", "a posture move", "at rest".
  void what_plays(char* out, uint32_t n, uint64_t now) const;
  // Why the board's calibration or params must not change now (a walk, a trick), or null.
  const char* busy_why() const;

  // The stops, for whoever asks.
  void halt_walk();                                                  // the quick stop
  void abort_walk(const char* why = "aborted", bool asked = false);  // the stream ended now
  void stop_play(int transition_ticks = tricks::TrickPlayer::kTrickStopTicks);
  void cancel_play();
  void release(uint32_t ticket) { maker_.release(ticket); }

  // What they read: the walker, the player, the maker.
  const tricks::TrickPlayer& player() const { return player_; }
  const engine::Walker& walker() const { return walker_; }
  const engine::Maker& maker() const { return maker_; }
  engine::Maker& maker() { return maker_; }  // its poll and warm-up (ask() is this module's alone)

  // The asker of the last play started (what plays now asked for it).
  Asker play_asker() const { return play_asker_; }
  // Requests by asker since start, accepted and refused (the tests; every one is in the recording).
  uint32_t asked(Asker who) const { return asked_[(int)who]; }
  uint32_t refused(Asker who) const { return refused_[(int)who]; }
  uint32_t unchecked() const { return unchecked_; }  // posture goals the board moved by itself
  // The last answer given (the tests).
  const Answer& last() const { return last_; }

 private:
  Answer start_play(const Request& r);
  Answer start_walk(const Request& r);
  Answer latch(const Request& r);
  Answer start_make(const Request& r);
  const char* name_of(const Request& r) const;
  void record(const Request& r, const Answer& a, const char* name);
  Answer refuse(uint8_t reason, const char* why);

  SerialLink& link_;
  tricks::TrickPlayer& player_;
  Log& log_;
  engine::Walker& walker_;
  engine::Maker maker_;
  record::EventLog* events_ = nullptr;
  const power::Battery* battery_ = nullptr;
  const power::MoveTable* moves_ = nullptr;
  intent::Intent* intent_ = nullptr;
  behaviour::Alive* alive_ = nullptr;
  Asker play_asker_ = Asker::Key;
  intent::Cmd prior_ = intent::Cmd::None;  // asked() when no SET_POSTURE goal is latched
  uint32_t prior_play_ = 0;                // the trick play whose end set prior_
  bool laptop_intent_ = false;  // the intent under way is the laptop's (its hold does not cancel it)
  struct Deferred {
    bool on;
    Asker who;
    intent::State goal;
    int8_t balance;
    double tempo;
  } deferred_ = {false, Asker::Key, intent::State::Unknown, -1, 1.0};
  char deferred_words_[24] = {};
  uint32_t asked_[kAskers] = {};
  uint32_t refused_[kAskers] = {};
  uint32_t unchecked_ = 0;
  Answer last_;
};

}  // namespace request
}  // namespace kilo

#endif
