// maker: the one place the mind's moves are made, for everyone who asks for one: the original firmware's
// tricks (engine/skill.h), the rear-up (engine/rear.h), the face wash (engine/paw.h), the pee (engine/pee.h)
// and the stretch (engine/stretch.h). The walk (engine/walker.h) and the moves of the posture intents (the
// posture moves and the get-up, intent/intent.h) are not made here: they are how an intent is reached, and
// the intent layer plans each step of its own.
//
// Who asks (Asker), first first: a person's key (remote/remote.h), the laptop's TRICK (through the remote),
// the behaviour tree's tricks (the greet's "hi": Mind::Body), the idle layer's tricks (behaviour/alive.h).
// The distance guard asks nothing here (its reactions are postures, the walk back and the idle layer's
// flinch).
//
// The way of every ask:
// 1. ask() gives a ticket. Every ask that may be made (2.: no asker before it holds a move) is judged by the
//    move's battery first (BatteryJudge: the request path's battery_allows, the one rule for every named move, spec
//    [battery] move_*): refused, the ticket is Failed with the judge's why and reason() says so; nothing else changes.
//    The move is Ready at once when it is made already (a skill made before from the
//    same posture, the stretch made ahead) or quick to make (the face wash, the pee); else Planning: one
//    move is made at a time, a slice a loop pass (poll(), engine/work.h); else Failed, and why() says why
//    (no such move, the model says it tips him, ...). Asked again for the same, it goes on: the same ticket.
// 2. Whose move is made: an ask replaces the one being made, or made and not yet played, of an asker after
//    it; that asker's ticket is Failed ("gave way to ...") and it never gets that move. An ask while an
//    asker before it has a move being made, or made and not yet played, is Failed ("the planner is
//    making ...") and changes nothing.
// 3. Ready: ready() is the move, held for its asker until it lets it go (release()): played through the one
//    trick player (tricks/player.h) when the asker says so (a key's move waits for the trick before it to
//    land), or not wanted any more. Nothing else is made into it meanwhile.
// 4. A move the player plays is never written: the next one is made beside it (the skills keep their last
//    two, and never write the one the player last started; the others are refused while theirs plays).
// Every move made carries its design number (tricks/model.h Trick.design: spec [designs], where the rule
// for raising it is), set by its engine, as the get-up's engine/pop.h sets its own.
// Between makes, with what is left of the pass: the stretch made ahead (warm_stretch()) and every skill
// screened by the model (Skills::screen_all: what the idle layer draws from).
#ifndef KILO_MIND_ENGINE_MAKER_H
#define KILO_MIND_ENGINE_MAKER_H
#include <stdint.h>
#include "engine/paw.h"
#include "engine/pee.h"
#include "engine/pop.h"
#include "engine/rear.h"
#include "engine/skill.h"
#include "engine/stretch.h"
#include "tricks/player.h"
#include "util/log.h"

namespace kilo {
namespace request {
class Requests;  // the one path that starts a move (request/request.h)
}
struct EngineTestAccess;  // the host tests' access to the engines themselves (kernel/host/tests/fakes.h)
namespace engine {

enum class Asker : uint8_t { Key, Laptop, Behaviour, Idle };  // first first
constexpr int kAskers = 4;
const char* asker_name(Asker a);  // "a key", "the laptop", "the behaviour", "the idle moves"

struct MoveAsk {
  const char* name = "";     // one of the original's skills ("hi"), "rear_up", "wash_face", "pee", "stretch"
  Asker who = Asker::Key;
  uint8_t at = kOwnPosture;  // where he is, where the move starts and ends: STAND or SIT (a skill: REST too;
                             // kOwnPosture: the skill's own)
  real tempo = 1;            // the face wash, the pee, the stretch: this many times their own pace
  int count = 0;             // the face wash's strokes, the pee's tail twitches
};

// What says whether a move of this name may play. A move with other checks than the predictor's gets its nominal path
// alone while it plays (tricks/player.h): no corners, so no widening by them and no verdict.
enum class Checks : uint8_t {
  Predictor,  // the predictor's, its corners' verdict
  Screen,     // a skill: the same corners, along the move as it was made (engine/skill.h)
  Own,        // the rear-up's and the get-up's: made with their own (engine/rear.h, engine/pop.h)
};
Checks checks_of(const char* name);
// Of a move's frames as they are named, the first of its planned way down, from where a stop goes on with the frames
// themselves (tricks/model.h land_to); n: none of it is known.
int way_down_from(const char* name, const char* const* names, int n);

// Whether a named move may start on the battery now (the request path's battery_allows): false and why (for the
// asker's log line) when it may not. The judge records the refusal itself (a REFUSED trick run, counted).
class BatteryJudge {
 public:
  virtual bool battery_allows(const char* move, char* why, uint32_t n) = 0;

 protected:
  ~BatteryJudge() = default;
};

// A move made, for its asker to play.
struct Made {
  const tricks::Trick* trick = nullptr;
  real load = 0;      // the most a leg servo carries along it, kg cm (the model; 0: the player's prediction says)
  bool skill = false;  // one of the original's: screen is its prediction as made
  Screen screen;
  // What the model says of it, for the asker's line: "from stand (the model's worst lean 12.0 deg)", "up to
  // 31.0 deg nose up (the model)"
  char what[80] = "made from the model";
};

class Maker {
 public:
  // Made on the body the player judges by (state/kilo.h Body).
  explicit Maker(const tricks::TrickPlayer& player, Log* log = nullptr);
  // The judge of every ask's battery (null: none, every move may start).
  void set_battery(BatteryJudge* judge) { battery_ = judge; }

  PlanState state(uint32_t ticket) const;  // Planning, Ready, Failed (why()); Failed for a ticket let go
  const char* why(uint32_t ticket) const;
  uint8_t reason(uint32_t ticket) const;  // Failed: enum key_reason (BATTERY: the judge's; HELD: the planner is another's; MODEL)
  const Made* ready(uint32_t ticket) const;  // Ready: the move; else null
  void release(uint32_t ticket);  // the asker is done with it: played, or not wanted (a make under way stops)
  // Whether the named move is made from posture `at` (enum posture): one of the original's from STAND, SIT or
  // REST (its way in, engine/skill.h); the face wash, the pee and the stretch from STAND or SIT; the rear-up
  // from STAND only. From anywhere else its asker takes him to standing first (the planned stand).
  static bool starts_from(const char* name, uint8_t at);
  // Once a loop pass: the move being made, then the work ahead, a slice (engine/work.h).
  void poll();
  // The stretch at this tempo made ahead, from STAND and from SIT (the idle layer's, when its personality has it).
  void warm_stretch(real tempo);

  const Skills& skills() const { return skills_; }
  const Rear& rear() const { return rear_; }  // the rear-up as last made (its loads, its stand)
  const BodyModel& model() const { return model_; }

 private:
  // The ticket (never 0). Only the request path asks (request/request.h, which owns the maker); the host
  // tests of the maker itself through EngineTestAccess.
  friend class request::Requests;
  friend struct kilo::EngineTestAccess;
  uint32_t ask(const MoveAsk& a);

  enum class Kind : uint8_t { None, Skill, Rear, Paw, Pee, Stretch };
  struct Entry {
    uint32_t ticket = 0;
    PlanState state = PlanState::None;
    Kind kind = Kind::None;
    MoveAsk a;
    const char* why = nullptr;
    uint8_t reason = KILO_KEY_REASON_NONE;  // Failed: reason()
    char why_buf[96] = {};
    Made made;
  };
  static Kind kind_of(const char* name);
  static bool same(const MoveAsk& a, const MoveAsk& b);
  const tricks::Trick* playing() const;
  bool plays(const tricks::Trick& t) const { return playing() == &t; }
  void start(Entry& e);
  void step(Entry& e);
  void fail(Entry& e, const char* why, uint8_t reason = KILO_KEY_REASON_MODEL);
  void ready_skill(Entry& e);
  void ready(Entry& e, const tricks::Trick& t, real load);
  void ready_rear(Entry& e);  // and the model's loads, stand and margins into the log
  StretchGoal stretch_goal(const MoveAsk& a) const;
  Entry* entry(uint32_t ticket);
  const Entry* entry(uint32_t ticket) const;

  const tricks::TrickPlayer& player_;
  Log* log_;
  BatteryJudge* battery_ = nullptr;
  const BodyModel& model_;
  Skills skills_;
  Rear rear_;
  PawWash paw_;
  Pee pee_;
  Stretch stretch_;
  bool warm_ = false;
  StretchGoal warm_goal_;
  Entry entries_[kAskers];
  int making_ = -1;  // the asker whose move is being made
  uint32_t seq_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
