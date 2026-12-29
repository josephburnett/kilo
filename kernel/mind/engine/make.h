// make: making a move is one stage (move_make, protocol/streams.toml), whichever engine makes it: a trick
// (engine/maker.h), the way from one posture to another (engine/posture.h), one of the idle layer's small moves
// (behaviour/alive.h), the get-up (engine/pop.h).
//
// What is asked (MakeAsk) is all that goes into the move beside the model: which, from Kilo at which moment, with
// which numbers; so it is recorded (MAKE), and the same code makes the same move again on the laptop
// (kernel/host/core/moves.cpp). What comes of it (Making) is recorded once it is made or cannot be (MADE).
// It is made a slice at a time (engine/work.h): a new id begins a move, the same id again goes on with it, and id 0 asks
// for nothing: a slice of the work ahead, what the maker makes before anybody asks. What was made ahead is the same move.
#ifndef KILO_MIND_ENGINE_MAKE_H
#define KILO_MIND_ENGINE_MAKE_H
#include <stdint.h>
#include "engine/not_made.h"
#include "engine/pop.h"
#include "engine/posture.h"
#include "engine/work.h"
#include "platform.h"
#include "proto/kilo_protocol.h"
#include "tricks/model.h"

namespace kilo {
namespace state {
struct Body;
}
namespace record {
class EventLog;
}
namespace stream {
class Runner;
}
namespace engine {

struct MakeAsk {
  uint32_t id = 0;
  uint8_t maker = KILO_MOVE_MAKER_TRICK;
  uint8_t asker = KILO_REQUEST_ASKER_KEY;
  const char* name = "";
  Start from;                  // where he is and the move starts, and a TRICK comes back to; GET_UP: how he lies (known: the board said)
  uint8_t to = 0;              // WAY: the posture he goes to
  real tempo = 1;              // TRICK, WAY: this many times its own pace
  int count = 0;               // TRICK: the face wash's strokes, the pee's twitches
  real share = 1;              // SMALL: of the size drawn; GET_UP: of the full wind-up
  bool left = false;           // GET_UP: over his left side
  uint64_t seed = 0;           // SMALL: the dice
  // Not of the move, so not recorded: how much of the pass this slice may take, and what may not be written over: the
  // trick the player started last, and whether it plays still.
  uint32_t steps = kAllSteps;
  const tricks::Trick* last = nullptr;
  bool plays = false;
};

// The memory a move is made in, and what is made: the stage's output.
class Making {
 public:
  PlanState state() const { return state_; }
  const tricks::Trick* trick() const { return state_ == PlanState::Ready ? trick_ : nullptr; }
  bool mirror() const { return mirror_; }
  const char* why() const { return why_.words != nullptr ? why_.words : ""; }  // Failed
  const NotMade& not_made() const { return why_; }
  uint32_t steps() const { return steps_; }
  uint16_t passes() const { return passes_; }
  // How much of what the move is meant to have the one made has not (MADE misses): the rear-up's (engine/rear.h RearStand), a way
  // between postures that is only the least bad (1).
  virtual int misses() const { return 0; }
  // Something is left to make ahead of time.
  virtual bool ahead(const state::Body& /*m*/) const { return false; }
  void take(const state::Body& m, const MakeAsk& a);

 protected:
  ~Making() = default;
  virtual PlanState begin(const state::Body& m, const MakeAsk& a) = 0;
  virtual PlanState plan(const state::Body& /*m*/, const MakeAsk& /*a*/) { return state_; }
  virtual void plan_ahead(const state::Body& /*m*/, uint32_t /*steps*/) {}
  PlanState made(const tricks::Trick& t, bool mirror = false) {
    trick_ = &t;
    mirror_ = mirror;
    return PlanState::Ready;
  }
  PlanState failed(const NotMade& why) {
    why_ = why;
    return PlanState::Failed;
  }

 private:
  uint32_t id_ = 0, steps_ = 0;
  uint16_t passes_ = 0;
  PlanState state_ = PlanState::None;
  const tricks::Trick* trick_ = nullptr;
  bool mirror_ = false;
  NotMade why_;
};

// The ways between postures.
class WayMaker final : public Making {
 public:
  bool ahead(const state::Body& /*m*/) const override { return !way_.warmed(); }
  const PostureMove& way() const { return way_; }
  int misses() const override { return way_.way().least_bad; }
  PostureMove& way() { return way_; }  // (for the tests: forget(), judge_uncertainty())

 private:
  PlanState begin(const state::Body& m, const MakeAsk& a) override;
  PlanState plan(const state::Body& m, const MakeAsk& a) override;
  void plan_ahead(const state::Body& m, uint32_t steps) override;
  PlanState said(PlanState s) { return s == PlanState::Ready ? made(way_.trick()) : s == PlanState::Failed ? failed(NotMade(KILO_NOT_MADE_NO_WAY, way_.why())) : s; }
  PostureMove way_;
};

// The get-up, one try.
class GetUpMaker final : public Making {
 public:
  const Pop& pop() const { return pop_; }

 private:
  PlanState begin(const state::Body& m, const MakeAsk& a) override;
  Pop pop_;
};

// The stage: a slice of the move asked for.
void move_make(const state::Body& body, const MakeAsk& ask, Making* out);

// Who asks the stage: the makers' asks numbered in one row, each recorded as it is asked and as it is made.
class Makers {
 public:
  explicit Makers(stream::Runner& loop) : loop_(loop) {}
  void set_events(record::EventLog* events) { events_ = events; }
  PlanState begin(MakeAsk* a, Making* m);  // sets a's id
  PlanState go_on(MakeAsk* a, Making* m, uint32_t steps);
  void ahead(Making* m, uint32_t steps);

 private:
  PlanState run(const MakeAsk& a, Making* m);
  stream::Runner& loop_;
  record::EventLog* events_ = nullptr;
  uint32_t ids_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
