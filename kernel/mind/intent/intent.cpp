#include "intent/intent.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace intent {

uint8_t posture_of(State s) {
  switch (s) {
    case State::Sitting:
      return KILO_POSTURE_SIT;
    case State::Resting:
      return KILO_POSTURE_REST;
    default:
      return KILO_POSTURE_STAND;
  }
}

namespace {
const char* posture_word(uint8_t posture) {
  return posture == KILO_POSTURE_SIT ? "sit" : posture == KILO_POSTURE_REST ? "rest" : "stand";
}
}  // namespace

void Intent::mark(const char* line) {
  if (host_ != nullptr) host_->intent_mark(line);
}

// The move about to play, against what each joint reaches (the joint limits and the end of each servo's
// travel with the model's calibration, the right hind re-seated: engine::travel_cut). The get-up is built
// inside it; the posture table's REST asks the left front knee for -45, which its servo (zero 141) stops
// at -32.3, and the engine's rest model plans with -32.3. The body cuts it all the same (TELEMETRY
// limited, EVENT JOINT_TRAVEL); the log and the recording say so before the key goes out, so the
// prediction can be held against the body's report.
void Intent::travel_check() {
  engine::TravelCut c = engine::travel_cut(model_, engine::Servos::Reseated, *move_, mirror_);
  if (c.frame < 0) return;
  int id = tricks::kCanonical[c.k], reach10 = planner::round_i(c.reached * 10);
  logf(log_, LogLevel::Info, "intent: the move %s asks joint %d for %d deg in frame %d: it reaches %d tenths", move_->name,
       id, planner::round_i(c.asked), c.frame, reach10);
  char l[120];
  format(l, sizeof l, "intent travel move=%s frame=%d joint=%d asked=%d reaches_x10=%d", move_->name, c.frame, id,
         planner::round_i(c.asked), reach10);
  mark(l);
}

void Intent::enter(Phase p, uint64_t now) {
  phase_ = p;
  phase_at_ = now;
}

bool Intent::latch(uint8_t posture, bool balance) {
  kilo_set_posture_t g = {0, posture, 0, (uint8_t)(balance ? KILO_POSTURE_FLAGS_BALANCE : 0)};
  return link_.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
}

bool Intent::be(State goal, int8_t balance, const char* who, const char** why, planner::real tempo) {
  if (goal_index(goal) < 0) {
    if (why != nullptr) *why = "not a state to ask for";
    return false;
  }
  if (link_.state().proto_ok == 0) {
    if (why != nullptr) *why = "protocol mismatch: refusing to drive";
    return false;
  }
  uint64_t now = clock_.now_us();
  bool again = active() && goal == goal_;
  goal_ = goal;
  balance_ = balance == 1;
  tempo_ = planner::clamp(tempo, engine::kPostureTempoMin, engine::kPostureTempoMax);
  format(who_, sizeof who_, "%s", who != nullptr ? who : "");
  if (again) return true;  // the same goal while it is on its way: nothing new
  n_.asked++;
  ended_ = nullptr;
  reached_ = false;
  if (!active()) {
    steps_ = fails_ = rightings_ = 0;
    pop_history_ = engine::PopHistory();
    pop_judge_ = false;  // a try whose end was never checked (cancelled): not counted
    asked_at_ = now;
    known_play_ = player_.result().play;
    // a posture takes the legs from the stream: end a walk first, so no POSE restarts the stream under the move
    if (walker_.active()) walker_.abort();
    enter(Phase::Settle, now);
  }
  // (a new goal while a step runs: the step ends, then Check goes on toward the new goal)
  logf(log_, LogLevel::Info, "intent: be %s (%s; he is %s)", state_name(goal), who_, state_name(est_.state()));
  char l[96];
  format(l, sizeof l, "intent goal=%s who=%s state=%s", state_name(goal), who_[0] != 0 ? who_ : "-",
         state_name(est_.state()));
  mark(l);
  return true;
}

void Intent::cancel(const char* why) {
  if (!active()) return;
  if (phase_ == Phase::Move && move_started_ && player_.busy()) player_.stop();
  n_.cancelled++;
  logf(log_, LogLevel::Info, "intent: %s dropped (%s)", state_name(goal_), why);
  format(ended_buf_, sizeof ended_buf_, "dropped: %s", why);
  ended_ = ended_buf_;
  reached_ = false;
  char l[96];
  format(l, sizeof l, "intent end=cancelled goal=%s why=%s", state_name(goal_), why);
  mark(l);
  phase_ = Phase::Idle;
}

void Intent::on_event(const kilo_event_t& e) {
  if (phase_ != Phase::Reflex) return;
  if (e.code == KILO_EVENT_LYING) lying_ = true;
}

void Intent::finish(bool reached, const char* why) {
  uint64_t now = clock_.now_us();
  unsigned ms = (unsigned)((now - asked_at_) / 1000u);
  reached_ = reached;
  format(ended_buf_, sizeof ended_buf_, "%s", why);
  ended_ = ended_buf_;
  if (reached) {
    n_.reached++;
    logf(log_, LogLevel::Info, "intent: %s reached (%d step%s, %u ms)", state_name(goal_), steps_,
         steps_ == 1 ? "" : "s", ms);
  } else {
    n_.gave_up++;
    logf(log_, LogLevel::Warn, "intent: %s given up: %s (%d step%s, %d failed, %u ms)", state_name(goal_), why, steps_,
         steps_ == 1 ? "" : "s", fails_, ms);
  }
  char l[120];
  format(l, sizeof l, "intent end=%s goal=%s steps=%d failed=%d ms=%u why=%s", reached ? "reached" : "gave_up",
         state_name(goal_), steps_, fails_, ms, why);
  mark(l);
  phase_ = Phase::Idle;
}

void Intent::give_up(State st, const char* why) {
  // upright: he is left as he is (no move the model has not planned); fallen, as he lies, and with the
  // righting experiment limp (no servo left pushing against the floor), with a signal
  if (!fallen(st)) {
    logf(log_, LogLevel::Warn, "intent: he is left as he is (%s)", state_name(st));
  } else if (righting_) {
    if (phase_ == Phase::Move && move_started_ && player_.busy()) player_.stop();
    bool ok = latch(KILO_POSTURE_LIMP, false);
    n_.left_limp++;
    logf(log_, LogLevel::Warn, "intent: righting gave up: he is left LIMP on the floor, he needs a hand%s",
         ok ? "" : ": LIMP REFUSED by the link");
    if (host_ != nullptr) host_->intent_gave_up_down();
  }
  finish(false, why);
}

// The body's own posture change toward `to` (a step of its own: Check follows).
void Intent::body_posture(State to, uint64_t now, const char* why) {
  uint8_t posture = posture_of(to);
  from_ = est_.state();
  to_ = to;
  move_ = nullptr;
  steps_++;
  n_.postures++;
  if (host_ != nullptr) host_->intent_moves();
  bool ok = latch(posture, to == goal_ && balance_);
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "intent: step %d: the body's own change to %s (%s)%s", steps_,
       posture_word(posture), why, ok ? "" : ": REFUSED by the link");
  char l[96];
  format(l, sizeof l, "intent step=%d kind=posture to=%s from=%s", steps_, state_name(to), state_name(from_));
  mark(l);
  enter(Phase::Posture, now);
}

bool Intent::reflex_busy() const {
  const BodyState& b = link_.state();
  return b.has_telemetry && b.telemetry.mode == KILO_MODE_FALLEN;
}

// The placeholder step from a fallen state: wait for the body's fall reflex to let go (it lays him
// down: no get-up of its own), or for a hand to right him.
void Intent::wait_reflex(State st, uint64_t now) {
  from_ = st;
  if (!fallen(st)) to_ = State::Standing;
  move_ = nullptr;
  lying_ = false;
  steps_++;
  n_.reflex_waits++;
  logf(log_, LogLevel::Info, "intent: step %d: he is %s: waiting for a hand to right him (the body has no get-up)", steps_,
       fallen(st) ? state_name(st) : "fallen (the body says)");
  char l[96];
  format(l, sizeof l, "intent step=%d kind=wait_reflex from=%s", steps_, state_name(st));
  mark(l);
  enter(Phase::Reflex, now);
}

void Intent::start_edge(const Edge& e, State st, uint64_t now) {
  switch (e.kind) {
    case EdgeKind::Right: {
      if (rightings_ >= kMaxRightings) {
        give_up(st, "the get-up did not right him");
        return;
      }
      // the engine's get-up for this try: which side and how hard, from where he lies and the tries before
      const BodyState& b = link_.state();
      int16_t roll = b.has_telemetry ? b.telemetry.roll : 0;
      engine::PopRecord rec = engine::pop_record(model_);  // the model's record and this boot's tries
      for (int i = 0; i < 2; i++) {
        rec.up[i] += pop_boot_.up[i];
        rec.tries[i] += pop_boot_.tries[i];
      }
      pop_goal_ = engine::pop_plan(st == State::OnBack, st == State::OnLeftSide, roll, pop_history_,
                                   engine::pop_reach(model_), rec);
      if (!pop_.build(model_, pop_goal_)) {
        give_up(st, pop_.why() != nullptr ? pop_.why() : "the engine has no get-up");
        return;
      }
      rightings_++;
      n_.rightings++;
      from_ = st;
      to_ = e.to;
      move_ = &pop_.trick();
      mirror_ = pop_.mirror();
      move_started_ = false;
      steps_++;
      enter(Phase::Move, now);
      return;  // poll() starts it once the trick player is free
    }
    case EdgeKind::Engine: {
      engine::PostureGoal pg;
      pg.posture = posture_of(e.to);
      pg.tempo = tempo_;
      from_ = st;
      to_ = e.to;
      engine::PlanState ps = posture_.ask_from(model_, posture_of(st), pg);
      if (ps == engine::PlanState::Planning) {
        enter(Phase::Plan, now);  // worked out a slice a pass; he holds still meanwhile
        ps = posture_.plan(model_, engine::slice_left());
      }
      planned(ps, now);
      return;
    }
    case EdgeKind::Posture:
      body_posture(e.to, now, "no pose the model knows");
      return;
    case EdgeKind::WaitReflex:
      to_ = e.to;
      wait_reflex(st, now);
      return;
    default:
      give_up(st, "no step leads from there");
  }
}

// An Engine step's move: Ready, it plays (Move); Failed, the body's own change; still Planning, wait (Plan).
void Intent::planned(engine::PlanState ps, uint64_t now) {
  if (ps == engine::PlanState::Planning) return;
  if (phase_ == Phase::Plan && ps == engine::PlanState::Ready)
    logf(log_, LogLevel::Info, "intent: the way from %s to %s worked out in %u ms (%u rest steps)",
         state_name(from_), state_name(to_), (unsigned)((now - phase_at_) / 1000u), (unsigned)posture_.plan_steps());
  if (ps != engine::PlanState::Ready) {
    logf(log_, LogLevel::Warn, "intent: the engine has no move from %s to %s: %s", state_name(from_),
         state_name(to_), posture_.why() != nullptr ? posture_.why() : "?");
    give_up(from_, "the engine found no way");
    return;
  }
  move_ = &posture_.trick();
  mirror_ = false;
  move_started_ = false;
  steps_++;
  enter(Phase::Move, now);
}

void Intent::warm() {
  if (phase_ != Phase::Plan) posture_.warm(model_, engine::slice_left());
}

// A try of the get-up has ended: what it did, for the log and the next try's plan (engine::pop_plan).
void Intent::pop_tried(const tricks::PlayResult& r) {
  int i = pop_history_.n;
  if (i < engine::kPopTries) {
    pop_history_.left[i] = mirror_;
    pop_history_.best_a16[i] = r.to_go_best_a16;
    pop_history_.n = i + 1;
  }
  // degrees short of upright, going round through the throwing side: 180 on his back, 90 on that side
  pop_judge_ = true;  // up or not: Check says, once the estimate has followed
  int from = (int)(r.to_go_start_a16 / 16), best = (int)(r.to_go_best_a16 / 16);
  logf(log_, LogLevel::Info, "intent: get-up try %d over his %s side: %d deg to go at the start, %d at best; catch %s +%u ms",
       rightings_, mirror_ ? "left" : "right", from, best, tricks::gate_how_name(r.gate_how[1]),
       (unsigned)r.gate_wait_ms[1]);
  char l[120];
  format(l, sizeof l, "intent pop try=%d side=%s windup=%d from=%d best=%d still=%s catch=%s catch_ms=%u", rightings_,
         mirror_ ? "left" : "right", planner::round_i(pop_goal_.windup * 100), from, best,
         tricks::gate_how_name(r.gate_how[0]), tricks::gate_how_name(r.gate_how[1]), (unsigned)r.gate_wait_ms[1]);
  mark(l);
}

// A try's outcome (he is up when the estimate no longer says he lies), added to this boot's record; the
// running record, the model's ([model.getup]) and this boot's, logged for the model.
void Intent::pop_judged(State st) {
  pop_judge_ = false;
  const int side = mirror_ ? 0 : 1;
  const bool up = !fallen(st) && st != State::Moving && st != State::Unknown;
  pop_boot_.tries[side]++;
  if (up) pop_boot_.up[side]++;
  engine::PopRecord m = engine::pop_record(model_);
  int t[2], u[2];
  for (int i = 0; i < 2; i++) {
    t[i] = m.tries[i] + pop_boot_.tries[i];
    u[i] = m.up[i] + pop_boot_.up[i];
  }
  logf(log_, LogLevel::Info,
       "intent: get-up record: over his left %d of %d up, his right %d of %d (this boot %d/%d, %d/%d; [model.getup] "
       "%d/%d, %d/%d)",
       u[0], t[0], u[1], t[1], pop_boot_.up[0], pop_boot_.tries[0], pop_boot_.up[1], pop_boot_.tries[1], m.up[0],
       m.tries[0], m.up[1], m.tries[1]);
  char l[120];
  format(l, sizeof l, "intent pop result=%s side=%s left_up=%d left_tries=%d right_up=%d right_tries=%d",
         up ? "up" : "down", mirror_ ? "left" : "right", u[0], t[0], u[1], t[1]);
  mark(l);
}

void Intent::decide(State st, uint64_t now) {
  const BodyState& b = link_.state();
  if (st == goal_) {
    // there: the goal's posture latched (the body is in it or takes it), unless it holds it already: STANCE
    // is standing too while the random mode stands in it (keep_stance), and taking STAND would undo it
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    uint8_t want = posture_of(goal_), flags = balance_ ? (uint8_t)KILO_POSTURE_FLAGS_BALANCE : (uint8_t)0;
    bool held = g != nullptr && g->payload[3] == flags &&
                (g->payload[1] == want || (want == KILO_POSTURE_STAND && g->payload[1] == KILO_POSTURE_STANCE && keep_stance_));
    bool ok = held || latch(want, balance_);
    finish(ok, ok ? "there" : "the link refused SET_POSTURE");
    return;
  }
  if (steps_ >= kMaxSteps) {
    give_up(st, "too many steps");
    return;
  }
  if (fails_ >= kMaxFails) {
    give_up(st, "three steps did not end where the model said");
    return;
  }
  if (b.has_telemetry && b.telemetry.mode == KILO_MODE_LIMP && (!fallen(st) || righting_)) {
    // the servos are off: REST first (a trick is refused in LIMP), then look again. Down, with the
    // righting experiment: the body's fall reflex trips on it and holds him; the move then takes over
    bool ok = latch(KILO_POSTURE_REST, false);
    logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "intent: the servos are off: REST first%s",
         ok ? "" : ": REFUSED by the link");
    if (host_ != nullptr) host_->intent_moves();
    enter(Phase::Wake, now);
    return;
  }
  int g = goal_index(goal_);
  int idx = (int)st < kStates && g >= 0 ? (righting_ ? kNextRighting : kNext)[(int)st][g] : -1;
  if (idx < 0) {
    give_up(st, "no step leads from there");
    return;
  }
  start_edge(kEdges[idx], st, now);
}

void Intent::poll() {
  if (phase_ == Phase::Idle) return;
  uint64_t now = clock_.now_us();
  State st = est_.state();
  switch (phase_) {
    case Phase::Idle:
      return;
    case Phase::Settle:
      if (reflex_busy() && !righting_) {  // the reflex has the joints and refuses every goal: wait for it
        wait_reflex(st, now);
        return;
      }
      if (st == State::Moving) {
        if (now - phase_at_ < kSettleWaitUs) return;
        give_up(st, "he did not come to rest: nothing to plan a move from");
        return;
      }
      decide(st, now);
      return;
    case Phase::Wake:
      if (now - phase_at_ < kWakeUs) return;
      enter(Phase::Settle, now);
      return;
    case Phase::Plan:
      planned(posture_.plan(model_, engine::slice_left()), now);
      return;
    case Phase::Move: {
      if (!move_started_) {
        if (player_.busy()) {
          if (now - phase_at_ < kPlayerWaitUs) return;
          give_up(from_, "the trick player stayed busy");
          return;
        }
        const char* why = nullptr;
        if (host_ != nullptr) host_->intent_moves();
        play_ = player_.start(*move_, mirror_, tricks::kSpeedUnity, &why);
        if (play_ == 0) {
          logf(log_, LogLevel::Warn, "intent: the move %s was refused: %s", move_->name, why != nullptr ? why : "?");
          give_up(from_, "the move was refused");
          return;
        }
        move_started_ = true;
        known_play_ = play_;
        n_.moves++;
        if (fallen(from_))
          logf(log_, LogLevel::Info,
               "intent: step %d: %s -> %s by the get-up: a throw over his %s side, wind-up %d%% (try %d of %d; the "
               "experiment)",
               steps_, state_name(from_), state_name(to_), mirror_ ? "left" : "right",
               planner::round_i(pop_goal_.windup * 100), rightings_, kMaxRightings);
        else
          logf(log_, LogLevel::Info,
               "intent: step %d: %s -> %s by the engine's move (%s; tempo %d%%; the weight %d mm inside at "
               "its worst, %d all at once)",
               steps_, state_name(from_), state_name(to_), posture_.plan_text(), planner::round_i(tempo_ * 100),
               planner::round_i(posture_.margin()), planner::round_i(posture_.direct_margin()));
        char l[120];
        format(l, sizeof l, "intent step=%d kind=move move=%s from=%s to=%s play=%u", steps_, move_->name,
               state_name(from_), state_name(to_), (unsigned)play_);
        mark(l);
        travel_check();
        return;
      }
      if (player_.busy()) return;
      const tricks::PlayResult& r = player_.result();
      bool done = r.play == play_ && r.state == tricks::PlayState::Done && r.reason == tricks::kDone;
      if (fallen(from_) && r.play == play_) pop_tried(r);
      if (done) {
        // the body is in the move's end posture: latch it, so nothing else pulls him out of it
        latch(move_->end_posture, to_ == goal_ && balance_);
      } else {
        logf(log_, LogLevel::Warn, "intent: the move %s did not finish: %s", move_->name,
             r.play != play_ ? "another play took the trick player"
                             : r.state == tricks::PlayState::Failed ? (r.error != nullptr ? r.error : "failed")
                                                                   : r.guard != nullptr ? r.guard
                                                                                        : tricks::done_reason_name(r.reason));
      }
      enter(Phase::Check, now);
      return;
    }
    case Phase::Posture:
      if (now - phase_at_ < kPostureMinUs) return;
      enter(Phase::Check, now);
      return;
    case Phase::Reflex:
      if (lying_) {
        give_up(st, "the body's fall reflex laid him down (no get-up without the righting experiment): he needs a hand");
        return;
      }
      if (!reflex_busy() && !fallen(st) && st != State::Moving && st != State::Unknown) {
        enter(Phase::Check, now);  // righted by a hand
        return;
      }
      if (now - phase_at_ >= kReflexWaitUs) give_up(st, "nothing righted him: he needs a hand");
      return;
    case Phase::Check: {
      if (now - phase_at_ < kCheckMinUs) return;  // the estimate needs this long to follow
      bool timeout = now - phase_at_ >= kCheckWaitUs;
      if (st == State::Moving && !timeout) return;
      if (st != to_) {
        fails_++;
        n_.failed_steps++;
        logf(log_, LogLevel::Warn, "intent: step %d meant to end %s; he is %s", steps_, state_name(to_),
             state_name(st));
      }
      char l[96];
      format(l, sizeof l, "intent step=%d ended=%s meant=%s", steps_, state_name(st), state_name(to_));
      mark(l);
      if (pop_judge_) pop_judged(st);
      if (st == State::Moving) {  // never settled: nothing to plan from
        give_up(st, "he did not come to rest");
        return;
      }
      decide(st, now);
      return;
    }
  }
}

}  // namespace intent
}  // namespace kilo
