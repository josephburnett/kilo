#include "intent/intent.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace intent {

bool get_up_from(State s) { return next_step(s, State::Standing).kind == StepKind::Right; }

namespace {
const char* posture_word(uint8_t posture) {
  return posture == KILO_POSTURE_SIT ? "sit" : posture == KILO_POSTURE_REST ? "rest" : "stand";
}
}  // namespace

void Intent::did(uint8_t event, const char* why, uint32_t took_ms) {
  if (host_ == nullptr) return;
  host_->intent_did({event, (uint8_t)goal_, (uint8_t)est_.state(), (uint8_t)steps_, (uint8_t)fails_, took_ms}, why);
}

void Intent::step_did(bool ended, State state, uint32_t play, const char* move) {
  if (host_ == nullptr) return;
  host_->intent_step({(uint8_t)(ended ? 1 : 0), (uint8_t)steps_, (uint8_t)state, (uint8_t)to_, play}, move);
}

// The move about to play, against what each joint reaches (the joint limits and the end of each servo's
// travel with the model's calibration: engine::travel_cut). The get-up is built
// inside it; the posture table's REST asks the left front knee for -45, which its servo (zero 141) stops
// at -32.3, and the engine's rest model plans with -32.3. The body cuts it all the same (TELEMETRY
// limited, EVENT JOINT_TRAVEL); the log and the recording say so before the key goes out, so the
// prediction can be held against the body's report.
void Intent::travel_check() {
  engine::TravelCut c = engine::travel_cut(model_, engine::Servos::Calibrated, *move_, mirror_);
  if (c.frame < 0) return;
  int id = tricks::kCanonical[c.k], reach10 = planner::round_i(c.reached * 10);
  logf(log_, LogLevel::Info, "intent: the move %s asks joint %d for %d deg in frame %d: it reaches %d tenths", move_->name,
       id, (int)planner::round_i(c.asked), c.frame, reach10);
  if (host_ != nullptr)
    host_->travel_cut({(uint8_t)c.frame, (uint8_t)id, (int16_t)planner::round_i(c.asked), (int16_t)reach10}, move_->name);
}

void Intent::enter(Phase p, uint64_t now) {
  phase_ = p;
  phase_at_ = now;
  req_.posture_still(!moving());
}

bool Intent::latch(uint8_t posture, bool balance, request::Check check) {
  return req_.ask(request::Request::goal(request::Asker::Intent, posture, check,
                                         balance ? KILO_POSTURE_FLAGS_BALANCE : 0))
      .accepted;
}

bool Intent::be(State goal, int8_t balance, const char* who, const char** why, planner::real tempo, bool get_up) {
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
  if (get_up) get_up_ = true;
  if (again) return true;  // the same goal while it is on its way: nothing new
  n_.asked++;
  ended_ = nullptr;
  reached_ = false;
  if (!active()) {
    steps_ = fails_ = rightings_ = 0;
    get_up_ = get_up;
    pop_history_ = engine::PopHistory();
    pop_judge_ = false;  // a try whose end was never checked (cancelled): not counted
    asked_at_ = now;
    enter(Phase::Settle, now);
  }
  // (a new goal while a step runs: the step ends, then Check goes on toward the new goal)
  logf(log_, LogLevel::Info, "intent: be %s (%s; he is %s)", state_name(goal), who_, state_name(est_.state()));
  did(KILO_INTENT_EVENT_ASKED, who_);
  return true;
}

void Intent::cancel(const char* why, uint8_t reason) {
  if (!active()) return;
  if (phase_ == Phase::Move && move_started_ && owner_.plays(play_)) req_.stop_play();
  n_.cancelled++;
  logf(log_, LogLevel::Info, "intent: %s dropped (%s)", state_name(goal_), why);
  format(ended_buf_, sizeof ended_buf_, "dropped: %s", why);
  ended_ = ended_buf_;
  reached_ = false;
  did(KILO_INTENT_EVENT_CANCELLED, why, (uint32_t)((clock_.now_us() - asked_at_) / 1000u));
  phase_ = Phase::Idle;
  req_.release_posture(reason, why);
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
  did(reached ? KILO_INTENT_EVENT_REACHED : KILO_INTENT_EVENT_GAVE_UP, why, ms);
  phase_ = Phase::Idle;
  req_.release_posture(reached ? KILO_KEY_REASON_NONE : KILO_KEY_REASON_OTHER, reached ? "" : ended_buf_);
}

void Intent::give_up(State st, const char* why) {
  // upright: he is left as he is (no move the model has not planned); fallen, limp (no servo left pushing
  // against the floor), with a signal
  if (!fallen(st)) {
    logf(log_, LogLevel::Warn, "intent: he is left as he is (%s)", state_name(st));
  } else {
    if (phase_ == Phase::Move && move_started_ && owner_.plays(play_)) req_.stop_play();
    bool ok = latch(KILO_POSTURE_LIMP, false, request::Check::Limp);
    n_.left_limp++;
    logf(log_, LogLevel::Warn, "intent: righting gave up: he is left LIMP on the floor, he needs a hand (or B1)%s",
         ok ? "" : ": LIMP REFUSED by the link");
    if (host_ != nullptr) host_->intent_gave_up_down();
  }
  finish(false, why);
}

// The body's own posture change toward `to` (a step of its own: Check follows).
void Intent::body_posture(State to, uint64_t now, request::Check check, const char* why) {
  uint8_t posture = posture_of(to);
  from_ = est_.state();
  to_ = to;
  move_ = nullptr;
  steps_++;
  n_.postures++;
  if (host_ != nullptr) host_->intent_moves();
  bool ok = latch(posture, to == goal_ && balance_, check);
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "intent: step %d: the body's own change to %s (%s)%s", steps_,
       posture_word(posture), why, ok ? "" : ": REFUSED by the link");
  step_did(false, from_, 0, "");
  enter(Phase::Posture, now);
}

void Intent::start_step(const Step& e, State st, uint64_t now) {
  switch (e.kind) {
    case StepKind::Right: {
      if (rightings_ >= kMaxRightings) {
        give_up(st, "the get-up did not right him");
        return;
      }
      // the engine's get-up for this try: which side and how hard, from where he lies and the tries before
      const BodyState& b = link_.state();
      int16_t roll = b.has_telemetry ? b.telemetry.roll : 0;
      pop_goal_ = engine::pop_plan(model_, st == State::OnBack, st == State::OnLeftSide, roll, pop_history_,
                                   engine::pop_reach(model_));
      // the move from where he lies (without a reading: on his back)
      make_ = engine::MakeAsk();
      make_.maker = KILO_MOVE_MAKER_GET_UP;
      make_.asker = KILO_REQUEST_ASKER_INTENT;
      make_.name = engine::kPopName;
      make_.from = engine::Start(KILO_POSTURE_LIMP);
      make_.from.known = b.has_telemetry;
      make_.from.at.at[state::kPitch] = b.telemetry.pitch;
      make_.from.at.at[state::kRoll] = roll;
      make_.left = pop_goal_.left;
      make_.share = pop_goal_.windup;
      if (req_.makers().begin(&make_, &pop_) != engine::PlanState::Ready) {
        give_up(st, pop_.why()[0] != 0 ? pop_.why() : "the engine has no get-up");
        return;
      }
      // the battery for this try (a move's battery, as every key's trick)
      char why[96] = "";
      if (host_ != nullptr && !host_->battery_allows(engine::kPopName, why, sizeof why)) {
        n_.battery_refused++;
        logf(log_, LogLevel::Warn, "intent: the get-up refused: %s; he stays as he lies", why);
        finish(false, "the battery is too low for the get-up");
        return;
      }
      rightings_++;
      n_.rightings++;
      from_ = st;
      to_ = e.to;
      move_ = pop_.trick();
      mirror_ = pop_.mirror();
      move_started_ = false;
      steps_++;
      enter(Phase::Move, now);
      return;  // poll() starts it once the trick player is free
    }
    case StepKind::Engine: {
      from_calib_ = false;
      from_ = st;
      to_ = e.to;
      engine::PlanState ps = make_way(posture_of(st), tempo_);
      if (ps == engine::PlanState::Planning) {
        enter(Phase::Plan, now);  // worked out a slice a pass; he holds still meanwhile
        ps = req_.makers().go_on(&make_, &posture_, engine::slice_left());
      }
      planned(ps, now);
      return;
    }
    case StepKind::Posture:
      body_posture(e.to, now, request::Check::Unchecked, "no pose the model knows");
      return;
    default:
      give_up(st, "no step leads from there");
  }
}

// The way from a posture to to_ asked of its maker.
engine::PlanState Intent::make_way(uint8_t from, planner::real tempo) {
  make_ = engine::MakeAsk();
  make_.maker = KILO_MOVE_MAKER_WAY;
  make_.asker = KILO_REQUEST_ASKER_INTENT;
  make_.to = posture_of(to_);
  const char* name = engine::posture_move(make_.to);
  make_.name = name != nullptr ? name : "";
  make_.from = from;
  make_.tempo = tempo;
  return req_.makers().begin(&make_, &posture_);
}

// An Engine step's move: Ready, it plays (Move); Failed, the body's own change; still Planning, wait (Plan).
void Intent::planned(engine::PlanState ps, uint64_t now) {
  if (ps == engine::PlanState::Planning) return;
  if (phase_ == Phase::Plan && ps == engine::PlanState::Ready)
    logf(log_, LogLevel::Info, "intent: the way from %s to %s worked out in %u ms (%u rest steps)",
         state_name(from_), state_name(to_), (unsigned)((now - phase_at_) / 1000u), (unsigned)posture_.way().plan_steps());
  const engine::PostureWay& way = posture_.way().way();
  if (way.refused > 0 && host_ != nullptr)
    host_->ways_tip({(uint8_t)from_, (uint8_t)to_, (uint8_t)way.refused, (uint8_t)(ps == engine::PlanState::Ready ? 0 : 1),
                     (uint8_t)way.tip.model, (uint8_t)way.tip.frame, (uint16_t)planner::round_i(way.tip.off_mm * 10)},
                    engine::point_name(way.tip.point));
  if (ps != engine::PlanState::Ready) {
    logf(log_, LogLevel::Warn, "intent: the engine has no move from %s to %s:", state_name(from_), state_name(to_));
    logf(log_, LogLevel::Warn, "intent: %s", posture_.why());
    give_up(from_, "the engine found no way");
    return;
  }
  if (from_calib_) {
    // out of the calibration pose the board takes no pose of ours: its own change, every joint at once. The
    // model has followed that way too, and it goes only if it keeps him on his feet
    if (posture_.way().direct_margin() < engine::kPostureMarginMm) {
      give_up(from_, "the board's own way out of the calibration pose tips him");
      return;
    }
    body_posture(State::Standing, now, request::Check::Judged, "out of the calibration pose, its way followed on the model");
    return;
  }
  move_ = posture_.trick();
  mirror_ = false;
  move_started_ = false;
  steps_++;
  enter(Phase::Move, now);
}

void Intent::warm() {
  if (phase_ != Phase::Plan) req_.makers().ahead(&posture_, engine::slice_left());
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
  if (host_ != nullptr)
    host_->get_up_tried({0, (uint8_t)rightings_, (uint8_t)(mirror_ ? 1 : 0), 0, (uint8_t)planner::round_i(pop_goal_.windup * 100),
                         (int16_t)from, (int16_t)best, r.gate_wait_ms[1]},
                        tricks::gate_how_name(r.gate_how[0]), tricks::gate_how_name(r.gate_how[1]));
}

// A try's outcome: he is up when the estimate no longer says he lies.
void Intent::pop_judged(State st) {
  pop_judge_ = false;
  const bool up = !fallen(st) && st != State::Moving && st != State::Unknown;
  logf(log_, LogLevel::Info, "intent: get-up try %d over his %s side: %s (he is %s)", rightings_,
       mirror_ ? "left" : "right", up ? "up" : "not up", state_name(st));
  if (host_ != nullptr)
    host_->get_up_tried({1, (uint8_t)rightings_, (uint8_t)(mirror_ ? 1 : 0), (uint8_t)(up ? 1 : 0), 0, 0, 0, 0}, "", "");
}

void Intent::decide(State st, uint64_t now) {
  if (req_.calib() && steps_ < numbers_.steps_max) {
    from_ = st;
    to_ = State::Standing;
    from_calib_ = true;
    engine::PlanState ps = make_way(KILO_POSTURE_CALIB, 1);
    if (ps == engine::PlanState::Planning) enter(Phase::Plan, now);
    planned(ps, now);
    return;
  }
  if (st == goal_) {
    // there: the goal's posture latched (the body is in it or takes it), unless it holds it already
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    uint8_t want = posture_of(goal_), flags = balance_ ? (uint8_t)KILO_POSTURE_FLAGS_BALANCE : (uint8_t)0;
    bool held = g != nullptr && g->payload[3] == flags && g->payload[1] == want;
    bool ok = held || latch(want, balance_, request::Check::Held);
    finish(ok, ok ? "there" : "the link refused SET_POSTURE");
    return;
  }
  if (steps_ >= numbers_.steps_max) {
    give_up(st, "too many steps");
    return;
  }
  if (fails_ >= numbers_.fails_max) {
    give_up(st, "too many steps did not end where the model said");
    return;
  }
  if (req_.reading().limp()) {
    // the servos are off: REST first (the board takes no pose in LIMP), then look again. Resting he lies in it
    // already. Down: the body's fall reflex trips on it and holds him; the get-up then takes over
    bool ok = latch(KILO_POSTURE_REST, false, st == State::Resting ? request::Check::Held : request::Check::Unchecked);
    logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "intent: the servos are off: REST first%s",
         ok ? "" : ": REFUSED by the link");
    if (host_ != nullptr) host_->intent_moves();
    enter(Phase::Wake, now);
    return;
  }
  Step next = next_step(st, goal_);
  if (next.kind == StepKind::None) {
    give_up(st, "no step leads from there");
    return;
  }
  if (next.kind == StepKind::Right && !get_up_) {
    // down, and this intent is not the get-up: it ends here; the get-up is the righting's (its guards)
    logf(log_, LogLevel::Info, "intent: he is %s: the get-up is the righting's, not this intent's", state_name(st));
    finish(false, "he is down: the get-up is the righting's");
    return;
  }
  start_step(next, st, now);
}

void Intent::poll() {
  if (phase_ == Phase::Idle) return;
  uint64_t now = clock_.now_us();
  State st = est_.state();
  switch (phase_) {
    case Phase::Idle:
      return;
    case Phase::Settle:
      if (st == State::Moving) {
        if (now - phase_at_ < us(numbers_.settle_ms)) return;
        give_up(st, "he did not come to rest: nothing to plan a move from");
        return;
      }
      decide(st, now);
      return;
    case Phase::Wake:
      if (now - phase_at_ < us(numbers_.wake_ms)) return;
      enter(Phase::Settle, now);
      return;
    case Phase::Plan:
      planned(req_.makers().go_on(&make_, &posture_, engine::slice_left()), now);
      return;
    case Phase::Move: {
      if (!move_started_) {
        if (host_ != nullptr) host_->intent_moves();
        request::Answer a = req_.ask(request::Request::play(request::Asker::Intent, *move_, mirror_));
        play_ = a.id;
        if (play_ == 0) {
          logf(log_, LogLevel::Warn, "intent: the move %s was refused: %s", move_->name, a.detail[0] != 0 ? a.detail : "?");
          give_up(from_, "the move was refused");
          return;
        }
        move_started_ = true;
        n_.moves++;
        if (fallen(from_))
          logf(log_, LogLevel::Info,
               "intent: step %d: %s -> %s by the get-up: a throw over his %s side, wind-up %d%% (try %d of %d)",
               steps_, state_name(from_), state_name(to_), mirror_ ? "left" : "right",
               (int)planner::round_i(pop_goal_.windup * 100), rightings_, kMaxRightings);
        else
          logf(log_, LogLevel::Info,
               "intent: step %d: %s -> %s by the engine's move (%s; tempo %d%%; the weight %d mm inside at "
               "its worst, %d all at once)",
               steps_, state_name(from_), state_name(to_), posture_.way().plan_text(), (int)planner::round_i(tempo_ * 100),
               (int)planner::round_i(posture_.way().margin()), (int)planner::round_i(posture_.way().direct_margin()));
        step_did(false, from_, play_, move_->name);
        travel_check();
        return;
      }
      if (owner_.plays(play_)) return;
      const tricks::PlayResult& r = player_.result();
      bool done = r.play == play_ && r.state == tricks::PlayState::Done && r.reason == tricks::kDone;
      if (fallen(from_) && r.play == play_) pop_tried(r);
      if (done) {
        // the body is in the move's end posture: latch it, so nothing else pulls him out of it
        latch(move_->end_posture, to_ == goal_ && balance_, request::Check::Held);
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
      if (now - phase_at_ < us(numbers_.posture_ms)) return;
      enter(Phase::Check, now);
      return;
    case Phase::Check: {
      if (now - phase_at_ < us(numbers_.check_min_ms)) return;  // the estimate needs this long to follow
      bool timeout = now - phase_at_ >= us(numbers_.check_max_ms);
      if (st == State::Moving && !timeout) return;
      if (st != to_) {
        fails_++;
        n_.failed_steps++;
        logf(log_, LogLevel::Warn, "intent: step %d meant to end %s; he is %s", steps_, state_name(to_),
             state_name(st));
      }
      step_did(true, st, 0, "");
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
