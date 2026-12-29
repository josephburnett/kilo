#include "remote/remote.h"
#include "remote/client.h"
#include "util/dmath.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace remote {

double speed_factor(const Levels& n, const engine::Gait& p, int level) {
  int m = level < 0 ? -level : level;
  if (m < 1) m = 1;
  if (m > kSpeedSteps) m = kSpeedSteps;
  const double* f = engine::is_trot(p) ? n.trot : str_eq(p.name, "crawl") ? n.crawl : n.walk;
  return f[m - 1];
}

int back_steps(const Levels& n, const engine::Gait& p) { return engine::is_trot(p) ? n.trot_back : kSpeedSteps; }
int default_level(const Levels& n, const engine::Gait& p) { return engine::is_trot(p) ? n.trot_start : n.start; }

int matching_level(const Levels& n, const engine::Gait& from, const engine::Gait& to, int level) {
  const int sign = level < 0 ? -1 : 1;
  const int most = sign < 0 ? back_steps(n, to) : kSpeedSteps;
  const double f = speed_factor(n, from, level);
  int best = 1;
  double best_d = 1e9;
  for (int m = 1; m <= most; m++) {
    double d = d_fabs(speed_factor(n, to, sign * m) - f);
    if (d < best_d - 1e-9) {
      best_d = d;
      best = m;
    }
  }
  return sign * best;
}

namespace {
int iabs(int v) { return v < 0 ? -v : v; }

// "55.6": one decimal, as the walker logs its speed
void format_speed(char* buf, uint32_t cap, double mm_s) { format_fixed(buf, cap, d_iround(mm_s * 10.0), 1); }

bool rest_key(const Key& k) { return k.kind == Kind::Posture && str_eq(k.name, "rest"); }
bool explore_key(const Key& k) { return k.kind == Kind::Behaviour && str_eq(k.name, "explore"); }
bool calib_key(const Key& k) { return k.kind == Kind::Posture && str_eq(k.name, "calib"); }
// A key whose wish is a move (state/want.h): from down, the get-up first. The others (A5 the behaviour
// runner, C5 the calibration posture) keep their meaning there: refused while he is down, with the reason.
bool move_key(const Key& k) {
  switch (k.kind) {
    case Kind::Posture: return !calib_key(k);
    case Kind::Trick:
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed:
    case Kind::Righting: return true;
    default: return false;
  }
}
uint8_t want_kind(const Key& k) {
  switch (k.kind) {
    case Kind::Posture: return calib_key(k) ? KILO_WANT_KIND_MODE : KILO_WANT_KIND_POSTURE;
    case Kind::Trick: return KILO_WANT_KIND_TRICK;
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed: return KILO_WANT_KIND_WALK;
    case Kind::Righting: return KILO_WANT_KIND_GET_UP;
    default: return KILO_WANT_KIND_MODE;
  }
}
}  // namespace

double stop_timeout_s(const planner::BodyModel& m, double period_ms) {
  if (period_ms <= 0) {  // the slowest gait's cycle at its default speed
    for (const engine::Gait& p : engine::kGaitTable) {
      double t = (double)engine::timing(m, p, engine::default_speed(m, p)).period_ms;
      if (t > period_ms) period_ms = t;
    }
  }
  return m.feed.stop_strides * period_ms / 1000.0 + m.feed.stop_extra_ms / 1000.0;
}

RemoteControl::RemoteControl(SerialLink& link, request::Requests& requests, Clock& clock, Log& log, const ModelNumbers& n)
    : num_(n.loops), link_(link), req_(requests), owner_(requests.owner()), walker_(requests.walker()), player_(requests.player()), maker_(requests.maker()),
      clock_(clock), log_(log), pattern_(engine::find_gait("walk")), level_(n.loops.levels.start) {}

request::Asker RemoteControl::asker() const {
  return by_;
}

bool RemoteControl::direction(engine::Direction* d) const {
  if (!owner_.holds(walk_) && !walk_coming()) return false;
  *d = dir();
  return true;
}

bool RemoteControl::walk_coming() const {
  return phase_ != Phase::Idle && want_kind(*key_) == KILO_WANT_KIND_WALK;
}

double RemoteControl::speed_mm_s() const {
  return speed_factor(num_.levels, *pattern_, level_) * (double)engine::default_speed(walker_.solver().model(), *pattern_);
}

// What the level walks at, with the trim the gait walks straight with (the log's real mm/s).
engine::Timing RemoteControl::timing_now() const {
  const planner::real v = (planner::real)speed_mm_s();
  return engine::timing(walker_.solver().model(), *pattern_, v, dir(), 0, walker_.straight_trim(*pattern_, v));
}

// The steer levels allowed now: the trot's long swing (+4, +5) at most trot_long_steer.
int RemoteControl::steer_most() const {
  return engine::is_trot(*pattern_) && level_ > num_.levels.trot_long_from - 1 ? num_.levels.trot_long_steer : kSteerSteps;
}

void RemoteControl::key_seen(const Key& key) {
  if (!calib_key(key)) calib_held_ = false;
}

double RemoteControl::steer_value() const {
  if (steer_ == 0 || heading_ != Heading::Straight) return 0;
  double v = num_.levels.steer[iabs(steer_) - 1];
  return steer_ > 0 ? v : -v;
}

void RemoteControl::steer_text(char* buf, uint32_t cap) const {
  if (steer_ == 0 || heading_ != Heading::Straight) buf[0] = '\0';
  else format(buf, cap, ", steering %s %d", steer_ > 0 ? "left" : "right", iabs(steer_));
}

engine::WalkGoal RemoteControl::walk_goal() const {
  engine::WalkGoal g;
  g.gait = pattern_;
  g.direction = dir();
  g.speed_mm_s = (planner::real)speed_mm_s();
  g.steer = (planner::real)steer_value();
  return g;
}

engine::Direction RemoteControl::dir() const {
  if (heading_ == Heading::Left) return engine::Direction::Left;
  if (heading_ == Heading::Right) return engine::Direction::Right;
  return level_ > 0 ? engine::Direction::Forward : engine::Direction::Back;
}

// The remote's own walk is going on; when it has ended (by a key or by
// itself), the level and heading go back to the start.
bool RemoteControl::walking() {
  if (owner_.holds(walk_)) return true;
  if (walk_ != 0) reset_motion();
  return false;
}

void RemoteControl::reset_motion() {
  walk_ = 0;
  level_ = default_level(num_.levels, *pattern_);
  heading_ = Heading::Straight;
  steer_ = 0;
}

void RemoteControl::perform(const Key& key, uint16_t arg) { take(key, arg, request::Asker::Key); }

bool RemoteControl::take(const Key& key, uint16_t arg, request::Asker by) {
  if (owner_.maintenance() && !rest_key(key)) {  // nobody moves him but A7
    failures_++;
    outcome(&key, arg, KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_MAINTENANCE, "maintenance: nothing may move him");
    return false;
  }
  // A7 where it is the one key (Mind::ir_key). While a laptop holds him it stops him where he is and moves him nowhere. In
  // maintenance it stops him while he is on his way down; stopped or lying there, it lays him down.
  const bool going_down = owner_.posing_to(KILO_POSTURE_REST) || (phase_ != Phase::Idle && key_ != nullptr && rest_key(*key_));
  if (by == request::Asker::Key && rest_key(key) && (owner_.maintenance() ? going_down : owner_.laptop())) {
    stop_here(key, arg);
    return true;
  }
  if (phase_ == Phase::MeasureStand) {  // any key, C5 too, ends the wait to measure
    replaced(key);
  } else if (walk_coming() && by == request::Asker::Key && (key.kind == Kind::Turn || key.kind == Kind::Speed)) {
    char what[160];
    const uint8_t reason = change_walk(key, true, what, sizeof what);
    const bool ok = reason == KILO_KEY_REASON_NONE;
    actions_++;
    if (!ok) failures_++;
    outcome(&key, arg, ok ? KILO_KEY_OUTCOME_DONE : KILO_KEY_OUTCOME_REFUSED, reason, what);
    return true;
  } else if (phase_ != Phase::Idle) {
    // the same key again while its own wish is on its way: it is the wish already (no restart)
    if (key_ != nullptr && by == by_ && str_eq(key.grid, key_->grid) && str_eq(key.name, key_->name)) {
      outcome(&key, arg, KILO_KEY_OUTCOME_DONE, KILO_KEY_REASON_NONE, "already on its way (the first press goes on)");
      return true;
    }
    replaced(key);
  }
  begin(key, arg, by);
  return true;
}

// The key on its way (not started yet) gives way to a newer one: its outcome REPLACED (the wish's own end is
// the newer key's ask, state/want.h); what it asked of the maker is let go. What it set going to get there (a
// walk's stop, a trick's way back, the get-up, the stand) goes on: the newer key's way starts from there.
void RemoteControl::replaced(const Key& by) {
  char why[48];
  format(why, sizeof why, "replaced by %s", by.grid);
  outcome(key_, arg_, KILO_KEY_OUTCOME_REPLACED, KILO_KEY_REASON_NONE, why);
  req_.release(ticket_);
  ticket_ = 0;
  phase_ = Phase::Idle;
  measure_next_ = false;
}

void RemoteControl::poll() {
  step();
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* refused = behaviour_ != nullptr ? behaviour_->trick_refused(&reason) : nullptr;
  if (refused != nullptr) {  // the trick A5 asked for did not play: the key refused, as it comes
    failures_++;
    outcome(key_for(key_command(asked_arg_)), asked_arg_, KILO_KEY_OUTCOME_REFUSED, reason, refused);
  }
}

void RemoteControl::set_step(uint8_t step) {
  if (want_ != nullptr) want_->step(step);
}

void RemoteControl::done(const char* what, bool failed) {
  phase_ = Phase::Idle;
  req_.release(ticket_);  // played, refused or cancelled: the maker holds nothing more for this key
  ticket_ = 0;
  last_failed_ = failed;
  actions_++;
  if (failed) failures_++;
  char said[160];
  format(said, sizeof said, "%s%s", note_, what);
  const uint8_t reason =
      failed ? (reason_ != KILO_KEY_REASON_NONE ? reason_ : (uint8_t)KILO_KEY_REASON_OTHER) : (uint8_t)KILO_KEY_REASON_NONE;
  outcome(key_, arg_, failed                          ? KILO_KEY_OUTCOME_REFUSED
                      : key_->kind == Kind::Ignore    ? KILO_KEY_OUTCOME_NO_ACTION
                                                      : KILO_KEY_OUTCOME_DONE,
          reason, said);
  if (want_ != nullptr) want_->end(failed ? KILO_WANT_STEP_REFUSED : KILO_WANT_STEP_STARTED, reason, said);
  reason_ = KILO_KEY_REASON_NONE;
}

void RemoteControl::refuse(const char* what, uint8_t reason) {
  reason_ = reason;
  done(what, true);
}

void RemoteControl::outcome(const Key* key, uint16_t arg, uint8_t outcome, uint8_t reason, const char* detail) {
  if (outcome == KILO_KEY_OUTCOME_REFUSED && reason == KILO_KEY_REASON_BATTERY) battery_refusals_++;  // (the Mind's eyes)
  if (events_ == nullptr) return;
  events_->key_outcome(arg, key != nullptr ? key->grid : "?", key != nullptr ? key->label : "", outcome, reason,
                       detail);
}

// The walk as it now is ("walk forward (trot) 55.6 mm/s, steering left 1").
void RemoteControl::walk_text(char* what, uint32_t n, const char* where, const char* note) const {
  char v[16], st[24];
  format_speed(v, sizeof v, (double)timing_now().speed_mm_s);
  steer_text(st, sizeof st);
  format(what, n, "walk %s (%s) %s mm/s%s%s%s", engine::direction_name(dir()), pattern_->name, v, st, where, note);
}

// A7 while a laptop holds him, or in maintenance on his way down: at once, whatever moves him stopped where he is, his
// servos on. It is a wish of its own that is over at once (WANT: CLEARED, STOPPED), so that whoever asks why he does not
// lie finds it. In maintenance A7 again, or the laptop's maintenance or lie-down again, lays him down.
void RemoteControl::stop_here(const Key& key, uint16_t arg) {
  if (want_ != nullptr) {
    want_->ask(KILO_WANT_KIND_MODE, (uint8_t)request::Asker::Key, arg, key.grid, "stop", (uint32_t)(clock_.now_us() / 1000u));
    want_->end(KILO_WANT_STEP_CLEARED, KILO_KEY_REASON_STOPPED, "A7 stopped him where he is");
  }
  if (phase_ != Phase::Idle) {  // the action on its way: cancelled (its posture or walk never goes out)
    outcome(key_, arg_, KILO_KEY_OUTCOME_CANCELLED, KILO_KEY_REASON_NONE, "A7 stopped him");
    req_.release(ticket_);
    ticket_ = 0;
    phase_ = Phase::Idle;
  }
  cur_ = key;
  key_ = &cur_;
  by_ = request::Asker::Key;
  arg_ = arg;
  note_ = "";
  describe(arg, text_, sizeof text_);
  char what[112];
  const uint32_t from = format(what, sizeof what, "stopped (");
  uint32_t n = from;
  auto part = [&](const char* s) {
    n += format(what + n, sizeof what - n, "%s%s", n > from ? ", " : "", s);
  };
  if (owner_.posing()) {  // a posture move or the get-up: its move stopped, the intent dropped
    req_.cancel_intent("A7 stopped him");
    part("posture move stopped");
  }
  bool trick = owner_.playing();
  if (owner_.walking()) {  // the quick stop: the feet down where they are, the legs squared up, STANCE
    req_.halt_walk();
    part("walk: the quick stop");
  }
  if (measure_ != nullptr && owner_.measuring()) {  // into STAND
    measure_->stop(text_);
    part("measurement stopped: standing");
  }
  if (behaviour_ != nullptr && owner_.behaviour()) {  // its own trick is cancelled as it stops
    behaviour_->stop();
    part("behaviour runner stopped");
  }
  if (trick) {
    stop_trick(KILO_STOP_CAUSE_ASKED);  // over its stop_ticks: rear_up comes down to SIT
    part("trick stopped");
  }
  if (n == from) part("holding the posture");
  format(what + n, sizeof what - n, ")");
  reset_motion();
  calib_held_ = false;
  done(what, false);
}

void RemoteControl::begin(const Key& key, uint16_t arg, request::Asker by) {
  const bool pressed = by == request::Asker::Key;
  cur_ = key;
  key_ = &cur_;
  by_ = by;
  if (by != request::Asker::Laptop) balance_ = -1;
  arg_ = arg;
  note_ = "";
  got_up_ = false;
  up_started_ = false;
  if (pressed) describe(arg, text_, sizeof text_);
  else format(text_, sizeof text_, "%s (0x00, %s)", key.grid, key.name);
  uint64_t now = clock_.now_us();
  if (want_ != nullptr)
    want_->ask(want_kind(key), (uint8_t)asker(), pressed ? arg : 0, key.grid, key.name[0] != 0 ? key.name : key.label,
               (uint32_t)(now / 1000u));
  if (want_kind(key) == KILO_WANT_KIND_WALK && !walking()) new_walk(key);
  measure_next_ = pressed && measure_ != nullptr && calib_key(key) && calib_held_ && req_.calib();  // C5 again, no key between: the self-measurement
  calib_held_ = false;
  if (measure_ != nullptr && owner_.measuring()) {  // every key stops it first (into STAND)
    measure_->stop(text_);
    if (calib_key(key)) {
      measure_next_ = false;
      done("measurement stopped: standing", false);
      return;
    }
    note_ = "measurement stopped, ";  // then the key's own action, once it has ended
    set_step(KILO_WANT_STEP_STOPPING);
    phase_ = Phase::StopMeasure;
    deadline_ = now + ms_to_us(num_.remote.trick_stop_ms);
    return;
  }
  dispatch(now);
}

uint8_t RemoteControl::needs_posture(uint8_t* where) const {
  const uint8_t at = posture_hook_->at();
  *where = at;
  const bool limp = req_.reading().limp();
  const bool held = limp || req_.calib();  // the board takes no pose: a posture first
  if (!held && at != KILO_POSTURE_SIT && at != KILO_POSTURE_REST) return 0;
  bool starts = false;
  switch (key_->kind) {
    case Kind::Posture:  // (C5: the board's own change, from where a posture holds him)
      return calib_key(*key_) && limp ? KILO_POSTURE_STAND : 0;
    case Kind::Trick: starts = engine::Maker::starts_from(key_->name, at); break;
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed: starts = engine::Walker::starts_from(at); break;
    default: return 0;
  }
  if (!starts) return KILO_POSTURE_STAND;
  return !held ? 0 : at == KILO_POSTURE_REST ? KILO_POSTURE_REST : KILO_POSTURE_STAND;
}

// The key's own action (begin(): the self-measurement dealt with).
void RemoteControl::dispatch(uint64_t now) {
  phase_ = Phase::Idle;
  const Key& key = *key_;
  if (behaviour_ != nullptr && owner_.behaviour()) {
    const bool exploring = behaviour_->exploring();
    if (key.kind == Kind::Behaviour && explore_key(key) == exploring) {
      // the mode's own key again. A5: one of the random mode's tricks (behaviour/alive.h); C7: a look around now
      const char* what = nullptr;
      const bool ok = exploring ? behaviour_->look_about(&what) : behaviour_->trick(&what);
      if (!exploring) asked_arg_ = arg_;
      done(what != nullptr ? what : exploring ? "exploring: a look around" : ok ? "random mode: a trick" : "random mode: no trick", !ok);
      return;
    }
    // in the random mode a trick key plays its trick and the mode goes on after it (the runner holds off meanwhile:
    // Owner::asked_trick()); every other key, and every key in the exploring mode, ends the mode and does its own action
    if (key.kind != Kind::Trick || exploring) {
      behaviour_->stop();
      note_ = exploring ? "exploring ended, " : "behaviour runner stopped, ";
    }
  }
  switch (key.kind) {
    case Kind::Posture:
      if (!walking() && owner_.posing_to((uint8_t)posture_code(key.name))) {
        done("posture: already on its way there (the engine's move goes on)", false);  // a second B6 does not stop the move
        return;
      }
      stop_then_arrive(now);
      return;
    case Kind::Behaviour:
    case Kind::Righting:
      stop_then_arrive(now);
      return;
    case Kind::Trick:
      if (owner_.plays(play_) && str_eq(play_name_, key.name)) {  // the same trick's key again: it goes on
        char what[96];
        format(what, sizeof what, "%s is playing already (B6 stops it)", key.name);
        done(what, false);
        return;
      }
      stop_then_arrive(now);  // another trick under way comes down by its landing first, then this one
      return;
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed: {
      if (!walking()) {  // the walk begin() set out
        after_stops(now);
        return;
      }
      char what[160];
      const uint8_t reason = change_walk(key, false, what, sizeof what);
      if (reason == KILO_KEY_REASON_NONE) done(what, false);
      else refuse(what, reason);
      return;
    }
    default:
      done("no action on this key", false);
      return;
  }
}

// The walk a gait, turn or speed key starts from still.
void RemoteControl::new_walk(const Key& key) {
  reset_motion();
  if (key.kind == Kind::Gait) {
    pattern_ = engine::find_gait(key.name);
    level_ = default_level(num_.levels, *pattern_);
  } else if (key.kind == Kind::Turn) {
    heading_ = str_eq(key.name, "left") ? Heading::Left : Heading::Right;
  } else {  // B7 forward, B5 backward, at the slowest level, in the gait last used
    level_ = str_eq(key.name, "faster") ? 1 : -1;
  }
}

// What the key makes of the walk he has: its gait, level, heading and steer. False: nothing, and why.
bool RemoteControl::turn_to(const Key& key, const char** why) {
  const engine::Gait* was = pattern_;
  const int was_level = level_, was_steer = steer_;
  const Heading was_heading = heading_;
  *why = ": unchanged";
  if (key.kind == Kind::Gait) {
    // the direction kept (it changes only through a stop), the steer back to neutral; the gait in use out of a
    // turn in place: straight forward
    const engine::Gait* p = engine::find_gait(key.name);
    if (p != pattern_) {
      level_ = matching_level(num_.levels, *pattern_, *p, level_);  // the nearest factor (into the trot backward: -3 at most)
      pattern_ = p;
    } else if (heading_ != Heading::Straight) {
      heading_ = Heading::Straight;
      level_ = iabs(level_);
    }
    steer_ = 0;
  } else if (key.kind == Kind::Turn) {
    const Heading h = str_eq(key.name, "left") ? Heading::Left : Heading::Right;
    if (heading_ != Heading::Straight) {
      heading_ = h;  // turning in place: the other key turns the other way
    } else {  // steer a level that way, without stopping (the trot at +4, +5: one)
      const int most = steer_most();
      if (h == Heading::Left && steer_ < most) steer_++;
      if (h == Heading::Right && steer_ > -most) steer_--;
      *why = most < kSteerSteps ? ": already the tightest at this speed" : ": already the tightest";
    }
  } else {
    // The driving rules: the direction changes only through a stop, so the speed keys never stop or reverse a walk,
    // each clamped, never through zero; and every press sets the steer back to neutral.
    const bool up = str_eq(key.name, "faster");
    steer_ = 0;
    if (heading_ != Heading::Straight) {  // turning in place: straight forward (B7) or backward (B5) at once
      heading_ = Heading::Straight;
      level_ = up ? 1 : -1;
    } else {  // forward: B7 faster, B5 slower; backward: B5 faster, B7 slower
      const bool forward = level_ > 0, quicker = up == forward;
      const int most = forward ? kSpeedSteps : back_steps(num_.levels, *pattern_);
      int m = iabs(level_) + (quicker ? 1 : -1);
      m = m > most ? most : m < 1 ? 1 : m;
      level_ = forward ? m : -m;
      *why = quicker ? ": already the fastest" : ": already the slowest";
    }
  }
  return pattern_ != was || level_ != was_level || heading_ != was_heading || steer_ != was_steer;
}

uint8_t RemoteControl::change_walk(const Key& key, bool coming, char* what, uint32_t n) {
  const engine::Gait* was = pattern_;
  const int was_level = level_, was_steer = steer_;
  const Heading was_heading = heading_;
  const char* why = "";
  if (turn_to(key, &why)) {
    const request::Request r = request::Request::walking(coming ? request::Asker::Key : asker(), walk_goal());
    const request::Answer a = coming ? req_.change_coming(r) : req_.ask(r);
    if (!a.accepted) {  // the walk goes on as it was
      pattern_ = was;
      level_ = was_level;
      heading_ = was_heading;
      steer_ = was_steer;
      format(what, n, "walk failed: %s", a.detail);
      return a.reason;
    }
    why = "";
  }
  walk_text(what, n, coming ? ", on its way" : "", why);
  return KILO_KEY_REASON_NONE;
}

// The quick stop of a walk (planner/plan.h halt()), waited for, then a trick stopped, then arrive(). A get-up
// is not stopped: arrive() waits for it.
void RemoteControl::stop_then_arrive(uint64_t now) {
  reset_motion();
  if (owner_.walking()) {
    set_step(KILO_WANT_STEP_STOPPING);
    req_.halt_walk();
    double period = (double)walker_.solver().timing().period_ms;
    phase_ = Phase::StopWalk;
    deadline_ = now + (uint64_t)(stop_timeout_s(walker_.solver().model(), period) * 1e6);
    return;
  }
  phase_ = Phase::StopWalk;
  deadline_ = now;
  step();
}

// A trick playing (not the get-up's move) comes down the safe way, its crossfade settles, then arrive().
void RemoteControl::after_stops(uint64_t now) {
  if (owner_.playing() && !owner_.getting_up()) {
    set_step(KILO_WANT_STEP_STOPPING);
    stop_trick(by_ == request::Asker::Mind ? KILO_STOP_CAUSE_NO_SENSOR : KILO_STOP_CAUSE_REPLACED);
    phase_ = Phase::StopTrick;
    deadline_ = now + ms_to_us(num_.remote.trick_stop_ms);
    return;
  }
  if (now < settle_until_) {
    phase_ = Phase::Settle;
    return;
  }
  arrive();
}

// From where he is to the key's own action: down and the key a move, the get-up first; the move starts from
// standing and he sits or rests, the planned stand first; then act().
void RemoteControl::arrive() {
  phase_ = Phase::Idle;
  const uint64_t now = clock_.now_us();
  const char* name = key_->kind == Kind::Trick ? key_->name : key_->label;
  char what[160];
  if (move_key(*key_) && (posture_hook_->down() != nullptr || owner_.getting_up())) {
    if (key_->kind == Kind::Righting && up_started_ == false && owner_.getting_up()) {
      done("righting: the get-up is under way already", false);
      return;
    }
    if (got_up_) {  // up once for this wish, and down again
      format(what, sizeof what, "%s refused: %s again after the get-up", name,
             posture_hook_->down() != nullptr ? posture_hook_->down() : "down");
      refuse(what, KILO_KEY_REASON_FALLEN);
      return;
    }
    phase_ = Phase::GetUp;
    up_started_ = false;
    deadline_ = now + ms_to_us(num_.remote.get_up_ms);
    set_step(KILO_WANT_STEP_GETTING_UP);
    step();
    return;
  }
  uint8_t at = 0;
  first_ = needs_posture(&at);
  if (first_ != 0) {
    const bool rest = first_ == KILO_POSTURE_REST;
    request::Answer a = take_posture(rest ? "rest" : "stand");
    if (!a.accepted) {
      format(what, sizeof what, "%s refused: the %s first refused: %s", name, rest ? "rest" : "stand", a.detail);
      refuse(what, a.reason);
      return;
    }
    phase_ = Phase::StandFirst;
    deadline_ = now + ms_to_us(num_.remote.stand_ms);
    set_step(KILO_WANT_STEP_STANDING_UP);
    return;
  }
  act();
}

void RemoteControl::step() {
  uint64_t now = clock_.now_us();
  switch (phase_) {
    case Phase::Idle:
      return;
    case Phase::StopMeasure:  // the self-measurement a key stopped: its end (STAND), then the key's action
      if (owner_.measuring() && now < deadline_) return;
      dispatch(now);
      return;
    case Phase::StopWalk: {
      if (owner_.walking() && now < deadline_) return;
      if (owner_.walking()) req_.abort_walk();  // the posture takes the legs anyway
      after_stops(now);
      return;
    }
    case Phase::StopTrick:
      if (owner_.playing() && now < deadline_) return;
      if (settle_us_ != 0) {  // the play ends as the transition starts: wait for its end
        settle_until_ = now + settle_us_;
        settle_us_ = 0;
      }
      if (now < settle_until_) {
        phase_ = Phase::Settle;
        return;
      }
      arrive();
      return;
    case Phase::Settle:
      if (now < settle_until_) return;
      arrive();
      return;
    case Phase::GetUp: {  // down: the checked get-up, then the key's move
      const char* name = key_->kind == Kind::Trick ? key_->name : key_->label;
      char what[192];
      if (owner_.getting_up()) {
        up_started_ = true;
        return;
      }
      if (up_started_) {  // it ran and ended
        const request::Answer up = righting_->ran();
        if (up.accepted) {
          got_up_ = true;
          arrive();
          return;
        }
        format(what, sizeof what, "%s refused: the get-up did not get him up: %s", name, up.detail);
        refuse(what, up.reason);
        return;
      }
      bool wait = false;
      const request::Answer a = righting_->start(asker(), key_->kind != Kind::Righting, &wait);
      if (a.accepted) {
        up_started_ = true;
        if (key_->kind == Kind::Righting) done("righting (the get-up)", false);
        return;
      }
      if (wait && now < deadline_) return;
      format(what, sizeof what, "%s refused: %s", name, a.detail);
      if (key_->kind == Kind::Trick && notes_ != nullptr) notes_->refused(key_->name, a.detail);
      refuse(what, a.reason);
      return;
    }
    case Phase::StandFirst: {  // sitting or resting: the planned stand, then the key's move
      if (owner_.posing_to(first_) && now < deadline_) return;
      if (posture_hook_->where() == first_) {
        act();
        return;
      }
      char what[160];
      format(what, sizeof what, "%s refused: he did not %s first", key_->kind == Kind::Trick ? key_->name : key_->label,
             first_ == KILO_POSTURE_REST ? "come to rest" : "stand up");
      refuse(what, KILO_KEY_REASON_OTHER);
      return;
    }
    case Phase::Plan: {  // the key's trick made a slice a pass (engine/maker.h)
      engine::PlanState s = maker_.state(ticket_);
      if (s == engine::PlanState::Planning && now < deadline_) return;
      if (s != engine::PlanState::Ready) {
        if (s == engine::PlanState::Planning) refused_trick("not made in time", KILO_KEY_REASON_MODEL);
        else refused_trick(maker_.why(ticket_), maker_.reason(ticket_));
        return;
      }
      play_made();
      return;
    }
    case Phase::MeasureStand: {  // the second C5: standing, then the self-measurement once he is still
      if (now < measure_from_ + ms_to_us(num_.remote.measure_settle_ms)) return;
      const request::Answer a = measure_->start();
      char what[112];
      if (a.accepted) {
        done("standing, measuring (about 2 minutes; any key stops it)", false);
      } else if (now >= deadline_) {
        format(what, sizeof what, "standing, measure refused: %s", a.detail);
        refuse(what, a.reason);
      }
      return;
    }
  }
}

void RemoteControl::stop_trick(uint8_t cause) {
  uint8_t ticks = player_.stop_ticks();
  req_.stop_play(tricks::TrickPlayer::kTrickStopTicks, cause);
  // the way back streamed (the player busy until he is there): nothing more to wait for; else the body's
  // own change to the end posture, its crossfade + 0.1 s
  settle_us_ = !player_.stopping() && ticks != 0 ? ticks_to_us(ticks) + 100000u : 0;
}

// "<trick> refused: <why>": the key refused. For the battery the maker's judge recorded the refused trick; any other
// why is recorded here.
void RemoteControl::refused_trick(const char* why, uint8_t reason) {
  char what[160];
  if (reason != KILO_KEY_REASON_BATTERY && notes_ != nullptr) notes_->refused(key_->name, why);
  format(what, sizeof what, "%s refused: %s", key_->name, why);
  refuse(what, reason);
}

void RemoteControl::start_trick() {
  const BodyState& s = link_.state();
  char what[96];
  if (s.has_telemetry && (s.telemetry.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) != 0) {
    format(what, sizeof what, "%s refused: on USB power (no battery)", key_->name);
    if (notes_ != nullptr) notes_->refused(key_->name, "usb_power (no battery)");
    refuse(what, KILO_KEY_REASON_USB_POWER);
    return;
  }
  if (!s.has_telemetry) {
    format(what, sizeof what, "%s refused: no TELEMETRY from the body", key_->name);
    if (notes_ != nullptr) notes_->refused(key_->name, "no TELEMETRY");
    refuse(what, KILO_KEY_REASON_NO_BODY);
    return;
  }
  // made from the model now, a slice a pass (the rear-up, engine/rear.h; the original firmware's, engine/
  // skill.h, from where the state estimate has him, over the last posture key); the move's battery is judged
  // as it is asked for (the maker's judge: Requests::battery_allows)
  engine::MakeAsk a;
  a.name = key_->name;
  a.from = posture_hook_->at();
  request::Answer made = req_.ask(request::Request::making(asker(), a));
  ticket_ = made.id;
  if (!made.accepted) {
    refused_trick(made.detail, made.reason);
    return;
  }
  set_step(KILO_WANT_STEP_MAKING);
  phase_ = Phase::Plan;
  deadline_ = clock_.now_us() + ms_to_us(num_.remote.plan_ms);
}

// The key's trick made: play it.
void RemoteControl::play_made() {
  char what[192];
  const engine::Made& made = *maker_.ready(ticket_);
  const tricks::Trick& t = *made.trick;
  request::Answer a = req_.ask(request::Request::play(asker(), t));
  if (!a.accepted) {
    refused_trick(a.detail, a.reason);
    return;
  }
  play_ = a.id;
  play_name_ = key_->name;
  uint32_t ticks = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &ticks);
  format(what, sizeof what, "%s started: %s, %u s; B6 stops it", key_->name, made.what,
         (unsigned)((ticks * KILO_TICK_MS + 500u) / 1000u));
  done(what, false);
}

bool RemoteControl::laptop_trick(const char* name) {
  const int i = engine::find_trick(name);
  if (i < 0) {
    logf(log_, LogLevel::Warn, "remote laptop: no trick %s", name);
    return false;
  }
  laptop_key_ = {0, "laptop", "", Kind::Trick, engine::trick_name(i), "trick"};
  return take(laptop_key_, 0, request::Asker::Laptop);
}

bool RemoteControl::laptop_posture(const char* name, int8_t balance) {
  // the names as static words (the caller's may be its own buffer)
  const char* n = str_eq(name, "stand") || str_eq(name, "balance") ? "stand"
                  : str_eq(name, "sit")                            ? "sit"
                  : str_eq(name, "rest")                           ? "rest"
                  : str_eq(name, "calib")                          ? "calib"
                                                                   : nullptr;
  if (n == nullptr) return false;
  laptop_key_ = {0, "laptop", "", Kind::Posture, n, "posture"};
  balance_ = str_eq(name, "balance") && balance < 0 ? (int8_t)1 : balance;
  const uint32_t before = actions_;
  if (!take(laptop_key_, 0, request::Asker::Laptop)) return false;
  return !(phase_ == Phase::Idle && actions_ != before && last_failed_);
}

void RemoteControl::lie_down() {
  if (phase_ != Phase::Idle) {  // on his way to lying already, by himself or by A7; any other wish cannot be done now
    if (key_->kind == Kind::Posture && str_eq(key_->name, own_key_.name)) return;
    refuse("refused: his motion sensor has failed: he lies down", KILO_KEY_REASON_NO_SENSOR);
  }
  take(own_key_, 0, request::Asker::Mind);
}

request::Answer RemoteControl::take_posture(const char* name) {
  char who[24];
  format(who, sizeof who, by_ == request::Asker::Key ? "remote %s" : "%s", key_->grid);
  return posture_hook_->posture(asker(), name, balance_, who);
}

void RemoteControl::act() {
  phase_ = Phase::Idle;
  char what[112];
  const char* why = nullptr;
  switch (key_->kind) {
    case Kind::Posture: {
      if (measure_next_) {  // the second C5: stand (the routine starts from STAND), then measure (step())
        measure_next_ = false;
        request::Answer a = take_posture("stand");
        if (!a.accepted) {
          format(what, sizeof what, "measure failed: stand refused: %s", a.detail);
          refuse(what, a.reason);
          return;
        }
        phase_ = Phase::MeasureStand;
        measure_from_ = clock_.now_us();
        deadline_ = measure_from_ + ms_to_us(num_.remote.measure_wait_ms);
        logf(log_, LogLevel::Info, "remote %s: standing, then the self-measurement", text_);
        return;
      }
      request::Answer a = take_posture(key_->name);
      calib_held_ = a.accepted && calib_key(*key_) && by_ == request::Asker::Key;
      format(what, sizeof what, "posture %s%s%s%s", key_->name, a.accepted ? "" : " refused: ",
             a.accepted ? "" : a.detail, calib_held_ ? " (C5 again: measure himself)" : "");
      if (a.accepted) done(what, false);
      else refuse(what, a.reason);
      return;
    }
    case Kind::Trick:
      start_trick();
      return;
    case Kind::Behaviour: {
      why = "no behaviour runner";
      const bool explore = explore_key(*key_);
      bool ok = behaviour_ != nullptr && behaviour_->start(asker(), explore, &why);
      const char* mode = explore ? "exploring" : "behaviour runner";
      if (ok && why != nullptr) format(what, sizeof what, "%s started (%s)", mode, why);
      else if (ok) format(what, sizeof what, "%s started", mode);
      else format(what, sizeof what, "%s failed: %s", mode, why);
      if (!ok && req_.reading().failed()) reason_ = KILO_KEY_REASON_NO_SENSOR;
      done(what, !ok);
      return;
    }
    case Kind::Righting: {  // (down: Phase::GetUp asked it) not down: the request path's refusal, and why
      bool wait = false;
      const request::Answer a = righting_->start(asker(), false, &wait);
      if (a.accepted) format(what, sizeof what, "righting (the get-up)");
      else format(what, sizeof what, "righting refused: %s", a.detail);
      reason_ = a.reason;
      done(what, !a.accepted);
      return;
    }
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed: {
      request::Answer w = req_.ask(request::Request::walking(asker(), walk_goal()));
      why = w.accepted ? nullptr : w.detail;
      if (why != nullptr) {
        reset_motion();
        format(what, sizeof what, "walk failed: %s", why);
        refuse(what, w.reason);
        return;
      }
      walk_ = w.id;
      walk_text(what, sizeof what);
      done(what, false);
      return;
    }
    default:
      done("no action on this key", false);
      return;
  }
}

}  // namespace remote
}  // namespace kilo
