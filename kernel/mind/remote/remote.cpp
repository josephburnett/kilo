#include "remote/remote.h"
#include "behaviour/tree.h"
#include "remote/client.h"
#include "util/dmath.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace remote {

const double kTrotSpeedFactors[kSpeedSteps] = {0.4, 0.7, 1.0, 1.25, 1.4};  // 57.6 .. 201.6 mm/s: 8, 8, 8, 10, 11-tick swings
// The walk and the crawl (remote.h; the feet's push with the trim -0.23 in the engine's
// own solver: kernel/host/tests/test_engine.cpp test_the_levels_are_honest prints it).
const double kWalkSpeedFactors[kSpeedSteps] = {0.4, 0.6, 0.8, 1.0, 1.1};
const double kCrawlSpeedFactors[kSpeedSteps] = {0.4, 0.6, 0.8, 1.0, 1.15};
const double kSteerLevels[kSteerSteps] = {0.25, 0.5, 1.0};

double speed_factor(const engine::Gait& p, int level) {
  int m = level < 0 ? -level : level;
  if (m < 1) m = 1;
  if (m > kSpeedSteps) m = kSpeedSteps;
  const double* f = engine::is_trot(p) ? kTrotSpeedFactors : str_eq(p.name, "crawl") ? kCrawlSpeedFactors : kWalkSpeedFactors;
  return f[m - 1];
}

int back_steps(const engine::Gait& p) { return engine::is_trot(p) ? kTrotBackSteps : kSpeedSteps; }
int default_level(const engine::Gait& p) { return engine::is_trot(p) ? 3 : 4; }

int matching_level(const engine::Gait& from, const engine::Gait& to, int level) {
  const int sign = level < 0 ? -1 : 1;
  const int most = sign < 0 ? back_steps(to) : kSpeedSteps;
  const double f = speed_factor(from, level);
  int best = 1;
  double best_d = 1e9;
  for (int m = 1; m <= most; m++) {
    double d = d_fabs(speed_factor(to, sign * m) - f);
    if (d < best_d - 1e-9) {
      best_d = d;
      best = m;
    }
  }
  return sign * best;
}

namespace {
constexpr uint64_t kTrickStopWaitUs = 6000000;  // a stopped trick's end (the body leaving the stream; the rear-up lands the way it went up)
// A key's trick made within this, or the key fails. The most work one takes: hi, about 40000
// rest steps (its way in, the engine's way back from its paw put down, the landings), at most kPassRestSteps
// a loop pass: about 0.8 s on the Pi (19 us a step), 2.5 s in the host tests' 4 ms passes.
constexpr uint64_t kPlanUs = 6000000;

int iabs(int v) { return v < 0 ? -v : v; }

// "55.6": one decimal, as the walker logs its speed
void format_speed(char* buf, uint32_t cap, double mm_s) { format_fixed(buf, cap, d_iround(mm_s * 10.0), 1); }

bool stop_key(const Key& k) { return k.kind == Kind::Posture && (str_eq(k.name, "stand") || str_eq(k.name, "rest")); }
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

double stop_timeout_s(double period_ms) {
  if (period_ms <= 0) {  // the slowest gait's cycle at its default speed
    for (const engine::Gait& p : engine::kGaitTable) {
      double t = (double)engine::timing(p, engine::default_speed(p)).period_ms;
      if (t > period_ms) period_ms = t;
    }
  }
  return 2 * period_ms / 1000.0 + 3.5;  // walker.py stop_timeout(): the stride's ramp-down is up to 2 s
}

RemoteControl::RemoteControl(SerialLink& link, request::Requests& requests, Clock& clock, Log& log)
    : link_(link), req_(requests), walker_(requests.walker()), player_(requests.player()), maker_(requests.maker()),
      clock_(clock), log_(log), pattern_(engine::find_gait("walk")) {}

request::Asker RemoteControl::asker() const {
  return laptop_ ? request::Asker::Laptop : request::Asker::Key;
}

bool RemoteControl::direction(engine::Direction* d) const {
  if (!walking_ || !walker_.active()) return false;
  *d = dir();
  return true;
}

double RemoteControl::speed_mm_s() const {
  return speed_factor(*pattern_, level_) * (double)engine::default_speed(*pattern_);
}

// What the level walks at, with the trim the gait walks straight with (the log's real mm/s).
engine::Timing RemoteControl::timing_now() const {
  const planner::real v = (planner::real)speed_mm_s();
  return engine::timing(*pattern_, v, dir(), 0, walker_.straight_trim(*pattern_, v));
}

// The steer levels allowed now: the trot's long swing (+4, +5) at most kTrotFastSteerSteps.
int RemoteControl::steer_most() const {
  return engine::is_trot(*pattern_) && level_ > kTrotLongFrom - 1 ? kTrotFastSteerSteps : kSteerSteps;
}

// The fastest backward level of the gait in use (the trot's is capped).
int RemoteControl::forward_most() const { return kSpeedSteps; }
int RemoteControl::back_most() const { return back_steps(*pattern_); }

void RemoteControl::key_seen(const Key& key) {
  if (!calib_key(key)) calib_held_ = false;
}

bool RemoteControl::calib_held() const {
  const Goal* g = const_cast<SerialLink&>(link_).goal(KILO_MSG_SET_POSTURE);
  return calib_held_ && g != nullptr && g->len >= 2 && g->payload[1] == KILO_POSTURE_CALIB;
}

double RemoteControl::steer_value() const {
  if (steer_ == 0 || heading_ != Heading::Straight) return 0;
  double v = kSteerLevels[iabs(steer_) - 1];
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
  g.balance = true;
  g.steer = (planner::real)steer_value();
  return g;
}

engine::Direction RemoteControl::dir() const {
  if (heading_ == Heading::Left) return engine::Direction::Left;
  if (heading_ == Heading::Right) return engine::Direction::Right;
  return level_ > 0 ? engine::Direction::Forward : engine::Direction::Back;
}

int RemoteControl::mode() const {
  const BodyState& s = link_.state();
  return s.has_telemetry ? s.telemetry.mode : -1;
}

// Anything on the legs to stop first: the walker, or the body still in mode STREAM.
bool RemoteControl::body_walking() const { return walker_.active() || mode() == KILO_MODE_STREAM; }

// The remote's own walk is going on; when it has ended (by a key or by
// itself), the level and heading go back to the start.
bool RemoteControl::walking() {
  if (walking_ && walker_.active()) return true;
  if (walking_) reset_motion();
  return false;
}

void RemoteControl::reset_motion() {
  walking_ = false;
  level_ = default_level(*pattern_);
  heading_ = Heading::Straight;
  steer_ = 0;
}

void RemoteControl::perform(const Key& key, uint16_t arg) { take(key, arg, false); }

void RemoteControl::take(const Key& key, uint16_t arg, bool laptop) {
  if (key.kind == Kind::Freeze) {  // at once, ahead of everything: the wish cleared
    freeze(key, arg);
    return;
  }
  if (phase_ == Phase::MeasureStand) {  // any key, C5 too, ends the wait to measure
    replaced(key);
  } else if (phase_ != Phase::Idle) {
    // the same key again while its own wish is on its way: it is the wish already (no restart)
    if (key_ != nullptr && laptop == laptop_ && str_eq(key.grid, key_->grid) && str_eq(key.name, key_->name)) {
      char d[48];
      if (laptop) format(d, sizeof d, "laptop (0x00, %s)", key.name);
      else describe(arg, d, sizeof d);
      logf(log_, LogLevel::Info, "remote %s: already on its way (the first press goes on)", d);
      outcome(&key, arg, KILO_KEY_OUTCOME_DONE, KILO_KEY_REASON_NONE, "already on its way (the first press goes on)");
      return;
    }
    replaced(key);
  }
  begin(key, arg, laptop);
}

// The key on its way (not started yet) gives way to a newer one: its outcome REPLACED (the wish's own end is
// the newer key's ask, state/want.h); what it asked of the maker is let go. What it set going to get there (a
// walk's stop, a trick's way back, the get-up, the stand) goes on: the newer key's way starts from there.
void RemoteControl::replaced(const Key& by) {
  char why[48];
  format(why, sizeof why, "replaced by %s", by.grid);
  logf(log_, LogLevel::Info, "remote %s: %s%s", text_, note_, why);
  outcome(key_, arg_, KILO_KEY_OUTCOME_REPLACED, KILO_KEY_REASON_NONE, why);
  req_.release(ticket_);
  ticket_ = 0;
  phase_ = Phase::Idle;
  measure_next_ = false;
}

void RemoteControl::poll() {
  step();
  bool battery = false;
  const char* refused = behaviour_ != nullptr ? behaviour_->trick_refused(&battery) : nullptr;
  if (refused != nullptr) {  // the trick A5 asked for did not play: the key refused, as it comes
    failures_++;
    if (battery) battery_refusals_++;
    logf(log_, LogLevel::Warn, "remote %s: %s", asked_text_, refused);
    outcome(key_for(key_command(asked_arg_)), asked_arg_, KILO_KEY_OUTCOME_REFUSED,
            battery ? KILO_KEY_REASON_BATTERY : KILO_KEY_REASON_MODEL, refused);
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
  format(last_, sizeof last_, "%s%s", note_, what);
  logf(log_, failed ? LogLevel::Warn : LogLevel::Info, "remote %s: %s", text_, last_);
  const uint8_t reason =
      failed ? (reason_ != KILO_KEY_REASON_NONE ? reason_ : (uint8_t)KILO_KEY_REASON_OTHER) : (uint8_t)KILO_KEY_REASON_NONE;
  outcome(key_, arg_, failed ? KILO_KEY_OUTCOME_REFUSED : KILO_KEY_OUTCOME_DONE, reason, last_);
  if (want_ != nullptr) want_->end(failed ? KILO_WANT_STEP_REFUSED : KILO_WANT_STEP_STARTED, reason, last_);
  reason_ = KILO_KEY_REASON_NONE;
}

void RemoteControl::refuse(const char* what, uint8_t reason) {
  reason_ = reason;
  done(what, true);
}

void RemoteControl::outcome(const Key* key, uint16_t arg, uint8_t outcome, uint8_t reason, const char* detail) {
  if (events_ == nullptr) return;
  events_->key_outcome(arg, key != nullptr ? key->grid : "?", key != nullptr ? key->label : "", outcome, reason,
                       detail);
}

// The walk as it now is ("walk forward (trot) 55.6 mm/s, steering left 1").
void RemoteControl::walk_done(const char* suffix, const char* prefix) {
  char what[112], v[16], st[24];
  engine::Timing t = timing_now();
  format_speed(v, sizeof v, (double)t.speed_mm_s);
  steer_text(st, sizeof st);
  format(what, sizeof what, "%swalk %s (%s) %s mm/s%s%s", prefix, engine::direction_name(dir()), pattern_->name, v,
         st, suffix);
  done(what, false);
}

void RemoteControl::freeze(const Key& key, uint16_t arg) {
  if (want_ != nullptr) want_->end(KILO_WANT_STEP_CLEARED, KILO_KEY_REASON_NONE, "C7 cleared it");
  if (phase_ != Phase::Idle) {  // the action on its way: cancelled (its posture or walk never goes out)
    logf(log_, LogLevel::Info, "remote %s: cancelled (C7 froze Kilo)", text_);
    outcome(key_, arg_, KILO_KEY_OUTCOME_CANCELLED, KILO_KEY_REASON_NONE, "C7 froze Kilo");
    req_.release(ticket_);
    ticket_ = 0;
    phase_ = Phase::Idle;
  }
  cur_ = key;
  key_ = &cur_;
  laptop_ = false;
  arg_ = arg;
  note_ = "";
  describe(arg, text_, sizeof text_);
  if (frozen_) {
    done("frozen already: only B6 or A7 act now", false);
    return;
  }
  char what[112] = "frozen (";
  uint32_t n = 8;
  auto part = [&](const char* s) {
    n += format(what + n, sizeof what - n, "%s%s", n > 8 ? ", " : "", s);
  };
  if (req_.intent_active()) {  // a posture move or the get-up: its move stopped, the intent dropped
    req_.cancel_intent("C7 froze Kilo");
    part("posture move stopped");
  }
  bool trick = player_.busy();
  if (walker_.active()) {  // the quick stop: the feet down where they are, the legs squared up, STANCE
    req_.halt_walk();
    part("walk: the quick stop");
  }
  if (measure_ != nullptr && measure_->active()) {  // into STAND
    measure_->stop(text_);
    part("measurement stopped: standing");
  }
  if (behaviour_ != nullptr && behaviour_->active()) {  // its own trick is cancelled as it stops
    behaviour_->stop();
    part("behaviour runner stopped");
  }
  if (trick) {
    stop_trick(KILO_STOP_CAUSE_ASKED);  // over its stop_ticks: rear_up comes down to SIT
    part("trick stopped");
  }
  if (n == 8) part("holding the posture");
  format(what + n, sizeof what - n, "): only B6 or A7 act now");
  reset_motion();
  frozen_ = true;
  calib_held_ = false;
  done(what, false);
}

void RemoteControl::begin(const Key& key, uint16_t arg, bool laptop) {
  cur_ = key;
  key_ = &cur_;
  laptop_ = laptop;
  if (!laptop) balance_ = -1;
  arg_ = arg;
  note_ = "";
  got_up_ = false;
  up_started_ = false;
  if (laptop) format(text_, sizeof text_, "laptop (0x00, %s)", key.name);
  else describe(arg, text_, sizeof text_);
  uint64_t now = clock_.now_us();
  if (want_ != nullptr)
    want_->ask(want_kind(key), (uint8_t)asker(), laptop ? 0 : arg, key.grid, key.name[0] != 0 ? key.name : key.label,
               (uint32_t)(now / 1000u));
  if (frozen_) {  // C7's hold: B6 and A7 end it; every other key is refused (the refused signal)
    if (!stop_key(key)) {
      refuse("refused: frozen (C7): only B6 or A7 act now", KILO_KEY_REASON_FROZEN);
      return;
    }
    frozen_ = false;
    note_ = "unfrozen, ";
  }
  measure_next_ = calib_key(key) && calib_held();  // C5 again, no key between: the self-measurement
  calib_held_ = false;
  if (measure_ != nullptr && measure_->active()) {  // every key stops it first (into STAND)
    measure_->stop(text_);
    if (calib_key(key)) {
      measure_next_ = false;
      done("measurement stopped: standing", false);
      return;
    }
    note_ = "measurement stopped, ";  // then the key's own action, once it has ended
    set_step(KILO_WANT_STEP_STOPPING);
    phase_ = Phase::StopMeasure;
    deadline_ = now + kTrickStopWaitUs;
    return;
  }
  dispatch(now);
}

bool RemoteControl::trick_under_way() const {
  if (key_ != nullptr && key_->kind == Kind::Trick && phase_ != Phase::Idle) return true;
  return play_ != 0 && player_.busy() && player_.result().play == play_;
}

void RemoteControl::played(uint32_t play) {
  play_ = play;
  play_name_ = key_->name;
}

bool RemoteControl::getting_up() const { return righting_ != nullptr && righting_->running(); }

// The move starts from standing (a walk; a named move the maker makes only from standing) and he sits or rests
// (by the state estimate; moving or not known, the posture he was last put in).
bool RemoteControl::needs_stand(uint8_t* where) const {
  if (posture_hook_ == nullptr) return false;
  uint8_t at = posture_hook_->where();
  if (at == 0) at = at_;
  *where = at;
  if (at != KILO_POSTURE_SIT && at != KILO_POSTURE_REST) return false;
  switch (key_->kind) {
    case Kind::Trick: return !engine::Maker::starts_from(key_->name, at);
    case Kind::Gait:
    case Kind::Turn:
    case Kind::Speed: return !engine::Walker::starts_from(at);
    default: return false;
  }
}

// The key's own action (begin(): frozen and the self-measurement dealt with).
void RemoteControl::dispatch(uint64_t now) {
  phase_ = Phase::Idle;
  const Key& key = *key_;
  if (behaviour_ != nullptr && behaviour_->active()) {
    if (key.kind == Kind::Behaviour) {  // A5 again: one of the random mode's tricks (behaviour/alive.h)
      const char* what = nullptr;
      bool ok = behaviour_->trick(&what);
      format(asked_text_, sizeof asked_text_, "%s", text_);
      asked_arg_ = arg_;
      done(what != nullptr ? what : ok ? "random mode: a trick" : "random mode: no trick", !ok);
      return;
    }
    // a trick key plays its trick and the random mode goes on after it (the runner holds off meanwhile:
    // trick_under_way()); every other key ends the random mode and does its own action
    if (key.kind != Kind::Trick) {
      behaviour_->stop();
      note_ = "behaviour runner stopped, ";
    }
  }
  switch (key.kind) {
    case Kind::Posture:
      if (posture_hook_ != nullptr && !walking() && posture_hook_->on_its_way(key.name)) {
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
      if (trick_under_way() && str_eq(play_name_, key.name)) {  // the same trick's key again: it goes on
        char what[96];
        format(what, sizeof what, "%s is playing already (B6 or C7 stop it)", key.name);
        done(what, false);
        return;
      }
      stop_then_arrive(now);  // another trick under way comes down by its landing first, then this one
      return;
    case Kind::Gait: {
      const engine::Gait* p = engine::find_gait(key.name);
      if (p == nullptr) {
        refuse("walk failed: no such gait", KILO_KEY_REASON_WALK);
        return;
      }
      if (walking()) {
        // the direction kept (it changes only through a stop), the steer back to neutral; the gait in
        // use out of a turn in place: straight forward
        bool same = p == pattern_;
        int was_level = level_, was_steer = steer_;
        Heading was_heading = heading_;
        if (!same) level_ = matching_level(*pattern_, *p, level_);  // the nearest factor (into the trot backward: -3 at most)
        pattern_ = p;
        steer_ = 0;
        if (same && heading_ != Heading::Straight) {
          heading_ = Heading::Straight;
          level_ = iabs(level_);
        }
        if (same && level_ == was_level && heading_ == was_heading && steer_ == was_steer) {
          walk_done(": unchanged");
          return;
        }
        act();
        return;
      }
      reset_motion();
      pattern_ = p;
      level_ = default_level(*p);
      break;  // a trick first, then the walk (act)
    }
    case Kind::Turn: {
      Heading h = str_eq(key.name, "left") ? Heading::Left : Heading::Right;
      if (walking()) {
        if (heading_ != Heading::Straight) {  // turning in place: the other key turns the other way
          if (heading_ == h) {
            walk_done(": unchanged");
            return;
          }
          heading_ = h;
          act();
          return;
        }
        // walking forward or backward: steer a level that way, without stopping (the trot at +4, +5: one)
        int most = steer_most();
        int sv = h == Heading::Left ? (steer_ < most ? steer_ + 1 : steer_) : (steer_ > -most ? steer_ - 1 : steer_);
        if (sv == steer_) {
          walk_done(most < kSteerSteps ? ": already the tightest at this speed" : ": already the tightest");
          return;
        }
        steer_ = sv;
        act();
        return;
      }
      reset_motion();
      heading_ = h;
      break;
    }
    case Kind::Speed: {
      // The driving rules: the direction changes only through a stop, so the
      // speed keys never stop or reverse a walk; and every press sets the steer back to neutral.
      bool up = str_eq(key.name, "faster");
      if (!walking()) {  // standing or another still posture: B7 forward, B5 backward, at the slowest level
        reset_motion();
        level_ = up ? 1 : -1;
        break;  // a trick first, then the walk (act), in the gait last used
      }
      if (heading_ != Heading::Straight) {  // turning in place: straight forward (B7) or backward (B5) at once
        heading_ = Heading::Straight;
        level_ = up ? 1 : -1;
        steer_ = 0;
        request::Answer a = req_.ask(request::Request::walking(asker(), walk_goal()));
        if (!a.accepted) {  // refused: the walk's state starts over
          reset_motion();
          char what[96];
          format(what, sizeof what, "turn ended: walk failed: %s", a.detail);
          refuse(what, KILO_KEY_REASON_WALK);
          return;
        }
        walk_done("", "turn ended: ");
        return;
      }
      // forward: B7 faster, B5 slower; backward: B5 faster, B7 slower; each clamped, never through zero
      const bool forward = level_ > 0;
      const bool quicker = up == forward;
      const int most = forward ? forward_most() : back_most();
      int m = iabs(level_);
      m = quicker ? (m < most ? m + 1 : most) : (m > 1 ? m - 1 : 1);
      const int l = forward ? m : -m;
      const char* end = "";
      if (l == level_)
        end = quicker ? (forward ? ": already the fastest forward" : ": already the fastest back")
                      : (forward ? ": already the slowest forward" : ": already the slowest back");
      const bool changed = l != level_ || steer_ != 0;
      level_ = l;
      steer_ = 0;
      const char* why = nullptr;
      if (changed) {
        request::Answer a = req_.ask(request::Request::walking(asker(), walk_goal()));
        if (!a.accepted) why = a.detail;
      }
      char factor[16], v[16], what[160];
      behaviour::format_g(factor, sizeof factor, speed_factor(*pattern_, level_));
      engine::Timing t = timing_now();
      format_speed(v, sizeof v, (double)t.speed_mm_s);
      format(what, sizeof what, "speed %s%sx (%s %s mm/s %s)%s%s%s", level_ < 0 ? "-" : "", factor, pattern_->name, v,
             engine::direction_name(dir()), end, why != nullptr ? ": walk failed: " : "", why != nullptr ? why : "");
      if (why != nullptr) reason_ = KILO_KEY_REASON_WALK;
      done(what, why != nullptr);
      return;
    }
    default:
      done("no action on this key", false);
      return;
  }
  // A walk from still: a playing trick is stopped first
  after_stops(now);
}

// The quick stop of a walk (planner/plan.h halt()), waited for, then a trick stopped, then arrive(). A get-up
// is not stopped: arrive() waits for it.
void RemoteControl::stop_then_arrive(uint64_t now) {
  reset_motion();
  if (body_walking() && !getting_up()) {
    set_step(KILO_WANT_STEP_STOPPING);
    req_.halt_walk();
    double period = walker_.active() ? (double)walker_.solver().timing().period_ms : 0.0;
    phase_ = Phase::StopWalk;
    deadline_ = now + (uint64_t)(stop_timeout_s(period) * 1e6);
    return;
  }
  phase_ = Phase::StopWalk;
  deadline_ = now;
  step();
}

// A trick playing (not the get-up's move) comes down the safe way, its crossfade settles, then arrive().
void RemoteControl::after_stops(uint64_t now) {
  if (player_.busy() && !getting_up()) {
    set_step(KILO_WANT_STEP_STOPPING);
    stop_trick();
    phase_ = Phase::StopTrick;
    deadline_ = now + kTrickStopWaitUs;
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
  if (move_key(*key_) && posture_hook_ != nullptr && (posture_hook_->down() != nullptr || getting_up())) {
    if (key_->kind == Kind::Righting && up_started_ == false && getting_up()) {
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
    deadline_ = now + kGetUpWaitUs;
    set_step(KILO_WANT_STEP_GETTING_UP);
    step();
    return;
  }
  uint8_t at = 0;
  if (needs_stand(&at)) {
    request::Answer a = take_posture("stand");
    if (!a.accepted) {
      format(what, sizeof what, "%s refused: the stand first refused: %s", name, a.detail);
      refuse(what, a.reason != KILO_KEY_REASON_NONE ? a.reason : (uint8_t)KILO_KEY_REASON_OTHER);
      return;
    }
    logf(log_, LogLevel::Info, "remote %s: he %s: the planned stand first, then %s", text_,
         at == KILO_POSTURE_REST ? "rests" : "sits", name);
    phase_ = Phase::StandFirst;
    deadline_ = now + kStandFirstUs;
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
      if (measure_ != nullptr && measure_->active() && now < deadline_) return;
      dispatch(now);
      return;
    case Phase::StopWalk: {
      if (walker_.active() && now < deadline_) return;
      if (walker_.active()) req_.abort_walk();  // the posture takes the legs anyway
      after_stops(now);
      return;
    }
    case Phase::StopTrick:
      if (player_.busy() && now < deadline_) return;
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
      if (getting_up()) {
        up_started_ = true;
        return;
      }
      if (up_started_) {  // it ran and ended
        bool battery = false;
        const char* why = righting_->failed(&battery);
        if (why == nullptr) {
          got_up_ = true;
          logf(log_, LogLevel::Info, "remote %s: up: now %s", text_, name);
          arrive();
          return;
        }
        format(what, sizeof what, "%s refused: the get-up did not get him up: %s", name, why);
        if (battery) battery_refusals_++;
        refuse(what, battery ? KILO_KEY_REASON_BATTERY : KILO_KEY_REASON_FALLEN);
        return;
      }
      bool wait = false;
      const char* why = righting_ != nullptr ? righting_->start(asker(), key_->kind != Kind::Righting, &wait)
                                             : "no get-up in this mind";
      if (why == nullptr) {
        up_started_ = true;
        if (key_->kind == Kind::Righting) done("righting (the get-up; C7 stops it)", false);
        else logf(log_, LogLevel::Info, "remote %s: he is down: the get-up first, then %s", text_, name);
        return;
      }
      if (wait && now < deadline_) return;
      format(what, sizeof what, "%s refused: %s", name, why);
      if (key_->kind == Kind::Trick && notes_ != nullptr) notes_->refused(key_->name, why);
      refuse(what, KILO_KEY_REASON_FALLEN);
      return;
    }
    case Phase::StandFirst: {  // sitting or resting: the planned stand, then the key's move
      if (posture_hook_->on_its_way("stand") && now < deadline_) return;
      if (posture_hook_->where() == KILO_POSTURE_STAND) {
        at_ = KILO_POSTURE_STAND;
        act();
        return;
      }
      char what[160];
      format(what, sizeof what, "%s refused: he did not stand up first", key_->kind == Kind::Trick ? key_->name : key_->label);
      refuse(what, KILO_KEY_REASON_OTHER);
      return;
    }
    case Phase::Plan: {  // the key's trick made a slice a pass (engine/maker.h)
      engine::PlanState s = maker_.state(ticket_);
      if (s == engine::PlanState::Planning && now < deadline_) return;
      if (s != engine::PlanState::Ready) {
        refused_trick(s == engine::PlanState::Planning ? "not made in time" : maker_.why(ticket_), KILO_KEY_REASON_MODEL);
        return;
      }
      play_made();
      return;
    }
    case Phase::MeasureStand: {  // the second C5: standing, then the self-measurement once he is still
      if (now < measure_from_ + kMeasureSettleUs) return;
      const char* why = measure_ != nullptr ? measure_->start() : "no self-measurement";
      char what[112];
      if (why == nullptr) {
        done("standing, measuring (about 2 minutes; any key stops it)", false);
      } else if (now >= deadline_) {
        format(what, sizeof what, "standing, measure refused: %s", why);
        bool battery = measure_ != nullptr && measure_->refused_battery();
        if (battery) battery_refusals_++;
        refuse(what, battery ? KILO_KEY_REASON_BATTERY : KILO_KEY_REASON_OTHER);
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

// "<trick> refused: <why>": the key refused. A battery refusal counts in battery_refusals() (the Mind's eyes;
// the maker's judge recorded the refused trick); any other why is recorded here.
void RemoteControl::refused_trick(const char* why, uint8_t reason) {
  char what[160];
  if (reason == KILO_KEY_REASON_BATTERY) battery_refusals_++;
  else if (notes_ != nullptr) notes_->refused(key_->name, why);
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
  engine::MoveAsk a;
  a.name = key_->name;
  a.who = laptop_ ? engine::Asker::Laptop : engine::Asker::Key;
  uint8_t seen = posture_hook_ != nullptr ? posture_hook_->where() : 0;
  if (seen != 0) at_ = seen;
  a.at = at_;
  request::Answer made = req_.ask(request::Request::making(asker(), a));
  ticket_ = made.id;
  if (!made.accepted) {
    refused_trick(made.detail, made.reason);
    return;
  }
  set_step(KILO_WANT_STEP_MAKING);
  phase_ = Phase::Plan;
  deadline_ = clock_.now_us() + kPlanUs;
}

// The key's trick made: play it.
void RemoteControl::play_made() {
  char what[192];
  const engine::Made& made = *maker_.ready(ticket_);
  const tricks::Trick& t = *made.trick;
  request::Answer a = req_.ask(request::Request::play(asker(), t));
  if (!a.accepted) {
    refused_trick(a.detail, KILO_KEY_REASON_MODEL);
    return;
  }
  played(a.id);
  uint32_t ticks = 0;
  tricks::total_ticks(t, tricks::kSpeedUnity, &ticks);
  format(what, sizeof what, "%s started: %s, %u s; B6 or C7 stop it", key_->name, made.what,
         (unsigned)((ticks * KILO_TICK_MS + 500u) / 1000u));
  done(what, false);
}

bool RemoteControl::laptop_trick(const char* name) {
  int i = engine::find_skill(name);
  if (i < 0) {
    logf(log_, LogLevel::Warn, "remote laptop: no trick %s", name);
    return false;
  }
  laptop_key_ = {0, "laptop", "", Kind::Trick, engine::kSkills[i].name, "trick"};
  take(laptop_key_, 0, true);
  return true;
}

bool RemoteControl::laptop_posture(const char* name, int8_t balance) {
  // the names as static words (the caller's may be its own buffer)
  const char* n = str_eq(name, "stand") || str_eq(name, "balance") ? "stand"
                  : str_eq(name, "sit")                            ? "sit"
                  : str_eq(name, "rest")                           ? "rest"
                                                                   : nullptr;
  if (n == nullptr) return false;
  laptop_key_ = {0, "laptop", "", Kind::Posture, n, "posture"};
  balance_ = str_eq(name, "balance") && balance < 0 ? (int8_t)1 : balance;
  const uint32_t before = actions_;
  take(laptop_key_, 0, true);
  return !(phase_ == Phase::Idle && actions_ != before && last_failed_);
}

request::Answer RemoteControl::take_posture(const char* name) {
  int code = posture_code(name);  // where the next trick starts from (engine/skill.h): stand, sit or rest
  at_ = code == KILO_POSTURE_STAND || code == KILO_POSTURE_SIT || code == KILO_POSTURE_REST ? (uint8_t)code
                                                                                              : engine::kOwnPosture;
  if (posture_hook_ != nullptr) {
    char who[24];
    format(who, sizeof who, laptop_ ? "laptop" : "remote %s", key_->grid);
    return posture_hook_->posture(asker(), name, balance_, who);
  }
  if (code < 0) {
    request::Answer a;
    a.reason = KILO_KEY_REASON_OTHER;
    a.detail = "no such posture";
    return a;
  }
  return req_.ask(request::Request::goal(asker(), (uint8_t)code,
                                         code == KILO_POSTURE_LIMP ? request::Check::Limp : request::Check::Unchecked, 0,
                                         0, true));
}

void RemoteControl::act() {
  phase_ = Phase::Idle;
  char what[96];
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
        deadline_ = measure_from_ + kMeasureWaitUs;
        logf(log_, LogLevel::Info, "remote %s: standing, then the self-measurement", text_);
        return;
      }
      request::Answer a = take_posture(key_->name);
      calib_held_ = a.accepted && calib_key(*key_);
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
      bool ok = behaviour_ != nullptr && behaviour_->start(&why);
      if (ok && why != nullptr) format(what, sizeof what, "behaviour runner started (%s)", why);
      else if (ok) format(what, sizeof what, "behaviour runner started");
      else format(what, sizeof what, "behaviour runner failed: %s", why);
      done(what, !ok);
      return;
    }
    case Kind::Righting: {  // (down: Phase::GetUp asked it) not down: the request path's refusal, and why
      bool wait = false;
      why = righting_ != nullptr ? righting_->start(asker(), false, &wait) : "no righting";
      if (why == nullptr) format(what, sizeof what, "righting (the get-up; C7 stops it)");
      else format(what, sizeof what, "righting refused: %s", why);
      if (why != nullptr) reason_ = KILO_KEY_REASON_WALK;
      done(what, why != nullptr);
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
        refuse(what, KILO_KEY_REASON_WALK);
        return;
      }
      walking_ = true;
      at_ = KILO_POSTURE_STAND;  // a walk ends standing
      walk_done("");
      return;
    }
    default:
      done("no action on this key", false);
      return;
  }
}

}  // namespace remote
}  // namespace kilo
