#include "guard/guard.h"
#include "proto/kilo_names.h"
#include "remote/remote.h"
#include "util/dmath.h"
#include "util/fmt.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace guard {

namespace {
// The gaits that turn round slowly, so very close they only stop: the crawl (its strides 0.5 mm a
// tick: 4 s to walk back) and the trot (0.75 mm a tick: 0.7 s from 144 mm/s, 1.5 s from a 50 mm
// stride, while the quick stop has him still in 0.2 to 0.6 s).
bool turns_slowly(const char* gait) { return str_eq(gait, "crawl") || str_eq(gait, "trot"); }
}  // namespace

const char* eyes_name(Eyes e) {
  switch (e) {
    case Eyes::Blue: return "blue";
    case Eyes::Red: return "red";
    case Eyes::Orange: return "orange";
    default: return "green";
  }
}

const char* action_name(Action a) {
  switch (a) {
    case Action::Stopping: return "stopping";
    case Action::Backing: return "backing";
    case Action::Holding: return "holding";
    default: return "watch";
  }
}

const char* still_name(intent::State s) {
  switch (s) {
    case intent::State::Standing: return "standing";
    case intent::State::Sitting: return "sitting";
    case intent::State::Resting: return "lying";
    default: return "moving";
  }
}

double stop_way_mm(const planner::BodyModel& m, const char* gait, double v) {
  if (v <= 0) return 0;
  if (str_eq(gait, "crawl")) return m.stop.crawl_mm;  // slow: the lean as the legs square up, not the speed
  double a = str_eq(gait, "walk") ? m.stop.walk_decel_mm_s2 : m.stop.trot_decel_mm_s2;
  return m.stop.slack_mm + v * v / (2 * a);
}

double react_s(const planner::BodyModel& m, const ModelNumbers& n) {
  double ms = n.loops.range.min_readings * n.params.us_period_ticks * KILO_TICK_MS + (double)m.link_ms +
              m.feed.replan_ahead_ticks * KILO_TICK_MS + (double)m.servo_lag_ms + (double)m.servo_tau_ms +
              n.loops.guard.react_margin_ms;
  return ms / 1000;
}

double blue_mm(const planner::BodyModel& m, const ModelNumbers& n, const char* gait, double v) {
  double b = n.loops.guard.stop_gap_mm + (v > 0 ? v * react_s(m, n) + stop_way_mm(m, gait, v) : 0);
  return b < n.loops.range.ahead_min_mm ? n.loops.range.ahead_min_mm : b;
}

// ---- the guard ------------------------------------------------------------------------------

DistanceGuard::DistanceGuard(SerialLink& link, request::Requests& requests, Clock& clock,
                             const state::Sensed& sensed, const ModelNumbers& n)
    : link_(link), req_(requests), owner_(requests.owner()), walker_(requests.walker()), clock_(clock), sensed_(sensed),
      numbers_(n), n_(n.loops.guard), range_(sensed.range), blue_(range_.numbers().stand_blue_mm), red_(range_.numbers().stand_red_mm),
      blue_walk_(range_.numbers().ahead_min_mm) {}

void DistanceGuard::set_enabled(bool on) {
  if (on == on_) return;
  on_ = on;
  if (!on && action_ != Action::Watch) set_action(Action::Watch, "the guard was switched off");
  did(KILO_GUARD_EVENT_SWITCHED, "");
}

// What the walker does now, as the guard sees it: the forward walk's speed and gait in *v, *gait.
DistanceGuard::Walk DistanceGuard::walk_kind(double* v, const char** gait) const {
  if (!owner_.walking()) return Walk::None;
  if (walker_.solver().stopping() && walker_.phase() == engine::WalkPhase::Streaming) return Walk::Stopping;
  const engine::WalkGoal& g = walker_.goal();
  switch (g.direction) {
    case engine::Direction::Forward: {
      double s = walker_.phase() == engine::WalkPhase::Streaming ? (double)walker_.solver().timing().speed_mm_s
                                                                    : (double)g.speed_mm_s;
      if (s < 0) s = (double)engine::default_speed(walker_.solver().model(), *g.gait);
      *v = s;
      *gait = g.gait->name;
      return Walk::Forward;
    }
    case engine::Direction::Left:
    case engine::Direction::Right: return Walk::Turn;
    case engine::Direction::Back: return Walk::Back;
    default: return Walk::Other;
  }
}

bool DistanceGuard::forward_walk(double* v, const char** gait) const { return walk_kind(v, gait) == Walk::Forward; }

void DistanceGuard::did(uint8_t event, const char* why) {
  kilo_rec_guard_t r = {};
  r.event = event;
  r.on = on_ ? 1 : 0;
  r.zone = (uint8_t)zone_, r.action = (uint8_t)action_, r.seen = (uint8_t)range_.last();
  r.close = range_.close_hold() ? 1 : 0;
  r.range = range_.has() ? (int16_t)d_iround(range_.mm()) : (int16_t)-1;
  r.raw = range_.raw();
  r.blue = (int16_t)d_iround(blue_), r.red = (int16_t)d_iround(red_), r.floor_from = (int16_t)d_iround(sensed_.floor_mm);
  r.speed = (int16_t)d_iround(v_);
  if (host_ != nullptr) host_->guard_did(r, why, gait_);
}

// Said each time what the guard makes of it changes: the state and the reason (not the
// readings themselves, which change every sample).
void DistanceGuard::decide(const char* state, const char* reason) {
  char key[sizeof decided_];
  format(key, sizeof key, "%s: %s", state, reason);
  if (str_eq(key, decided_)) return;
  format(decided_, sizeof decided_, "%s", key);
  did(KILO_GUARD_EVENT_DECIDED, key);
}

double DistanceGuard::ahead_mm() {
  double v = 0;
  const char* gait = "";
  const bool fwd = forward_walk(&v, &gait);
  if (action_ == Action::Watch) {  // acting or holding, the speed when the guard acted holds the walking thresholds
    v_ = fwd ? v : 0;
    gait_ = fwd ? gait : "";
  }
  // the walking thresholds are in force while walking forward, and through the guard's own stop and back-off
  // of a forward walk; once the walk has ended (holding, standing, sitting), and turning or backward, the still ones
  walking_ = (action_ == Action::Watch || action_ == Action::Holding) ? fwd : v_ > 0;
  blue_walk_ = blue_mm(req_.body(), numbers_, gait_, v_);
  return blue_walk_;
}

void DistanceGuard::on_telemetry() {
  blue_ = walking_ ? blue_walk_ : range_.numbers().stand_blue_mm;
  red_ = walking_ ? range_.numbers().near_mm : range_.numbers().stand_red_mm;
  double fv;
  const char* fg;
  const bool fwd = forward_walk(&fv, &fg);
  Zone z = walking_ ? range_.ahead() : range_.stand();
  if (fwd && range_.has() && (!has_min_ || range_.mm() < min_mm_)) {
    min_mm_ = range_.mm();
    has_min_ = true;
  }
  if (z != zone_) {
    zone_changes_++;
    if (z == Zone::Red) red_new_ = true;
    if (z == Zone::Blue && zone_ == Zone::Green) blue_new_ = true;
    if (z == Zone::Green) blue_new_ = red_new_ = false;
    if (z == Zone::Blue) red_new_ = false;
    zone_ = z;
    did(KILO_GUARD_EVENT_ZONE, "");
  }
  uint64_t us = clock_.now_us();
  bool green = range_.ahead() == Zone::Green;  // the hold releases once the way is clear for walking forward
  if (green && !green_) green_since_ = us;
  green_ = green;
}

void DistanceGuard::set_action(Action a, const char* why) {
  action_ = a;
  action_at_ = clock_.now_us();
  did(KILO_GUARD_EVENT_ACTED, why);
}

// The quick stop of whatever walk runs, then (Stopping) sit and the sitting variant.
void DistanceGuard::quick_stop(uint64_t now, const char* why) {
  stop_known_ = false;
  req_.halt_walk();
  deadline_ = now + (uint64_t)(remote::stop_timeout_s(walker_.solver().model(), (double)walker_.solver().timing().period_ms) * 1e6);
  set_action(Action::Stopping, why);
}

// Back off: the walk running turns backward, or (standing) a backward walk starts; back_s once it walks back.
void DistanceGuard::back_off(uint64_t now, const char* why) {
  hisses_++;
  backs_++;
  if (host_ != nullptr && !host_->may_back(n_.back_mm_s * n_.back_s)) {
    quick_stop(now, "very close, and no floor known behind him: the quick stop");
    return;
  }
  pullbacks_++;
  engine::WalkGoal g = walker_.goal();
  if (!owner_.walking()) {  // standing: a slow walk (the walk pattern: three feet down at every tick)
    g = engine::WalkGoal();
    g.gait = engine::find_gait("walk");
  }
  g.direction = engine::Direction::Back;
  g.speed_mm_s = (planner::real)n_.back_mm_s;
  g.steer = 0;
  bool streaming = owner_.walking() && walker_.phase() == engine::WalkPhase::Streaming && !walker_.solver().stopping();
  if (req_.ask(request::Request::walking(request::Asker::Guard, g)).accepted) {
    back_started_ = streaming;  // a walk already streaming turns backward at once (the strides slew through zero)
    deadline_ = now + (uint64_t)((streaming ? n_.back_s : remote::stop_timeout_s(walker_.solver().model(), 0) + 1) * 1e6);
    set_action(Action::Backing, why);
    return;
  }
  quick_stop(now, "very close, backing refused: the quick stop");
}

// Standing or sitting still (or lying), something new in BLUE or RED: true if he did something.
bool DistanceGuard::react_still(uint64_t now, intent::State s) {
  if (s != intent::State::Standing && s != intent::State::Sitting) return false;
  if (red_new_) {
    red_new_ = blue_new_ = false;
    if (host_ != nullptr && host_->looked_at()) {
      decide(still_name(s), "eyes only (his own look turned the beam onto it: nothing came close)");
      return false;
    }
    if (backs_ >= n_.backs_max) {
      decide(still_name(s), "eyes only (backed off twice: clear for 1 s first)");
      return false;
    }
    reactions_++;
    if (s == intent::State::Standing) {
      back_off(now, "very close while standing: backing off");
      return true;
    }
    backs_++;
    hisses_++;
    bool ok = host_ != nullptr && host_->flinch();
    set_action(Action::Holding, ok ? "very close while sitting: leaning back" : "very close while sitting: the lean refused");
    return true;
  }
  if (blue_new_) {
    blue_new_ = false;
    if (host_ != nullptr && host_->known_thing()) {
      decide(still_name(s), "eyes only (it stands there in his grid: nothing came close)");
      return false;
    }
    if (host_ != nullptr && host_->looked_at()) {
      decide(still_name(s), "eyes only (his own look turned the beam onto it: nothing came close)");
      return false;
    }
    reactions_++;
    if (host_ != nullptr) host_->notice();
    if (s == intent::State::Standing) {
      if (host_ != nullptr) host_->sit_and_behave();
      set_action(Action::Holding, "something close while standing: looks at it, sits");
    } else {
      set_action(Action::Holding, "something close while sitting: looks at it");
    }
    return true;
  }
  return false;
}

void DistanceGuard::poll() {
  uint64_t now = clock_.now_us();
  eyes_step();
  if (!on_) {
    decide("off", "eyes only (the guard is off)");
    return;
  }
  double v = 0;
  const char* gait = "";
  Walk wk = walk_kind(&v, &gait);
  const char* blocked = host_ != nullptr ? host_->not_now() : nullptr;
  bool may = blocked == nullptr;
  intent::State still = wk == Walk::None && host_ != nullptr ? host_->still() : intent::State::Unknown;
  const char* state = wk == Walk::Forward ? "walk-forward"
                      : wk == Walk::Turn  ? "turn-in-place"
                      : wk == Walk::Back  ? "walk-back"
                      : wk == Walk::Other ? "walk-in-place"
                      : wk == Walk::Stopping ? "stopping"
                                             : still_name(still);
  if (!may) {
    decide(blocked, "eyes only");
    return;
  }
  switch (action_) {
    case Action::Watch: {
      if (zone_ == Zone::Green) {
        decide(state, range_.last() != Seen::Floor ? "clear"
                      : sensed_.floor_mm < 0 ? "nothing seen (lying: every reading is the floor)"
                               : "nothing seen (the beam on the floor)");
        return;
      }
      if (wk == Walk::Forward) {
        v_ = v;
        gait_ = gait;
        // the crawl and the trot turn round slowly (turns_slowly): they only stop
        if (zone_ == Zone::Red && backs_ < n_.backs_max && !turns_slowly(gait)) {
          red_new_ = blue_new_ = false;
          decide(state, "back off");
          back_off(now, "very close: backing off");
          return;
        }
        if (zone_ == Zone::Red && backs_ < n_.backs_max) {  // the crawl or the trot, very close: stop (the hiss, counted)
          hisses_++;
          backs_++;
        }
        stops_++;
        red_new_ = blue_new_ = false;
        decide(state, "the quick stop");
        // (what he walks at is something he already has standing there: the walk is stopped as for anything, and he is
        // not sat down for it afterwards)
        const bool known = host_ != nullptr && host_->known_thing();
        quick_stop(now, zone_ == Zone::Red ? "very close: the quick stop" : "too close: the quick stop");
        stop_known_ = known;
        return;
      }
      if (wk == Walk::Turn) {
        if (zone_ == Zone::Red && red_new_ && backs_ < n_.backs_max) {
          red_new_ = blue_new_ = false;
          stops_++;
          hisses_++;
          backs_++;
          reactions_++;
          decide(state, "the quick stop (very close while turning)");
          quick_stop(now, "very close while turning in place: the quick stop");
          return;
        }
        decide(state, zone_ == Zone::Red ? "eyes only (red was there before the turn)" : "eyes only (blue while turning)");
        return;
      }
      if (wk == Walk::None) {
        if (react_still(now, still)) {
          decide(state, action_ == Action::Backing ? "back off" : "react");
          return;
        }
        decide(state, still == intent::State::Resting ? "eyes only (lying: the floor)"
                      : still != intent::State::Standing && still != intent::State::Sitting ? "eyes only (between postures)"
                                             : "eyes only (no change of zone)");
        return;
      }
      decide(state, wk == Walk::Back ? "eyes only (walking away from it)" : "eyes only");
      return;
    }
    case Action::Stopping:
      if (zone_ == Zone::Red && backs_ < n_.backs_max && owner_.walking() && !turns_slowly(gait_) &&
          walker_.goal().direction == engine::Direction::Forward && (host_ == nullptr || host_->may_back(n_.back_mm_s * n_.back_s))) {
        // RED during BLUE's stop: back off once it has stopped (the back walk waits for the stop)
        red_new_ = false;
        pullbacks_++;
        hisses_++;
        backs_++;
        engine::WalkGoal g = walker_.goal();
        g.direction = engine::Direction::Back;
        g.speed_mm_s = (planner::real)n_.back_mm_s;
        g.steer = 0;
        if (req_.ask(request::Request::walking(request::Asker::Guard, g)).accepted) {  // queued after the stop: back_s from when it walks back
          back_started_ = false;
          deadline_ = now + (uint64_t)((remote::stop_timeout_s(walker_.solver().model(), (double)walker_.solver().timing().period_ms) + 1) * 1e6);
          set_action(Action::Backing, "very close while stopping: backing off");
          return;
        }
      }
      decide(state, "stopping");
      if (owner_.walking() && now < deadline_) return;
      if (owner_.walking()) req_.abort_walk("the guard's stop took too long");
      if (stop_known_) {
        set_action(Action::Holding, "stopped at what stands there in his grid: he stays up");
        return;
      }
      if (host_ != nullptr) host_->sit_and_behave();
      set_action(Action::Holding, "stopped: sitting");
      return;
    case Action::Backing:
      decide(state, "backing off");
      if (!back_started_) {  // a back walk queued behind the stop or still in its setup: back_s once it walks back
        bool back = owner_.walking() && walker_.phase() == engine::WalkPhase::Streaming &&
                    walker_.goal().direction == engine::Direction::Back && !walker_.solver().stopping();
        if (back) {
          back_started_ = true;
          deadline_ = now + (uint64_t)(n_.back_s * 1e6);
          return;
        }
        if (now < deadline_ && owner_.walking()) return;
        if (owner_.walking()) req_.halt_walk();
        if (host_ != nullptr) host_->sit_and_behave();
        set_action(Action::Holding, "backing did not start: sitting");
        return;
      }
      if (!owner_.walking()) {  // ended by itself (a key, a fall): sit
        if (host_ != nullptr) host_->sit_and_behave();
        set_action(Action::Holding, "backing ended: sitting");
        return;
      }
      if (now < deadline_) return;
      req_.halt_walk();
      deadline_ = now + (uint64_t)(remote::stop_timeout_s(walker_.solver().model(), 0) * 1e6);
      set_action(Action::Stopping, "backed off: the quick stop");
      return;
    case Action::Holding:
      // A forward walk while holding (a key that took over the stop and kept the walk forward,
      // B5 from +5 to +4): the quick stop again. Forward keys are refused; this catches the rest.
      if (wk == Walk::Forward) {
        stops_++;
        decide(state, "the quick stop (a forward walk while holding)");
        quick_stop(now, "a forward walk while holding: the quick stop");
        return;
      }
      if (wk == Walk::Turn && zone_ == Zone::Red && red_new_ && backs_ < n_.backs_max) {
        red_new_ = blue_new_ = false;
        stops_++;
        hisses_++;
        backs_++;
        reactions_++;
        decide(state, "the quick stop (very close while turning)");
        quick_stop(now, "very close while turning in place: the quick stop");
        return;
      }
      if (wk == Walk::None && react_still(now, still)) {
        decide(state, "react (holding)");
        return;
      }
      if (green_ && now - green_since_ >= (uint64_t)(n_.clear_s * 1e6)) {
        releases_++;
        backs_ = 0;
        v_ = 0;
        gait_ = "";
        set_action(Action::Watch, "clear: forward walking allowed again");
        req_.head_release(request::Asker::Guard);  // (its look at what came close is over)
        decide(state, "clear");
        return;
      }
      decide(state, green_                   ? "holding (clear soon)"
                    : zone_ == Zone::Green ? "holding: clear to stand, too close to walk forward"
                                           : "holding: eyes only");
      return;
  }
}

bool DistanceGuard::refuses_forward(char* why, uint32_t n) const {
  if (!on_) return false;
  bool acting = action_ != Action::Watch;
  if (!acting && range_.ahead() == Zone::Green) return false;
  uint32_t len = 0;
  why[0] = 0;
  if (acting)
    len = range_.has() ? (uint32_t)format(why, n, "%s: %s, %d mm ahead", action_name(action_), zone_name(zone_),
                                           d_iround(range_.mm()))
                        : (uint32_t)format(why, n, "%s: %s, nothing seen", action_name(action_), zone_name(zone_));
  if (len >= n) return true;
  if (range_.ahead() != Zone::Green && (!acting || zone_ != range_.ahead())) {  // closer than a forward walk stops for
    if (!acting) format(why, n, "%d mm ahead, ", d_iround(range_.mm()));
    else format(why + len, n - len, "; ");
    len = (uint32_t)str_len(why);
    if (len < n)
      format(why + len, n - len, "a forward walk needs %d (clear above %d)", d_iround(blue_walk_),
             d_iround(blue_walk_ + range_.numbers().ahead_exit_mm));
  }
  return true;
}

void DistanceGuard::key_took_over() {
  if (action_ == Action::Stopping || action_ == Action::Backing) set_action(Action::Holding, "a key took over");
}

bool DistanceGuard::eyes_driven() const {
  const BodyState& b = link_.state();
  return b.has_hello && b.proto_ok == 1 && (b.hello.caps & KILO_HELLO_CAPS_EYES) != 0;
}

void DistanceGuard::eyes_step() {
  // the colour only: the Mind's eye language (signal/signal.h) shows it, or a signal over it
  eyes_ = zone_ == Zone::Red ? Eyes::Red : zone_ == Zone::Blue ? Eyes::Blue : battery_ != nullptr && battery_->tired() ? Eyes::Orange : Eyes::Green;
}

void DistanceGuard::fill(kilo_host_guard_status_t& s) const {
  mem_zero(&s, sizeof s);
  s.enabled = on_ ? 1 : 0;
  s.zone = (uint8_t)zone_;
  s.action = (uint8_t)action_;
  s.eyes = (uint8_t)eyes_;
  s.eyes_driven = eyes_driven() ? 1 : 0;
  s.dist_mm = range_.has() ? (uint16_t)d_iround(range_.mm()) : 0;
  s.raw_mm = range_.raw();
  s.blue_mm = (uint16_t)d_iround(blue_);
  s.red_mm = (uint16_t)d_iround(red_);
  s.speed_mm_s = (uint16_t)d_iround(v_);
  s.zone_changes = zone_changes_;
  s.stops = stops_;
  s.pullbacks = pullbacks_;
  s.refused = refused_;
}

void DistanceGuard::metrics_line(char* out, uint32_t n) const {
  format(out, n,
         "guard: on=%u zone=%s action=%s eyes=%s eyes_driven=%u zone_changes=%u stops=%u pullbacks=%u refused=%u "
         "releases=%u reactions=%u hisses=%u readings=%u dropouts=%u floor_ignored=%u min_mm=%d",
         on_ ? 1u : 0u, zone_name(zone_), action_name(action_), eyes_name(eyes_), eyes_driven() ? 1u : 0u,
         (unsigned)zone_changes_, (unsigned)stops_, (unsigned)pullbacks_, (unsigned)refused_, (unsigned)releases_,
         (unsigned)reactions_, (unsigned)hisses_, (unsigned)range_.readings(), (unsigned)range_.dropouts(),
         (unsigned)range_.floor_ignored(), has_min_ ? d_iround(min_mm_) : -1);
}

}  // namespace guard
}  // namespace kilo
