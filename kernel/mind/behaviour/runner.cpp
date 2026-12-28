#include "behaviour/runner.h"
#include "link/names.h"
#include "proto/kilo_protocol.h"
#include "util/dmath.h"
#include "util/log.h"

namespace kilo {
namespace behaviour {

namespace {

int pct(double v) { return (int)(v * 100.0 + 0.5); }

}  // namespace

Runner::Runner(BodyIface& body, const Personality& cfg, Log& log, uint64_t seed, double hz)
    : body_(body), cfg_(cfg), log_(log), seed_(seed), period_(1.0 / hz), rng_(seed), lib_(cfg) {
  ctx_.body = &body;
  ctx_.cfg = &cfg;
  ctx_.rng = &rng_;
  ctx_.drives = Drives::from_personality(cfg);
}

void Runner::stop() {
  if (stopped_) return;
  stopped_ = true;
  lib_.root().halt();
}

void Runner::restart() {
  if (!stopped_ || poweroff_done_) return;
  stopped_ = false;
  started_ = false;  // poll()'s grid starts again at the next poll
  has_last_now_ = false;  // no drive update across the stopped time
  has_key_ = false;
  ctx_.data.forget_goals();
  logged_choice_ = -2;
  run_ticks_ = 0;
  startled_ = false;
}

bool Runner::last_tick(double* t) const {
  if (run_ticks_ == 0) return false;
  *t = last_tick_at_;
  return true;
}

void Runner::startle() {
  lib_.root().startle();
  ctx_.data.has_posture = true;  // the startle's own, asked already
  ctx_.data.posture = "stand";
  ctx_.data.posture_balance = 1;
  startled_ = true;
}

void Runner::percepts(const Snapshot& snap) {
  BehaviourPercepts p;
  double startle = 0.0;
  if ((snap.fallen && !was_fallen_) || startled_) startle = 1.0;
  startled_ = false;
  was_fallen_ = snap.fallen;
  if (source_ != nullptr) {
    double s = 0.0;
    source_->provide(p, &s);
    startle = d_max(startle, s);
  }
  p.startle = startle;
  ctx_.percepts = p;
}

void Runner::body_events(const Snapshot& snap) {
  if (be_has_link_ && (snap.connected != be_connected_ || snap.alive != be_alive_))
    logf(log_, LogLevel::Info, "behaviour: body connection connected=%d alive=%d", snap.connected ? 1 : 0,
         snap.alive ? 1 : 0);
  be_has_link_ = true;
  be_connected_ = snap.connected;
  be_alive_ = snap.alive;
  if (snap.has_epoch) {
    if (be_has_epoch_ && snap.epoch != be_epoch_)
      logf(log_, LogLevel::Info, "behaviour: body epoch %d -> %d", be_epoch_, snap.epoch);
    be_has_epoch_ = true;
    be_epoch_ = snap.epoch;
  }
}

void Runner::log_choice() {
  const Choice& c = lib_.root().last();
  if (c.chosen == logged_choice_) return;
  logged_choice_ = c.chosen;
  const Drives& d = ctx_.drives;
  if (events_ != nullptr)
    events_->choice(c.name, c.reason, (uint8_t)pct(d.energy), (uint8_t)pct(d.curiosity), (uint8_t)pct(d.sociability),
                    (uint8_t)pct(d.arousal));
}

const TickRecord& Runner::step() {
  Snapshot snap;
  body_.on_tick();
  body_.snapshot(snap);
  if (!has_key_ || snap.has_epoch != key_has_epoch_ || snap.epoch != key_epoch_ || snap.reboots != key_reboots_ ||
      snap.connected != key_connected_) {
    if (has_key_) lib_.root().halt();  // what runs asked its posture once, at its start: start afresh
    ctx_.data.forget_goals();
    has_key_ = true;
    key_has_epoch_ = snap.has_epoch;
    key_epoch_ = snap.epoch;
    key_reboots_ = snap.reboots;
    key_connected_ = snap.connected;
  }
  bool paused = paused_ != nullptr && paused_(paused_arg_);
  if (paused != was_paused_) {
    was_paused_ = paused;
    lib_.root().halt();  // pause: stop what runs; resume: start afresh
    ctx_.data.forget_goals();
    logf(log_, LogLevel::Info, "behaviour: %s", paused ? "paused (a laptop client or an asked trick has the body)" : "resumed");
    logged_choice_ = -2;
  }
  ctx_.state = snap;
  if (paused) {
    ticks_++;
    run_ticks_++;
    rec_ = TickRecord();
    rec_.t = ctx_.clock != nullptr ? ctx_.clock(ctx_.clock_arg) : ctx_.now;
    rec_.tick = ticks_;
    rec_.paused = true;
    last_tick_at_ = rec_.t;
    return rec_;
  }
  percepts(snap);
  ctx_.begin_tick();
  double now = ctx_.now;
  body_events(snap);
  double dt = has_last_now_ ? now - last_now_ : 0.0;
  has_last_now_ = true;
  last_now_ = now;
  DriveInputs in;
  in.activity = lib_.root().last().activity;
  in.moving = snap.moving;
  in.social = ctx_.percepts.face || ctx_.percepts.pet;
  in.startle = ctx_.percepts.startle;
  ctx_.drives.update(dt, in, cfg_);
  uint32_t errors_before = ctx_.errors;
  lib_.root().tick(ctx_);
  ctx_.end_tick();
  ticks_++;
  run_ticks_++;
  last_tick_at_ = now;
  rec_ = TickRecord();
  rec_.t = now;
  rec_.tick = ticks_;
  rec_.choice = &lib_.root().last();
  rec_.path = ctx_.path;
  rec_.path_n = ctx_.path_n;
  rec_.drives = ctx_.drives;
  rec_.percepts = ctx_.percepts;
  rec_.mode = snap.mode;
  rec_.battery_mv = snap.battery_mv;
  rec_.errors = ctx_.errors - errors_before;
  if (rec_.errors != 0 && ctx_.error_node != nullptr)
    logf(log_, LogLevel::Warn, "behaviour: %s: %s", ctx_.error_node, ctx_.error_text);
  log_choice();
  if (ctx_.data.poweroff && !poweroff_done_) {
    poweroff_done_ = true;
    stopped_ = true;
    logf(log_, LogLevel::Warn, "behaviour: wind-down done: poweroff requested (seed %u)", (unsigned)seed_);
  }
  return rec_;
}

bool Runner::poll(double now) {
  if (stopped_) return false;
  if (!started_) {
    started_ = true;
    start_ = now;
    k_ = 0;
  }
  if (now < start_ + (double)k_ * period_) return false;
  step();
  k_++;
  if (start_ + (double)k_ * period_ - now < -1.0) {  // fell far behind: resync rather than burst
    overruns_++;
    start_ = now;
    k_ = 0;
  }
  return true;
}

}  // namespace behaviour
}  // namespace kilo
