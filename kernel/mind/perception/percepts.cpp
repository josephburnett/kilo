#include "perception/percepts.h"
#include "link/consts.h"
#include "state/kilo.h"

namespace kilo {
namespace perception {

namespace {
TiltDirection direction(double dp, double dr) {
  if (d_fabs(dp) >= d_fabs(dr)) return dp > 0 ? TiltDirection::NoseDown : TiltDirection::NoseUp;
  return dr > 0 ? TiltDirection::RightUp : TiltDirection::LeftUp;
}
// An event whose numbers are the attitude it came at.
void at_attitude(const state::Reading& r, PerceptEvent* e) {
  e->has_a = e->has_b = true;
  const PitchRoll<int32_t> at = state::attitude_of(r.t);
  e->a = from_a16((double)at.pitch);
  e->b = from_a16((double)at.roll);
}
}  // namespace

const char* percept_name(Percept p) {
  switch (p) {
    case Percept::Near: return "near";
    case Percept::Approaching: return "approaching";
    case Percept::Clear: return "clear";
    case Percept::Tilted: return "tilted";
    case Percept::Level: return "level";
    case Percept::PickedUp: return "picked_up";
    case Percept::PutDown: return "put_down";
    case Percept::Tap: return "tap";
    case Percept::Pet: return "pet";
    case Percept::Startle: return "startle";
    default: return "?";
  }
}

const char* tilt_direction_name(TiltDirection d) {
  switch (d) {
    case TiltDirection::NoseDown: return "nose_down";
    case TiltDirection::NoseUp: return "nose_up";
    case TiltDirection::RightUp: return "right_up";
    case TiltDirection::LeftUp: return "left_up";
    default: return "";
  }
}

void percepts(const state::Body& body, const state::Reading& r, const state::Sensed& s, const TouchExpected& e, const TouchResidual& o,
              Percepts* p) {
  const auto& n = body.numbers.loops.percepts;
  p->new_.n = 0;
  p->has_t_ = true;
  p->t_ = o.t;
  p->event_hold_s_ = n.event_hold_s, p->pet_hold_s_ = n.pet_hold_s;
  p->ranges(s);
  if (e.known()) p->tilt(n, r, o);
  p->pickup(n, r, s, e, o);
  p->jolt(n, e, o);
  p->rocked(n, e, o);
  for (int i = 0; i < p->new_.n; i++) {
    if (p->recent_n_ == Percepts::kRecent) p->recent_head_ = (p->recent_head_ + 1) % Percepts::kRecent, p->recent_n_--;
    p->recent_[(p->recent_head_ + p->recent_n_++) % Percepts::kRecent] = p->new_.e[i];
    p->event_total_++;
  }
}

PerceptEvent& Percepts::add(Percept p) {
  has_last_[(int)p] = true;
  last_[(int)p] = t_;
  return new_.add(t_, p);
}

bool Percepts::last_event_time(Percept p, double* t) const {
  if (!has_last_[(int)p]) return false;
  *t = last_[(int)p];
  return true;
}

void Percepts::ranges(const state::Sensed& s) {
  const Range& r = s.range;
  if (r.near() && !near_) {
    PerceptEvent& e = add(Percept::Near);
    e.has_a = true;
    e.a = r.mm();
  }
  if (r.clear() && !clear_ && range_known_) {
    PerceptEvent& e = add(Percept::Clear);
    e.has_a = r.has();
    e.a = r.mm();
    e.no_echo = !r.has();
  }
  near_ = r.near(), clear_ = r.clear();
  range_known_ = range_known_ || r.has() || clear_;
  if (s.approach.approaching() && !approaching_ && may(Percept::Approaching, r.numbers().approach_cooldown_s)) {
    PerceptEvent& e = add(Percept::Approaching);
    e.has_a = e.has_b = true;
    e.a = r.mm();
    e.b = s.approach.left_mm_s();
  }
  approaching_ = s.approach.approaching();
}

void Percepts::tilt(const Numbers& n, const state::Reading& r, const TouchResidual& o) {
  const double over = d_max(d_fabs(o.tilt_pitch), d_fabs(o.tilt_roll));
  if (!(tilted_ ? over < n.tilt_exit_deg : over > n.tilt_deg)) {
    has_tilt_since_ = false;
    if (tilted_) tilt_dir_ = direction(o.tilt_pitch, o.tilt_roll);
    return;
  }
  if (!has_tilt_since_) {
    has_tilt_since_ = true;
    tilt_since_ = t_;
    return;
  }
  if (t_ - tilt_since_ < n.tilt_confirm_s) return;
  has_tilt_since_ = false;
  tilted_ = !tilted_;
  tilt_dir_ = tilted_ ? direction(o.tilt_pitch, o.tilt_roll) : TiltDirection::None;
  PerceptEvent& e = add(tilted_ ? Percept::Tilted : Percept::Level);
  at_attitude(r, &e);
  e.direction = tilt_dir_;
}

void Percepts::pickup(const Numbers& n, const state::Reading& r, const state::Sensed& s, const TouchExpected& e, const TouchResidual& o) {
  if (picked_up_) {
    if (d_max(d_fabs(o.tilt_pitch), d_fabs(o.tilt_roll)) >= n.tilt_deg || !s.still.calm(r.at_us, (uint64_t)(n.put_down_calm_s * 1e6))) return;
    picked_up_ = false;
    put_downs_++;
    at_attitude(r, &add(Percept::PutDown));
    return;
  }
  const bool powered = (r.t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) != 0;
  if (!e.judged_body || e.fall || o.moved_readings < (uint32_t)n.pickup_min_readings || o.moved < (powered ? n.pickup_deg : n.pickup_unpowered_deg)) {
    has_pick_since_ = false;
    return;
  }
  if (!has_pick_since_) {
    has_pick_since_ = true;
    pick_since_ = t_;
  }
  if (t_ - pick_since_ < n.pickup_confirm_s) return;
  picked_up_ = true;
  has_pick_since_ = false;
  PerceptEvent& up = add(Percept::PickedUp);
  at_attitude(r, &up);
  up.servos_powered = powered;
}

// A startle, or a tap: up and gone again.
void Percepts::jolt(const Numbers& n, const TouchExpected& e, const TouchResidual& o) {
  if (e.judged && may(Percept::Startle, n.startle_cooldown_s) &&
      ((o.jolt_known && o.jolt >= n.startle_deg && o.jolt_from_calm) || o.turns >= n.startle_rate_dps)) {
    PerceptEvent& x = add(Percept::Startle);
    x.has_a = o.jolt_known, x.a = o.jolt;
    x.has_b = true, x.b = o.turns;
  }
  if (!o.jolt_known || !e.judged || picked_up_) {
    tap_state_ = Tap::Idle;
    return;
  }
  if (tap_state_ == Tap::Idle) {
    if (o.jolt < n.tap_min_deg) return;
    tap_state_ = e.before_moved < n.tap_quiet_deg && o.jolt_from_quiet ? Tap::Cand : Tap::Busy;
    tap_from_ = t_;
    tap_peak_ = o.jolt;
    return;
  }
  const bool gone = o.jolt <= n.tap_return_deg;
  if (tap_state_ == Tap::Cand) {
    tap_peak_ = d_max(tap_peak_, o.jolt);
    if (gone && tap_peak_ < n.startle_deg && may(Percept::Tap, n.tap_cooldown_s)) {
      PerceptEvent& x = add(Percept::Tap);
      x.has_a = x.has_b = true;
      x.a = tap_from_, x.b = tap_peak_, x.c = t_ - tap_from_;
    }
    if (!gone && t_ - tap_from_ > n.tap_max_s) tap_state_ = Tap::Busy;
  }
  if (gone) tap_state_ = Tap::Idle;
}

void Percepts::rocked(const Numbers& n, const TouchExpected& e, const TouchResidual& o) {
  if (!e.judged || picked_up_ || !o.rock_known || o.rock < n.pet_min_deg || o.rock > n.pet_max_deg || o.rock_rate > n.pet_max_rate_dps ||
      o.rock_crossings < n.pet_min_half_cycles || o.rock_half_s < n.pet_half_min_s || o.rock_half_s > n.pet_half_max_s)
    return;
  has_pet_ = true;
  pet_seen_ = t_;
  if (!may(Percept::Pet, n.pet_cooldown_s)) return;
  PerceptEvent& x = add(Percept::Pet);
  x.has_a = x.has_b = true;
  x.a = o.rock, x.b = o.rock_crossings / 2;
}

}  // namespace perception
}  // namespace kilo
