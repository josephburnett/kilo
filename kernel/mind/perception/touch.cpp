#include "perception/touch.h"
#include "link/consts.h"
#include "perception/percepts.h"
#include "state/kilo.h"
#include "util/angle.h"
#include "util/median.h"

namespace kilo {
namespace perception {

namespace {
uint64_t us(double s) { return (uint64_t)(s * 1e6 + 0.5); }
double seconds(const state::Reading& r) { return (double)r.at_us / 1e6; }
int16_t a16(double deg) { return (int16_t)d_iround(d_clamp(to_a16(deg), -32767, 32767)); }
}  // namespace

// ---- what he should be --------------------------------------------------------------------------

int TouchExpected::from(double s) const {
  int i = n_;
  while (i > 0 && (*this)[i - 1].t >= now().t - s - 1e-9) i--;
  return i;
}

bool TouchExpected::falls(const state::Body& body, const state::Reading& r, const state::Sensed& s) {
  const auto& n = body.numbers.fall;
  const int ticks = (uint16_t)(r.t.tick - tick_);
  tick_ = r.t.tick;
  // (his back reads past 90 in pitch, and past a side in roll)
  const PitchRoll<int32_t> at = state::attitude_of(r.t);
  const bool past = from_a16((double)at.most()) > n.deg;
  past_ = !past || s.reflex ? 0 : past_ + (past_ == 0 ? 1 : ticks);
  if (!r.settled || state::servos_off(r.t)) return false;
  intent::State lies;
  if (s.reflex) return s.estimator.attitude_class((int16_t)at.pitch, (int16_t)at.roll, &lies);
  return past && past_ <= n.samples;
}

TouchExpected::At TouchExpected::beside(int i, const At& from) const {
  const At& a = (*this)[i];
  const PitchRoll<double> off = tilt_off_deg(a.pitch, a.roll, from.pitch, from.roll);
  return {a.t, from.pitch + off.pitch, from.roll + off.roll};
}

void touch_expect(const state::Body& body, const state::Reading& r, const state::Sensed& sensed, const OwnMove& own, const Percepts& before,
                  TouchExpected* e) {
  const auto& n = body.numbers.loops.percepts;
  const double t = seconds(r);
  const bool first = e->n_ == 0;
  const auto learn_from = [&](double from) { e->learns_ = true, e->learns_from_ = from; };
  // what has moved him since
  if (before.put_downs() != e->put_downs_) {
    e->put_downs_ = before.put_downs();
    learn_from(before.t());
  }
  if (own.count != e->own_moves_) {
    e->own_moves_ = own.count;
    e->quiet_from_ = d_max(e->quiet_from_, own.latest + n.settle_s);
    e->quiet_body_from_ = d_max(e->quiet_body_from_, own.latest_body + n.settle_s);
    learn_from(own.last);
  }
  if (first) learn_from(t);
  const bool moves = state::board_moves_unfallen(r.t.mode) || state::streams(r.t);
  if ((!first && r.t.mode != e->mode_ && r.t.mode != KILO_MODE_FALLEN) || (e->own && !moves)) {
    e->quiet_from_ = d_max(e->quiet_from_, t + n.settle_s);
    e->quiet_body_from_ = d_max(e->quiet_body_from_, t + n.settle_s);
    learn_from(t);
  }
  e->mode_ = r.t.mode;
  e->own = moves;
  e->fall = e->falls(body, r, sensed);
  if (!r.settled) {  // the board started: where he is is not known yet, so nothing is off it, and it is learned anew
    e->n_ = 0;
    e->judged = e->judged_body = e->before = false;
    return;
  }

  const double keep = d_max(d_max(n.pet_window_s, n.before_window_s), d_max(n.put_down_calm_s, n.pickup_window_s)) + 0.5;
  const auto drop = [&] { e->head_ = (e->head_ + 1) % TouchExpected::kKept, e->n_--; };
  if (e->n_ == TouchExpected::kKept) drop();
  const PitchRoll<int32_t> at = state::attitude_of(r.t);
  e->kept_[(e->head_ + e->n_++) % TouchExpected::kKept] = {t, from_a16((double)at.pitch), from_a16((double)at.roll)};
  while (t - (*e)[0].t > keep) drop();
  e->judged = !moves && t >= e->quiet_from_;
  e->judged_body = !moves && t >= e->quiet_body_from_;

  if (e->learns_ && !before.picked_up() && !moves && t >= d_max(e->quiet_from_, e->learns_from_ + n.settle_s) &&
      sensed.still.calm(r.at_us, us(n.settle_s))) {
    double p = 0, q = 0;
    const int from = e->from(n.settle_s);
    for (int i = from; i < e->n_; i++) {
      const TouchExpected::At a = e->beside(i, (*e)[from]);
      p += a.pitch, q += a.roll;
    }
    p /= e->n_ - from, q /= e->n_ - from;
    if (d_max(d_fabs(p), d_fabs(q)) <= n.reference_max_deg) e->pitch = p, e->roll = q;
    e->learns_ = false;
  }

  const double hi = t - n.before_gap_s, lo = hi - n.before_window_s;
  double p[TouchExpected::kKept], q[TouchExpected::kKept];
  int k = 0;
  for (int i = 0, from = -1; i < e->n_; i++) {
    if ((*e)[i].t < lo || (*e)[i].t > hi) continue;
    if (from < 0) from = i;
    const TouchExpected::At a = e->beside(i, (*e)[from]);
    p[k] = a.pitch, q[k++] = a.roll;
  }
  e->before = k >= 5;
  if (!e->before) return;
  e->before_pitch = median(p, k);
  e->before_roll = median(q, k);
  e->before_moved = from_a16((double)sensed.still.moved(us(hi), us(n.before_window_s)).a16);
}

kilo_rec_touch_expected_t TouchExpected::record(uint16_t tick) const {
  return {tick, (uint8_t)((judged ? KILO_TOUCH_FLAGS_JUDGED : 0) | (own ? KILO_TOUCH_FLAGS_OWN : 0) | (learns_ ? 0 : KILO_TOUCH_FLAGS_LEARNED) |
                          (fall ? KILO_TOUCH_FLAGS_FALL : 0)),
          a16(pitch), a16(roll)};
}

// ---- how far he is off it -------------------------------------------------------------------------

bool TouchResidual::under(double at, double below, double within) const {
  for (int i = 0; i < n_; i++) {
    const Was& w = jolts_[(head_ + i) % kJolts];
    if (at - within - 1e-9 <= w.t && w.t < at && w.jolt < below) return true;
  }
  return false;
}

void touch_residual(const state::Body& body, const state::Reading& r, const state::Sensed& sensed, const TouchExpected& e, TouchResidual* o) {
  const auto& n = body.numbers.loops.percepts;
  const PitchRoll<int32_t> at = state::attitude_of(r.t);
  const double t = seconds(r), pitch = from_a16((double)at.pitch), roll = from_a16((double)at.roll);
  o->t = t;
  const PitchRoll<double> tilt = e.known() ? tilt_off_deg(pitch, roll, e.pitch, e.roll) : PitchRoll<double>{0, 0};
  o->tilt_pitch = tilt.pitch, o->tilt_roll = tilt.roll;
  const Moved m = sensed.still.moved(r.at_us, us(n.pickup_window_s));
  o->moved = from_a16((double)m.a16);
  o->moved_readings = m.readings;
  const double g[3] = {from_a16((double)r.t.rate_pitch), from_a16((double)r.t.rate_roll), from_a16((double)r.t.rate_yaw)};
  o->turns = d_sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);

  o->jolt_known = e.before;
  if (e.before) {
    o->jolt = tilt_off_deg(pitch, roll, e.before_pitch, e.before_roll).most();
    const auto drop = [&] { o->head_ = (o->head_ + 1) % TouchResidual::kJolts, o->n_--; };
    if (o->n_ == TouchResidual::kJolts) drop();
    o->jolts_[(o->head_ + o->n_++) % TouchResidual::kJolts] = {t, o->jolt};
    while (t - o->jolts_[o->head_].t > d_max(n.tap_rise_s, n.startle_rise_s) + 0.05) drop();
    o->jolt_from_calm = o->under(t, body.numbers.loops.still.calm_deg, n.startle_rise_s);
    o->jolt_from_quiet = o->under(t, n.tap_min_deg / 2, n.tap_rise_s);
  } else {
    o->head_ = o->n_ = 0;
    o->jolt = 0, o->jolt_from_calm = o->jolt_from_quiet = false;
  }
  o->rocking(n, e);

  if (o->due || o->said_ == 0) {
    o->second = {};
    o->said_ = t;
  }
  o->second.tick = r.t.tick;
  const auto most = [](int16_t a, double v) { return (int16_t)d_max(a, d_iround(d_min(v, 32767))); };
  if (e.judged) {
    kilo_rec_touch_residual_t& s = o->second;
    s.readings++;
    s.tilt = most(s.tilt, to_a16(d_max(d_fabs(o->tilt_pitch), d_fabs(o->tilt_roll))));
    if (!e.fall) s.moved = most(s.moved, to_a16(o->moved));
    s.jolt = most(s.jolt, to_a16(o->jolt));
    s.turns = most(s.turns, o->turns);
    if (o->rock_known) s.rock = most(s.rock, to_a16(o->rock));
  }
  o->due = t - o->said_ >= 1;
}

void TouchResidual::rocking(const ModelNumbers::Loops::Percepts& c, const TouchExpected& e) {
  const int w = e.from(c.pet_window_s), n = e.size() - w;
  rock_known = e.judged && n >= 20 && e.now().t - e[w].t >= c.pet_window_s * 0.9;
  if (!rock_known) return;
  rock = -1;
  for (int axis = 0; axis < 2; axis++) {  // pitch, then roll: the one with the larger swing
    const auto at = [&](int i) {
      const TouchExpected::At a = e.beside(w + i, e[w]);
      return axis == 0 ? a.pitch : a.roll;
    };
    double lo = at(0), hi = lo;
    for (int i = 0; i < n; i++) {  // smoothed over three samples
      x_[i] = i == 0 || i == n - 1 ? at(i) : (at(i - 1) + at(i) + at(i + 1)) / 3;
      lo = d_min(lo, x_[i]), hi = d_max(hi, x_[i]);
    }
    if (hi - lo <= rock) continue;
    rock = hi - lo;
    for (int i = 0; i < n; i++) best_[i] = x_[i];
  }
  rock_rate = 0;
  double mean = 0;
  for (int i = 0; i < n; i++) {
    mean += best_[i];
    if (i > 0) rock_rate = d_max(rock_rate, d_fabs(best_[i] - best_[i - 1]) / d_max(e[w + i].t - e[w + i - 1].t, 1e-3));
  }
  mean /= n;
  const double band = d_max(c.pet_band_min_deg, c.pet_band_frac * rock);
  int side = 0, halves = 0;
  double last = 0;
  rock_crossings = 0;
  for (int i = 0; i < n; i++) {
    const int s = best_[i] > mean + band ? 1 : best_[i] < mean - band ? -1 : 0;
    if (s == 0 || s == side) continue;
    if (side != 0) {
      if (rock_crossings++ > 0) x_[halves++] = e[w + i].t - last;
      last = e[w + i].t;
    }
    side = s;
  }
  rock_half_s = halves > 0 ? median(x_, halves) : 0;
}

}  // namespace perception
}  // namespace kilo
