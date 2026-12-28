#include "watch/stages.h"
#include "planner/fmath.h"
#include "state/kilo.h"
#include "tricks/model.h"

namespace kilo {
namespace watch {

using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::round_i;

namespace {
int16_t sat16(int32_t v) { return (int16_t)(v < -32767 ? -32767 : v > 32767 ? 32767 : v); }
uint8_t inc(uint8_t n) { return n < 255 ? (uint8_t)(n + 1) : n; }
}  // namespace

uint32_t board_acts_us(const BodyModel& m) {
  // a low-pass that moves k = 1 / 2^shift of the way each tick: its time constant, tick / -ln(1 - k)
  // (-ln(1 - k) = k + k^2 / 2 + k^3 / 3 + ...)
  real k = (real)1 / (real)(1u << m.balance.lowpass_shift), kn = k, ln = 0;
  for (int n = 1; n <= 40; n++, kn *= k) ln += kn / (real)n;
  return (uint32_t)round_i((real)KILO_TICK_MS / ln * 1000) + servo_us(m);
}

uint8_t balance_axes(uint8_t support) {
  const uint8_t front = KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF;
  const uint8_t hind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB;
  if ((support & 0x0F) == 0x0F) return 3;
  if ((support & hind) != 0 && (support & front) == 0) return 1;
  return 0;
}

bool path_at(const Path& p, const int16_t start[2], uint32_t t, int axis, real* a16, uint8_t* seg) {
  if (p.cut && t >= p.seg[p.n - 1].end_us) return false;
  for (uint8_t i = 0; i < p.n; i++) {
    const Segment& s = p.seg[i];
    if (t >= s.end_us && i + 1 < p.n) continue;
    *seg = i;
    if (!p.predicted[axis]) {
      *a16 = start[axis];
      return true;
    }
    int32_t a = i == 0 ? start[axis] : p.seg[i - 1].at[axis], b = s.at[axis];
    real u = 1;
    if (t < s.to_us && s.to_us > s.from_us) u = t <= s.from_us ? 0 : (real)(t - s.from_us) / (real)(s.to_us - s.from_us);
    if (s.eased) u = tricks::eased(u);
    if (s.knot_u[axis] != 0) {  // the line goes through the knot
      real ku = (real)s.knot_u[axis] / 255;
      if (u <= ku) {
        b = s.knot[axis];
        u = u / ku;
      } else {
        a = s.knot[axis];
        u = (u - ku) / (1 - ku);
      }
    }
    // the shorter way round (lying, the roll and the reflected pitch go through +-180)
    *a16 = (real)a + (real)wrap_a16(b - a) * u;
    return true;
  }
  return false;
}

void expect(const state::Body& body, const Path& path, const At& at, const state::Reading& reading,
            const Expected& before, Expected* out) {
  *out = before;
  if (!before.any) {
    const PitchRoll<int32_t> from = state::attitude_of(reading.t);
    out->start[kRoll] = (int16_t)from.roll;
    out->start[kPitch] = (int16_t)from.pitch;
  }
  const uint32_t dead = path.answered ? 0 : servo_dead_us(body), us = at.us(), play_us = at.play_us(), x = us > dead ? us - dead : 0;
  real now[2] = {};
  uint8_t seg = 0;
  out->any = path_at(path, out->start, x, kRoll, &now[kRoll], &seg) && path_at(path, out->start, x, kPitch, &now[kPitch], &seg);
  if (!out->any) return;
  if (!before.any) {
    out->follow[kRoll] = now[kRoll];
    out->follow[kPitch] = now[kPitch];
    out->follow_us = x;
  }
  const uint32_t step = KILO_TICK_MS * 250u;  // a quarter tick
  const real tau_us = path.answered ? 0 : body.servo_tau_ms * 1000;
  while (out->follow_us < x) {
    uint32_t dt = path.answered || x - out->follow_us < step ? x - out->follow_us : step;
    out->follow_us += dt;
    real k = tau_us > 0 ? 1 - planner::m_exp(-(real)dt / tau_us) : 1;
    for (int w = 0; w < 2; w++) {
      real v = 0;
      uint8_t s = 0;
      path_at(path, out->start, out->follow_us, w, &v, &s);
      out->follow[w] += (real)wrap_a16(round_i(v - out->follow[w])) * k;
    }
  }
  out->seg = seg;
  out->play_us = play_us;
  for (int w = 0; w < 2; w++) {
    out->predicted[w] = path.predicted[w];
    out->at[w] = (int16_t)wrap_a16(round_i(out->follow[w]));
    out->rate[w] = before.any && play_us > before.play_us
                       ? (out->follow[w] - before.follow[w]) * 1000000 / (real)(play_us - before.play_us)
                       : 0;
  }
}

void attitude_rates(const kilo_telemetry_t& t, real steepest_deg, real out[2]) {
  const PitchRoll<int32_t> at = state::attitude_of(t);
  const real r = planner::radians((real)at.roll / 16), p = planner::radians((real)at.pitch / 16);
  const real cr = planner::m_cos(r), sr = planner::m_sin(r), cp = planner::m_cos(p);
  const real least = planner::m_cos(planner::radians(steepest_deg));
  const real tan = planner::m_sin(p) / (cp >= 0 ? m_max(cp, least) : m_min(cp, -least));
  out[kRoll] = (real)t.rate_roll + tan * (sr * (real)t.rate_pitch - cr * (real)t.rate_yaw);
  out[kPitch] = cr * (real)t.rate_pitch + sr * (real)t.rate_yaw;
}

void residual(const state::Body& body, const At& at, const state::Reading& reading, const Expected& expected,
              const Residual& before, Residual* out) {
  *out = Residual();
  if (!expected.any) return;
  out->any = true;
  out->us = at.us();
  real rate[2];
  attitude_rates(reading.t, body.numbers.loops.watch.steepest_deg, rate);
  const PitchRoll<int32_t> is = state::attitude_of(reading.t);
  const PitchRoll<int32_t> off = tilt_off_a16(is.pitch, is.roll, expected.at[kPitch], expected.at[kRoll]);
  out->off[kRoll] = sat16(off.roll), out->off[kPitch] = sat16(off.pitch);
  for (int w = 0; w < 2; w++) {
    out->rate[w] = rate[w] - expected.rate[w];
  }
  // the readings of the time the board's correction acts in, and the one before them
  const uint32_t window = board_acts_us(body), now = at.play_us();
  out->past_us[0] = now;
  out->past[0][kRoll] = out->off[kRoll];
  out->past[0][kPitch] = out->off[kPitch];
  out->n = 1;
  for (int i = 0; i < before.n && out->n < Residual::kPast; i++) {
    if (before.past_us[i] >= out->past_us[out->n - 1]) continue;
    out->past_us[out->n] = before.past_us[i];
    out->past[out->n][kRoll] = before.past[i][kRoll];
    out->past[out->n][kPitch] = before.past[i][kPitch];
    out->n++;
    if (now - before.past_us[i] >= window) break;
  }
  if (now - out->past_us[out->n - 1] < window) return;
  // the slope of the line through them, on the side he is off to now
  for (int w = 0; w < 2; w++) {
    real mt = 0, mv = 0, tt = 0, tv = 0;
    for (int i = 0; i < out->n; i++) {
      mt += (real)(now - out->past_us[i]) / 1000000;
      mv += out->past[i][w];
    }
    mt /= (real)out->n;
    mv /= (real)out->n;
    for (int i = 0; i < out->n; i++) {
      real t = mt - (real)(now - out->past_us[i]) / 1000000;
      tt += t * t;
      tv += t * (out->past[i][w] - mv);
    }
    real grown = tt > 0 ? tv / tt * (real)window / 1000000 : 0;
    out->grown[w] = sat16(round_i(out->off[w] < 0 ? -grown : grown));
  }
}

namespace {

// The attitudes the way into segment i passes through: its two ends and its knot.
void span(const Path& p, const Expected& e, int axis, real* lo, real* hi) {
  const Segment& s = p.seg[e.seg];
  int32_t a = e.seg == 0 ? e.start[axis] : p.seg[e.seg - 1].at[axis];
  int32_t b = a + wrap_a16(s.at[axis] - a);
  *lo = (real)(a < b ? a : b);
  *hi = (real)(a < b ? b : a);
  if (s.knot_u[axis] != 0) {
    real k = (real)(a + wrap_a16(s.knot[axis] - a));
    *lo = m_min(*lo, k);
    *hi = m_max(*hi, k);
  }
}

// A reading carried on for lead_us past what the way passes through (a16, signed; 0: not past it).
real beyond(const Path& p, const Expected& e, int axis, int16_t meas, real rate, uint32_t lead_us) {
  real lo = 0, hi = 0;
  span(p, e, axis, &lo, &hi);
  const real q = (real)meas + rate * (real)lead_us / 1000000;
  return q > hi ? q - hi : q < lo ? q - lo : (real)0;
}

// What he stands on all the way into segment i.
uint8_t stands_on(const Path& p, uint8_t i) { return (uint8_t)(p.seg[i].support & p.seg[i > 0 ? i - 1 : i].support); }

// The hold: started, kept or ended.
void hold(const state::Body& body, const At& at, int32_t off, int32_t wide, Judged* out) {
  const auto& n = body.numbers.loops.watch;
  const int32_t band = round_i(n.adapt_band_deg * 16) + wide;
  if (!out->holding) {
    out->hold_n = off * 100 > band * n.adapt_start_pct ? inc(out->hold_n) : 0;
    if (out->hold_n < n.adapt_start_readings || out->holds >= n.adapt_max_holds || !at.keys_left) return;
    out->action = KILO_WATCH_ACTION_HOLD;
    out->holding = true;
    out->hold_from_us = at.play_us();
    out->hold_n = 0;
    out->holds++;
    return;
  }
  out->hold_n = off * 100 <= band * n.adapt_settle_pct ? inc(out->hold_n) : 0;
  if (out->hold_n < n.adapt_settle_readings && at.play_us() - out->hold_from_us < (uint32_t)n.adapt_max_ms * 1000u) return;
  out->action = KILO_WATCH_ACTION_GO_ON;
  out->holding = false;
  out->hold_n = 0;
}

}  // namespace

NotUp not_up(const state::Body& body, const Path& path, uint32_t us, int16_t pitch, const Expected& e) {
  constexpr uint8_t kFront = KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF, kHind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB;
  const Segment& s = path.seg[e.seg];
  NotUp out;
  out.may = e.seg != 0 && e.predicted[kPitch] && (s.support & kFront) == 0 && (s.support & kHind) == kHind &&
            us >= s.to_us + servo_us(body);
  if (!out.may) return out;
  out.off = wrap_a16(pitch - s.at[kPitch]);
  out.from = wrap_a16(pitch - path.seg[e.seg - 1].at[kPitch]);
  out.band = body.numbers.loops.watch.not_up_deg * 16 + (real)s.wide;
  return out;
}

Losing losing(const state::Body& body, const Path& path, const state::Reading& reading, const Expected& e, const Residual& r) {
  const auto& n = body.numbers.loops.watch;
  const uint8_t support = stands_on(path, e.seg), axes = balance_axes(support);
  Losing out;
  out.may = path.rooms && e.predicted[kRoll] && axes != 3 && (support & 0x0F) != 0;
  if (!out.may) return out;
  out.lost = beyond(path, e, kRoll, (int16_t)state::attitude_of(reading.t).roll, r.rate[kRoll], (axes >> kRoll & 1) != 0 ? board_acts_us(body) : 0);
  if ((out.lost < 0) != (r.off[kRoll] < 0)) out.lost = 0;
  out.band = n.losing_band_deg * 16 + (real)path.seg[e.seg].wide;
  out.grown = (real)r.grown[kRoll];
  out.least = n.losing_grown_deg * 16;
  return out;
}

void judge(const state::Body& body, const Path& path, const At& at, const state::Reading& reading,
           const Expected& e, const Residual& r, const Judged& before, Judged* out) {
  *out = Judged();
  out->holding = before.holding;
  out->hold_n = before.hold_n;
  out->holds = before.holds;
  out->hold_from_us = before.hold_from_us;
  if (!e.any || !r.any) return;
  const auto& n = body.numbers.loops.watch;
  if (at.us() < path.watch_from_us || (path.watch_until_us != 0 && at.us() >= path.watch_until_us)) {
    out->hold_n = 0;
    return;
  }
  const Segment& s = path.seg[e.seg];
  int32_t off[2];
  for (int w = 0; w < 2; w++) off[w] = !e.predicted[w] ? 0 : r.off[w] < 0 ? -r.off[w] : r.off[w];
  int32_t most = m_max(off[0], off[1]);

  if (path.own_band > 0) {
    out->flags = KILO_JUDGED_FLAGS_WATCHED | KILO_JUDGED_FLAGS_GET_UP;
    out->room[kRoll] = out->room[kPitch] = path.own_band;
    if (most <= path.own_band) return;
    out->flags |= KILO_JUDGED_FLAGS_PAST;
    out->over = inc(before.over);
    if (out->over < n.get_up_over_readings) return;
    out->rule = KILO_WATCH_RULE_GET_UP_BAND;
    out->axis = off[kRoll] > off[kPitch] ? kRoll : kPitch;
    out->action = KILO_WATCH_ACTION_STOP;
    return;
  }

  if (path.rooms) {
    out->flags = KILO_JUDGED_FLAGS_WATCHED;
    const uint8_t axes = balance_axes(stands_on(path, e.seg));
    const uint32_t board = board_acts_us(body);
    const real reach = (real)(body.balance.max_corr_deg * 16);
    const real follow = (real)(body.balance.slew_deg_per_tick * 16 * 1000) / KILO_TICK_MS;  // a16/s
    const PitchRoll<int32_t> is = state::attitude_of(reading.t);
    const int16_t meas[2] = {(int16_t)is.roll, (int16_t)is.pitch};
    int past = -1;
    for (int w = 0; w < 2; w++) {
      if (!e.predicted[w]) continue;
      const bool takes = (axes >> w & 1) != 0 && (real)off[w] <= reach && m_fabs(r.rate[w]) <= follow;
      if (takes) out->flags |= w == kRoll ? KILO_JUDGED_FLAGS_TAKES_ROLL : KILO_JUDGED_FLAGS_TAKES_PITCH;
      out->lead_us[w] = takes ? board : stop_acts_us(body);
      const real ahead = beyond(path, e, w, meas[w], r.rate[w], out->lead_us[w]);
      out->ahead[w] = sat16(round_i(ahead));
      out->room[w] = s.room[w][ahead >= 0 ? 0 : 1];
      if (past < 0 && m_fabs(ahead) > (real)out->room[w]) past = w;
    }
    if (past >= 0) {
      out->axis = (uint8_t)past;
      out->flags |= KILO_JUDGED_FLAGS_PAST;
      out->over = inc(before.over);
      if (out->over >= n.over_readings) out->rule = KILO_WATCH_RULE_ROOM;
    }
    if (losing(body, path, reading, e, r).past()) {
      out->flags |= KILO_JUDGED_FLAGS_LOSING;
      out->losing = inc(before.losing);
      if (out->rule == KILO_WATCH_RULE_NONE && !s.down && out->losing >= n.over_readings) {
        out->rule = KILO_WATCH_RULE_LOSING;
        out->axis = kRoll;
      }
    }
    if (not_up(body, path, at.us(), (int16_t)state::attitude_of(reading.t).pitch, e).past()) {
      out->flags |= KILO_JUDGED_FLAGS_NOT_UP;
      out->not_up = inc(before.not_up);
      if (out->rule == KILO_WATCH_RULE_NONE && out->not_up >= n.over_readings) {
        out->rule = KILO_WATCH_RULE_NOT_UP;
        out->axis = kPitch;
      }
    }
    if (out->rule != KILO_WATCH_RULE_NONE) {
      if (path.move == KILO_WATCH_MOVE_PLAY) out->action = KILO_WATCH_ACTION_STOP;
      return;
    }
  }

  if (path.may_hold) hold(body, at, most, s.wide, out);
  else out->hold_n = 0;
}

}  // namespace watch
}  // namespace kilo
