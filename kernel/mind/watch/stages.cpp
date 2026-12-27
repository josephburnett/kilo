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

void expect(const state::Body& body, const Path& path, const At& at, const int16_t& roll, const int16_t& pitch,
            const Expected& before, Expected* out) {
  *out = before;
  if (!before.any) {
    out->start[kRoll] = roll;
    out->start[kPitch] = pitch;
  }
  uint32_t dead = servo_dead_us(body), x = at.us > dead ? at.us - dead : 0;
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
  const real tau_us = body.servo_tau_ms * 1000;
  while (out->follow_us < x) {
    uint32_t dt = x - out->follow_us < step ? x - out->follow_us : step;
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
  out->play_us = at.play_us;
  for (int w = 0; w < 2; w++) {
    out->predicted[w] = path.predicted[w];
    out->at[w] = (int16_t)wrap_a16(round_i(out->follow[w]));
    out->rate[w] = before.any && at.play_us > before.play_us
                       ? (out->follow[w] - before.follow[w]) * 1000000 / (real)(at.play_us - before.play_us)
                       : 0;
  }
}

void attitude_rates(int16_t roll, int16_t pitch, int16_t rate_roll, int16_t rate_pitch, int16_t rate_yaw, real out[2]) {
  const real r = planner::radians((real)roll / 16), p = planner::radians((real)pitch / 16);
  const real cr = planner::m_cos(r), sr = planner::m_sin(r), cp = planner::m_cos(p);
  // (straight up or down there is no roll to speak of: no steeper than 85 degrees)
  const real t = planner::m_sin(p) / (cp >= 0 ? m_max(cp, (real)0.087) : m_min(cp, (real)-0.087));
  out[kRoll] = (real)rate_roll + t * (sr * (real)rate_pitch - cr * (real)rate_yaw);
  out[kPitch] = cr * (real)rate_pitch + sr * (real)rate_yaw;
}

void residual(const state::Body&, const At& at, const int16_t& roll, const int16_t& pitch, const int16_t& rate_roll,
              const int16_t& rate_pitch, const int16_t& rate_yaw, const Expected& expected, const Residual& before,
              Residual* out) {
  *out = Residual();
  if (!expected.any) return;
  out->any = true;
  out->us = at.us;
  out->play_us = at.play_us;
  const int16_t meas[2] = {roll, pitch};
  bool next = before.any && at.play_us > before.play_us;
  const uint32_t dt = at.play_us - before.play_us;
  real rate[2];
  attitude_rates(roll, pitch, rate_roll, rate_pitch, rate_yaw, rate);
  for (int w = 0; w < 2; w++) {
    int32_t d = wrap_a16((int32_t)meas[w] - expected.at[w]);
    out->off[w] = sat16(d);
    out->rate[w] = rate[w] - expected.rate[w];
    if (!next) continue;
    int32_t was = before.off[w];
    bool farther = d > 0 ? was > 0 && d > was : d < 0 && was < 0 && d < was;
    if (farther) out->growing_us[w] = before.growing_us[w] + dt;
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

// The hold: started, kept or ended.
void hold(const BodyModel& m, const At& at, int32_t off, int32_t band, Judged* out) {
  const auto& n = m.watch;
  if (!out->holding) {
    out->hold_n = off * 100 > band * n.adapt_start_pct ? inc(out->hold_n) : 0;
    if (out->hold_n < n.adapt_start_readings || out->holds >= n.adapt_max_holds || !at.keys_left) return;
    out->action = KILO_WATCH_ACTION_HOLD;
    out->holding = true;
    out->hold_from_us = at.play_us;
    out->hold_n = 0;
    out->holds++;
    return;
  }
  out->hold_n = off * 100 <= band * n.adapt_settle_pct ? inc(out->hold_n) : 0;
  if (out->hold_n < n.adapt_settle_readings && at.play_us - out->hold_from_us < (uint32_t)n.adapt_max_ms * 1000u) return;
  out->action = KILO_WATCH_ACTION_GO_ON;
  out->holding = false;
  out->hold_n = 0;
}

}  // namespace

void judge(const state::Body& body, const Path& path, const At& at, const int16_t& roll, const int16_t& pitch,
           const Expected& e, const Residual& r, const Judged& before, Judged* out) {
  *out = Judged();
  out->holding = before.holding;
  out->hold_n = before.hold_n;
  out->holds = before.holds;
  out->hold_from_us = before.hold_from_us;
  if (!e.any || !r.any) return;
  const auto& n = body.watch;
  if (at.us < path.watch_from_us || (path.watch_until_us != 0 && at.us >= path.watch_until_us)) {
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
    uint8_t support = (uint8_t)(s.support & (e.seg > 0 ? path.seg[e.seg - 1].support : s.support));
    uint8_t axes = balance_axes(support);
    const uint32_t board = board_acts_us(body);
    const real reach = (real)(body.balance.max_corr_deg * 16);
    const real follow = (real)(body.balance.slew_deg_per_tick * 16 * 1000) / KILO_TICK_MS;  // a16/s
    const int16_t meas[2] = {roll, pitch};
    bool past = false;
    for (int w = 0; w < 2; w++) {
      if (!e.predicted[w]) continue;
      bool takes = (axes >> w & 1) != 0 && (real)off[w] <= reach && m_fabs(r.rate[w]) <= follow;
      if (takes) out->flags |= w == kRoll ? KILO_JUDGED_FLAGS_TAKES_ROLL : KILO_JUDGED_FLAGS_TAKES_PITCH;
      out->lead_us[w] = takes ? board : stop_acts_us(body);
      real q = (real)meas[w] + r.rate[w] * (real)out->lead_us[w] / 1000000, lo = 0, hi = 0;
      span(path, e, w, &lo, &hi);
      real ahead = q > hi ? q - hi : q < lo ? q - lo : 0;
      out->ahead[w] = sat16(round_i(ahead));
      out->room[w] = s.room[w][ahead >= 0 ? 0 : 1];
      if (!past && m_fabs(ahead) > (real)out->room[w]) {
        past = true;
        out->axis = (uint8_t)w;
      }
    }
    if (past) {
      out->flags |= KILO_JUDGED_FLAGS_PAST;
      out->over = inc(before.over);
      if (out->over >= n.over_readings) out->rule = KILO_WATCH_RULE_ROOM;
    }
    bool hind = axes == 1;
    if (hind && s.band > 0 && off[kRoll] > s.band && r.growing_us[kRoll] >= board) {
      out->flags |= KILO_JUDGED_FLAGS_LOSING;
      if (out->rule == KILO_WATCH_RULE_NONE && !s.down) {
        out->rule = KILO_WATCH_RULE_LOSING;
        out->axis = kRoll;
      }
    }
    if (out->rule != KILO_WATCH_RULE_NONE) {
      if (path.move == KILO_WATCH_MOVE_PLAY) out->action = KILO_WATCH_ACTION_STOP;
      return;
    }
  }

  if (path.may_hold && s.band > 0) hold(body, at, most, s.band, out);
  else out->hold_n = 0;
}

}  // namespace watch
}  // namespace kilo
