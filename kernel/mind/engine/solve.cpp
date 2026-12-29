#include "engine/solve.h"
#include "engine/heading.h"
#include "engine/sway.h"
#include "engine/work.h"

namespace kilo {
namespace engine {

using planner::ceil_i;
using planner::clamp;
using planner::fit_attitude;
using planner::floor_i;
using planner::kPi;
using planner::leg_lengths;
using planner::m_cos;
using planner::m_fabs;
using planner::m_inf;
using planner::m_max;
using planner::m_min;
using planner::m_sqrt;
using planner::radians;
using planner::round_i;
using planner::stability;
using planner::V2;
using planner::V3;
using planner::world_points;
using planner::hull;
using planner::kLeft;
using planner::kFront;

static real smooth01(real s) {  // 0..1 -> 0..1 with zero slope at both ends
  s = m_min((real)1.0, m_max((real)0.0, s));
  return ((real)1.0 - m_cos(kPi * s)) / (real)2.0;
}

// Each leg's servos by the body's joint id (LF RF RB LB): its shoulder and its knee.
constexpr int kShoulder[kLegs] = {8, 9, 10, 11};
constexpr int kKnee[kLegs] = {12, 13, 14, 15};

// Where a pair of the trot lands on a side whose stride is s: half the stride and the shift, at most trot_land_past_mm past half
// the stride, and as far past the shoulder the other way.
static real trot_land(const BodyModel& m, real s, real shift) {
  const real past = m.walk.trot_land_past_mm, half = s / 2, at = half + shift;
  return s >= 0 ? clamp(at, -past, half + past) : clamp(at, half - past, past);
}

// The shifts past which trot_land moves neither side's landing any further.
static void trot_shifts(const BodyModel& m, const real s[2], real* lo, real* hi) {
  *lo = *hi = 0;
  for (int side = 0; side < 2; side++) {
    const real past = m.walk.trot_land_past_mm, over = past + m_fabs(s[side]) / 2;  // back over half the stride, and past the shoulder
    *lo = m_min(*lo, s[side] >= 0 ? -over : -past);
    *hi = m_max(*hi, s[side] >= 0 ? past : over);
  }
}

static real lift_at(real h, int j, int w) { return h * ((real)1.0 - m_cos(2 * kPi * (real)j / (real)w)) / 2; }

// ---- the legs' kinematics: one tick of the clock, the swings and the slide ---------------------

void Solver::Kin::step(const BodyModel& m, const Ctx& c, bool wait) {
  const auto& n = m.walk;
  for (int leg = 0; leg < kLegs; leg++) lift[leg] = 0;
  uint8_t lifts = 0;
  if (!wait) {
    if (!c.trot) clock.set_cycle(stance + (real)c.w_new);
    if (!c.hold_clock) {
      clock.slew_offsets(swinging(), n.clock_slew);
      lifts = clock.advance(false) & c.allow;
    }
    if (c.next_cycle > 0) clock.set_cycle(c.next_cycle);
    // the commands move toward what was asked
    for (int i = 0; i < 2; i++) s[i] += clamp(c.s_tgt[i] - s[i], -c.slew, c.slew);
    stance = m_min(stance * ((real)1.0 + n.stance_slew), m_max(stance / ((real)1.0 + n.stance_slew), c.stance_tgt));
    h += clamp(c.h_tgt - h, -n.height_slew_mm, n.height_slew_mm);
    centre += clamp(c.centre_tgt - centre, -n.centre_slew_mm, n.centre_slew_mm);
  }
  for (int leg = 0; leg < kLegs; leg++) {
    int side = kLeft[leg] ? 0 : 1;
    if (j[leg] == 0 && (lifts & (1u << leg))) {  // lift-off
      j[leg] = 1;
      w[leg] = c.w_new;
      x0[leg] = x[leg];
      hl[leg] = c.step_h;
      caught[leg] = false;
    } else if (j[leg] > 0 && !wait) {
      j[leg]++;
    }
    if (j[leg] == 0) {
      if (!wait) x[leg] -= s[side] / stance;
      continue;
    }
    if (caught[leg]) {  // a caught foot comes down where it is, in catch_ticks
      if (!wait) caught_t[leg]++;
      lift[leg] = caught_lift[leg] * ((real)1.0 - smooth01((real)caught_t[leg] / (real)n.catch_ticks));
      if (caught_t[leg] >= n.catch_ticks) {
        j[leg] = 0;
        caught[leg] = false;
        lift[leg] = 0;
      }
      continue;
    }
    real sj = (real)j[leg] / (real)w[leg];
    real to = c.trot ? trot_land(m, s[side], shift) : s[side] / (real)2.0 + centre;
    x[leg] = x0[leg] + (to - x0[leg]) * smooth01(sj);
    lift[leg] = lift_at(hl[leg], j[leg], w[leg]);
    if (j[leg] >= w[leg]) {  // touchdown
      j[leg] = 0;
      lift[leg] = 0;
    }
  }
}

uint8_t Solver::Kin::swinging() const {
  uint8_t m = 0;
  for (int leg = 0; leg < kLegs; leg++)
    if (j[leg] > 0) m |= (uint8_t)(1u << leg);
  return m;
}

// ---- the solver -----------------------------------------------------------------------------

Solver::Solver(const BodyModel& model) : model_(&model) {
  take(default_gait());
  lw_ = model.walk.trot_swing_min_ticks;
  stats_.min_margin = m_inf();
}

void Solver::start(const Gait& g, Direction d, real speed_mm_s, uint32_t tick, real start_height, real steer,
                   real cadence) {
  tick_ = tick;
  lag_ = model_->lag_ticks(kTickMs);
  settle_ = model_->settle_ticks(kTickMs);
  alpha_ = model_->response_alpha(kTickMs);
  for (int leg = 0; leg < kLegs; leg++) {  // the leg's servos' dead time beyond the robot's, in ticks
    real d = (model_->joint_lag_ms(kShoulder[leg]) + model_->joint_lag_ms(kKnee[leg])) / 2 - model_->servo_lag_ms;
    lead_[leg] = d / kTickMs;
  }
  has_prev_feet_ = false;
  resp_ = {0, 0};
  take(g);
  pending_ = nullptr;
  direction_ = d;
  steer_ = clamp(steer, -1, 1);
  trim_ = 0;
  speed_mm_s_ = speed_mm_s < 0 ? own_.default_mm_s : m_fabs(speed_mm_s);
  cadence_ = cadence;
  k_ = Kin();
  k_.h = start_height < 0 ? model_->stance_height(model_->stance_h_256) : start_height;
  for (int leg = 0; leg < kLegs; leg++) halt_kept_[leg] = false;
  stopping_ = halting_ = finishing_ = done_ = false;
  halt_t_ = 0;
  halt_slew_ = 0;
  finish_t_ = finish_n_ = 0;
  held_ = 0;
  lw_ = model_->walk.trot_swing_min_ticks;
  err_[0] = err_[1] = 0;
  prev_att_ = {0, 0};
  hist_n_ = (int)lag_ + 3;
  if (hist_n_ > kHistMax) hist_n_ = kHistMax;
  for (int i = 0; i < hist_n_; i++) att_hist_[i] = {0, 0};
  for (int k = 0; k < kHorizon; k++) path_dx_[k] = path_roll_[k] = 0;
  dx_ = roll_ = dx_prev_ = roll_prev_ = 0;
  has_last_ = false;
  stats_ = {0, 0, 0, m_inf(), 0};
  apply_timing();
  k_.stance = stance_tgt_;
  begin_gait();
}

// The clock for the gait now: its first lift start_ticks from now.
void Solver::begin_gait() {
  Timing tm = timing();
  real cycle = gait_->trots ? own_.cycle_ticks : tm.cycle_ticks;
  real off[kLegs];
  offsets(*model_, *gait_, gait_->trots ? own_.swing_ticks : tm.swing_ticks, cycle, off, reversed());
  real first = 1;
  for (int leg = 0; leg < kLegs; leg++) first = m_min(first, off[leg]);
  k_.clock.start(off, cycle, first - (real)model_->walk.start_ticks / cycle);
  lw_ = model_->walk.trot_swing_min_ticks;
  k_.shift = 0;
}

void Solver::apply_timing() {
  Timing tm = timing();
  w_tgt_ = tm.swing_ticks;
  stance_tgt_ = tm.stance_ticks;
  if (!gait_->trots) {  // the lifts' places in the cycle for this swing and cadence
    real off[kLegs];
    offsets(*model_, *gait_, w_tgt_, tm.cycle_ticks, off, reversed());
    k_.clock.retarget(off);
  }
  aim_strides(tm);
}

// The strides asked of each side: 0 going home, else the speed's bent by the steer and the trim.
void Solver::aim_strides(const Timing& tm) {
  if (homing()) {
    s_tgt_[0] = s_tgt_[1] = 0;
  } else {
    real cap = gait_->trots ? model_->walk.trot_side_mm_per_tick * (real)trot_swing_for(*model_, tm.speed_mm_s) - model_->walk.trot_side_less_mm
                               : side_cap(*model_, *gait_, tm.swing_ticks);
    side_strides(*model_, direction_, tm.stride_mm, s_tgt_, steer_ + trim_, cap);
  }
}

void Solver::set_speed(real v) {
  speed_mm_s_ = m_fabs(v);
  apply_timing();
}
void Solver::set_direction(Direction d) {
  direction_ = d;
  apply_timing();
}
void Solver::set_steer(real s) {
  steer_ = clamp(s, -1, 1);
  apply_timing();
}
void Solver::set_trim(real t) {
  trim_ = clamp(t, -1, 1);
  apply_timing();
}
void Solver::set_cadence(real c) {
  cadence_ = c;
  apply_timing();
}

void Solver::set_gait(const Gait& g) {
  if (stopping_) return;
  if (&g == gait_) {
    if (pending_ != nullptr) {
      pending_ = nullptr;
      apply_timing();
    }
    return;
  }
  pending_ = &g;
  apply_timing();
}

void Solver::stop() {
  stopping_ = true;
  pending_ = nullptr;
  apply_timing();
}

void Solver::halt() {
  if (done_ || finishing_ || halting_) return;
  stopping_ = halting_ = true;
  halt_t_ = 0;
  pending_ = nullptr;
  for (int leg = 0; leg < kLegs; leg++) halt_kept_[leg] = false;
  halt_slew_ = m_max(own_.stride_slew_mm, m_max(m_fabs(k_.s[0]), m_fabs(k_.s[1])) / (real)model_->walk.halt_ramp_ticks);
  apply_timing();
  for (int leg = 0; leg < kLegs; leg++) {  // every foot in the air comes down where it is
    // a foot in its last tick of swing lands anyway
    if (k_.j[leg] == 0 || k_.caught[leg] || k_.j[leg] >= k_.w[leg] - 1) continue;
    k_.caught[leg] = true;
    k_.caught_t[leg] = 0;
    k_.caught_lift[leg] = lift_at(k_.hl[leg], k_.j[leg], k_.w[leg]);
    halt_kept_[leg] = true;
  }
}

void Solver::ask(const Asked& a) {
  set_gait(*a.gait);
  direction_ = a.direction;
  steer_ = clamp(a.steer, -1, 1);
  cadence_ = a.cadence;
  speed_mm_s_ = m_fabs(a.speed_mm_s);
  apply_timing();
  if (a.stop) stop();
  if (a.halt) halt();
}

real Solver::height_target() const {
  if (finishing_) return model_->stance_height(model_->stance_h_256);
  return model_->stance_height(own_.body_h_256);
}

real Solver::centre_target() const {
  if (!gait_->centre_com || homing()) return 0;
  real xs[kLegs] = {0, 0, 0, 0};
  real z = model_->stance_height(own_.body_h_256);
  real zs[kLegs] = {z, z, z, z};
  return model_->com(xs, zs).x;
}

bool Solver::strides_gone() const { return m_fabs(k_.s[0]) < (real)0.05 && m_fabs(k_.s[1]) < (real)0.05; }

bool Solver::leg_home(int leg) const {
  if (!strides_gone()) return false;
  real tol = halting_ ? model_->walk.halt_home_mm : model_->walk.home_mm;
  return m_fabs(k_.x[leg]) < tol || halt_kept_[leg];
}

bool Solver::home() const {
  if (k_.swinging() != 0) return false;
  for (int leg = 0; leg < kLegs; leg++)
    if (!leg_home(leg)) return false;
  return true;
}

// Where the pair that lifts now (w ticks of swing) is to land, ahead of half a stride: where he rocks least while it carries him.
// How he sways from now on is followed on the one prediction of it (engine/sway.h) with two landings, trot_land_try_mm either
// side of the last; his roll goes with the landing as good as in a line, so the two say where its squares are the least, from
// the pair's touchdown to the next pair's, both as the servos answer them. trot_land_share of the way there is taken each step,
// and the shift goes no further than a landing does (trot_shifts): asked for more, it stays there (stats().at_bound), and is
// back as soon as the sway asks for less.
real Solver::trot_shift(int w, const Sway* now) {
  constexpr int kMost = Sway::kMostAhead;
  const auto& n = model_->walk;
  real lo, hi;
  trot_shifts(*model_, s_tgt_, &lo, &hi);
  const real last = clamp(k_.shift, lo, hi);  // (the strides may be others since)
  const real at[2] = {m_max(lo, last - n.trot_land_try_mm), m_min(hi, last + n.trot_land_try_mm)};
  const int answered = round_i(lag_) + round_i(model_->servo_tau_ms / kTickMs);
  const int from = w + 1 + answered, to = m_min(2 * (w + 1) + answered, kMost);
  real roll[2][kMost];
  for (int i = 0; i < 2; i++) {
    Kin k = k_;
    k.shift = at[i];
    Ctx c = context();
    c.w_new = w;
    c.next_cycle = (real)(2 * (w + 1));
    Sway s = now != nullptr ? *now : Sway();
    TickPlan p = {};
    for (int t = 0; t < to; t++) {
      k.step(*model_, c, false);
      c.next_cycle = 0;
      p.tick = tick_ + (uint32_t)t;
      p.support = 0;
      real zs[kLegs];
      leg_lengths(*model_, k.x, k.h, 0, 0, zs);
      for (int leg = 0; leg < kLegs; leg++) {
        p.xq[leg] = (int16_t)round_i(k.x[leg] * 4);
        p.zq[leg] = (int16_t)round_i((zs[leg] - k.lift[leg]) * 4);
        if (k.lift[leg] <= (real)1e-6) p.support |= (uint8_t)(1u << leg);
      }
      const Sway before = s;
      sway(*model_, p, gait_index(*gait_), false, before, &s);
      roll[i][t] = s.tilt[kRollAxis];
    }
  }
  real num = 0, den = 0;
  for (int t = from; t < to; t++) {
    const real d = roll[1][t] - roll[0][t], mean = (roll[1][t] + roll[0][t]) / 2;
    num += mean * d;
    den += d * d;
  }
  if (den <= (real)1e-6) return last;  // (the two rock him alike: they say nothing of a better one)
  const real off = (at[0] + at[1]) / 2 + (at[0] - at[1]) * num / den - last;  // from the last landing to the best
  const real next = last + n.trot_land_share * clamp(off, -n.trot_land_past_mm, n.trot_land_past_mm);
  if (next < lo || next > hi) stats_.at_bound++;
  return clamp(next, lo, hi);
}

// A w-tick swing from where the foot is to `to` turns no joint more than trot_joint_deg_per_tick.
bool Solver::swing_ok(int leg, real to, int w) const {
  const real lim = radians(model_->walk.trot_joint_deg_per_tick);
  const real x0 = k_.x[leg], h = k_.h, lift = own_.step_h_mm;
  real a1, a2;
  model_->ik(leg, x0, h, &a1, &a2);
  for (int j = 1; j <= w; j++) {
    real b1, b2;
    real sj = (real)j / (real)w;
    model_->ik(leg, x0 + (to - x0) * smooth01(sj), h - lift * ((real)1.0 - m_cos(2 * kPi * sj)) / 2, &b1, &b2);
    if (m_fabs(b1 - a1) > lim || m_fabs(b2 - a2) > lim) return false;
    a1 = b1;
    a2 = b2;
  }
  return true;
}

// The trot's swing for the pair lifting now (as the trot walked on the floor): the
// speed's, at most a tick longer than the last pair's (the build-up) and at most a tick shorter,
// long enough for the step it carries, and away from the steady trot long enough for no joint to
// pass trot_joint_deg_per_tick. Sets this step's landing.
int Solver::trot_swing(uint8_t legs, const Sway* now) {
  const auto& n = model_->walk;
  const int w_min = n.trot_swing_min_ticks, w_most = n.trot_swing_max_ticks + n.trot_swing_over_ticks;
  const bool going_home = homing();
  int wt = trot_swing_for(*model_, timing().speed_mm_s);
  int w = going_home ? w_min : (wt < lw_ + 1 ? wt : lw_ + 1);
  real to[kLegs] = {};
  const bool goes = !going_home && m_max(m_fabs(s_tgt_[0]), m_fabs(s_tgt_[1])) > (real)1e-6;
  if (!goes) k_.shift = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    if (!(legs & (1u << leg))) continue;
    int side = kLeft[leg] ? 0 : 1;
    real sc = k_.s[side];
    if (going_home) {
      to[leg] = sc / (real)2.0;
    } else {
      const real lt = trot_land(*model_, s_tgt_[side], k_.shift), lc = trot_land(*model_, sc, k_.shift);  // (by the last step's shift)
      to[leg] = m_fabs(lc - k_.x[leg]) > m_fabs(lt - k_.x[leg]) ? lc : lt;
    }
    real d = m_fabs(to[leg] - k_.x[leg]) + m_fabs(sc) / m_max((real)1.0, k_.stance);
    int need = ceil_i(d / n.trot_step_mm_per_tick - (real)1e-9);
    if (need > w) w = need;
  }
  if (lw_ - 1 > w) w = lw_ - 1;
  if (w > w_most) w = w_most;
  if (w < w_min) w = w_min;
  if (going_home || pending_ != nullptr) {
    for (; w < w_most; w++) {
      bool ok = true;
      for (int leg = 0; leg < kLegs && ok; leg++)
        if (legs & (1u << leg)) ok = swing_ok(leg, to[leg], w);
      if (ok) break;
    }
  }
  lw_ = w;
  if (goes) k_.shift = trot_shift(w, now);
  return w;
}

Solver::Ctx Solver::context() const {
  Ctx c;
  c.s_tgt[0] = s_tgt_[0];
  c.s_tgt[1] = s_tgt_[1];
  c.slew = halting_ ? halt_slew_ : own_.stride_slew_mm;
  c.stance_tgt = stance_tgt_;
  c.h_tgt = height_target();
  c.centre_tgt = centre_target();
  c.w_new = w_tgt_;
  c.step_h = own_.step_h_mm;
  c.trot = gait_->trots;
  c.allow = 0xF;
  c.hold_clock = false;
  c.next_cycle = 0;
  return c;
}

// Signed distance (mm, + inside) of the centre of mass from each edge of the support polygon, the
// gait-frame feet shifted by dx and the body rolled.
int Solver::edge_margins(const real xg[kLegs], const real lift[kLegs], uint8_t support, real h, real dx,
                         real roll, real out[kLegs]) const {
  real xs[kLegs], zs[kLegs];
  for (int leg = 0; leg < kLegs; leg++) xs[leg] = xg[leg] - dx;
  leg_lengths(*model_, xs, h, 0, roll, zs);
  for (int leg = 0; leg < kLegs; leg++) zs[leg] -= lift[leg];
  V3 com, feet[kLegs];
  world_points(*model_, xs, zs, 0, roll, &com, feet);
  V2 pts[kLegs], poly[kLegs];
  int n = 0;
  for (int leg = 0; leg < kLegs; leg++)
    if (support & (1u << leg)) pts[n++] = {feet[leg].x, feet[leg].y};
  n = hull(pts, n, poly);
  for (int i = 0; i < n; i++) {
    V2 a = poly[i], b = poly[(i + 1) % n];
    real ex = b.x - a.x, ey = b.y - a.y;
    real L = m_sqrt(ex * ex + ey * ey);
    if (L == 0) L = 1;
    out[i] = (ex * (com.y - a.y) - ey * (com.x - a.x)) / L;
  }
  return n;
}

// The weight's path over the next kHorizon ticks (solve.h, 3.): the margins linearised about the
// last path, then sweeps of the smoothest path inside them; this tick's pose is its first point.
void Solver::solve_lean(const Ctx& now, bool advanced) {
  const auto& own = model_->walk;
  const bool want = own_.margin_mm >= 0 && !finishing_;
  if (advanced) {
    for (int k = 0; k + 1 < kHorizon; k++) {
      path_dx_[k] = path_dx_[k + 1];
      path_roll_[k] = path_roll_[k + 1];
    }
  }
  struct Row {
    real g[2];
    real b;
  };
  static_assert(kHorizon <= 64, "the path's rows");
  Row rows[kHorizon][3];
  uint8_t nrows[kHorizon] = {};
  if (want) {
    // the feet over the horizon: tick 0 is this tick's (already stepped), then as the clock goes
    Kin k = k_;
    Ctx c = now;
    c.next_cycle = 0;
    real lift0[kLegs];
    for (int leg = 0; leg < kLegs; leg++) lift0[leg] = k_.lift[leg];
    for (int t = 0; t < kHorizon; t++) {
      const real* lift = lift0;
      if (t > 0) {
        c.hold_clock = halting_ && halt_t_ + t < own.halt_hold_ticks;  // the quick stop's hold, as it runs out
        k.step(*model_, c, false);
        lift = k.lift;
      }
      uint8_t support = 0;
      int n_up = 0;
      for (int leg = 0; leg < kLegs; leg++) {
        if (lift[leg] <= (real)1e-6) support |= (uint8_t)(1u << leg);
        else n_up++;
      }
      if (n_up != 1) continue;
      real m0[kLegs], m1[kLegs], m2[kLegs];
      real pdx = path_dx_[t], pr = path_roll_[t];
      int n = edge_margins(k.x, lift, support, k.h, pdx, pr, m0);
      edge_margins(k.x, lift, support, k.h, pdx + 1, pr, m1);
      edge_margins(k.x, lift, support, k.h, pdx, pr + 1, m2);
      int e2 = 0;
      for (int e = 0; e < n && e2 < 3; e++) {
        real g0 = m1[e] - m0[e], g1 = m2[e] - m0[e];
        if (m0[e] > own_.margin_mm + own.weight_far_mm) continue;  // far inside: not a constraint here
        rows[t][e2] = {{g0, g1}, own_.margin_mm - m0[e] + g0 * pdx + g1 * pr};
        e2++;
      }
      nrows[t] = (uint8_t)e2;
    }
  }
  // sweeps: each point the smoothest given its neighbours, then inside its margins and bounds
  const real a = 1, b = own.weight_smooth, c2 = own.weight_smooth2;
  const real den = a + 2 * b + 6 * c2;
  const real wr = own_.roll_cost;
  for (int it = 0; it < own.weight_sweeps; it++) {
    for (int t = 0; t < kHorizon; t++) {
      real u[2];
      for (int q = 0; q < 2; q++) {
        const real* p = q == 0 ? path_dx_ : path_roll_;
        real m1 = t >= 1 ? p[t - 1] : (q == 0 ? dx_ : roll_);
        real m2 = t >= 2 ? p[t - 2] : t == 1 ? (q == 0 ? dx_ : roll_) : (q == 0 ? dx_prev_ : roll_prev_);
        real p1 = t + 1 < kHorizon ? p[t + 1] : p[kHorizon - 1];
        real p2 = t + 2 < kHorizon ? p[t + 2] : p[kHorizon - 1];
        u[q] = (b * (m1 + p1) + c2 * (4 * m1 + 4 * p1 - m2 - p2)) / den;
      }
      for (int pass = 0; pass < 3; pass++)
        for (int e = 0; e < nrows[t]; e++) {
          const Row& r = rows[t][e];
          real v = r.g[0] * u[0] + r.g[1] * u[1];
          if (v >= r.b) continue;
          real nn = r.g[0] * r.g[0] + r.g[1] * r.g[1] / wr;
          if (nn < (real)1e-9) continue;
          real l = (r.b - v) / nn;
          u[0] += r.g[0] * l;
          u[1] += r.g[1] * l / wr;
        }
      path_dx_[t] = clamp(u[0], -own.weight_shift_max_mm, own.weight_shift_max_mm);
      path_roll_[t] = clamp(u[1], -own_.roll_max_deg, own_.roll_max_deg);
    }
  }
  if (!want) {
    for (int t = 0; t < kHorizon; t++) path_dx_[t] = path_roll_[t] = 0;
  }
  dx_prev_ = dx_;
  roll_prev_ = roll_;
  dx_ += clamp(path_dx_[0] - dx_, -own.weight_shift_step_mm, own.weight_shift_step_mm);
  roll_ += clamp(path_roll_[0] - roll_, -own.weight_roll_step_deg, own.weight_roll_step_deg);
}

// The margin the lifts due now would leave: the feet after this tick, the body where the path
// puts it this tick (the lean gate).
real Solver::lift_margin(const Ctx& c) const {
  const auto& w = model_->walk;
  Kin k = k_;
  k.step(*model_, c, false);
  uint8_t support = 0;
  for (int leg = 0; leg < kLegs; leg++)
    if (k.lift[leg] <= (real)1e-6) support |= (uint8_t)(1u << leg);
  real dx = dx_ + clamp(path_dx_[1] - dx_, -w.weight_shift_step_mm, w.weight_shift_step_mm);
  real roll = roll_ + clamp(path_roll_[1] - roll_, -w.weight_roll_step_deg, w.weight_roll_step_deg);
  real m[kLegs];
  int n = edge_margins(k.x, k.lift, support, k.h, dx, roll, m);
  real lo = m_inf();
  for (int e = 0; e < n; e++) lo = m_min(lo, m[e]);
  return lo;
}

// The quick stop: the clock passes over the turns of the legs that are home already, and over the slow gait's time on
// four feet, to the next leg that steps home. It lifts crawl_gap_min_ticks after the last foot is down (or the hold is over), and later while the weight is not there (next()).
void Solver::skip_wait(uint8_t steps_home) {
  if (!strides_gone()) return;  // which legs are home is not known yet
  int down = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    if (k_.j[leg] == 0) continue;
    steps_home &= (uint8_t)~(1u << leg);
    down = planner::m_max(down, k_.w[leg] - k_.j[leg]);
  }
  int next = -1;
  for (int leg = 0; leg < kLegs; leg++)
    if ((steps_home & (1u << leg)) && (next < 0 || k_.clock.ahead(leg) < k_.clock.ahead(next))) next = leg;
  const int held = model_->walk.halt_hold_ticks - halt_t_;  // (the clock stands meanwhile)
  const real due = (real)(down + model_->walk.crawl_gap_min_ticks - (held > 0 ? held : 0));
  if (next >= 0 && due >= 1 && k_.clock.ahead(next) > due) k_.clock.skip_to(next, due);
}

const TickPlan& Solver::next(const Sway* now) {
  work().solver_ticks++;
  const auto& n = model_->walk;
  // a gait change: once every leg is home, the new gait from its first lift
  if (pending_ != nullptr && home()) {
    take(*pending_);
    pending_ = nullptr;
    apply_timing();
    k_.stance = stance_tgt_;
    begin_gait();
  }
  if (stopping_ && !finishing_ && home()) {
    finishing_ = true;
    finish_t_ = 0;
    finish_dx_ = dx_;
    finish_roll_ = roll_;
    real need = kPi / 2 * m_fabs(dx_) / n.level_mm_s / kTickS;  // the shift back at most level_mm_s
    finish_n_ = m_max((real)(settle_ + n.level_ticks), need) > (real)(settle_ + n.level_ticks) ? ceil_i(need) : settle_ + n.level_ticks;
  }
  if (finishing_ && finish_t_ >= finish_n_ + settle_) done_ = true;

  Ctx c = context();
  // which legs may lift: none in the quick stop's hold, none at home while stopping
  uint8_t allow = 0xF;
  if (finishing_) allow = 0;
  c.hold_clock = halting_ && halt_t_ < n.halt_hold_ticks;
  for (int leg = 0; leg < kLegs; leg++)
    if (homing() && leg_home(leg)) allow &= (uint8_t)~(1u << leg);
  c.allow = allow;
  if (halting_ && !c.trot) skip_wait(allow);
  StepClock peek = k_.clock;
  if (!c.trot) peek.set_cycle(k_.stance + (real)c.w_new);
  uint8_t due = c.hold_clock ? 0 : peek.advance(false) & allow & (uint8_t)~k_.swinging();

  // the clock waits: a lift due while the body is off the plan (not in the quick stop), or the weight not yet there
  bool wait = false;
  if (due != 0 && held_ < n.hold_max_ticks) {
    if (!halting_ && m_max(m_fabs(err_[0]), m_fabs(err_[1])) > n.gate_deg) {
      wait = true;
      stats_.holds++;
    } else if (own_.margin_mm >= 0 && lift_margin(c) < own_.margin_mm - n.weight_tol_mm) {
      wait = true;
      stats_.waits++;
    }
  }
  if (wait) held_++;
  else if (due != 0) held_ = 0;
  if (due != 0 && c.trot && !wait) {
    c.w_new = trot_swing(due, now);
    c.next_cycle = (real)(2 * (c.w_new + 1));
  }
  // a swinging leg lands at once when the body tips toward it
  for (int leg = 0; leg < kLegs; leg++) {
    int j = k_.j[leg];
    if (j < 1 || j >= k_.w[leg] || k_.caught[leg]) continue;
    if (tip_toward(leg) > n.catch_deg) {
      k_.caught[leg] = true;
      k_.caught_t[leg] = 0;
      k_.caught_lift[leg] = lift_at(k_.hl[leg], j, k_.w[leg]);
      stats_.catches++;
      if (halting_) halt_kept_[leg] = true;
    }
  }
  k_.step(*model_, c, wait);
  solve_lean(c, !wait);
  if (finishing_) {  // the level-out: the shift and the roll back to 0
    real f = smooth01((real)(finish_t_ + 1) / (real)finish_n_);
    dx_ = finish_dx_ * ((real)1.0 - f);
    roll_ = finish_roll_ * ((real)1.0 - f);
    finish_t_++;
  }
  if (halting_) halt_t_++;

  // the feet in the body frame, the legs' lengths, the lift
  TickPlan& out = last_;
  real xs[kLegs], zs[kLegs], xi[kLegs], zi[kLegs];
  for (int leg = 0; leg < kLegs; leg++) xs[leg] = k_.x[leg] - dx_;
  leg_lengths(*model_, xs, k_.h, 0, roll_, zs);
  uint8_t support = 0, lifting = 0;
  int n_lifting = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    real x = clamp(xs[leg], kXMinMm, kXMaxMm);
    real z = clamp(zs[leg] - k_.lift[leg], kZMinMm, kZMaxMm);
    xi[leg] = (real)round_i(x * 4) / 4;  // the plan's feet, as POSE can carry them
    zi[leg] = (real)round_i(z * 4) / 4;
    // each leg's own servo lead ([model.correction]): a leg whose servos start later than the
    // robot's gets its foot that much earlier, along its path (0 for every leg until measured)
    real lead = lead_[leg];
    real xl = x, zl = z;
    if (lead != 0 && has_prev_feet_) {
      xl = clamp(x + (x - prev_x_[leg]) * lead, kXMinMm, kXMaxMm);
      zl = clamp(z + (z - prev_z_[leg]) * lead, kZMinMm, kZMaxMm);
    }
    prev_x_[leg] = x;
    prev_z_[leg] = z;
    out.xq[leg] = (int16_t)round_i(xl * 4);
    out.zq[leg] = (int16_t)round_i(zl * 4);
    if (k_.lift[leg] <= (real)1e-6) support |= (uint8_t)(1u << leg);
    else {
      lifting |= (uint8_t)(1u << leg);
      n_lifting++;
    }
  }
  Attitude att = fit_attitude(*model_, xi, zi, support, prev_att_);
  prev_att_ = att;
  for (int i = 0; i + 1 < hist_n_; i++) att_hist_[i] = att_hist_[i + 1];
  att_hist_[hist_n_ - 1] = att;
  real lp, lr;
  lagged(&lp, &lr);
  resp_.pitch += (lp - resp_.pitch) * alpha_;
  resp_.roll += (lr - resp_.roll) * alpha_;
  real m = stability(*model_, xi, zi, support, att.pitch, att.roll);
  if (n_lifting == 1) stats_.min_margin = m_min(stats_.min_margin, m);
  out.tick = tick_;
  out.support = support;
  out.lifting = lifting;
  out.n_lifting = (uint8_t)n_lifting;
  out.pitch = clamp(resp_.pitch, -kAttMaxDeg, kAttMaxDeg);
  out.roll = clamp(resp_.roll, -kAttMaxDeg, kAttMaxDeg);
  out.plan_pitch = att.pitch;
  out.plan_roll = att.roll;
  out.margin = m;
  out.lean_dx = dx_;
  out.lean_roll = roll_;
  has_last_ = true;
  has_prev_feet_ = true;
  tick_++;
  return out;
}

void walk_plan(const state::Body&, const Asked& asked, const HeadingHold& heading, const Lean& lean, const Sway& sway,
               const Solver& before, Solver* out) {
  *out = before;
  out->ask(asked);
  out->set_trim(heading.trim());
  out->observe(lean.err[kPitchAxis], lean.err[kRollAxis]);
  out->next(&sway);
}

void Solver::lagged(real* pitch, real* roll) const {
  int n = hist_n_ - 1;
  int i = floor_i(lag_);
  real f = lag_ - (real)i;
  int ia = n - i > 0 ? n - i : 0;
  int ib = n - i - 1 > 0 ? n - i - 1 : 0;
  Attitude a = att_hist_[ia], b = att_hist_[ib];
  *pitch = a.pitch + (b.pitch - a.pitch) * f;
  *roll = a.roll + (b.roll - a.roll) * f;
}

real Solver::tip_toward(int leg) const {
  real side = kLeft[leg] ? (real)1.0 : (real)-1.0;
  real end = kFront[leg] ? (real)1.0 : (real)-1.0;
  return side * err_[1] + end * err_[0];
}

}  // namespace engine
}  // namespace kilo
