#include "measure/script.h"
#include "util/str.h"

namespace kilo {
namespace measure {

using planner::LB;
using planner::LF;
using planner::RB;
using planner::RF;

const Experiment kExperimentTable[kExperiments] = {
    {"level", -1, 0, 0, -1},
    {"stairs_pitch", -1, 0, 0, -1},
    {"stairs_roll", -1, 0, 0, -1},
    {"twist", -1, 0, 0, -1},
    {"splay", -1, 0, 0, -1},
    {"edge_lf", LF, 37, 70, -1},
    {"edge_rf", RF, 37, -70, -1},
    {"edge_lb", LB, -37, 70, -1},
    {"edge_rb", RB, -37, -70, -1},
    {"edge_lf_away", LF, 37, 70, -1},
    {"edge_lf_toward", LF, 37, 69, -1},
    {"edge_rf_away", RF, 37, -70, -1},
    {"edge_lb_toward", LB, -37, 69, -1},
    {"quick_lf", -1, 0, 0, LF},
    {"quick_rf", -1, 0, 0, RF},
    {"quick_lb", -1, 0, 0, LB},
    {"quick_rb", -1, 0, 0, RB},
    {"head", -1, 0, 0, -1},
    {"tail", -1, 0, 0, -1},
    {"check", -1, 0, 0, -1},
    {"level_end", -1, 0, 0, -1},
};

namespace {

// The experiments' indices (kExperimentTable's order).
enum : uint8_t {
  kLevel,
  kStairsPitch,
  kStairsRoll,
  kTwist,
  kSplay,
  kEdgeLf,
  kEdgeRf,
  kEdgeLb,
  kEdgeRb,
  kEdgeLfAway,
  kEdgeLfToward,
  kEdgeRfAway,
  kEdgeLbToward,
  kQuickLf,
  kQuickRf,
  kQuickLb,
  kQuickRb,
  kHead,
  kTail,
  kCheck,
  kLevelEnd
};

int iabs(int v) { return v < 0 ? -v : v; }

struct Layout {
  const Numbers<real>::Loops::Measure& num;
  Step* steps;
  int n = 0;

  void add(uint8_t exp, const char* phase, StepKind kind, int ticks, bool keep_x, const int dx[4], const int dz[4],
           const int* head = nullptr) {
    if (n == kMaxSteps) return;  // (other numbers than the model's: the script ends there)
    Step& s = steps[n++];
    s.exp = exp;
    s.phase = phase;
    s.kind = kind;
    s.ticks = (uint16_t)ticks;
    s.keep_x = keep_x;
    for (int k = 0; k < 4; k++) {
      s.dx[k] = (int8_t)dx[k];
      s.dz[k] = (int8_t)dz[k];
    }
    s.has_head = head != nullptr;
    for (int k = 0; k < 3; k++) s.head[k] = (int8_t)(head != nullptr ? head[k] : 0);
  }

  void all(int v, int out[4]) {
    for (int k = 0; k < 4; k++) out[k] = v;
  }

  void roll_dz(int mm, int out[4]) {  // + left side down (TELEMETRY roll +)
    out[LF] = -mm;
    out[RF] = mm;
    out[RB] = mm;
    out[LB] = -mm;
  }

  void pitch_dz(int mm, int out[4]) {  // + nose down (TELEMETRY pitch +)
    out[LF] = -mm;
    out[RF] = -mm;
    out[RB] = mm;
    out[LB] = mm;
  }

  void twist_dz(int mm, int out[4]) {  // + LF and RB longer, RF and LB shorter
    out[LF] = mm;
    out[RF] = -mm;
    out[RB] = mm;
    out[LB] = -mm;
  }

  void edge(uint8_t exp, int leg, int x0, int x1, int roll_mm) {
    int dz[4], up[4], zero[4] = {0, 0, 0, 0}, a[4], b[4];
    roll_dz(roll_mm, dz);
    for (int k = 0; k < 4; k++) up[k] = k == leg ? dz[k] - num.lift_mm : dz[k];
    all(x0, a);
    all(x1, b);
    add(exp, "to_start", StepKind::Move, 20, false, a, dz);
    add(exp, "settle", StepKind::Hold, 10, false, a, dz);
    add(exp, "lift", StepKind::Move, 10, false, a, up);
    add(exp, "lifted", StepKind::Hold, num.lifted_ticks, false, a, up);
    add(exp, "sweep", StepKind::Sweep, iabs(x1 - x0) * num.ticks_per_mm, false, b, up);
    add(exp, "lower", StepKind::Move, 10, true, zero, dz);
    add(exp, "lowered", StepKind::Hold, 10, true, zero, dz);
    add(exp, "home", StepKind::Move, 20, false, zero, zero);
    add(exp, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
  }

  // A foot lifted quickly and held, twice at each of two places.
  void quick(uint8_t exp, int leg, int x_far, int x_near) {
    int zero[4] = {0, 0, 0, 0}, up[4] = {0, 0, 0, 0}, dx[4];
    up[leg] = -num.lift_mm;
    const int xs[2] = {x_far, x_near};
    for (int x : xs) {
      all(x, dx);
      add(exp, "to_start", StepKind::Move, 20, false, dx, zero);
      add(exp, "settle", StepKind::Hold, 15, false, dx, zero);
      for (int r = 0; r < num.quick_repeats; r++) {
        add(exp, "up", StepKind::Move, num.quick_up_ticks, false, dx, up);
        add(exp, "up_hold", StepKind::Hold, num.quick_hold_ticks, false, dx, up);
        add(exp, "down", StepKind::Move, num.quick_up_ticks, false, dx, zero);
        add(exp, "down_hold", StepKind::Hold, num.quick_down_ticks, false, dx, zero);
      }
    }
    add(exp, "home", StepKind::Move, 20, false, zero, zero);
    add(exp, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
  }

  // The head's pan (joint 0) or the tail (2) to +deg and -deg in turn, each held.
  void swing(uint8_t exp, int joint, int deg) {
    int zero[4] = {0, 0, 0, 0}, h0[3] = {0, 0, 0}, hp[3] = {0, 0, 0}, hm[3] = {0, 0, 0};
    hp[joint] = deg;
    hm[joint] = -deg;
    add(exp, "hold", StepKind::Hold, num.turn_hold_ticks, false, zero, zero, h0);
    for (int r = 0; r < num.turn_repeats; r++) {
      add(exp, "turn", StepKind::Move, num.turn_ticks, false, zero, zero, hp);
      add(exp, "plus", StepKind::Hold, num.turn_hold_ticks, false, zero, zero, hp);
      add(exp, "turn", StepKind::Move, num.turn_ticks, false, zero, zero, hm);
      add(exp, "minus", StepKind::Hold, num.turn_hold_ticks, false, zero, zero, hm);
    }
    add(exp, "turn", StepKind::Move, num.turn_ticks, false, zero, zero, h0);
    add(exp, "hold", StepKind::Hold, num.turn_hold_ticks, false, zero, zero, h0);
    add(exp, "release", StepKind::Move, 2, false, zero, zero);
    add(exp, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
  }

  void build() {
    int zero[4] = {0, 0, 0, 0}, dz[4], dx[4];
    add(kLevel, "level", StepKind::Hold, 75, false, zero, zero);
    // the stairs: each level's half difference, the largest in thirds (pitch) and halves (roll), in the order played from home
    const int kPitch[] = {1, 2, 3, 0, -1, -2, -3, 0, 3, 2, 1, 0, -3, -2, -1, 0};
    const int kRoll[] = {1, 2, 0, -1, -2, 0, 2, 1, 0, -2, -1, 0};
    for (int lv : kPitch) {
      pitch_dz(lv * num.step_pitch_mm / 3, dz);
      add(kStairsPitch, "step", StepKind::Move, num.stair_move_ticks, false, zero, dz);
      add(kStairsPitch, "hold", StepKind::Hold, num.stair_hold_ticks, false, zero, dz);
    }
    for (int lv : kRoll) {
      roll_dz(lv * num.step_roll_mm / 2, dz);
      add(kStairsRoll, "step", StepKind::Move, num.stair_move_ticks, false, zero, dz);
      add(kStairsRoll, "hold", StepKind::Hold, num.stair_hold_ticks, false, zero, dz);
    }
    // the twist, the body twist_x_mm forward
    all(num.twist_x_mm, dx);
    add(kTwist, "to_start", StepKind::Move, 20, false, dx, zero);
    add(kTwist, "hold", StepKind::Hold, num.stair_hold_ticks, false, dx, zero);
    const int kTwists[] = {1, 2, 1, 0, -1, -2, -1, 0};
    for (int k : kTwists) {
      twist_dz(k, dz);
      add(kTwist, "step", StepKind::Move, num.stair_move_ticks, false, dx, dz);
      add(kTwist, "hold", StepKind::Hold, num.stair_hold_ticks, false, dx, dz);
    }
    add(kTwist, "home", StepKind::Move, 20, false, zero, zero);
    add(kTwist, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
    // the splay: nose down, the feet's rectangle longer, shorter, twice
    pitch_dz(num.splay_pitch_mm, dz);
    const int out[4] = {num.splay_out_mm, num.splay_out_mm, -num.splay_out_mm, -num.splay_out_mm};
    const int inn[4] = {-num.splay_in_mm, -num.splay_in_mm, num.splay_in_mm, num.splay_in_mm};
    add(kSplay, "step", StepKind::Move, 4, false, zero, dz);
    add(kSplay, "hold", StepKind::Hold, num.stair_hold_ticks, false, zero, dz);
    const int* kSplays[] = {out, inn, out, inn, zero};
    for (const int* x : kSplays) {
      add(kSplay, "step", StepKind::Move, 12, false, x, dz);
      add(kSplay, "hold", StepKind::Hold, num.stair_hold_ticks, false, x, dz);
    }
    add(kSplay, "home", StepKind::Move, 4, false, zero, zero);
    add(kSplay, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
    int S = num.sweep_span_mm;
    edge(kEdgeLf, LF, num.crossing_front_mm + S, num.crossing_front_mm - S, 0);  // front feet lifted: the tripod stands with the feet forward
    edge(kEdgeRf, RF, num.crossing_front_mm + S, num.crossing_front_mm - S, 0);
    edge(kEdgeLb, LB, num.crossing_back_mm - S, num.crossing_back_mm + S, 0);  // back feet lifted: the other way
    edge(kEdgeRb, RB, num.crossing_back_mm - S - num.rb_back_mm, num.rb_most_mm, 0);  // the RB shoulder's clamp: no further forward
    // rolled, against the flat sweep of the same foot: LF both ways, RF away, LB toward (what the RB
    // shoulder's reach allows, all four feet sweeping together)
    S = num.roll_span_mm;
    edge(kEdgeLfAway, LF, num.crossing_away_mm + S, num.crossing_away_mm - S, -num.roll_sweep_mm);
    edge(kEdgeLfToward, LF, num.crossing_lf_toward_mm + S, num.crossing_lf_toward_mm - S, num.roll_sweep_toward_mm);
    edge(kEdgeRfAway, RF, num.crossing_away_mm + S, num.crossing_away_mm - S, num.roll_sweep_mm);
    edge(kEdgeLbToward, LB, num.crossing_lb_toward_mm - S, num.crossing_lb_toward_mm + S, num.roll_sweep_toward_mm);
    // quick lifts: on the tripod's side of the crossing (front feet: the feet forward of it; back: behind)
    quick(kQuickLf, LF, num.crossing_front_mm + num.quick_far_mm, num.crossing_front_mm + num.quick_near_mm);
    quick(kQuickRf, RF, num.crossing_front_mm + num.quick_far_mm, num.crossing_front_mm + num.quick_near_mm);
    quick(kQuickLb, LB, num.crossing_back_mm - num.quick_far_mm, num.crossing_back_mm - num.quick_near_mm);
    quick(kQuickRb, RB, num.crossing_back_mm - num.quick_far_mm, num.crossing_back_mm - num.quick_near_mm);
    swing(kHead, 0, num.head_pan_deg);
    swing(kTail, 2, num.tail_swing_deg);
    // the check poses: x for all four feet, dz, the foot lifted or -1
    const struct {
      int x;
      int dz[4];
      int leg;
    } kChecks[] = {
        {0, {-5, -1, 5, 1}, -1},    // pitch 3 and roll 2
        {0, {7, 1, -7, -1}, -1},    // pitch -4 and roll -3
        {-10, {-3, 3, 3, -3}, -1},  // forward, rolled 3
        {10, {-2, -2, 2, 2}, -1},   // back, pitched 2
        {-16, {0, 0, 0, 0}, LB},    // LB up
        {22, {-2, 2, 2, -2}, RF},   // RF up, rolled 2
    };
    for (const auto& c : kChecks) {
      all(c.x, dx);
      add(kCheck, "step", StepKind::Move, 15, false, dx, c.dz);
      if (c.leg < 0) {
        add(kCheck, "hold", StepKind::Hold, num.stair_hold_ticks, false, dx, c.dz);
      } else {
        int up[4];
        for (int k = 0; k < 4; k++) up[k] = k == c.leg ? c.dz[k] - num.lift_mm : c.dz[k];
        add(kCheck, "hold", StepKind::Hold, 10, false, dx, c.dz);
        add(kCheck, "up", StepKind::Move, 10, false, dx, up);
        add(kCheck, "up_hold", StepKind::Hold, num.stair_hold_ticks, false, dx, up);
        add(kCheck, "down", StepKind::Move, 10, false, dx, c.dz);
      }
    }
    add(kCheck, "home", StepKind::Move, 20, false, zero, zero);
    add(kCheck, "home_hold", StepKind::Hold, num.home_hold_ticks, false, zero, zero);
    add(kLevelEnd, "level_end", StepKind::Hold, 50, false, zero, zero);
  }
};

// a + (b - a) j / n, rounded half away from zero, in integers
int lerp(int a, int b, uint32_t j, uint32_t n) {
  int num = (b - a) * (int)j;
  int an = iabs(num);
  int q = an / (int)n, rem = an % (int)n;
  if (2 * rem >= (int)n) q++;
  return a + (num >= 0 ? q : -q);
}

}  // namespace

int home_z(const planner::BodyModel& m) { return (m.stance_h_256 * (int)(m.l1_mm + m.l2_mm) + 128) / 256; }

Script::Script(const planner::BodyModel& m) : m_(m) {
  Layout l{m.measure, steps_};
  l.build();
  n_ = l.n;
  reset();
}

uint32_t Script::max_ticks() const {
  uint32_t t = 0;
  for (int i = 0; i < n_; i++) t += steps_[i].ticks;
  return t;
}

void Script::reset() {
  i_ = 0;
  j_ = t_ = 0;
  for (int k = 0; k < 4; k++) {
    x_[k] = sx_[k] = 0;
    z_[k] = sz_[k] = home_z(m_);
  }
  sweep_end_ = 0;
  tipped_ = tip_pending_ = false;
  tipped_at_ = 0;
  done_ = false;
  head_on_ = shead_on_ = false;
  for (int k = 0; k < 3; k++) head_[k] = shead_[k] = 0;
  for (Hist& h : hist_) h = {0xFFFFFFFFu, 0};
}

void Script::begin() {
  for (int k = 0; k < 4; k++) {
    sx_[k] = x_[k];
    sz_[k] = z_[k];
  }
  shead_on_ = head_on_;
  for (int k = 0; k < 3; k++) shead_[k] = head_[k];
  const Step& st = steps_[i_];
  if (st.kind == StepKind::Sweep) {
    sweep_end_ = st.dx[0];
    if (tip_pending_) {  // tipped as the foot came up: the sweep is only tip_extra_mm
      int d = st.dx[0] > sx_[0] ? 1 : -1;
      int end = sx_[0] + d * m_.measure.tip_extra_mm;
      sweep_end_ = d > 0 ? (end < st.dx[0] ? end : st.dx[0]) : (end > st.dx[0] ? end : st.dx[0]);
      tip_pending_ = false;
    }
  } else if (!str_eq(st.phase, "lifted")) {
    tipped_ = false;
    tip_pending_ = false;
  }
}

int Script::x_at(uint32_t tick) const {
  const Hist& h = hist_[tick % kHistory];
  return h.tick == tick ? h.x : x_[0];
}

bool Script::tip(uint32_t tick_seen) {
  if (done_ || tipped_) return false;
  const Step& st = steps_[i_];
  if (str_eq(st.phase, "lifted") && i_ + 1 < n_ && steps_[i_ + 1].kind == StepKind::Sweep) {
    tipped_ = true;
    tip_pending_ = true;
    tipped_at_ = tick_seen;
    return true;
  }
  if (st.kind != StepKind::Sweep) return false;
  int x_then = x_at(tick_seen);
  int d = st.dx[0] > sx_[0] ? 1 : -1;
  int end = x_then + d * m_.measure.tip_extra_mm;
  int lim = st.dx[0];
  sweep_end_ = d > 0 ? (end < lim ? end : lim) : (end > lim ? end : lim);
  tipped_ = true;
  tipped_at_ = tick_seen;
  return true;
}

uint32_t Script::ticks_of(const Step& s) const {
  return s.kind == StepKind::Sweep ? (uint32_t)(iabs(sweep_end_ - sx_[0]) * m_.measure.ticks_per_mm) : s.ticks;
}

bool Script::last() const { return !done_ && i_ + 1 == n_ && j_ > 0 && j_ >= ticks_of(steps_[i_]); }

bool Script::next(Pose* out, bool* first) {
  if (done_) return false;
  const Step* st;
  for (;;) {
    st = &steps_[i_];
    if (j_ == 0) begin();
    if (j_ < ticks_of(*st)) break;
    i_++;
    j_ = 0;
    if (i_ == n_) {
      done_ = true;
      return false;
    }
  }
  *first = j_ == 0;
  j_++;
  int tx[4], tz[4];
  for (int k = 0; k < 4; k++) {
    tx[k] = st->keep_x ? sx_[k] : st->dx[k];
    tz[k] = home_z(m_) + st->dz[k];
  }
  if (st->kind == StepKind::Move) {
    for (int k = 0; k < 4; k++) {
      x_[k] = lerp(sx_[k], tx[k], j_, st->ticks);
      z_[k] = lerp(sz_[k], tz[k], j_, st->ticks);
    }
  } else if (st->kind == StepKind::Sweep) {
    int d = st->dx[0] > sx_[0] ? 1 : -1;
    int mm = (int)((j_ - 1) / m_.measure.ticks_per_mm) + 1;  // 1 mm at the step's first tick, then every ticks_per_mm
    for (int k = 0; k < 4; k++) {
      x_[k] = sx_[k] + d * mm;
      z_[k] = tz[k];
    }
    hist_[t_ % kHistory] = {t_, x_[0]};
  }
  // the head: held at the step's; a Move from or to the posture's (0 0 0) goes from or to 0 0 0
  if (!st->has_head && (st->kind != StepKind::Move || !shead_on_)) {
    head_on_ = false;
  } else {
    head_on_ = true;
    for (int k = 0; k < 3; k++) {
      int h0 = shead_on_ ? shead_[k] : 0, h1 = st->has_head ? st->head[k] : 0;
      head_[k] = st->kind == StepKind::Move ? lerp(h0, h1, j_, st->ticks) : h1;
    }
    if (!st->has_head && j_ == st->ticks) head_on_ = false;
  }
  for (int k = 0; k < 4; k++) {
    out->x[k] = (int8_t)x_[k];
    out->z[k] = (uint8_t)z_[k];
  }
  out->has_head = head_on_;
  for (int k = 0; k < 3; k++) out->head[k] = (int8_t)(head_on_ ? head_[k] : 0);
  t_++;
  return true;
}

// ---- the rigid model -----------------------------------------------------------------------------

namespace {
real plane_h(const planner::BodyModel& m, const real xs[4], const real zs[4], int leg, planner::Attitude a) {
  real pa, pb;
  planner::plane_coeffs(a.pitch, a.roll, &pa, &pb);
  planner::V2 h = m.hip(leg);
  return zs[leg] + m.foot_r_mm + pa * (h.x + xs[leg]) + pb * h.y;
}
}  // namespace

planner::Attitude rigid_rest(const planner::BodyModel& m, const real xs[4], const real zs[4], uint8_t prev,
                             uint8_t* support) {
  planner::Attitude a4 = planner::fit_attitude(m, xs, zs, 0xF);
  real H = 0;
  for (int leg = 0; leg < 4; leg++) H += plane_h(m, xs, zs, leg, a4);
  H /= 4;
  real worst = 0;
  for (int leg = 0; leg < 4; leg++) worst = planner::m_max(worst, planner::m_fabs(plane_h(m, xs, zs, leg, a4) - H));
  if (worst <= m.measure.touch_mm) {
    *support = 0xF;
    return a4;
  }
  bool have = false;
  real best_m = 0;
  planner::Attitude best = a4;
  uint8_t best_sup = 0xF;
  for (int off = 0; off < 4; off++) {
    uint8_t sup = (uint8_t)(0xF & ~(1u << off));
    planner::Attitude a = planner::fit_attitude(m, xs, zs, sup);
    int first = off == 0 ? 1 : 0;
    real h = plane_h(m, xs, zs, first, a);
    if (plane_h(m, xs, zs, off, a) - h > m.measure.touch_mm) continue;  // the fourth leg reaches below the floor
    real mg = planner::stability(m, xs, zs, sup, a.pitch, a.roll);
    if (sup == prev && mg >= 0) {
      *support = sup;
      return a;
    }
    if (!have || mg > best_m) {
      have = true;
      best_m = mg;
      best = a;
      best_sup = sup;
    }
  }
  *support = have ? best_sup : 0xF;
  return have ? best : a4;
}

}  // namespace measure
}  // namespace kilo
