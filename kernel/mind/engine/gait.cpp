#include "engine/gait.h"
#include "util/str.h"

namespace kilo {
namespace engine {

using planner::ceil_i;
using planner::m_exp;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::m_sqrt;
using planner::round_i;

// LF RF RB LB. The walk lifts LB, LF, RB, RF; the trot LF+RB, then RF+LB; the crawl as the walk, slower, its four-foot
// time shared evenly.
const Gait kGaitTable[kGaits] = {
    {"walk", 4, 1, {{LB, 0}, {LF, 0}, {RB, 0}, {RF, 0}}, true, false, false},
    {"trot", 2, 2, {{LF, RB}, {RF, LB}, {0, 0}, {0, 0}}, false, true, false},
    {"crawl", 4, 1, {{LB, 0}, {LF, 0}, {RB, 0}, {RF, 0}}, false, false, true},
};

GaitNumbers numbers_of(const planner::BodyModel& m, const Gait& g) {
  const auto& t = m.gaits;
  const int i = gait_index(g);
  GaitNumbers n;
  for (int k = 0; k < 4; k++) n.gap_share[k] = (real)t.gap_share[i][k];
  n.swing_ticks = g.pendulum ? m.walk.trot_swing_min_ticks : t.swing_ticks[i];
  n.cycle_ticks = g.pendulum ? (real)(2 * (n.swing_ticks + 1)) : t.cycle_ticks[i];
  n.stride_mm = t.stride_mm[i];
  n.step_h_mm = t.step_h_mm[i];
  n.body_h_256 = t.body_h_256[i];
  n.margin_mm = t.margin_mm[i];
  n.default_mm_s = t.default_mm_s[i];
  if (n.default_mm_s <= 0)  // its own stride over its stance
    n.default_mm_s = (real)((double)t.default_stride_mm[i] / (((double)n.cycle_ticks - n.swing_ticks) * (KILO_TICK_MS / 1000.0)));
  n.stride_slew_mm = t.stride_slew_mm[i];
  n.cycle_max_ticks = t.cycle_max_ticks[i];
  n.roll_max_deg = t.roll_max_deg[i];
  n.roll_cost = t.roll_cost[i];
  return n;
}

const Gait& default_gait() { return kGaitTable[1]; }

int gait_index(const Gait& g) {
  for (int i = 0; i < kGaits; i++)
    if (&kGaitTable[i] == &g) return i;
  return 0;
}

const Gait* find_gait(const char* name) {
  for (const Gait& g : kGaitTable)
    if (str_ieq(name, g.name)) return &g;
  return nullptr;
}

static const char* const kDirectionNames[] = {"forward", "back", "left", "right", "march"};

bool find_direction(const char* name, Direction* out) {
  if (str_ieq(name, "backward") || str_ieq(name, "backwards")) {
    *out = Direction::Back;
    return true;
  }
  for (int i = 0; i < 5; i++)
    if (str_ieq(name, kDirectionNames[i])) {
      *out = (Direction)i;
      return true;
    }
  return false;
}

const char* direction_name(Direction d) { return kDirectionNames[(int)d]; }

int trot_swing_for(const planner::BodyModel& m, real speed_mm_s) {
  const auto& n = m.walk;
  real v = m_fabs(speed_mm_s);
  if (v <= n.trot_swing_from_mm_s) return n.trot_swing_min_ticks;
  int w = n.trot_swing_min_ticks + ceil_i((v - n.trot_swing_from_mm_s) / n.trot_swing_step_mm_s - (real)1e-9);
  return w < n.trot_swing_max_ticks ? w : n.trot_swing_max_ticks;
}

Pendulum trot_pendulum(const planner::BodyModel& m, const Gait& g) {
  planner::V3 c = m.stance_com(m.gaits.body_h_256[gait_index(g)]);
  return {c.x, c.z, m.trot_rock_extra_ms};
}

static real pendulum_x(const Pendulum& p, int w) {  // the effective time on one diagonal over the pendulum's time constant
  real tau = m_sqrt(p.com_h_mm / planner::kGmmS2);
  return ((real)(w - 1) * kTickMs + p.extra_ms) / (real)1000.0 / tau;
}

real pendulum_k(const Pendulum& p, int w) {
  real x = pendulum_x(p, w);
  real e = m_exp(x), ei = (real)1.0 / e;
  real sh = (e - ei) / 2, ch = (e + ei) / 2;
  return (sh - x) / (ch - (real)1.0);
}

real pendulum_land_x(const Pendulum& p, int w, real v) {
  return p.com_x_mm + pendulum_k(p, w) * v * m_sqrt(p.com_h_mm / planner::kGmmS2);
}

real pendulum_tip_deg(const planner::BodyModel& m, const Pendulum& p, int w, real v, real land_mm) {
  real tau = m_sqrt(p.com_h_mm / planner::kGmmS2), x = pendulum_x(p, w), e = m_exp(x);
  real sh = (e - 1 / e) / 2, ch = (e + 1 / e) / 2;
  real diag = m_sqrt(m.track_mm * m.track_mm + m.length_mm * m.length_mm);
  real fall = m.track_mm / diag * ((p.com_x_mm - land_mm) * (ch - 1) + v * tau * (sh - x));
  return planner::degrees(m.length_mm / diag * fall / p.com_h_mm);
}

void offsets(const planner::BodyModel& m, const Gait& g, int w, real cycle, real out[kLegs], bool reverse) {
  const GaitNumbers own = numbers_of(m, g);
  real total = 0;
  for (int k = 0; k < g.n_groups; k++) total += own.gap_share[k];
  real gaps = m_max((real)0, cycle - (real)(g.n_groups * w));
  real t = 0;
  for (int i = 0; i < g.n_groups; i++) {
    // reversed: the forward cycle played backward in time, so the groups in the other order, each after
    // the four-foot time that followed it going forward
    int k = reverse ? g.n_groups - 1 - i : i;
    t += gaps * own.gap_share[reverse ? (k + 1) % g.n_groups : k] / total;
    for (int i = 0; i < g.group_size; i++) out[g.groups[k][i]] = t / cycle;
    t += (real)w;
  }
}

static Timing trot_timing(const planner::BodyModel& m, const Gait& g, real v, bool back, real cadence) {
  const auto& n = m.walk;
  real lo = n.stride_min_mm / (((real)n.trot_swing_min_ticks + n.trot_stance_plus_ticks) * kTickS);
  v = m_min(back ? n.trot_top_back_mm_s : n.trot_top_mm_s, m_max(lo, v));
  int w = trot_swing_for(m, v);
  if (cadence > 0 && cadence != 1) {
    int c = round_i((real)w / cadence);
    w = c < n.trot_swing_min_ticks ? n.trot_swing_min_ticks : c > n.trot_swing_max_ticks ? n.trot_swing_max_ticks : c;
  }
  real stance = (real)w + n.trot_stance_plus_ticks;
  real s = m_max(n.stride_min_mm, v * stance * kTickS);
  real cycle = (real)(2 * (w + 1));
  return {s, w, cycle, stance, cycle * kTickMs, s / (stance * kTickS), numbers_of(m, g).cycle_ticks / cycle};
}

Timing timing(const planner::BodyModel& m, const Gait& g, real speed_mm_s, Direction d, real cadence, real bend) {
  real v = m_fabs(speed_mm_s);
  if (g.pendulum) return trot_timing(m, g, v, d == Direction::Back, cadence);
  const auto& n = m.walk;
  const GaitNumbers own = numbers_of(m, g);
  real c = cadence > 0 ? m_min(n.cadence_max, m_max(n.cadence_min, cadence)) : (real)1.0;
  // the longest stride a side may take: walking straight with a bend, the longer side's stride is
  // (1 + |bend|) x the mean, and it is the one the gait's longest must hold
  real b = (d == Direction::Forward || d == Direction::Back) ? m_min((real)1.0, m_fabs(bend)) : (real)0.0;
  int slots = g.n_groups;
  int gap = g.stance_from_speed ? n.crawl_gap_min_ticks : 1;
  int w = round_i((real)own.swing_ticks / c);
  int wmin = own.swing_ticks * n.swing_min_pct / 100;
  if (w < wmin) w = wmin;
  real stride, cycle;
  if (g.stance_from_speed) {
    // the stride as long as it goes, the stance from the speed, slower than the longest stance a
    // shorter stride; the cadence asked scales the stride (a faster cadence: shorter steps)
    const real longest = side_cap(m, g, w) / ((real)1.0 + b);
    const real cycle_min = (real)(slots * (w + gap));
    real st_max = own.cycle_max_ticks - (real)w;
    stride = m_min(longest, longest / c);
    real stance = v > 0 ? stride / v / kTickS : st_max;
    if (stance > st_max) {
      stance = st_max;
      stride = m_max(n.stride_min_mm, v * stance * kTickS);
    }
    cycle = m_max(cycle_min, stance + (real)w);
  } else {
    // the cadence fixed (the gait's, or the goal's), the stride from the speed. Stride first: a stride
    // past what a side may take in this swing (side_cap()) takes a swing a tick longer, the gait's own
    // time on four feet kept (the walk's 8 ticks a cycle, for the weight to cross), the stride the
    // longest it may and the cycle as long as the speed allows; then cadence: at the gait's longest
    // stride, the cycle shortens as far as the swing lets it (a tick on four feet before each lift).
    const int w0 = w;
    const real own_gaps = m_max((real)(slots * gap), own.cycle_ticks - (real)(slots * own.swing_ticks));
    for (;;) {
      const real longest = side_cap(m, g, w) / ((real)1.0 + b);
      const real cycle_min = (real)(slots * (w + gap));
      cycle = m_max(cycle_min, own.cycle_ticks / c);
      if (w > w0) cycle = m_max(cycle, (real)(slots * w) + own_gaps);
      stride = v * (cycle - (real)w) * kTickS;
      if (stride <= longest) {
        if (w > w0) {  // a longer swing: its longest stride, its cycle from the speed
          cycle = longest / (v * kTickS) + (real)w;
          stride = longest;
        }
        break;
      }
      // in the gait's own swing a little quicker cadence first (at most a quarter of its time on four
      // feet given up: the walk at 58 mm/s keeps its 10-tick swing for a trim up to 0.3, so the step the
      // owner knows does not change as the learned trim moves about its -0.23)
      const real need = longest / (v * kTickS) + (real)w;
      if (w == w0 && need >= (real)(slots * w) + n.four_feet_keep_frac * own_gaps) {
        cycle = m_max(cycle_min, need);
        stride = longest;
        break;
      }
      // a longer swing only with the strides bent little: bent more (a trim past 0.3, as the virtual
      // body's soft left side needs), the long side's stride would be far past the short one's and the
      // body tilted about 3 times as far (mind/tests/test_heading.py); then the cadence alone, slower
      if (side_cap(m, g, w) < own.stride_mm && b <= n.long_swing_bend_max) {
        w++;
        continue;
      }
      cycle = m_max(cycle_min, longest / (v * kTickS) + (real)w);
      stride = m_min(longest, v * (cycle - (real)w) * kTickS);
      break;
    }
    stride = m_max(n.stride_min_mm, stride);
  }
  real stance = cycle - (real)w;
  return {stride, w, cycle, stance, cycle * kTickMs, stride / (stance * kTickS), own.cycle_ticks / cycle};
}

real side_cap(const planner::BodyModel& m, const Gait& g, int swing_ticks) {
  return m_min(m.gaits.stride_mm[gait_index(g)], m.walk.swing_mm_per_tick * (real)swing_ticks);
}

real default_speed(const planner::BodyModel& m, const Gait& g) { return numbers_of(m, g).default_mm_s; }

void speed_range(const planner::BodyModel& m, const Gait& g, real* lo, real* hi) {
  if (g.pendulum) {
    *lo = trot_timing(m, g, 0, false, 0).speed_mm_s;
    *hi = m.walk.trot_top_mm_s;
    return;
  }
  *lo = timing(m, g, 0).speed_mm_s;
  *hi = timing(m, g, 1e4).speed_mm_s;
}

void side_strides(const planner::BodyModel& m, Direction d, real stride, real out[2], real steer, real cap) {
  switch (d) {
    case Direction::Forward:
    case Direction::Back: {
      real s = d == Direction::Forward ? stride : -stride;
      real w = m_max((real)-1.0, m_min((real)1.0, steer)) * m_fabs(s);
      real left = s - w, right = s + w;
      real most = m_max(m_fabs(left), m_fabs(right));
      if (cap > 0 && most > cap) {
        left = left * cap / most;
        right = right * cap / most;
      }
      out[0] = left;
      out[1] = right;
      return;
    }
    case Direction::March:
      out[0] = out[1] = 0;
      return;
    case Direction::Left:
    case Direction::Right: {
      // each side turn_stride_frac of the stride, bent as walking straight (steer + left: the left side's stride
      // less steer x its size, the right's plus it): turning left more, turning right less
      real t = m.heading.turn_stride_frac * stride;
      real w = m_max((real)-1.0, m_min((real)1.0, steer)) * t;
      real left = (d == Direction::Left ? -t : t) - w, right = (d == Direction::Left ? t : -t) + w;
      real most = m_max(m_fabs(left), m_fabs(right));
      if (cap > 0 && most > cap) {
        left = left * cap / most;
        right = right * cap / most;
      }
      out[0] = left;
      out[1] = right;
      return;
    }
  }
}

}  // namespace engine
}  // namespace kilo
