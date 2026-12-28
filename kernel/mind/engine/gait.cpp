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

// LF RF RB LB. The walk lifts LB, LF, RB, RF; the trot LF+RB, then RF+LB; the crawl as the walk,
// slower, its four-foot time shared evenly. Heights and lifts as walked on the floor
// (the walk 8 mm at 205/256, the trot 8 mm, the crawl 15 mm at 179/256). The longest
// strides (the longer side's, with the heading trim) are what the remote's fastest level needs:
// the walk's 64 mm forward (at its 1 x, 58 mm/s, it steps 54 on the
// longer side in a 10-tick swing), the crawl's 60; the crawl's 1 x is a 50 mm stride over its
// stance.
constexpr real kCrawlDefaultMmS = (real)(50.0 / ((127.5 - 15) * 0.02));
const Gait kGaitTable[kGaits] = {
    // the walk: three shares of the four-foot time before a hind leg's lift, one before a fore leg's
    // (the weight crosses the diagonal there)
    {"walk", 4, 1, {{LB, 0}, {LF, 0}, {RB, 0}, {RF, 0}}, {3, 1, 3, 1}, 10, 48, 64, 8, 205, (real)3.5, 58, 1, true, false,
     false, 0, 6, 16},
    {"trot", 2, 2, {{LF, RB}, {RF, LB}, {0, 0}, {0, 0}}, {1, 1, 0, 0}, kTrotWMin, 2 * (kTrotWMin + 1), 52, 8, 205, -1,
     144, (real)0.75, false, true, false, 0, 0, 16},
    {"crawl", 4, 1, {{LB, 0}, {LF, 0}, {RB, 0}, {RF, 0}}, {1, 1, 1, 1}, 15, (real)127.5, 60, 15, 179, 8,
     kCrawlDefaultMmS, (real)0.5, false, false, true, 200, 12, 4},
};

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

int trot_swing_for(real speed_mm_s) {
  real v = m_fabs(speed_mm_s);
  if (v <= kTrotVFrom) return kTrotWMin;
  int w = kTrotWMin + ceil_i((v - kTrotVFrom) / kTrotVStep - (real)1e-9);
  return w < kTrotWMax ? w : kTrotWMax;
}

Pendulum trot_pendulum(const planner::BodyModel& m, const Gait& g) {
  planner::V3 c = m.stance_com(g.body_h_256);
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

void offsets(const Gait& g, int w, real cycle, real out[kLegs], bool reverse) {
  real total = 0;
  for (int k = 0; k < g.n_groups; k++) total += g.gap_share[k];
  real gaps = m_max((real)0, cycle - (real)(g.n_groups * w));
  real t = 0;
  for (int i = 0; i < g.n_groups; i++) {
    // reversed: the forward cycle played backward in time, so the groups in the other order, each after
    // the four-foot time that followed it going forward
    int k = reverse ? g.n_groups - 1 - i : i;
    t += gaps * g.gap_share[reverse ? (k + 1) % g.n_groups : k] / total;
    for (int i = 0; i < g.group_size; i++) out[g.groups[k][i]] = t / cycle;
    t += (real)w;
  }
}

// The crawl's shortest four-foot time before a swing: the body's move over the next three feet.
constexpr int kCrawlShiftMinTicks = KILO_LOOP_WALK_CRAWL_GAP_MIN_TICKS;

static Timing trot_timing(const Gait& g, real v, bool back, real cadence) {
  real lo = kStrideMinMm / (((real)kTrotWMin + kTrotStancePlus) * kTickS);
  v = m_min(back ? kTrotTopBackMmS : kTrotTopMmS, m_max(lo, v));
  int w = trot_swing_for(v);
  if (cadence > 0 && cadence != 1) {
    int c = round_i((real)w / cadence);
    w = c < kTrotWMin ? kTrotWMin : c > kTrotWMax ? kTrotWMax : c;
  }
  real stance = (real)w + kTrotStancePlus;
  real s = m_max(kStrideMinMm, v * stance * kTickS);
  real cycle = (real)(2 * (w + 1));
  return {s, w, cycle, stance, cycle * kTickMs, s / (stance * kTickS), (real)g.cycle_ticks / cycle};
}

Timing timing(const Gait& g, real speed_mm_s, Direction d, real cadence, real bend) {
  real v = m_fabs(speed_mm_s);
  if (g.pendulum) return trot_timing(g, v, d == Direction::Back, cadence);
  real c = cadence > 0 ? m_min(kCadenceMax, m_max(kCadenceMin, cadence)) : (real)1.0;
  // the longest stride a side may take: walking straight with a bend, the longer side's stride is
  // (1 + |bend|) x the mean, and it is the one the gait's longest must hold
  real b = (d == Direction::Forward || d == Direction::Back) ? m_min((real)1.0, m_fabs(bend)) : (real)0.0;
  int slots = g.n_groups;
  int gap = g.stance_from_speed ? kCrawlShiftMinTicks : 1;
  int w = round_i((real)g.swing_ticks / c);
  int wmin = g.swing_ticks * kSwingMinPct / 100;
  if (w < wmin) w = wmin;
  real stride, cycle;
  if (g.stance_from_speed) {
    // the stride as long as it goes, the stance from the speed, slower than the longest stance a
    // shorter stride; the cadence asked scales the stride (a faster cadence: shorter steps)
    const real longest = side_cap(g, w) / ((real)1.0 + b);
    const real cycle_min = (real)(slots * (w + gap));
    real st_max = g.cycle_max_ticks - (real)w;
    stride = m_min(longest, longest / c);
    real stance = v > 0 ? stride / v / kTickS : st_max;
    if (stance > st_max) {
      stance = st_max;
      stride = m_max(kStrideMinMm, v * stance * kTickS);
    }
    cycle = m_max(cycle_min, stance + (real)w);
  } else {
    // the cadence fixed (the gait's, or the goal's), the stride from the speed. Stride first: a stride
    // past what a side may take in this swing (side_cap()) takes a swing a tick longer, the gait's own
    // time on four feet kept (the walk's 8 ticks a cycle, for the weight to cross), the stride the
    // longest it may and the cycle as long as the speed allows; then cadence: at the gait's longest
    // stride, the cycle shortens as far as the swing lets it (a tick on four feet before each lift).
    const int w0 = w;
    const real own_gaps = m_max((real)(slots * gap), g.cycle_ticks - (real)(slots * g.swing_ticks));
    for (;;) {
      const real longest = side_cap(g, w) / ((real)1.0 + b);
      const real cycle_min = (real)(slots * (w + gap));
      cycle = m_max(cycle_min, g.cycle_ticks / c);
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
      if (w == w0 && need >= (real)(slots * w) + kFourFeetKeep * own_gaps) {
        cycle = m_max(cycle_min, need);
        stride = longest;
        break;
      }
      // a longer swing only with the strides bent little: bent more (a trim past 0.3, as the virtual
      // body's soft left side needs), the long side's stride would be far past the short one's and the
      // body tilted about 3 times as far (mind/tests/test_heading.py); then the cadence alone, slower
      if (side_cap(g, w) < g.stride_mm && b <= kLongSwingBendMax) {
        w++;
        continue;
      }
      cycle = m_max(cycle_min, longest / (v * kTickS) + (real)w);
      stride = m_min(longest, v * (cycle - (real)w) * kTickS);
      break;
    }
    stride = m_max(kStrideMinMm, stride);
  }
  real stance = cycle - (real)w;
  return {stride, w, cycle, stance, cycle * kTickMs, stride / (stance * kTickS), g.cycle_ticks / cycle};
}

real side_cap(const Gait& g, int swing_ticks) { return m_min(g.stride_mm, kSwingMmPerTick * (real)swing_ticks); }

real default_speed(const Gait& g) {
  if (g.default_mm_s >= 0) return g.default_mm_s;
  return g.stride_mm / ((g.cycle_ticks - (real)g.swing_ticks) * kTickS);
}

void speed_range(const Gait& g, real* lo, real* hi) {
  if (g.pendulum) {
    *lo = trot_timing(g, 0, false, 0).speed_mm_s;
    *hi = kTrotTopMmS;
    return;
  }
  *lo = timing(g, 0).speed_mm_s;
  *hi = timing(g, 1e4).speed_mm_s;
}

void side_strides(Direction d, real stride, real out[2], real steer, real cap) {
  switch (d) {
    case Direction::Forward:
    case Direction::Back: {
      real s = d == Direction::Forward ? stride : -stride;
      real w = m_max((real)-1.0, m_min((real)1.0, steer)) * m_fabs(s);
      real left = s - w, right = s + w;
      real m = m_max(m_fabs(left), m_fabs(right));
      if (cap > 0 && m > cap) {
        left = left * cap / m;
        right = right * cap / m;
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
      // each side kTurnFrac of the stride, bent as walking straight (steer + left: the left side's stride
      // less steer x its size, the right's plus it): turning left more, turning right less
      real t = kTurnFrac * stride;
      real w = m_max((real)-1.0, m_min((real)1.0, steer)) * t;
      real left = (d == Direction::Left ? -t : t) - w, right = (d == Direction::Left ? t : -t) + w;
      real m = m_max(m_fabs(left), m_fabs(right));
      if (cap > 0 && m > cap) {
        left = left * cap / m;
        right = right * cap / m;
      }
      out[0] = left;
      out[1] = right;
      return;
    }
  }
}

}  // namespace engine
}  // namespace kilo
