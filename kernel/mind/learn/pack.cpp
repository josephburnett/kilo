#include "learn/pack.h"
#include "learn/numbers.h"
#include "learn/held_out.h"
#include <algorithm>
#include <map>
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {
constexpr int64_t kSecond = 1000000;
int64_t window_us() { return (int64_t)numbers().loops.battery.rested_window_s * kSecond; }
int64_t step_us() { return (int64_t)numbers().loops.pack.step_s * kSecond; }

// Seconds from one reading to the next, a gap in the recording at most one.
double between_s(int64_t from, int64_t to) { return std::min(1.0, (double)(to - from) / 1e6); }
}  // namespace

// ---- the pack ------------------------------------------------------------------------------------------------------
Pack::Pack(std::vector<PackReading> readings, std::vector<PackRest> rests, bool recorded, std::vector<recording::Span> maintenance)
    : all_(std::move(readings)), rests_(std::move(rests)), recorded_(recorded), maintenance_(std::move(maintenance)) {
  for (const PackReading& r : all_)
    if (r.mv != 0 && !serviced(r.t_us)) pack_.push_back(r);
}

bool Pack::serviced(int64_t t_us) const {
  return std::any_of(maintenance_.begin(), maintenance_.end(), [&](const recording::Span& s) { return s.has(t_us); });
}

int64_t Pack::maintenance_from() const {
  int64_t from = INT64_MAX;
  for (const recording::Span& s : maintenance_) from = std::min(from, s.from_us);
  return from;
}

uint16_t Pack::at(int64_t t_us) const {
  for (const recording::Span& s : maintenance_)
    if (s.from_us < t_us && (s.to_us == recording::kNoTime || s.to_us > t_us - window_us())) return 0;
  const auto after = std::partition_point(rests_.begin(), rests_.end(),
                                          [&](const PackRest& r) { return recorded_ ? r.t_us <= t_us : r.t_us < t_us; });
  if (after == rests_.begin()) return 0;
  const PackRest& last = *(after - 1);
  return !recorded_ && last.t_us < t_us - window_us() ? 0 : last.mv;  // (made at each reading, not held between them)
}

bool Pack::covers(int64_t t_us, bool boot_start) const {
  if (at(t_us) == 0) return false;
  return recorded_ || boot_start || pack_.front().t_us <= t_us - (window_us() - numbers().loops.pack.cover_slack_s * kSecond);
}

// ---- what a play took ----------------------------------------------------------------------------------------------
Dip dip_of(const Pack& p, int64_t begin_us, int64_t end_us, int64_t next_us, bool boot_start) {
  constexpr int64_t kLateUs = 100000;  // the recording may end this much before the window does: readings come 40 ms apart
  Dip d;
  d.rested_mv = p.at(begin_us);
  if (d.rested_mv == 0) return d;
  d.why = DipWhy::NotCovered;
  if (!p.covers(begin_us, boot_start)) return d;
  d.until_us = end_us + play_after_us();
  d.cut = next_us != recording::kNoTime && next_us < d.until_us;
  if (d.cut) d.until_us = next_us;
  d.why = DipWhy::EndsEarly;
  if (p.pack().empty() || p.pack().back().t_us < d.until_us - kLateUs) return d;
  for (const PackReading& r : p.pack())
    if (r.t_us >= begin_us && (r.t_us < d.until_us || (r.t_us == d.until_us && !d.cut)) && (d.low_mv == 0 || r.mv < d.low_mv))
      d.low_mv = r.mv, d.low_us = r.t_us;
  d.why = d.low_mv == 0 ? DipWhy::NoReading : DipWhy::Known;
  return d;
}

std::vector<Counted> count(std::vector<Need>* table, const std::vector<Taken>& plays, int floor_mv, int empty_mv, int since_boot) {
  std::vector<Counted> out;
  for (const Taken& p : plays) {
    auto e = std::find_if(table->begin(), table->end(), [&](const Need& n) { return n.move == p.move; });
    const int64_t ms = p.t_us / 1000;
    Counted c;
    c.why = p.design_now == 0              ? NotCounted::NotJudged
            : !p.whole                     ? NotCounted::NotWhole
            : p.design != p.design_now     ? NotCounted::OtherDesign
            : p.boot < since_boot          ? NotCounted::BeforeThePack
            : e != table->end() && std::make_pair(p.boot, ms) <= std::make_pair(e->last_boot, e->last_ms) ? NotCounted::Already
                                                                                                          : NotCounted::Counted;
    if (c.why == NotCounted::Counted) {
      if (e == table->end()) e = table->insert(e, {p.move, empty_mv, 0, p.design_now, p.boot, p.boot, 0});
      else c.before_mv = e->limit_mv;
      c.limit_mv = e->limit_mv = limit_after(e->limit_mv, p.dip_mv, floor_mv);
      e->plays++;
      e->last_boot = p.boot, e->last_ms = ms;
    }
    out.push_back(c);
  }
  return out;
}

// ---- how fast he empties it ----------------------------------------------------------------------------------------
double charge_pct(double mv) {
  const auto& at = numbers().battery.curve_mv;
  const auto& pct = numbers().battery.curve_pct;
  constexpr int n = sizeof at / sizeof at[0];
  if (mv <= at[0]) return pct[0];
  for (int i = 1; i < n; i++)
    if (mv <= at[i]) return pct[i - 1] + (mv - at[i - 1]) * (pct[i] - pct[i - 1]) / (double)(at[i] - at[i - 1]);
  return pct[n - 1];
}

bool charge_of(const Pack& p, int64_t start_us, BootCharge* out) {
  *out = {};
  std::vector<PackReading> r;
  bool any = false;
  for (const PackReading& x : p.all())
    if (x.t_us < p.maintenance_from()) r.push_back(x), any = any || x.mv != 0;
  if (!any) return false;
  const auto since = [&](int64_t t) { return rounded((double)(t - start_us) / 1e6, 1); };
  out->span_s = rounded((double)(r.back().t_us - r.front().t_us) / 1e6, 1);
  std::array<double, kLoads> spent{};
  int64_t before = r.front().t_us, next = r.front().t_us + window_us();
  for (const PackReading& x : r) {
    spent[x.load] += between_s(before, x.t_us);
    before = x.t_us;
    if (x.t_us < next) continue;
    next = x.t_us + step_us();
    const int mv = p.at(x.t_us + 1);  // (its own reading among them)
    if (mv == 0) continue;
    BootCharge::Point at{since(x.t_us), mv, spent};
    for (double& s : at.spent) s = rounded(s, 1);
    out->points.push_back(at);
  }
  for (size_t i = 1; i < p.all().size(); i++)
    if (p.all()[i].servos != p.all()[i - 1].servos) out->servo_steps.push_back(since(p.all()[i].t_us));

  for (size_t i = 0; i < r.size();) {  // each stretch of one state; a gap of over a second ends it
    size_t k = i;
    while (k + 1 < r.size() && r[k + 1].load == r[i].load && r[k + 1].t_us - r[k].t_us <= kSecond) k++;
    const int64_t a = r[i].t_us, b = r[k].t_us;
    if (b - a >= numbers().loops.pack.spell_min_s * kSecond) {
      Values minutes, mv;
      for (int64_t t = a + window_us(); t <= b; t += step_us())
        if (const int at = p.at(t + 1); at != 0) minutes.push_back((double)(t - a) / 6e7), mv.push_back(at);
      const Line l = line(minutes, mv);
      if (l.any)
        out->spells.push_back({r[i].load, since(a), rounded((double)(b - a) / 1e6, 1), (int)mv.front(), (int)mv.back(), rounded(-l.b, 1)});
    }
    i = k + 1;
  }
  return !out->points.empty();
}

namespace {

int level_of(double mv) {
  int i = 0;
  while (i < kLevels - 1 && mv < numbers().loops.pack.level_mv[i]) i++;
  return i;
}

using Work = std::array<std::array<double, kLevels>, kLoads>;  // minutes

// Rests of one boot with no change of the servos' power among them: each, and the work since the first.
struct Stretch {
  size_t boot;
  Values mv;
  std::vector<Work> work;
};

std::vector<Stretch> stretches(const std::vector<BootCharge>& boots, double* left_out_s) {
  std::vector<Stretch> all, out;
  for (size_t b = 0; b < boots.size(); b++) {
    const auto& ps = boots[b].points;
    const auto& steps = boots[b].servo_steps;
    for (size_t i = 0; i < ps.size(); i++) {
      const auto& to = ps[i];
      if (i > 0) {
        const auto& from = ps[i - 1];
        const double window = (double)numbers().loops.battery.rested_window_s;
        if (std::none_of(steps.begin(), steps.end(), [&](double x) { return from.t_s - window < x && x <= to.t_s; })) {
          Work w = all.back().work.back();
          const int level = level_of((from.mv + to.mv) / 2.0);
          for (int k = 0; k < kLoads; k++) w[k][level] += std::max(0.0, to.spent[k] - from.spent[k]) / 60;
          all.back().mv.push_back(to.mv);
          all.back().work.push_back(w);
          continue;
        }
        *left_out_s += to.t_s - from.t_s;
      }
      all.push_back({b, {(double)to.mv}, {Work{}}});
    }
  }
  for (Stretch& s : all)
    if (s.mv.size() > 1) out.push_back(std::move(s));
  return out;
}

// The states with state_min_s over the stretches, and the levels under the full pack whose factor they tell: as long in
// it, of states that also have as long on the full pack.
struct Tells {
  std::array<bool, kLoads> loads{};
  std::array<bool, kLevels> levels{};
  bool any() const { return std::any_of(loads.begin(), loads.end(), [](bool x) { return x; }); }
};
Tells tells(const std::vector<const Stretch*>& ss, const std::array<bool, kLoads>* of) {
  Work at{};
  for (const Stretch* s : ss)
    for (int k = 0; k < kLoads; k++)
      for (int j = 0; j < kLevels; j++) at[k][j] += s->work.back()[k][j] * 60;
  Tells t;
  std::array<double, kLevels> anchored{};
  for (int k = 0; k < kLoads; k++) {
    double sum = 0;
    for (double s : at[k]) sum += s;
    t.loads[k] = (of == nullptr || (*of)[k]) && sum >= numbers().loops.pack.state_min_s;
    if (t.loads[k] && at[k][0] >= numbers().loops.pack.state_min_s)
      for (int j = 0; j < kLevels; j++) anchored[j] += at[k][j];
  }
  for (int j = 1; j < kLevels; j++) t.levels[j] = anchored[j] >= numbers().loops.pack.state_min_s;
  return t;
}

// y = what each stretch starts at + the columns' numbers, by least squares: each stretch about its own mean.
Values about_starts(const std::vector<const Stretch*>& ss, const std::vector<Values>& columns, const Values& y) {
  const size_t n = columns.size();
  std::vector<Values> a(n, Values(n, 0));
  Values b(n, 0);
  size_t from = 0;
  for (const Stretch* s : ss) {
    const size_t rows = s->mv.size();
    Values m(n, 0);
    double my = 0;
    for (size_t i = from; i < from + rows; i++) {
      for (size_t c = 0; c < n; c++) m[c] += columns[c][i] / (double)rows;
      my += y[i] / (double)rows;
    }
    for (size_t i = from; i < from + rows; i++)
      for (size_t c = 0; c < n; c++) {
        const double x = columns[c][i] - m[c];
        b[c] += x * (y[i] - my);
        for (size_t d = 0; d < n; d++) a[c][d] += x * (columns[d][i] - m[d]);
      }
    from += rows;
  }
  return solve_told(a, b);
}

// The states' falls with the factors held, then the factors with the falls held, in turn until they stand.
struct Falls {
  std::array<double, kLoads> fall{};
  std::array<double, kLevels> factor{};
};
Falls fit(const std::vector<const Stretch*>& ss, const Tells& t) {
  Falls f;
  f.factor.fill(1);
  Values y;
  std::vector<const Work*> work;
  for (const Stretch* s : ss) {
    y.insert(y.end(), s->mv.begin(), s->mv.end());
    for (const Work& w : s->work) work.push_back(&w);
  }
  for (int turn = 0; turn < 100; turn++) {
    std::vector<Values> columns;
    for (int k = 0; k < kLoads; k++) {
      if (!t.loads[k]) continue;
      columns.emplace_back();
      for (const Work* w : work) {
        double x = 0;
        for (int j = 0; j < kLevels; j++) x -= (*w)[k][j] * f.factor[j];
        columns.back().push_back(x);
      }
    }
    const Values falls = about_starts(ss, columns, y);
    for (int k = 0, c = 0; k < kLoads; k++) f.fall[k] = t.loads[k] ? falls[c++] : 0;
    const auto was = f.factor;
    std::vector<Values> levels;
    Values rest = y;
    for (int j = 0; j < kLevels; j++) {
      Values x;
      for (const Work* w : work) {
        double mv = 0;
        for (int k = 0; k < kLoads; k++) mv += (*w)[k][j] * f.fall[k];
        x.push_back(-mv);
      }
      if (t.levels[j]) levels.push_back(x);
      else
        for (size_t i = 0; i < x.size(); i++) rest[i] -= x[i];
    }
    if (levels.empty()) break;
    const Values factors = about_starts(ss, levels, rest);
    double moved = 0;
    for (int j = 0, c = 0; j < kLevels; j++) {
      if (t.levels[j]) f.factor[j] = factors[c++];
      moved = std::max(moved, fabs(f.factor[j] - was[j]));
    }
    if (moved < 1e-4) break;
  }
  return f;
}

// How many mV the spec's curve has a percent take between two voltages.
double steepness(double hi, double lo) { return (hi - lo) / std::max(1e-9, charge_pct(hi) - charge_pct(lo)); }

}  // namespace

Charge charge(const std::vector<BootCharge>& boots) {
  Charge c;
  const std::vector<Stretch> all = stretches(boots, &c.left_out_s);
  std::vector<const Stretch*> ss;
  size_t steps = 0;
  for (const Stretch& s : all) {
    ss.push_back(&s), steps += s.mv.size() - 1;
    for (int k = 0; k < kLoads; k++)
      for (double m : s.work.back()[k]) c.seconds[k] += m * 60;
  }
  const auto& curve = numbers().battery.curve_mv;
  const double full = curve[sizeof curve / sizeof curve[0] - 1];
  for (const BootCharge& b : boots) c.widest_mv = std::max(c.widest_mv, b.points.front().mv - b.points.back().mv);
  c.curve_span_mv = (int)full - curve[0];
  c.curve_enough = c.widest_mv >= numbers().loops.pack.cover_share * c.curve_span_mv;
  const Tells t = tells(ss, nullptr);
  c.fitted = t.loads, c.told = t.levels, c.told[0] = true;
  c.used = (int)std::count(t.loads.begin(), t.loads.end(), true);
  if (c.used == 0 || steps < (size_t)c.used + (size_t)std::count(t.levels.begin(), t.levels.end(), true) + 3) return c;
  c.enough = true;
  const Falls f = fit(ss, t);
  c.mv_per_min = f.fall, c.factor = f.factor;

  std::array<Values, kLoads> falls;
  std::array<Values, kLevels> factors;
  if (boots.size() >= (size_t)numbers().loops.pack.draws_min_boots) {
    std::vector<std::vector<const Stretch*>> of(boots.size());
    for (const Stretch* s : ss) of[s->boot].push_back(s);
    SeededRandom chance(1);
    for (int i = 0; i < numbers().loops.pack.draws; i++) {
      std::vector<const Stretch*> again;
      for (size_t k = 0; k < boots.size(); k++) {
        const auto& b = of[(size_t)(chance.random() * (double)boots.size())];
        again.insert(again.end(), b.begin(), b.end());
      }
      const Tells u = tells(again, &t.loads);
      const Falls g = u.any() ? fit(again, u) : Falls();
      for (int k = 0; k < kLoads; k++) falls[k].push_back(u.loads[k] ? g.fall[k] : NAN);
      for (int j = 0; j < kLevels; j++) factors[j].push_back(u.levels[j] ? g.factor[j] : NAN);
    }
  }
  for (int k = 0; k < kLoads; k++) {
    c.mv_per_min_sd[k] = spread_of_draws(falls[k]);
    std::vector<std::pair<double, double>> at;  // the pack, for how long
    double total = 0;
    for (const BootCharge& b : boots)
      for (size_t i = 1; i < b.points.size(); i++) {
        const double s = b.points[i].spent[k] - b.points[i - 1].spent[k];
        if (s > 0) at.push_back({(b.points[i - 1].mv + b.points[i].mv) / 2.0, s}), total += s;
      }
    std::sort(at.begin(), at.end());
    for (int q = 0; q < 3; q++) {
      double so_far = 0;
      for (const auto& [mv, s] : at)
        if ((so_far += s) >= (q + 1) * 0.25 * total) {
          c.quartiles[k][q] = (int)lrint(mv);
          break;
        }
    }
    for (const Stretch* s : ss)
      for (int j = 0; j < kLevels; j++) {
        const double sec = s->work.back()[k][j] * 60;
        if (j == 0) c.full_s[k] += sec;
        else if (!t.levels[j]) c.untold_s[k] += sec;
      }
  }
  const auto edge = [&](int j) { return j == 0 ? full : j == kLevels ? (double)curve[0] : (double)numbers().loops.pack.level_mv[j - 1]; };
  for (int j = 0; j < kLevels; j++) {
    c.factor_sd[j] = j == 0 ? NAN : spread_of_draws(factors[j]);
    c.spec[j] = steepness(edge(j), edge(j + 1)) / steepness(edge(0), edge(1));
  }
  return c;
}

HeldOut charge_held_out(const std::vector<BootCharge>& boots) {
  double across = 0;
  const std::vector<Stretch> all = stretches(boots, &across);
  const auto of = [&](size_t boot, bool its) {
    std::vector<const Stretch*> out;
    for (const Stretch& s : all)
      if ((s.boot == boot) == its) out.push_back(&s);
    return out;
  };
  Falls flat;
  flat.factor.fill(1);
  HeldOut h = each_left_out(
      boots.size(), flat, flat,
      [&](size_t k) {
        const auto others = of(k, false);
        const Tells t = tells(others, nullptr);
        return t.any() ? fit(others, t) : flat;
      },
      [&](const Falls& f, size_t k) {
        LeftOver l;
        for (const Stretch* s : of(k, true)) {
          Values off;
          for (size_t i = 0; i < s->mv.size(); i++) {
            double fallen = 0;
            for (int load = 0; load < kLoads; load++)
              for (int j = 0; j < kLevels; j++) fallen += s->work[i][load][j] * f.fall[load] * f.factor[j];
            off.push_back(s->mv[i] + fallen);
          }
          const double from = mean(off);
          for (double x : off) l.square += (x - from) * (x - from), l.n++;
        }
        return l;
      });
  h.told = NAN;
  return h;
}

// ---- how far each state draws the reading down -----------------------------------------------------------------------
SagSums sag_of(const Pack& p) {
  SagSums out;
  const std::vector<PackReading>& r = p.pack();
  if (r.size() < 2) return out;
  constexpr int kColumns = kLoads + 1;  // each state's step through the filter, then the reading
  const double span_s = (double)(r.back().t_us - r.front().t_us) / 1e6;
  const size_t knots = std::max<size_t>(2, (size_t)(span_s / numbers().loops.pack.drift_s) + 2);
  const double apart = std::max(span_s, 1e-6) / (double)(knots - 1);
  Values middle(knots, 1e-9), beside(knots, 0);  // of the line's own normal equations: tridiagonal
  std::vector<std::array<double, kColumns>> on(knots, std::array<double, kColumns>{});
  std::array<std::array<double, kColumns>, kColumns> sums{};
  std::array<double, kColumns> x{};
  for (size_t i = 0; i < r.size(); i++) {
    const double dt = i == 0 ? INFINITY : (double)(r[i].t_us - r[i - 1].t_us) / 1e6;
    const double through = dt > numbers().loops.battery.lost_s ? 1 : power::filtered(kSpec, dt);
    for (int k = 0; k < kLoads; k++) x[k] += ((r[i].load == k) - x[k]) * through;
    x[kLoads] = r[i].mv;
    if (i > 0) out.seconds[r[i].load] += between_s(r[i - 1].t_us, r[i].t_us);
    const double at = (double)(r[i].t_us - r.front().t_us) / 1e6 / apart;
    const size_t k = std::min((size_t)at, knots - 2);
    const double w = at - (double)k;
    middle[k] += (1 - w) * (1 - w), middle[k + 1] += w * w, beside[k] += w * (1 - w);
    for (int c = 0; c < kColumns; c++) {
      on[k][c] += (1 - w) * x[c], on[k + 1][c] += w * x[c];
      for (int d = 0; d < kColumns; d++) sums[c][d] += x[c] * x[d];
    }
  }
  // take the line out of every column: sums less on' (line)^-1 on
  std::vector<std::array<double, kColumns>> line = on;
  for (size_t k = 1; k < knots; k++) {
    const double f = beside[k - 1] / middle[k - 1];
    middle[k] -= f * beside[k - 1];
    for (int c = 0; c < kColumns; c++) line[k][c] -= f * line[k - 1][c];
  }
  for (size_t k = knots; k-- > 0;)
    for (int c = 0; c < kColumns; c++) line[k][c] = (line[k][c] - (k + 1 < knots ? beside[k] * line[k + 1][c] : 0)) / middle[k];
  for (size_t k = 0; k < knots; k++)
    for (int c = 0; c < kColumns; c++)
      for (int d = 0; d < kColumns; d++) sums[c][d] -= on[k][c] * line[k][d];
  for (int k = 0; k < kLoads; k++) {
    out.xy[k] = sums[k][kLoads];
    for (int j = 0; j < kLoads; j++) out.xx[k][j] = sums[k][j];
  }
  out.yy = sums[kLoads][kLoads], out.n = (double)r.size();
  return out;
}

namespace {
constexpr bool drawn(int load) { return load != KILO_PACK_LOAD_LIMP && load != KILO_PACK_LOAD_ASLEEP; }

// The states as they are held against LIMP (one of them is always on: without one left out nothing is told).
std::array<double, kLoads> sags(const std::vector<const SagSums*>& of) {
  std::vector<Values> a;
  Values b;
  for (int k = 0; k < kLoads; k++) {
    if (k == KILO_PACK_LOAD_LIMP) continue;
    a.emplace_back(), b.push_back(0);
    for (const SagSums* s : of) b.back() -= s->xy[k];
    for (int j = 0; j < kLoads; j++) {
      if (j == KILO_PACK_LOAD_LIMP) continue;
      a.back().push_back(0);
      for (const SagSums* s : of) a.back().back() += s->xx[k][j];
    }
  }
  const Values x = solve_told(a, b);
  std::array<double, kLoads> out{};
  for (int k = 0, c = 0; k < kLoads; k++)
    if (k != KILO_PACK_LOAD_LIMP) out[k] = x[c++];
  return out;
}
}  // namespace

double sag_leaves(const SagSums& b, const std::array<double, kLoads>& mv) {
  double left = b.yy;
  for (int k = 0; k < kLoads; k++) {
    left += 2 * mv[k] * b.xy[k];
    for (int j = 0; j < kLoads; j++) left += mv[k] * b.xx[k][j] * mv[j];
  }
  return left;
}

Sag sag(const std::vector<SagSums>& boots) {
  Sag s;
  s.sd.fill(NAN);
  std::vector<const SagSums*> all;
  double without = 0, with = 0, n = 0;
  for (const SagSums& b : boots) {
    all.push_back(&b);
    bool any = false;
    for (int k = 0; k < kLoads; k++) s.seconds[k] += b.seconds[k], any = any || (drawn(k) && b.seconds[k] > 0);
    s.boots += any;
  }
  s.mv = sags(all);
  for (int k = 0; k < kLoads; k++)
    if (!(s.known[k] = k == KILO_PACK_LOAD_LIMP || s.seconds[k] >= numbers().loops.pack.sag_min_s)) s.mv[k] = 0;
  for (const SagSums& b : boots) {
    n += b.n, without += b.yy, with += sag_leaves(b, s.mv);
  }
  if (n > 0) s.rms_without = sqrt(without / n), s.rms = sqrt(std::max(0.0, with) / n);
  if ((size_t)s.boots >= (size_t)numbers().loops.pack.draws_min_boots) {
    SeededRandom chance(1);
    std::array<Values, kLoads> draws;
    for (int i = 0; i < numbers().loops.pack.draws; i++) {
      std::vector<const SagSums*> again;
      std::array<double, kLoads> seconds{};
      for (size_t k = 0; k < boots.size(); k++) {
        again.push_back(&boots[(size_t)(chance.random() * (double)boots.size())]);
        for (int j = 0; j < kLoads; j++) seconds[j] += again.back()->seconds[j];
      }
      const auto mv = sags(again);
      for (int k = 0; k < kLoads; k++) draws[k].push_back(seconds[k] >= numbers().loops.pack.sag_min_s ? mv[k] : NAN);
    }
    for (int k = 0; k < kLoads; k++)
      if (s.known[k]) s.sd[k] = spread_of_draws(draws[k]);
  }
  return s;
}

}  // namespace learn
}  // namespace kilo
