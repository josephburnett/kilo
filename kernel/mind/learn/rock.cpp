#include "learn/rock.h"
#include "learn/numbers.h"
#include <algorithm>
#include <set>
#include <tuple>
#include "engine/gait.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {
constexpr uint8_t kLfRbUp = 0b1010, kRfLbUp = 0b0101;  // the plan's support bits (LF RF RB LB) with that pair in the air
constexpr int kAfter = 4;                              // ticks of roll past the swing: one before it, three after

bool trots(const Setting& s) {
  return s.walking && (s.gait == "trot" || s.gait == "longtrot") && s.v.steer == 0 &&
         (s.v.direction == KILO_WALK_DIRECTION_FORWARD || s.v.direction == KILO_WALK_DIRECTION_BACK);
}

double tip_at(const RockGroup& g, const engine::Pendulum& p, const planner::BodyModel& m) {
  const double v = g.like.speed * (g.like.direction == KILO_WALK_DIRECTION_FORWARD ? 1 : -1);
  return engine::pendulum_tip_deg(m, p, g.like.swing_ticks, (planner::real)v, (planner::real)g.land);
}
engine::Pendulum pendulum(const planner::BodyModel& m, double extra_ms) {
  engine::Pendulum p = engine::trot_pendulum(m, *engine::find_gait("trot"));
  p.extra_ms = (planner::real)extra_ms;
  return p;
}
double held(double tip, double at) { return at * tanh(tip / at); }

double rms_off(const std::vector<const RockGroup*>& gs) {
  double s = 0;
  for (const RockGroup* g : gs) s += (g->tip - g->model) * (g->tip - g->model);
  return gs.empty() ? NAN : sqrt(s / (double)gs.size());
}
}  // namespace

std::vector<Diagonal> diagonals_of(const Walk& w) {
  std::vector<Diagonal> out;
  const std::map<int64_t, Tick> ticks = w.ticks();
  const std::map<int64_t, Sent> feet = w.feet();
  uint32_t build = 0;
  for (const auto& b : w.of<kilo_rec_walk_begin_t>(KILO_WALK_RECORD_WALK_BEGIN)) build = b.v.mind_build;
  const auto planned = [&](int64_t k) -> const Tick* {
    const auto t = ticks.find(k);
    return t != ticks.end() && t->second.planned() ? &t->second : nullptr;
  };
  const auto sent = [&](int64_t k) -> const Sent* {
    const auto s = feet.find(k);
    return s != feet.end() ? &s->second : nullptr;
  };
  for (const auto& [k, t] : ticks) {
    const Tick* before = planned(k - 1);
    if (!t.planned() || before == nullptr || before->support() != 0xF || (t.support() != kLfRbUp && t.support() != kRfLbUp)) continue;
    const Setting* now = nullptr;
    for (size_t i = 0; i < w.settings.size(); i++)
      if (w.settings[i].tick + numbers().loops.rock.settle_ticks <= k && (i + 1 == w.settings.size() || k + 10 < w.settings[i + 1].tick))
        now = &w.settings[i];
    if (now == nullptr || !trots(*now)) continue;
    int two = 0;
    while (planned(k + two) != nullptr && planned(k + two)->support() == t.support()) two++;
    Diagonal d;
    d.build = build, d.tick = k, d.direction = now->v.direction, d.speed = now->speed(), d.stride = now->v.stride / 10.0;
    d.swing_ticks = two + 1;
    for (int i = 0; i < d.swing_ticks + kAfter; i++) {
      const auto x = ticks.find(k - 1 + i);
      if (x == ticks.end() || x->second.read == nullptr || x->second.read->t.mode != KILO_MODE_STREAM) break;
      d.roll.push_back(x->second.read->t.roll / 16.0);
    }
    if ((int)d.roll.size() < d.swing_ticks + kAfter) continue;
    const Sent *touch = sent(k - 2), *down = sent(k - 1);  // the standing pair's touchdown; four feet down
    if (touch == nullptr || down == nullptr || !touch->four_feet() || !down->four_feet()) continue;
    double least[4] = {1e9, 1e9, 1e9, 1e9};
    bool whole = true;
    for (int i = 0; i < two && whole; i++) {
      const Sent* up = sent(k + i);
      whole = up != nullptr;
      for (int leg = 0; leg < 4 && whole; leg++) {
        if (t.support() >> leg & 1) continue;
        whole = up->foot(leg);
        least[leg] = std::min(least[leg], up->pose.leg[2 * leg + 1] / 4.0);
      }
    }
    if (!whole) continue;
    for (int leg = 0; leg < 4; leg++) {
      if (t.support() >> leg & 1) d.land += touch->x(leg) / 2;
      else d.lift += (down->pose.leg[2 * leg + 1] / 4.0 - least[leg]) / 2;
    }
    d.sign = t.support() == kLfRbUp ? 1 : -1;
    out.push_back(d);
  }
  return out;
}

double tip_of(const std::vector<const Diagonal*>& like) {
  const size_t n = like[0]->roll.size();
  Values m(n, 0);
  for (const Diagonal* d : like) {
    const double middle = mean(d->roll);
    for (size_t i = 0; i < n; i++) m[i] += d->sign * (d->roll[i] - middle) / (double)like.size();
  }
  const auto [lo, hi] = std::minmax_element(m.begin(), m.end());
  return (*hi - *lo) / 2 * (m[(size_t)like[0]->swing_ticks + 1] > m[0] ? 1 : -1);
}

Catch caught(const std::vector<RockGroup>& groups, const planner::BodyModel& m, double extra_ms) {
  Catch best;
  if (groups.empty()) return best;
  const engine::Pendulum p = pendulum(m, extra_ms);
  Values tips;
  for (const RockGroup& g : groups) tips.push_back(tip_at(g, p, m));
  for (int i = 0; i < numbers().loops.rock.catches; i++) {
    const double at = numbers().loops.rock.catch_from_deg + numbers().loops.rock.catch_step_deg * i;
    double s = 0;
    for (size_t k = 0; k < tips.size(); k++) s += (groups[k].tip - held(tips[k], at)) * (groups[k].tip - held(tips[k], at));
    const double rms = sqrt(s / (double)tips.size());
    if (rms < best.rms) best = {rms, at};
  }
  return best;
}

namespace {
// The diagonals in groups of like ones; few: those in groups of fewer than least.
std::vector<RockGroup> grouped(const std::vector<Diagonal>& all, bool spread, int* few) {
  std::vector<RockGroup> out;
  std::map<std::tuple<uint32_t, bool, double, double, int, int>, std::vector<const Diagonal*>> by;
  for (const Diagonal& d : all)
    by[{d.build, d.direction == KILO_WALK_DIRECTION_FORWARD, d.speed, d.stride, d.swing_ticks, (int)lrint(d.lift)}].push_back(&d);
  SeededRandom chance(1);
  for (const auto& [key, ds] : by) {
    if (ds.size() < (size_t)numbers().loops.rock.least) {
      *few += (int)ds.size();
      continue;
    }
    RockGroup g;
    g.like = *ds[0], g.like.roll.clear();
    g.lift = std::get<5>(key), g.diagonals = (int)ds.size();
    std::set<uint32_t> boots;
    Values tips;
    for (const Diagonal* d : ds) g.land += d->land / (double)ds.size(), boots.insert(d->boot);
    g.land = rounded(g.land, 2);
    g.boots.assign(boots.begin(), boots.end());
    for (int i = 0; spread && i < numbers().loops.rock.draws; i++) {
      std::vector<const Diagonal*> again;
      for (size_t k = 0; k < ds.size(); k++) again.push_back(ds[(size_t)(chance.random() * (double)ds.size())]);
      tips.push_back(tip_of(again));
    }
    g.tip = rounded(tip_of(ds), 2);
    if (spread) g.tip_sd = spread_of_draws(tips);
    out.push_back(g);
  }
  return out;
}
std::vector<RockGroup> fitted_to(const std::vector<RockGroup>& groups) {
  std::vector<RockGroup> out;
  for (const RockGroup& g : groups)
    if (g.like.swing_ticks == numbers().loops.rock.fitted_swing_ticks && g.lift == numbers().loops.rock.fitted_lift_mm) out.push_back(g);
  return out;
}
struct Best {
  double extra_ms = NAN;
  Catch at;
};
Best best_of(const std::vector<RockGroup>& groups, const planner::BodyModel& m) {
  Best best;
  for (int e = 0; e <= numbers().loops.rock.extra_most_ms; e += numbers().loops.rock.extra_step_ms)
    if (const Catch c = caught(groups, m, e); c.rms < best.at.rms) best = {(double)e, c};
  return best;
}
}  // namespace

RockSays rocking(const std::vector<Diagonal>& all, const planner::BodyModel& m) {
  RockSays out;
  out.groups = grouped(all, true, &out.few);
  if (out.groups.empty()) return out;
  const std::vector<RockGroup> fitted = fitted_to(out.groups);
  out.fitted = (int)fitted.size();
  out.catch_deg = caught(fitted.empty() ? out.groups : fitted, m, m.trot_rock_extra_ms).deg;  // (the fitted trots', where there are any)
  const engine::Pendulum p = pendulum(m, m.trot_rock_extra_ms);
  std::vector<const RockGroup*> every, theirs;
  Values longer;
  for (RockGroup& g : out.groups) {
    g.model = rounded(held(tip_at(g, p, m), out.catch_deg), 2);
    every.push_back(&g);
    if (g.like.swing_ticks == numbers().loops.rock.fitted_swing_ticks && g.lift == numbers().loops.rock.fitted_lift_mm) theirs.push_back(&g);
    if (g.like.swing_ticks > numbers().loops.rock.fitted_swing_ticks) longer.push_back(g.tip - g.model);
  }
  out.rms = rms_off(every), out.fitted_rms = rms_off(theirs), out.longer_off = mean(longer);
  if (out.fitted >= numbers().loops.rock.fit_groups) {
    const Best b = best_of(fitted, m);
    out.best_extra_ms = b.extra_ms, out.best_rms = b.at.rms;
  }
  return out;
}

HeldOut rock_held_out(const std::vector<Diagonal>& all, const planner::BodyModel& m, double* sd_ms) {
  // (a boot of too few like diagonals says nothing)
  std::map<uint32_t, std::vector<Diagonal>> by;
  for (const Diagonal& d : all) by[d.boot].push_back(d);
  std::vector<std::vector<RockGroup>> boots;
  std::vector<uint32_t> of;
  int few = 0;
  for (const auto& [boot, ds] : by)
    if (std::vector<RockGroup> gs = fitted_to(grouped(ds, false, &few)); !gs.empty()) boots.push_back(gs), of.push_back(boot);
  const auto at = [&](const std::vector<Diagonal>& ds, double extra_ms) {
    return Best{extra_ms, caught(fitted_to(grouped(ds, false, &few)), m, extra_ms)};
  };
  Values fits;
  const HeldOut h = each_left_out(
      boots.size(), at(all, m.trot_rock_extra_ms), at(all, 0),
      [&](size_t k) {
        std::vector<Diagonal> others;
        for (const Diagonal& d : all)
          if (d.boot != of[k]) others.push_back(d);
        const Best b = best_of(fitted_to(grouped(others, false, &few)), m);
        fits.push_back(b.extra_ms);
        return b;
      },
      [&](const Best& v, size_t k) {
        LeftOver l;
        if (isnan(v.extra_ms)) return l;
        const engine::Pendulum p = pendulum(m, v.extra_ms);
        for (const RockGroup& g : boots[k]) l.square += pow(g.tip - held(tip_at(g, p, m), v.at.deg), 2), l.n++;
        return l;
      });
  *sd_ms = sd(fits) * ((double)fits.size() - 1) / sqrt((double)fits.size());
  return h;
}

}  // namespace learn
}  // namespace kilo
