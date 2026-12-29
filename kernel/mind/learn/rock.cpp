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

}  // namespace

std::vector<Diagonal> diagonals_of(const Walk& w, const planner::BodyModel& m) {
  std::vector<Diagonal> out;
  const std::map<int64_t, Tick> ticks = w.ticks();
  const std::map<int64_t, Sent> feet = w.feet();
  std::map<int64_t, double> sway;
  each_sway(w, m, [&](int64_t tick, const Tick&, const engine::Sway& s) { sway[tick] = s.at[engine::kRollAxis] / 16.0; });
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
      if (x == ticks.end() || x->second.read == nullptr || x->second.read->t.mode != KILO_MODE_STREAM || sway.count(x->first) == 0) break;
      d.roll.push_back(x->second.read->t.roll / 16.0);
      d.sway.push_back(sway[x->first]);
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

double tip_of(const std::vector<const Diagonal*>& like, Values Diagonal::*of) {
  const size_t n = (like[0]->*of).size();
  Values m(n, 0);
  for (const Diagonal* d : like) {
    const Values& v = d->*of;
    const double middle = mean(v);
    for (size_t i = 0; i < n; i++) m[i] += d->sign * (v[i] - middle) / (double)like.size();
  }
  const auto [lo, hi] = std::minmax_element(m.begin(), m.end());
  return (*hi - *lo) / 2 * (m[(size_t)like[0]->swing_ticks + 1] > m[0] ? 1 : -1);
}

namespace {
// The diagonals in groups of like ones; few: those in groups of fewer than least.
std::vector<RockGroup> grouped(const std::vector<Diagonal>& all, int* few) {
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
    g.like = *ds[0], g.like.roll.clear(), g.like.sway.clear();
    g.lift = std::get<5>(key), g.diagonals = (int)ds.size();
    std::set<uint32_t> boots;
    Values tips;
    for (const Diagonal* d : ds) g.land += d->land / (double)ds.size(), boots.insert(d->boot);
    g.land = rounded(g.land, 2);
    g.boots.assign(boots.begin(), boots.end());
    for (int i = 0; i < numbers().loops.rock.draws; i++) {
      std::vector<const Diagonal*> again;
      for (size_t k = 0; k < ds.size(); k++) again.push_back(ds[(size_t)(chance.random() * (double)ds.size())]);
      tips.push_back(tip_of(again));
    }
    g.tip = rounded(tip_of(ds), 2);
    g.model = rounded(tip_of(ds, &Diagonal::sway), 2);
    g.tip_sd = spread_of_draws(tips);
    out.push_back(g);
  }
  return out;
}
}  // namespace

RockSays rocking(const std::vector<Diagonal>& all) {
  RockSays out;
  out.groups = grouped(all, &out.few);
  double s = 0;
  for (const RockGroup& g : out.groups) s += (g.tip - g.model) * (g.tip - g.model);
  if (!out.groups.empty()) out.rms = sqrt(s / (double)out.groups.size());
  return out;
}

}  // namespace learn
}  // namespace kilo
