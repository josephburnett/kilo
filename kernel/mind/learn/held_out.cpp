#include "learn/held_out.h"
#include "learn/numbers.h"
#include <algorithm>
#include <map>
#include <tuple>
#include "limits/limits.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

double rms_of(const std::vector<LeftOver>& of) {
  LeftOver all;
  for (const LeftOver& l : of) all.square += l.square, all.n += l.n;
  return all.n > 0 ? sqrt(all.square / all.n) : NAN;
}

double sd_of(const std::vector<LeftOver>& boots) {
  if (boots.size() < (size_t)numbers().loops.evidence.draws_min_boots) return NAN;
  SeededRandom chance(1);
  Values draws;
  for (int i = 0; i < numbers().loops.evidence.draws; i++) {
    std::vector<LeftOver> again;
    for (size_t k = 0; k < boots.size(); k++) again.push_back(boots[(size_t)(chance.random() * (double)boots.size())]);
    draws.push_back(rms_of(again));
  }
  return spread_of_draws(draws);
}

HeldOut held_out(const Values& boots, Middle by, double told) {
  return each_left_out(
      boots.size(), told, 0.0,
      [&](size_t k) {
        Values others = boots;
        others.erase(others.begin() + (long)k);
        return by == Middle::Mean ? mean(others) : median(others);
      },
      [&](double v, size_t k) { return LeftOver{(boots[k] - v) * (boots[k] - v), 1}; });
}

HeldOut held_out(const std::vector<SagSums>& boots, const std::array<double, kLoads>& told) {
  using Sags = std::array<double, kLoads>;
  return each_left_out(
      boots.size(), told, Sags{},
      [&](size_t k) {
        std::vector<SagSums> others = boots;
        others.erase(others.begin() + (long)k);
        return sag(others).mv;
      },
      [&](const Sags& mv, size_t k) { return LeftOver{std::max(0.0, sag_leaves(boots[k], mv)), boots[k].n}; });
}

HeldOut held_out(const std::vector<Miss>& misses) {
  std::map<uint32_t, LeftOver> left, none;
  for (const Miss& m : misses) {
    left[m.boot].square += m.off * m.off, left[m.boot].n++;
    none[m.boot].square += m.nothing * m.nothing, none[m.boot].n++;
  }
  std::vector<LeftOver> l, n;
  for (const auto& [boot, x] : left) l.push_back(x), n.push_back(none[boot]);
  HeldOut o;
  o.boots = (int)l.size(), o.left_out = rms_of(l), o.left_out_sd = sd_of(l), o.nothing = rms_of(n);
  return o;
}

bool Shown::tells_loads() const {
  bool asked = gave_group >= 0;
  for (const auto& group : past_s) asked = asked || group[0] > 0;
  return asked && legs != Legs::None;
}

Tally tally(const std::vector<Shown>& plays) {
  Tally t;
  for (const Shown& p : plays) {
    for (int g = 0; g < engine::kServoGroups; g++) {
      if (!p.tells_loads() || p.past_s[g][0] <= 0 || (p.legs == Legs::GaveWay && g != p.gave_group)) continue;
      LoadTally r = {p.move, g, p.legs == Legs::GaveWay, {}, {}};
      std::copy_n(p.past_s[g], engine::kLoadLevels, r.past_s.begin());
      const auto like = std::find_if(t.loads.begin(), t.loads.end(), [&](const LoadTally& x) {
        return x.move == r.move && x.group == r.group && x.gave == r.gave && x.past_s == r.past_s;
      });
      (like == t.loads.end() ? *t.loads.insert(like, r) : *like).boots.push_back(p.boot);
    }
    if (p.design == 0 || !tells_balance(p.outcome)) continue;
    auto row = std::find_if(t.balance.begin(), t.balance.end(), [&](const BalanceTally& x) {
      return x.move == p.move && x.body == p.body && x.design == p.design;
    });
    if (row == t.balance.end()) row = t.balance.insert(row, {p.move, p.body, p.design, 0, 0, 0, 0, 0, {}});
    const bool held = p.outcome == Outcome::Held;
    (held ? row->held : p.outcome == Outcome::Fell ? row->fell : row->off)++;
    row->gave += p.legs == Legs::GaveWay;
    if (held) row->off_deg = std::max(row->off_deg, p.off_deg);
    row->boots.push_back(p.boot);
  }
  std::sort(t.loads.begin(), t.loads.end(), [](const LoadTally& a, const LoadTally& b) {
    return std::tie(a.group, a.past_s, a.move) < std::tie(b.group, b.past_s, b.move);
  });
  std::sort(t.balance.begin(), t.balance.end(), [](const BalanceTally& a, const BalanceTally& b) {
    return std::tie(a.move, a.body, a.design) < std::tie(b.move, b.body, b.design);
  });
  return t;
}

namespace {
// The evidence of every boot of a play's body but its own, laid out as the mind has it.
struct Others {
  Tally t;
  std::vector<limits::LoadRow> loads;
  std::vector<limits::BalanceRow> balance;
  Others(const std::vector<Shown>& plays, const Shown& but) {
    std::vector<Shown> others;
    for (const Shown& p : plays)
      if (p.boot != but.boot && p.body == but.body) others.push_back(p);
    t = tally(others);
    for (const LoadTally& r : t.loads) {
      const uint16_t n = (uint16_t)r.boots.size();
      loads.push_back({r.move.c_str(), (uint8_t)r.group, r.gave, n, (uint16_t)r.boots.front(), (uint16_t)r.boots.back(), {}});
      for (int l = 0; l < engine::kLoadLevels; l++) loads.back().past_cs[l] = (uint16_t)lrint(r.past_s[(size_t)l] * 100);
    }
    for (const BalanceTally& r : t.balance)
      balance.push_back({r.move.c_str(), r.design, (uint16_t)r.held, (uint16_t)r.off, (uint16_t)r.fell});
  }
  limits::Evidence e() const { const auto& n = numbers().loops.evidence;
    return {loads.data(), (uint32_t)loads.size(), balance.data(), (uint32_t)balance.size(), {n.held_min, n.thin_plays, (engine::real)n.fell_share}}; }
};
}  // namespace

std::vector<Judged> loads_judged(const std::vector<Shown>& plays, engine::real step_s) {
  std::vector<Judged> out(plays.size());
  for (size_t i = 0; i < plays.size(); i++) {
    const Shown& p = plays[i];
    if (!p.tells_loads()) continue;
    const Others others(plays, p);
    engine::ServoLoad asks;
    for (int g = 0; g < engine::kServoGroups; g++)
      for (int l = 0; l < engine::kLoadLevels; l++) asks.past_s[g][l] = p.past_s[g][l];
    out[i] = {true, limits::load(others.e(), asks, step_s), p.legs == Legs::Held};
  }
  return out;
}

std::vector<Judged> balance_judged(const std::vector<Shown>& plays) {
  std::vector<Judged> out(plays.size());
  for (size_t i = 0; i < plays.size(); i++) {
    const Shown& p = plays[i];
    if (p.design == 0 || (p.outcome != Outcome::Held && p.outcome != Outcome::Fell)) continue;
    out[i] = {true, limits::balance(Others(plays, p).e(), p.move.c_str(), p.design, false, false), p.outcome == Outcome::Held};
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
