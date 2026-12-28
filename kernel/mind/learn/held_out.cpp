#include "learn/held_out.h"
#include <map>
#include "limits/limits.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {
struct Left {
  double square = 0, n = 0;
};

double rms(const std::vector<Left>& of) {
  Left all;
  for (const Left& l : of) all.square += l.square, all.n += l.n;
  return all.n > 0 ? sqrt(all.square / all.n) : NAN;
}

double sd_of(const std::vector<Left>& boots) {
  if (boots.size() < (size_t)KILO_LOOP_EVIDENCE_DRAWS_MIN_BOOTS) return NAN;
  SeededRandom chance(1);
  Values draws;
  for (int i = 0; i < KILO_LOOP_EVIDENCE_DRAWS; i++) {
    std::vector<Left> again;
    for (size_t k = 0; k < boots.size(); k++) again.push_back(boots[(size_t)(chance.random() * (double)boots.size())]);
    draws.push_back(rms(again));
  }
  return spread_of_draws(draws);
}

// fit(k): the number without boot k (null: with none left out); miss(value, k): what it leaves of boot k.
template <class V, class Fit, class Miss>
HeldOut hold(size_t n, const V& told, const V& nothing, Fit fit, Miss miss) {
  HeldOut o;
  o.boots = (int)n;
  std::vector<Left> left, as_told, none;
  for (size_t k = 0; k < n; k++) {
    if (n > 1) left.push_back(miss(fit(k), k));
    as_told.push_back(miss(told, k)), none.push_back(miss(nothing, k));
  }
  o.left_out = rms(left), o.left_out_sd = sd_of(left), o.told = rms(as_told), o.nothing = rms(none);
  return o;
}
}  // namespace

HeldOut held_out(const Values& boots, Middle by, double told) {
  return hold(
      boots.size(), told, 0.0,
      [&](size_t k) {
        Values others = boots;
        others.erase(others.begin() + (long)k);
        return by == Middle::Mean ? mean(others) : median(others);
      },
      [&](double v, size_t k) { return Left{(boots[k] - v) * (boots[k] - v), 1}; });
}

HeldOut held_out(const std::vector<SagSums>& boots, const std::array<double, kLoads>& told) {
  using Sags = std::array<double, kLoads>;
  return hold(
      boots.size(), told, Sags{},
      [&](size_t k) {
        std::vector<SagSums> others = boots;
        others.erase(others.begin() + (long)k);
        return sag(others).mv;
      },
      [&](const Sags& mv, size_t k) { return Left{std::max(0.0, sag_leaves(boots[k], mv)), boots[k].n}; });
}

HeldOut held_out(const std::vector<Miss>& misses) {
  std::map<uint32_t, Left> left, none;
  for (const Miss& m : misses) {
    left[m.boot].square += m.off * m.off, left[m.boot].n++;
    none[m.boot].square += m.nothing * m.nothing, none[m.boot].n++;
  }
  std::vector<Left> l, n;
  for (const auto& [boot, x] : left) l.push_back(x), n.push_back(none[boot]);
  HeldOut o;
  o.boots = (int)l.size(), o.left_out = rms(l), o.left_out_sd = sd_of(l), o.nothing = rms(n);
  return o;
}

namespace {
// The evidence of every boot but one, laid out as the mind has it.
struct Others {
  std::vector<limits::LoadRow> loads;
  std::vector<limits::BalanceRow> balance;
  limits::Evidence e() const { return {loads.data(), (uint32_t)loads.size(), balance.data(), (uint32_t)balance.size()}; }
};
Others without(const std::vector<Shown>& plays, uint32_t boot) {
  Others o;
  for (const Shown& p : plays) {
    if (p.boot == boot) continue;
    for (int g = 0; g < engine::kServoGroups; g++) {
      if (p.past_s[g][0] <= 0 || p.legs == Legs::None || (p.legs == Legs::GaveWay && g != p.gave_group)) continue;
      limits::LoadRow r = {p.move.c_str(), (uint8_t)g, p.legs == Legs::GaveWay, 1, (uint16_t)p.boot, (uint16_t)p.boot, {}};
      for (int l = 0; l < engine::kLoadLevels; l++) r.past_cs[l] = (uint16_t)lrint(p.past_s[g][l] * 100);
      o.loads.push_back(r);
    }
    if (p.design == 0 || !tells_balance(p.outcome)) continue;
    limits::BalanceRow* row = nullptr;
    for (limits::BalanceRow& r : o.balance)
      if (r.design == p.design && p.move == r.move) row = &r;
    if (row == nullptr) o.balance.push_back({p.move.c_str(), p.design, 0, 0, 0}), row = &o.balance.back();
    (p.outcome == Outcome::Held ? row->held : p.outcome == Outcome::Fell ? row->fell : row->off)++;
  }
  return o;
}
}  // namespace

std::vector<int> loads_judged(const std::vector<Shown>& plays, engine::real step_s) {
  std::vector<int> says;
  for (const Shown& p : plays) {
    says.push_back(-1);
    if (p.legs == Legs::None) continue;
    const Others others = without(plays, p.boot);
    engine::ServoLoad asks;
    for (int g = 0; g < engine::kServoGroups; g++)
      for (int l = 0; l < engine::kLoadLevels; l++) asks.past_s[g][l] = p.past_s[g][l];
    says.back() = limits::load(others.e(), asks, step_s).says;
  }
  return says;
}

std::vector<int> balance_judged(const std::vector<Shown>& plays) {
  std::vector<int> says;
  for (const Shown& p : plays) {
    says.push_back(-1);
    if (p.design == 0 || (p.outcome != Outcome::Held && p.outcome != Outcome::Fell)) continue;
    says.back() = limits::balance(without(plays, p.boot).e(), p.move.c_str(), p.design, false, false).says;
  }
  return says;
}

}  // namespace learn
}  // namespace kilo
