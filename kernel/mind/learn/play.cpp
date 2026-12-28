#include "learn/play.h"
#include "learn/numbers.h"
#include <algorithm>

namespace kilo {
namespace learn {


const char* outcome_name(Outcome o) {
  constexpr const char* kNames[] = {"held", "off balance", "fell", "replaced", "stopped", "lurched"};
  static_assert(sizeof kNames / sizeof kNames[0] == (size_t)Outcome::kCount);
  return o < Outcome::kCount ? kNames[(int)o] : nullptr;
}

Outcome outcome_of(bool fell, bool off_balance, bool done, bool replaced, uint8_t rule) {
  const bool past = rule != KILO_WATCH_RULE_NONE && rule != KILO_WATCH_RULE_NOT_UP;
  return fell ? Outcome::Fell : off_balance ? Outcome::OffBalance : done ? (past ? Outcome::Lurched : Outcome::Held) : replaced ? Outcome::Replaced : Outcome::Stopped;
}

Legs legs_of(uint8_t rule, Outcome o) {
  return rule == KILO_WATCH_RULE_NOT_UP ? Legs::GaveWay : o == Outcome::Held && rule == KILO_WATCH_RULE_NONE ? Legs::Held : Legs::None;
}

Strength strength(const std::vector<Pull>& plays, double hold_kgcm) {
  Strength s;
  s.high_kgcm = numbers().loops.plays.high_load * hold_kgcm;
  std::vector<Pull> of;
  int lo = INT32_MAX, hi = 0;
  for (const Pull& p : plays) {
    if (p.legs == Legs::None || p.rested_mv == 0 || p.kgcm < s.high_kgcm) continue;
    of.push_back(p);
    lo = std::min(lo, p.rested_mv), hi = std::max(hi, p.rested_mv);
    if (p.legs == Legs::Held) s.held++, s.held_most = fmax(s.held_most, p.kgcm);
    else s.gave++, s.gave_least = fmin(s.gave_least, p.kgcm);
  }
  if (!of.empty()) s.span_mv = hi - lo;
  s.enough = s.held >= numbers().loops.plays.strength_min_each && s.gave >= numbers().loops.plays.strength_min_each && s.span_mv >= numbers().loops.plays.span_mv;
  if (!s.enough) return s;
  s.separates = s.held_most < s.gave_least;
  if (s.separates) return s;
  Values w(3, 0);
  // the slope of the likelihood and its bend (with a ridge, for a w nothing tells)
  const auto bend = [&](double ridge, Values* slope) {
    std::vector<Values> h(3, Values(3, 0));
    if (slope != nullptr) slope->assign(3, 0);
    for (const Pull& p : of) {
      const double x[3] = {1, p.kgcm, (p.rested_mv - numbers().loops.plays.at_mv) / 1000.0};
      const double is = 1 / (1 + exp(-(x[0] * w[0] + x[1] * w[1] + x[2] * w[2])));
      for (int i = 0; i < 3; i++) {
        if (slope != nullptr) (*slope)[(size_t)i] += x[i] * ((p.legs == Legs::GaveWay) - is);
        for (int j = 0; j < 3; j++) h[(size_t)i][(size_t)j] += x[i] * x[j] * is * (1 - is);
      }
    }
    for (size_t i = 0; i < 3; i++) h[i][i] += ridge;
    return h;
  };
  for (int turn = 0; turn < 50; turn++) {
    Values slope;
    const auto h = bend(1e-6, &slope);
    const Values step = solve_told(h, slope);
    double most = 0;
    for (size_t i = 0; i < 3; i++) w[i] += step[i], most = std::max(most, fabs(step[i]));
    if (most < 1e-8) break;
  }
  if (!isfinite(w[0] + w[1] + w[2]) || fabs(w[1]) > 1e3 || fabs(w[1]) < 1e-9) {
    s.separates = true;
    return s;
  }
  s.kgcm = -w[0] / w[1], s.per_volt = -w[2] / w[1];
  // their spread: the inverse of the bend, by the slopes of the two in w
  const auto h = bend(1e-9, nullptr);
  const auto spread = [&](const Values& g) {
    const Values x = solve_told(h, g);
    return sqrt(g[0] * x[0] + g[1] * x[1] + g[2] * x[2]);
  };
  s.kgcm_sd = spread({-1 / w[1], w[0] / (w[1] * w[1]), 0});
  s.per_volt_sd = spread({0, w[2] / (w[1] * w[1]), -1 / w[1]});
  return s;
}

Margin margin(const std::vector<Kept>& plays) {
  Margin m;
  for (const Kept& p : plays) {
    if (p.own_path) {
      (p.held ? m.own_held : m.own_over)++;
      continue;
    }
    (p.held ? m.held : m.over)++;
    if (p.held) m.held_least = fmin(m.held_least, p.margin_mm);
    else m.over_most = fmax(m.over_most, p.margin_mm);
    if (p.tips < 0) continue;
    m.asked++;
    (p.held ? (p.tips ? m.held_refused : m.held_passed) : (p.tips ? m.over_refused : m.over_passed))++;
  }
  m.known = m.held > 0 && m.over > 0;
  m.overlap = m.known && m.over_most >= m.held_least;
  for (const Kept& p : plays) m.between += m.known && !p.own_path && p.margin_mm >= m.held_least && p.margin_mm <= m.over_most;
  m.enough = m.held >= numbers().loops.plays.margin_min_each && m.over >= numbers().loops.plays.margin_min_each;
  if (m.enough && !m.overlap) m.rule = m.over_most + (m.held_least - m.over_most) / 2;
  return m;
}

}  // namespace learn
}  // namespace kilo
