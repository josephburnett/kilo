#include "limits/limits.h"
#include "util/str.h"

namespace kilo {
namespace limits {

using engine::kLoadLevels;
using engine::kLoadLevelsKgcm;
using engine::kServoGroups;
using engine::real;

namespace {
#if KILO_LIMITS_LOAD_COUNT > 0
constexpr LoadRow kLoads[] = KILO_LIMITS_LOADS_INIT;
#else
constexpr const LoadRow* kLoads = nullptr;
#endif
#if KILO_LIMITS_BALANCE_COUNT > 0
constexpr BalanceRow kBalance[] = KILO_LIMITS_BALANCE_INIT;
#else
constexpr const BalanceRow* kBalance = nullptr;
#endif

constexpr real kTickS = (real)KILO_TICK_MS / 1000;  // a key's time is known to a tick

// What plays that held and plays that failed say together (NONE: too few, or none), by [loops.evidence].
uint8_t shown(const Rule& by, uint16_t held, uint16_t failed) {
  return failed > 0 && (real)held <= by.fell_share * failed ? KILO_LIMIT_SAYS_FAILS
         : held >= by.held_min                                   ? KILO_LIMIT_SAYS_HELD
                                                                                 : KILO_LIMIT_SAYS_NONE;
}

// The seconds asked beyond what the row held, at the level where that is most (*at). heavier: the row's times each
// count for one level more.
real beyond(const real* asks, const LoadRow* row, bool heavier, int* at) {
  real most = 0;
  for (int l = 0; l < kLoadLevels; l++) {
    const int of = heavier && l > 0 ? l - 1 : l;
    const real b = asks[l] - (row != nullptr ? (real)row->past_cs[of] / 100 : 0);
    if (b > most) most = b, *at = l;
  }
  return most;
}

// The plays of the group's that held as much as asked.
uint16_t held(const Evidence& e, const real* asks, int group) {
  uint32_t n = 0;
  int at = 0;
  for (uint32_t i = 0; i < e.n_loads; i++)
    if (!e.loads[i].gave && e.loads[i].group == group && beyond(asks, &e.loads[i], false, &at) <= kTickS) n += e.loads[i].plays;
  return (uint16_t)n;
}

// The plays of the group's that gave way under no more than asked. A row that more plays held as much as is left out:
// it was not the load that made him go.
uint16_t gave(const Evidence& e, const real* asks, int group) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < e.n_loads; i++) {
    const LoadRow& r = e.loads[i];
    if (!r.gave || r.group != group) continue;
    real past[kLoadLevels];
    bool no_more = true;
    for (int l = 0; l < kLoadLevels; l++) {
      past[l] = (real)r.past_cs[l] / 100;
      no_more = no_more && past[l] <= asks[l] + kTickS;
    }
    if (no_more && held(e, past, group) <= r.plays) n += r.plays;
  }
  return (uint16_t)n;
}

Verdict judge(const Evidence& e, const real* asks, int group, real step_s) {
  Verdict v;
  v.thin_plays = e.rule.thin_plays;
  v.group = (uint8_t)group;
  if (asks[0] <= 0) return v;
  v.held = held(e, asks, group), v.gave = gave(e, asks, group);
  int at = 0, unused = 0;
  real nearest = beyond(asks, nullptr, false, &at);
  bool step = beyond(asks, nullptr, true, &unused) <= step_s + kTickS;  // (a step past nothing he may always be asked)
  for (uint32_t i = 0; i < e.n_loads; i++) {
    const LoadRow& r = e.loads[i];
    if (r.gave) continue;
    int l = 0;
    const real by = beyond(asks, &r, false, &l);
    if (r.group == group && by < nearest) nearest = by, at = l;
    step = step || (r.group == group ? beyond(asks, &r, true, &unused) <= step_s + kTickS : by <= kTickS);
  }
  v.kgcm = kLoadLevelsKgcm[at];
  v.asks_s = asks[at];
  v.says = shown(e.rule, v.held, v.gave);
  if (v.says == KILO_LIMIT_SAYS_NONE) v.says = step ? KILO_LIMIT_SAYS_PROBE : KILO_LIMIT_SAYS_UNTRIED;
  return v;
}
}  // namespace

Rule rule_of(const ModelNumbers& n) { return {n.loops.evidence.held_min, n.loops.evidence.thin_plays, (real)n.loops.evidence.fell_share}; }
Evidence spec_evidence(const ModelNumbers& n) { return Evidence{kLoads, KILO_LIMITS_LOAD_COUNT, kBalance, KILO_LIMITS_BALANCE_COUNT, rule_of(n)}; }

Verdict load(const Evidence& e, const engine::ServoLoad& asks, real step_s) {
  static_assert(KILO_LIMIT_SAYS_HELD < KILO_LIMIT_SAYS_PROBE && KILO_LIMIT_SAYS_PROBE < KILO_LIMIT_SAYS_UNTRIED &&
                    KILO_LIMIT_SAYS_UNTRIED < KILO_LIMIT_SAYS_FAILS, "the worst is the largest");
  Verdict worst;
  for (int g = 0; g < kServoGroups; g++) {
    const Verdict v = judge(e, asks.past_s[g], g, step_s);
    if (v.says > worst.says || (v.says == worst.says && v.kgcm > worst.kgcm)) worst = v;
  }
  return worst;
}

Verdict balance(const Evidence& e, const char* move, uint16_t design, bool tips, bool in_a_corner) {
  Verdict v;
  v.thin_plays = e.rule.thin_plays;
  if (design == 0) return v;
  for (uint32_t i = 0; i < e.n_balance; i++) {
    const BalanceRow& r = e.balance[i];
    if (r.design != design || !str_eq(r.move, move)) continue;
    v.held = r.held, v.gave = r.fell;
    v.says = shown(e.rule, r.held, r.fell);
  }
  if (v.says == KILO_LIMIT_SAYS_NONE && (!tips || in_a_corner)) v.says = KILO_LIMIT_SAYS_PROBE;
  return v;
}

}  // namespace limits
}  // namespace kilo
