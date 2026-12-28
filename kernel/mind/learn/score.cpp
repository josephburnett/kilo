#include "learn/score.h"
#include "learn/numbers.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {
using Boots = std::vector<std::vector<LeftOver>>;

std::vector<LeftOver> of_value(const Boots& boots, size_t v) {
  std::vector<LeftOver> out;
  for (const auto& b : boots) out.push_back(b[v]);
  return out;
}

int best_of(const Boots& boots, Wants wants) {
  if (boots.empty()) return -1;
  const size_t values = boots[0].size();
  if (wants == Wants::Shortest) {
    const std::vector<LeftOver> longest = of_value(boots, values - 1);
    const double sd = sd_of(longest), most = rms_of(longest) + (isnan(sd) ? 0 : sd);
    for (size_t v = 0; v < values; v++)
      if (rms_of(of_value(boots, v)) <= most) return (int)v;
    return -1;
  }
  int best = -1;
  double least = INFINITY;
  for (size_t v = 0; v < values; v++)
    if (const double rms = rms_of(of_value(boots, v)); rms < least) least = rms, best = (int)v;
  return best;
}
}  // namespace

Scored scored(const Boots& boots, size_t model, Wants wants) {
  Scored s;
  s.boots = (int)boots.size();
  s.best = best_of(boots, wants);
  if (s.best < 0) return s;
  const std::vector<LeftOver> as_told = of_value(boots, model);
  for (const LeftOver& l : as_told) s.n += l.n;
  s.told = rms_of(as_told), s.left = rms_of(of_value(boots, (size_t)s.best));
  s.edge = s.best == 0 || (size_t)s.best + 1 == boots[0].size();
  std::vector<LeftOver> without;
  for (size_t k = 0; k < boots.size() && boots.size() > 1; k++) {
    Boots others = boots;
    others.erase(others.begin() + (long)k);
    const int v = best_of(others, wants);
    without.push_back(boots[k][v < 0 ? model : (size_t)v]);
  }
  s.held.boots = s.boots, s.held.told = s.told;
  s.held.left_out = rms_of(without), s.held.left_out_sd = sd_of(without);
  s.few = without.size() < (size_t)numbers().loops.evidence.draws_min_boots;
  if (s.few) return s;
  // how much less it leaves than the model's, over the boots drawn again: both of the same boots, so that what one boot
  // leaves whatever the value does not count
  SeededRandom chance(1);
  Values less;
  for (int i = 0; i < numbers().loops.evidence.draws; i++) {
    std::vector<LeftOver> a, b;
    for (size_t k = 0; k < boots.size(); k++) {
      const size_t of = (size_t)(chance.random() * (double)boots.size());
      a.push_back(as_told[of]), b.push_back(without[of]);
    }
    less.push_back(rms_of(a) - rms_of(b));
  }
  const double by = s.told - s.held.left_out;
  // (a shorter wait that leaves no more is the better one)
  s.prefers = (size_t)s.best != model && !s.edge &&
              (wants == Wants::Shortest && (size_t)s.best < model ? -by <= sd_of(as_told) : by > numbers().loops.evidence.worse_sds * spread_of_draws(less));
  return s;
}

}  // namespace learn
}  // namespace kilo
