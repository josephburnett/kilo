// bound: how a bound of a loop stands to what the loop leaves over (its residual) when nothing is the matter: how often it is
// passed, and where the readings end but for one in a thousand. A bound inside them acts on nothing; one far outside is
// waited for in vain. What was the matter no record says (a hand, a knock), so what passes is counted and not judged.
#ifndef KILO_MIND_LEARN_BOUND_H
#define KILO_MIND_LEARN_BOUND_H
#include <algorithm>
#include "learn/stats.h"

namespace kilo {
namespace learn {

struct Stands {
  int n = 0, past = 0;        // readings; those past the bound
  double usual = NAN;         // 999 in 1000 are within this of 0
  double most = NAN;
};
// off: the residuals, either way from 0.
inline Stands stands(Values off, double bound) {
  Stands s;
  for (double& v : off) v = fabs(v), s.past += v > bound;
  s.n = (int)off.size();
  if (off.empty()) return s;
  s.most = *std::max_element(off.begin(), off.end());
  s.usual = percentile(std::move(off), 0.999);
  return s;
}

}  // namespace learn
}  // namespace kilo

#endif
