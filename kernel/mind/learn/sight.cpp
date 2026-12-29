#include "learn/sight.h"
#include <math.h>

namespace kilo {
namespace learn {

StepShare step_share(const kilo_rec_step_residual_t* r, int n, double least_mm) {
  StepShare s;
  double push = 0, ahead = 0;
  const uint8_t not_these = KILO_MAP_RESIDUAL_FLAGS_LOST | KILO_MAP_RESIDUAL_FLAGS_NO_BODY;
  const auto counts = [&](const kilo_rec_step_residual_t& x) {
    return (x.flags & KILO_MAP_RESIDUAL_FLAGS_SCALE_HELD) && !(x.flags & not_these) && fabs(x.push / 10.0) >= least_mm;
  };
  for (int i = 0; i < n; i++) {
    if (!counts(r[i])) continue;
    // (a stretch walked backwards counts as one walked ahead)
    const double way = r[i].push < 0 ? -1 : 1;
    push += way * r[i].push / 10.0, ahead += way * r[i].ahead / 10.0, s.stretches++;
  }
  if (s.stretches == 0 || push <= 0) return s;
  s.push_mm = push, s.share = ahead / push;
  double sum = 0;
  for (int i = 0; i < n; i++)
    if (counts(r[i])) sum += pow((double)r[i].ahead / r[i].push - s.share, 2);
  s.sd = s.stretches > 1 ? sqrt(sum / (s.stretches - 1) / s.stretches) : 0;
  return s;
}

LensWide lens_wide(const kilo_rec_seen_residual_t* seen, const kilo_rec_where_t* where, int n, double least_px2) {
  LensWide l;
  double sum = 0;
  for (int i = 0; i < n; i++) {
    if (seen[i].frame != where[i].frame || where[i].speed != 0 || (where[i].flags & (KILO_WHERE_FLAGS_LOST | KILO_WHERE_FLAGS_NO_BODY))) continue;
    if (seen[i].wide_px2 < least_px2) continue;
    sum += seen[i].wide / 1e4 * seen[i].wide_px2, l.px2 += seen[i].wide_px2, l.pictures++;
  }
  l.wide = l.px2 > 0 ? sum / l.px2 : 0;
  return l;
}

}  // namespace learn
}  // namespace kilo
