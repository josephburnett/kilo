#include "state/view.h"

namespace kilo {
namespace state {
namespace {
constexpr double kFocal = 1.0045, kAspect = 4.0 / 3;
}
bool seen_at(const Body&, const P3& p, double* u, double* v) {
  if (p.z <= 0) return false;
  *u = 0.5 + kFocal * p.x / p.z;
  *v = 0.5 + kFocal * kAspect * p.y / p.z;
  return true;
}
P3 looks_along(const Body&, double u, double v) { return {(u - 0.5) / kFocal, (v - 0.5) / (kFocal * kAspect), 1}; }
double px_per_deg(const Body&, int width) { return kFocal * width * 3.14159265358979323846 / 180; }
}  // namespace state
}  // namespace kilo
