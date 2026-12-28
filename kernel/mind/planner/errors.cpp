#include "planner/errors.h"
#include "util/dmath.h"

namespace kilo {
namespace planner {

static real round2(double v) {
  const double s = v * 100.0 + 0.5;
  int64_t i = (int64_t)s;
  if ((double)i > s) i--;
  return (real)((double)i / 100.0);
}

bool estimate(const BodyModel& m, const ErrorSamples& s, ErrorEstimate* out) {
  const int n = s.n;
  if (n < m.walk.error_min_samples) return false;
  double op = 0, orr = 0, cp = 0, cr = 0;
  for (int i = 0; i < n; i++) {
    const ErrorSample& x = s.at(i);
    op += (double)x.mp - x.rp;
    orr += (double)x.mr - x.rr;
    cp += x.cp;
    cr += x.cr;
  }
  op /= n;
  orr /= n;
  double spike = 0;
  for (int i = 0; i < n; i++) {
    const ErrorSample& x = s.at(i);
    double a = d_fabs((double)x.mp - x.rp - op), b = d_fabs((double)x.mr - x.rr - orr);
    const double off = a > b ? a : b;
    if (off > spike) spike = off;
  }
  out->samples = (uint32_t)n;
  out->offset_pitch_deg = round2(op);
  out->offset_roll_deg = round2(orr);
  out->spike_deg = round2(spike);
  out->corr_pitch_deg = round2(cp / n);
  out->corr_roll_deg = round2(cr / n);
  int ticks = 0;
  out->lag_quality = 0;
  out->has_lag = best_lag(m, s, -m.walk.error_lag_max_ticks, m.walk.error_lag_max_ticks, &ticks, &out->lag_quality);
  out->lag_ms = (real)ticks * kTickMs;
  return true;
}

namespace {
// The samples a tick apart by k, i the earlier: of(i, j) for each. Ticks rising (the normal case): a merge walk
// finds tick t + k; else a search from the end (of several samples of one tick the last counts).
template <class F>
void pairs(const ErrorSamples& s, int k, bool rising, F of) {
  int walk = 0;
  for (int i = 0; i < s.n; i++) {
    const int64_t want = s.at(i).tick + k;
    if (rising) {
      while (walk < s.n && s.at(walk).tick < want) walk++;
      if (walk < s.n && s.at(walk).tick == want) of(s.at(i), s.at(walk));
    } else {
      int j = s.n - 1;
      while (j >= 0 && s.at(j).tick != want) j--;
      if (j >= 0) of(s.at(i), s.at(j));
    }
  }
}
}  // namespace

// By the Pearson correlation over the overlapping samples.
bool best_lag(const BodyModel& m, const ErrorSamples& s, int lo, int hi, int* ticks, real* quality) {
  const int n = s.n;
  if (n < m.walk.error_min_samples) return false;
  double mean = 0;
  for (int i = 0; i < n; i++) mean += s.at(i).rr;
  mean /= n;
  double var = 0;
  for (int i = 0; i < n; i++) {
    double d = s.at(i).rr - mean;
    var += d * d;
  }
  if (d_sqrt(var / n) < m.walk.error_swing_min_deg) return false;
  bool rising = true;
  for (int i = 1; i < n; i++) rising = rising && s.at(i).tick > s.at(i - 1).tick;
  int best_k = 0;
  bool found = false;
  double best_c = -2.0;
  for (int k = lo; k <= hi; k++) {
    double sa = 0, sb = 0;
    int cnt = 0;
    pairs(s, k, rising, [&](const ErrorSample& p, const ErrorSample& q) {
      sa += p.rr;
      sb += q.mr;
      cnt++;
    });
    if (cnt < m.walk.error_min_samples / 2) continue;
    const double ma = sa / cnt, mb = sb / cnt;
    double cov = 0, va = 0, vb = 0;
    pairs(s, k, rising, [&](const ErrorSample& p, const ErrorSample& q) {
      double a = p.rr - ma, b = q.mr - mb;
      cov += a * b;
      va += a * a;
      vb += b * b;
    });
    if (va <= 0 || vb <= 0) continue;
    double c = cov / d_sqrt(va * vb);
    if (c > best_c + 1e-9) {
      best_k = k;
      best_c = c;
      found = true;
    }
  }
  if (!found) return false;
  *ticks = best_k;
  *quality = round2(best_c);
  return true;
}

}  // namespace planner
}  // namespace kilo
