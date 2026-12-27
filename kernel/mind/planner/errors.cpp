#include "planner/errors.h"
#include "util/dmath.h"

namespace kilo {
namespace planner {

namespace {

real round2(double v) {
  const double s = v * 100.0 + 0.5;
  int64_t i = (int64_t)s;
  if ((double)i > s) i--;
  return (real)((double)i / 100.0);
}

// The samples behind an index, oldest first: an array, or the tracker's ring.
struct Ring {
  const ErrorSample* s;
  int head, size;
  const ErrorSample& operator()(int i) const { return s[(head + i) % size]; }
};

// The shift k (ticks) maximising the Pearson correlation, over the overlapping samples, of the predicted
// roll at t - k with the measured roll at t: + = the body is later than the prediction. No lag while the
// prediction hardly moves. Of two samples of one tick the later measured one counts.
void lag(const Ring& at, int n, ErrorEstimate* out) {
  out->has_lag = false;
  out->lag_ms = 0;
  out->lag_quality = 0;
  double mean = 0;
  for (int i = 0; i < n; i++) mean += at(i).rr;
  mean /= n;
  double var = 0;
  for (int i = 0; i < n; i++) {
    double d = at(i).rr - mean;
    var += d * d;
  }
  if (d_sqrt(var / n) < kErrMinSwingDeg) return;
  // Ticks rising (the normal case): a merge walk finds tick t + k; else a search from the end.
  bool rising = true;
  for (int i = 1; i < n; i++) rising = rising && at(i).tick > at(i - 1).tick;
  double best_c = -2.0;
  for (int k = -kErrMaxLagTicks; k <= kErrMaxLagTicks; k++) {
    double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
    int cnt = 0, walk = 0;
    for (int i = 0; i < n; i++) {
      const int64_t want = at(i).tick + k;
      int j = -1;
      if (rising) {
        while (walk < n && at(walk).tick < want) walk++;
        if (walk < n && at(walk).tick == want) j = walk;
      } else {
        for (j = n - 1; j >= 0 && at(j).tick != want; j--) {
        }
      }
      if (j < 0) continue;
      const double a = at(i).rr, b = at(j).mr;
      sa += a;
      sb += b;
      saa += a * a;
      sbb += b * b;
      sab += a * b;
      cnt++;
    }
    if (cnt < kErrMinSamples / 2) continue;
    const double va = saa - sa * sa / cnt, vb = sbb - sb * sb / cnt;
    if (va <= 1e-9 || vb <= 1e-9) continue;  // one of them never moved
    const double c = (sab - sa * sb / cnt) / d_sqrt(va * vb);
    if (c > best_c + 1e-9) {
      best_c = c;
      out->has_lag = true;
      out->lag_ms = (real)k * kTickMs;
    }
  }
  if (out->has_lag) out->lag_quality = round2(best_c);
}

bool estimate_over(const Ring& at, int n, ErrorEstimate* out) {
  if (n < kErrMinSamples) return false;
  double op = 0, orr = 0, cp = 0, cr = 0;
  for (int i = 0; i < n; i++) {
    const ErrorSample& s = at(i);
    op += (double)s.mp - s.rp;
    orr += (double)s.mr - s.rr;
    cp += s.cp;
    cr += s.cr;
  }
  op /= n;
  orr /= n;
  double spike = 0;
  for (int i = 0; i < n; i++) {
    const ErrorSample& s = at(i);
    double a = d_fabs((double)s.mp - s.rp - op), b = d_fabs((double)s.mr - s.rr - orr);
    double m = a > b ? a : b;
    if (m > spike) spike = m;
  }
  out->samples = (uint32_t)n;
  out->offset_pitch_deg = round2(op);
  out->offset_roll_deg = round2(orr);
  out->spike_deg = round2(spike);
  out->corr_pitch_deg = round2(cp / n);
  out->corr_roll_deg = round2(cr / n);
  lag(at, n, out);
  return true;
}

}  // namespace

bool estimate_errors(const ErrorSample* s, int n, ErrorEstimate* out) { return estimate_over({s, 0, n}, n, out); }

bool ErrorTracker::estimate(ErrorEstimate* out) const {
  return estimate_over({ring_, head_, kErrWindowTicks}, count_, out);
}

void ErrorTracker::reset() {
  head_ = 0;
  count_ = 0;
  n_ = 0;
  offset_ = {0, 0};
}

Attitude ErrorTracker::add(int64_t tick, int16_t pitch, int16_t roll, int16_t ref_pitch, int16_t ref_roll,
                           int16_t corr_pitch, int16_t corr_roll, const Attitude* ref) {
  ErrorSample s;
  s.tick = tick;
  s.mp = from_a16((real)pitch);
  s.mr = from_a16((real)roll);
  if (ref == nullptr) {
    s.rp = from_a16((real)ref_pitch);
    s.rr = from_a16((real)ref_roll);
  } else {
    s.rp = ref->pitch;
    s.rr = ref->roll;
  }
  s.cp = from_a16((real)corr_pitch);
  s.cr = from_a16((real)corr_roll);
  if (count_ < kErrWindowTicks) {
    ring_[(head_ + count_) % kErrWindowTicks] = s;
    count_++;
  } else {  // full: the oldest goes
    ring_[head_] = s;
    head_ = (head_ + 1) % kErrWindowTicks;
  }
  real ep = s.mp - s.rp, er = s.mr - s.rr;
  n_++;
  real a = m_max(alpha_, (real)1.0 / (real)n_);
  offset_ = {offset_.pitch + (ep - offset_.pitch) * a, offset_.roll + (er - offset_.roll) * a};
  return {ep - offset_.pitch, er - offset_.roll};
}

}  // namespace planner
}  // namespace kilo
