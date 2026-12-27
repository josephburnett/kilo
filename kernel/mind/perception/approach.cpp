#include "perception/approach.h"
#include "util/dmath.h"

namespace kilo {
namespace perception {

void Approach::feed(double t, const Range& r, double yaw_dps, double pan_deg, double down_deg, double ahead_mm) {
  if (count_ > 0) turn_ += yaw_dps * d_min(t - pt(count_ - 1).t, n_.stale_s);
  while (count_ > 0 && (count_ == kHist || t - pt(0).t > n_.speed_window_s)) {
    head_ = (head_ + 1) % kHist;
    count_--;
  }
  hist_[(head_ + count_++) % kHist] = {t, turn_ + pan_deg, down_deg, ahead_mm, r.renewed() ? r.mm() : -1};
  if (!r.has()) {
    for (int i = 0; i < count_; i++) hist_[(head_ + i) % kHist].mm = -1;
    state_ = KILO_APPROACH_STATE_NO_RANGE;
    closing_ = own_ = sweep_ = 0;
    fast_ = slow_ = 0;
    return;
  }
  if (!r.renewed()) return;

  double step[kHist];
  int first = -1, last = -1, n = 0;
  double lo[2] = {0, 0}, hi[2] = {0, 0};
  for (int i = 0; i < count_; i++) {
    const Pt& p = pt(i);
    if (first < 0 && p.mm < 0) continue;
    if (first < 0) first = i, lo[0] = hi[0] = p.turn, lo[1] = hi[1] = p.down;
    lo[0] = d_min(lo[0], p.turn), hi[0] = d_max(hi[0], p.turn);
    lo[1] = d_min(lo[1], p.down), hi[1] = d_max(hi[1], p.down);
    if (p.mm < 0) continue;
    if (last >= 0) {  // sorted in as it comes
      const double v = (pt(last).mm - p.mm) / d_max(p.t - pt(last).t, KILO_TICK_MS / 1000.0);
      int k = n++;
      for (; k > 0 && step[k - 1] > v; k--) step[k] = step[k - 1];
      step[k] = v;
    }
    last = i;
  }
  sweep_ = d_max(hi[0] - lo[0], hi[1] - lo[1]);
  if (sweep_ > n_.own_sweep_deg) {
    state_ = KILO_APPROACH_STATE_OWN_MOTION;
    closing_ = own_ = 0;
    fast_ = slow_ = 0;
    return;
  }
  const bool known = n + 1 >= n_.speed_min_points;
  closing_ = !known ? 0 : n % 2 ? step[n / 2] : (step[n / 2 - 1] + step[n / 2]) / 2;
  own_ = !known ? 0 : d_max(0, (pt(last).ahead - pt(first).ahead) / (pt(last).t - pt(first).t));
  if (!approaching()) {
    fast_ = known && left_mm_s() > n_.approach_mm_s && r.mm() <= n_.approach_max_mm ? fast_ + 1 : 0;
    slow_ = 0;
    state_ = fast_ >= n_.approach_readings ? KILO_APPROACH_STATE_APPROACHING
             : known                      ? KILO_APPROACH_STATE_NONE
                                          : KILO_APPROACH_STATE_NO_RANGE;
    return;
  }
  slow_ = known && left_mm_s() >= n_.approach_release_mm_s ? 0 : slow_ + 1;
  if (slow_ >= n_.approach_readings) state_ = KILO_APPROACH_STATE_NONE, fast_ = 0;
}

}  // namespace perception
}  // namespace kilo
