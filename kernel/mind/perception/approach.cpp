#include "perception/approach.h"
#include "util/dmath.h"
#include "util/median.h"

namespace kilo {
namespace perception {

void Approach::feed(double t, const Range& r, double yaw_dps, double pan_deg, double down_deg, double ahead_mm) {
  if (count_ > 0) turn_ += yaw_dps * d_min(t - pt(count_ - 1).t, n_.stale_s);
  while (count_ > 0 && (count_ == kHist || t - pt(0).t > window_s_)) {
    head_ = (head_ + 1) % kHist;
    count_--;
  }
  hist_[(head_ + count_++) % kHist] = {t, turn_ + pan_deg, down_deg, ahead_mm, r.renewed() ? r.mm() : -1};
  {
    double lo[2] = {pt(0).turn, pt(0).down}, hi[2] = {pt(0).turn, pt(0).down};
    for (int i = 1; i < count_; i++) {
      lo[0] = d_min(lo[0], pt(i).turn), hi[0] = d_max(hi[0], pt(i).turn);
      lo[1] = d_min(lo[1], pt(i).down), hi[1] = d_max(hi[1], pt(i).down);
    }
    beam_ = d_max(hi[0] - lo[0], hi[1] - lo[1]);
  }
  if (!r.has()) {
    for (int i = 0; i < count_; i++) hist_[(head_ + i) % kHist].mm = -1;
    state_ = KILO_APPROACH_STATE_NO_RANGE;
    closing_ = own_ = sweep_ = 0;
    rush_ = hourly_ = Rush();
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
    if (last >= 0) step[n++] = (pt(last).mm - p.mm) / d_max(p.t - pt(last).t, KILO_TICK_MS / 1000.0);
    last = i;
  }
  sweep_ = d_max(hi[0] - lo[0], hi[1] - lo[1]);
  if (sweep_ > n_.own_sweep_deg) {
    state_ = KILO_APPROACH_STATE_OWN_MOTION;
    closing_ = own_ = 0;
    rush_ = hourly_ = Rush();
    return;
  }
  const bool known = n + 1 >= n_.speed_min_points;
  closing_ = !known ? 0 : median(step, n);
  own_ = !known ? 0 : d_max(0, (pt(last).ahead - pt(first).ahead) / (pt(last).t - pt(first).t));
  const auto see = [&](Rush* r, double bound, double far) {
    const bool fast = known && left_mm_s() > bound && far <= n_.approach_max_mm, slow = !known || left_mm_s() < n_.approach_release_mm_s;
    r->see(r->on ? slow : fast, n_.approach_readings);
  };
  see(&rush_, n_.approach_mm_s, r.mm());
  see(&hourly_, n_.approach_hourly_mm_s, r.mm());
  state_ = rush_.on ? KILO_APPROACH_STATE_APPROACHING : known ? KILO_APPROACH_STATE_NONE : KILO_APPROACH_STATE_NO_RANGE;
}

}  // namespace perception
}  // namespace kilo
