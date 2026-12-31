#include "measure/head_sweep.h"
#include "proto/kilo_protocol.h"
#include "util/dmath.h"

namespace kilo {
namespace measure {

void head_sweep(const ModelNumbers& n, SweepLook out[kSweepLooks]) {
  const auto& m = n.loops.measure;
  const double p = m.sweep_pan_deg, t = m.sweep_tilt_deg;
  // a pan at each tilt, low to high; then a nod at each pan, left to right; each begins where the one before ended
  const double at[kSweepLooks][2] = {{-p, -t}, {p, -t}, {p, 0}, {-p, 0}, {-p, t}, {p, t}, {p, -t}, {0, -t}, {0, t}, {-p, t}, {-p, -t}, {0, 0}};
  double pan = 0, tilt = 0;
  for (int i = 0; i < kSweepLooks; i++) {
    const double far = d_max(d_fabs(at[i][0] - pan), d_fabs(at[i][1] - tilt));
    pan = at[i][0], tilt = at[i][1];
    out[i] = {pan, tilt, (double)m.sweep_dps, far / m.sweep_dps + m.sweep_hold_s};
  }
}

void head_nod(const ModelNumbers& n, SweepLook out[kNodLooks]) {
  const auto& m = n.loops.measure;
  const double lo = KILO_JOINT_HEAD_TILT_LO;
  const double side = m.nod_pan_deg, pans[3] = {0, side, -side};
  double pan = 0;
  int k = 0;
  for (const double p : pans) {
    out[k++] = {p, 0, (double)m.sweep_dps, d_fabs(p - pan) / m.sweep_dps + m.sweep_hold_s};
    pan = p;
    for (int i = 0; i < kNods; i++) {
      out[k++] = {p, lo, (double)m.nod_dps, -lo / m.nod_dps + m.sweep_hold_s};
      out[k++] = {p, 0, (double)m.nod_dps, -lo / m.nod_dps + m.sweep_hold_s};
    }
  }
  out[k] = {0, 0, (double)m.sweep_dps, d_fabs(pan) / m.sweep_dps + m.sweep_hold_s};
}

int head_looks(const ModelNumbers& n, Looks which, SweepLook out[kLooksMost]) {
  if (which == Looks::Nod) return head_nod(n, out), kNodLooks;
  return head_sweep(n, out), kSweepLooks;
}

double head_sweep_s(const ModelNumbers& n) {
  SweepLook looks[kSweepLooks];
  head_sweep(n, looks);
  double s = 0;
  for (const SweepLook& l : looks) s += l.for_s;
  return s;
}

const char* HeadSweep::begin(uint64_t now_us, Looks which) {
  if (on()) return "the head's sweep is under way";
  if (!host_.sweep_sight(true)) return "sight cannot be put to use now";
  which_ = which;
  at_ = -1, next_us_ = now_us;
  poll(now_us);
  return on() ? nullptr : "the look was refused";
}

void HeadSweep::poll(uint64_t now_us) {
  if (next_us_ == 0 || now_us < next_us_) return;
  SweepLook looks[kLooksMost];
  const int count = head_looks(n_, which_, looks);
  if (at_ + 1 >= count || !host_.sweep_look(looks[at_ + 1])) return stop();
  at_++;
  next_us_ = now_us + (uint64_t)(looks[at_].for_s * 1e6);
}

void HeadSweep::stop() {
  if (next_us_ == 0) return;
  // (the last look is straight ahead: one that ended early is taken there)
  if (at_ + 1 < (which_ == Looks::Nod ? kNodLooks : kSweepLooks)) host_.sweep_look({0, 0, (double)n_.loops.measure.sweep_dps, 0});
  host_.sweep_sight(false);
  at_ = -1, next_us_ = 0;
}

}  // namespace measure
}  // namespace kilo
