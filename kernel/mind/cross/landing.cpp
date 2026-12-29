#include "cross/landing.h"
#include "state/kilo.h"
#include "util/dmath.h"

namespace kilo {
namespace cross {

namespace {
int16_t whole(double v) { return (int16_t)d_iround(d_clamp(v, -32767, 32767)); }

// What the accelerometer feels, its zeros taken off, g.
double felt(const ModelNumbers& n, const Sample& s) {
  double sum = 0;
  for (int k = 0; k < 3; k++) {
    const double g = s.accel[k] - n.sources.gyro.accel_offset_counts[k] / n.sources.gyro.counts_per_g;
    sum += g * g;
  }
  return d_sqrt(sum);
}
}  // namespace

void landing(const state::Body& body, const Samples& raw, const state::Sensed& sensed, Landing* o) {
  const auto& n = body.numbers.loops.landing;
  const int64_t within_us = (int64_t)(n.within_ms * 1000);
  o->due = false;
  if (raw.size() == 0) return;
  if (raw.last().at_us < o->seen_us_ - within_us) o->seen_us_ = o->from_us_ = 0;  // (the board's clock began again)
  int i = raw.size();
  while (i > 0 && raw[i - 1].at_us > o->seen_us_) i--;
  for (; i < raw.size(); i++) {
    const Sample& s = raw[i];
    if (!s.raw) continue;
    o->seen_us_ = s.at_us;
    const double g = felt(body.numbers, s);
    kilo_rec_hard_landing_t& r = o->record;
    if (o->from_us_ != 0) {  // one under way: its hardest knock
      if (g * 1000 > r.jolt) r.jolt = (uint16_t)whole(g * 1000);
      if (s.at_us - o->from_us_ < within_us) continue;
      o->from_us_ = 0;
      o->due = true;
      return;  // (what is left is gone over the next time)
    }
    if (g < n.jolt_g || sensed.down()) continue;
    // the fastest he turned in the moment before (the knock shakes the gyro too: not its own sample)
    double most = 0;
    for (int j = i - 1; j >= 0 && s.at_us - raw[j].at_us <= within_us; j--) {
      const double turn = d_sqrt(raw[j].rate[0] * raw[j].rate[0] + raw[j].rate[1] * raw[j].rate[1]);
      if (turn <= most) continue;
      most = turn;
      r.rate_pitch = whole(raw[j].rate[0]), r.rate_roll = whole(raw[j].rate[1]);
    }
    if (most < n.turn_dps) continue;
    r.tick = (uint16_t)s.tick;
    r.jolt = (uint16_t)whole(g * 1000);
    o->from_us_ = s.at_us;
  }
}

}  // namespace cross
}  // namespace kilo
