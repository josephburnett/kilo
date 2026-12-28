#include "cross/samples.h"
#include "link/consts.h"
#include "util/dmath.h"

namespace kilo {
namespace cross {

Sample sample_of(const ModelNumbers& n, const kilo_imu_raw_t& m, int64_t tick, int64_t at_us) {
  const double dps = n.sources.gyro.counts_per_dps, g = n.sources.gyro.counts_per_g;
  Sample s;
  s.tick = tick, s.at_us = at_us, s.raw = true;
  s.rate[0] = -m.gyro_y / dps, s.rate[1] = m.gyro_x / dps, s.rate[2] = m.gyro_z / dps;
  s.accel[0] = m.accel_x / g, s.accel[1] = m.accel_y / g, s.accel[2] = m.accel_z / g;
  return s;
}

Sample sample_of(const kilo_telemetry_t& t, int64_t tick, int64_t at_us) {
  Sample s;
  s.tick = tick, s.at_us = at_us;
  s.rate[0] = from_a16((double)t.rate_pitch), s.rate[1] = from_a16((double)t.rate_roll), s.rate[2] = from_a16((double)t.rate_yaw);
  return s;
}

bool alike(const Sample& a, const Sample& b) {
  for (int k = 0; k < 3; k++)  // (the board's scaling in whole numbers: a sixteenth, and 24 parts in a million)
    if (d_fabs(a.rate[k] - b.rate[k]) > 1.0 / 16 + d_fabs(a.rate[k]) * 3e-5) return false;
  return true;
}

void Samples::add(const Sample& s) {
  if (n_ > 0 && s.tick < last().tick) n_ = 0;
  if (n_ > 0 && s.tick == last().tick) {
    Sample& l = ring_[(head_ + n_ - 1) % kKept];
    if (!alike(l, s)) unlike_++;
    if (s.raw) {
      l.raw = true;
      for (int k = 0; k < 3; k++) l.accel[k] = s.accel[k];
    }
    return;
  }
  if (n_ == kKept) head_ = (head_ + 1) % kKept, n_--;
  ring_[(head_ + n_++) % kKept] = s;
}

double Samples::tick_at(double t_us) const {
  return n_ == 0 ? 0 : (double)last().tick + (t_us - (double)last().at_us) / kTickUs;
}

}  // namespace cross
}  // namespace kilo
