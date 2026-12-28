#include "cross/samples.h"
#include "cross/checks.h"
#include "state/reading.h"
#include "util/dmath.h"
#include "util/mem.h"

namespace kilo {
namespace cross {

int samples_of(const ModelNumbers& n, const uint8_t* p, uint32_t len, const BoardClock& clock, Sample out[KILO_IMU_SAMPLES_MAX]) {
  const double dps = n.sources.gyro.counts_per_dps, g = n.sources.gyro.counts_per_g;
  uint16_t raw_tick;
  if (len < sizeof raw_tick) return 0;
  mem_copy(&raw_tick, p, sizeof raw_tick);
  kilo_imu_raw_t m = {};
  if (len == sizeof(kilo_old_imu_raw_t)) {
    m.n = 1;
    mem_copy(m.samples, p + sizeof raw_tick, sizeof m.samples[0]);
  } else if (len >= KILO_IMU_RAW_MIN_LEN && len <= sizeof m) {
    mem_copy(&m, p, len);
  }
  const int64_t tick = clock.tick_of(raw_tick), at_us = clock.taken_of(tick);
  for (int k = 0; k < m.n; k++) {
    const kilo_imu_sample_t& c = m.samples[m.n - 1 - k];
    Sample& s = out[k] = Sample();
    s.tick = tick, s.at_us = at_us - k * (int64_t)(n.sources.gyro.sample_ms * 1000), s.raw = true, s.older = k != 0;
    s.rate[0] = -c.gyro_y / dps, s.rate[1] = c.gyro_x / dps, s.rate[2] = c.gyro_z / dps;
    s.accel[0] = c.accel_x / g, s.accel[1] = c.accel_y / g, s.accel[2] = c.accel_z / g;
  }
  return m.n;
}

Sample sample_of(const kilo_telemetry_t& t, int64_t tick, int64_t at_us) {
  Sample s;
  s.tick = tick, s.at_us = at_us, s.frozen = state::sensor_failed(t);
  s.rate[0] = from_a16((double)t.rate_pitch), s.rate[1] = from_a16((double)t.rate_roll), s.rate[2] = from_a16((double)t.rate_yaw);
  return s;
}

bool alike(const Sample& a, const Sample& b) {
  for (int k = 0; k < 3; k++)  // (the board's scaling in whole numbers: a sixteenth, and 24 parts in a million)
    if (d_fabs(a.rate[k] - b.rate[k]) > 1.0 / 16 + d_fabs(a.rate[k]) * 3e-5) return false;
  return true;
}

void Samples::add(const Sample& s) {
  if (s.frozen) return;
  if (s.older) return put_older(this, s);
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
  push_back(s);
}

double Samples::tick_at(double t_us) const {
  return n_ == 0 ? 0 : (double)last().tick + (t_us - (double)last().at_us) / kTickUs;
}

}  // namespace cross
}  // namespace kilo
