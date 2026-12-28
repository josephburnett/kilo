// samples: what the checks read of the last second: the motion sensor's samples, each at the tick the board took it in and
// when that was by the mind's clock. IMU_RAW gives every one; TELEMETRY's rates are the same sample's (its tick's), and
// all there is of it in a recording from before the raw ones were kept.
//
// over(): the one way a series of rates is summed between two moments, here and over a recording (learn/lag.h).
#ifndef KILO_MIND_CROSS_SAMPLES_H
#define KILO_MIND_CROSS_SAMPLES_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace cross {

struct Sample {
  int64_t tick = 0;   // the board's, counted on past its 16 bits
  int64_t at_us = 0;  // the mind's clock
  double rate[3] = {};   // deg/s: pitch, roll, yaw, as TELEMETRY has them
  double accel[3] = {};  // g, the sensor's axes: x back, y right, z up
  bool raw = false;      // accel is there
};
Sample sample_of(const ModelNumbers& n, const kilo_imu_raw_t& m, int64_t tick, int64_t at_us);
Sample sample_of(const kilo_telemetry_t& t, int64_t tick, int64_t at_us);
// TELEMETRY's rates are the raw sample's of the same tick, to its rounding.
bool alike(const Sample& a, const Sample& b);

class Samples {
 public:
  static constexpr int kKept = 128;  // 2.5 s of every tick: the longest window, and a picture's way to the recording
  // The next one, or more of the last one (the same tick's). A tick that fell back (the board started again) begins afresh.
  void add(const Sample& s);
  uint32_t unlike() const { return unlike_; }  // of one tick, and with other rates: how many so far
  int size() const { return n_; }
  const Sample& operator[](int i) const { return ring_[(head_ + i) % kKept]; }  // oldest first
  const Sample& last() const { return (*this)[n_ - 1]; }
  double tick_at(double t_us) const;  // the board's tick (with its fraction) then, by the last sample

 private:
  Sample ring_[kKept];
  int head_ = 0, n_ = 0;
  uint32_t unlike_ = 0;
};

// f(seconds, rate) for each stretch between two samples from from_us to to_us, rate the mean over it on a straight line.
// False: the samples do not reach all the way, or two are further apart than gap_us. s: anything with size() and [i].
template <class S, class F>
bool over(const S& s, double from_us, double to_us, double gap_us, F f) {
  int lo = 0, hi = (int)s.size() - 1;
  if (hi < 1 || !((double)s[0].at_us <= from_us) || !((double)s[hi].at_us >= to_us)) return false;
  while (hi - lo > 1) {  // the last at or before from_us
    const int mid = (lo + hi) / 2;
    if ((double)s[mid].at_us <= from_us) lo = mid;
    else hi = mid;
  }
  for (int i = lo; i + 1 < (int)s.size() && (double)s[i].at_us < to_us; i++) {
    const Sample &p = s[i], &q = s[i + 1];
    const double a = (double)p.at_us, b = (double)q.at_us;
    if (!(b > a) || b - a > gap_us) return false;
    const double x = from_us > a ? from_us : a, y = to_us < b ? to_us : b, u = ((x + y) / 2 - a) / (b - a);
    double rate[3];
    for (int k = 0; k < 3; k++) rate[k] = p.rate[k] + u * (q.rate[k] - p.rate[k]);
    f((y - x) / 1e6, rate);
  }
  return true;
}

}  // namespace cross
}  // namespace kilo

#endif
