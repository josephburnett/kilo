// samples: what the checks read of the last second: the motion sensor's samples, each at the tick the board took it in and
// when that was by the mind's clock. IMU_RAW gives every one, two of a tick as a rule: the newest was made as the board
// took it, each one before it [sources.gyro] sample_ms earlier. TELEMETRY's rates are the newest's, and all there is of it
// in a recording from before the raw ones were kept.
//
// over(): the one way a series of rates is summed between two moments, here and over a recording (learn/lag.h).
#ifndef KILO_MIND_CROSS_SAMPLES_H
#define KILO_MIND_CROSS_SAMPLES_H
#include <stdint.h>
#include "link/consts.h"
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
  bool older = false;    // not the newest of its tick
  bool frozen = false;   // the sensor has failed: it is the last reading once more, and none
};
// The samples of an IMU_RAW's payload (today's, or the one sample of a board before protocol 3.8), the newest first, as they
// are to be added; how many. clock: cross::BoardClock, whose ticks and times they get.
struct BoardClock;
int samples_of(const ModelNumbers& n, const uint8_t* payload, uint32_t len, const BoardClock& clock, Sample out[KILO_IMU_SAMPLES_MAX]);
Sample sample_of(const kilo_telemetry_t& t, int64_t tick, int64_t at_us);
// TELEMETRY's rates are the raw sample's of the same tick, to its rounding.
bool alike(const Sample& a, const Sample& b);

class Samples {
 public:
  static constexpr int kKept = 256;  // 2.5 s of two a tick: the longest window, and a picture's way to the recording
  // The next one, or more of the last one (the same tick's), or one before the last (older). A tick that fell back (the board started again) begins afresh.
  void add(const Sample& s);
  uint32_t unlike() const { return unlike_; }  // of one tick, and with other rates: how many so far
  int size() const { return n_; }
  const Sample& operator[](int i) const { return ring_[(head_ + i) % kKept]; }  // oldest first
  const Sample& last() const { return (*this)[n_ - 1]; }
  Sample& operator[](int i) { return ring_[(head_ + i) % kKept]; }
  void push_back(const Sample& s) {  // (full: the oldest goes)
    if (n_ == kKept) head_ = (head_ + 1) % kKept, n_--;
    ring_[(head_ + n_++) % kKept] = s;
  }
  double tick_at(double t_us) const;  // the board's tick (with its fraction) then, by the last sample

 private:
  Sample ring_[kKept];
  int head_ = 0, n_ = 0;
  uint32_t unlike_ = 0;
};

// An older sample of the last one's tick into its place among them. One the spacing would put on or before the last of the
// tick before (three came, the two clocks having drifted by one) goes right after that; without room it is left out.
template <class S>
void put_older(S* s, Sample x) {
  constexpr int64_t kApartUs = kTickUs / 4;
  const int n = (int)s->size();
  if (n == 0 || (*s)[n - 1].tick != x.tick) return;
  int p = n - 1;  // the one it goes before
  while (p > 0 && (*s)[p - 1].tick == x.tick && (*s)[p - 1].at_us > x.at_us) p--;
  if (p > 0 && x.at_us < (*s)[p - 1].at_us + kApartUs) x.at_us = (*s)[p - 1].at_us + kApartUs;
  if (x.at_us + kApartUs > (*s)[p].at_us) return;
  const int after = n - p;
  s->push_back(Sample((*s)[n - 1]));
  const int last = (int)s->size() - 1;
  for (int k = 0; k < after; k++) (*s)[last - k] = (*s)[last - k - 1];
  (*s)[last - after] = x;
}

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
