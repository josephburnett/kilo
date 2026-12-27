#include "perception/percepts.h"
#include "link/consts.h"

namespace kilo {
namespace perception {

bool Sample::same(const Sample& o) const {
  if (t != o.t || pitch != o.pitch || roll != o.roll || has_rates != o.has_rates || mode != o.mode ||
      has_flags != o.has_flags)
    return false;
  if (has_rates && (rates[0] != o.rates[0] || rates[1] != o.rates[1] || rates[2] != o.rates[2])) return false;
  return !has_flags || flags == o.flags;
}

Sample sample_from_telemetry(const kilo_telemetry_t& m, double t) {
  Sample s = {};
  s.t = t;
  s.pitch = from_a16((double)m.pitch);
  s.roll = from_a16((double)m.roll);
  s.has_rates = true;
  s.rates[0] = from_a16((double)m.rate_pitch);
  s.rates[1] = from_a16((double)m.rate_roll);
  s.rates[2] = from_a16((double)m.rate_yaw);
  s.has_flags = true;
  s.flags = m.flags;
  s.mode = m.mode;
  return s;
}

const PerceptEvents& Percepts::update(const Sample& s, const Range& range, const Approach& approach, const Stillness& still) {
  new_.n = 0;
  double now = s.t;
  if (has_t_ && now <= t_ && has_sample_ && s.same(sample_)) return new_;  // the same telemetry polled twice
  has_t_ = true;
  t_ = now;
  has_sample_ = true;
  sample_ = s;
  us_.feed(now, range, approach, new_);
  ImuSample im;
  im.t = now;
  im.pitch = s.pitch;
  im.roll = s.roll;
  im.has_rates = s.has_rates;
  for (int i = 0; i < 3; i++) im.rates[i] = s.rates[i];
  im.has_flags = s.has_flags;
  im.flags = s.flags;
  im.mode = s.mode;
  imu_.feed(im, still, new_);
  for (int i = 0; i < new_.n; i++) {
    const PerceptEvent& e = new_.e[i];
    has_last_[(int)e.kind] = true;
    last_[(int)e.kind] = e.t;
    if (recent_n_ == kRecent) {
      recent_head_ = (recent_head_ + 1) % kRecent;
      recent_n_--;
    }
    recent_[(recent_head_ + recent_n_++) % kRecent] = e;
    event_total_++;
  }
  return new_;
}

bool Percepts::recent(Percept p) const {
  return has_last_[(int)p] && has_t_ && t_ - last_[(int)p] <= hold_s_;
}

bool Percepts::last_event_time(Percept p, double* t) const {
  if (!has_last_[(int)p]) return false;
  *t = last_[(int)p];
  return true;
}

}  // namespace perception
}  // namespace kilo
