#include "perception/stillness.h"
#include "state/reading.h"
#include "util/angle.h"

namespace kilo {
namespace perception {

namespace {
int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
int32_t imax(int32_t a, int32_t b) { return a > b ? a : b; }
}  // namespace

void Stillness::step(Still s, bool still, uint64_t at_us) {
  Run& r = run_[(int)s];
  if (!still) {
    r.readings = 0;
    return;
  }
  if (r.readings == 0) r.since_us = at_us;
  if (r.readings != 0xFFFFFFFFu) r.readings++;
}

void Stillness::on_telemetry(uint64_t at_us, const kilo_telemetry_t& t, bool settled) {
  const int32_t roll = iabs(t.rate_roll);
  const int32_t tilt = imax(iabs(t.rate_pitch), roll);
  rate_a16_ = imax(tilt, iabs(t.rate_yaw));
  step(Still::Rest, rate_a16_ < rest_a16_, at_us);
  step(Still::Roll, roll < rest_a16_, at_us);
  step(Still::Level, tilt < (int32_t)(n_.level_dps * 16), at_us);
  step(Still::Held, tilt < (int32_t)(n_.held_dps * 16), at_us);
  const PitchRoll<int32_t> at = state::attitude_of(t);
  bool floor = settled && rate_a16_ < (int32_t)(n_.floor_dps * 16);
  const int32_t drift = (int32_t)(n_.floor_drift_deg * 16);
  if (floor && still(Still::Floor)) floor = tilt_off_a16(at.pitch, at.roll, floor_pitch_, floor_roll_).most() < drift;
  step(Still::Floor, floor, at_us);
  if (readings(Still::Floor) == 1) {
    floor_pitch_ = (int16_t)at.pitch;
    floor_roll_ = (int16_t)at.roll;
  }
  if (!settled) {
    seen_n_ = 0;
    return;
  }
  seen_[(seen_head_ + seen_n_) % kSeen] = {at_us, (int16_t)at.pitch, (int16_t)at.roll};
  if (seen_n_ < kSeen) seen_n_++;
  else seen_head_ = (seen_head_ + 1) % kSeen;
}

// (each against the window's first: how far he went has no seam in it)
Moved Stillness::moved(uint64_t at_us, uint64_t window_us) const {
  Moved m;
  PitchRoll<int32_t> lo = {0, 0}, hi = {0, 0};
  const Seen* first = nullptr;
  for (int i = 0; i < seen_n_; i++) {
    const Seen& s = seen_[(seen_head_ + i) % kSeen];
    if (s.at_us > at_us || at_us - s.at_us > window_us) continue;
    if (m.readings++ == 0) first = &s;
    const PitchRoll<int32_t> off = tilt_off_a16(s.pitch, s.roll, first->pitch, first->roll);
    lo = {off.pitch < lo.pitch ? off.pitch : lo.pitch, off.roll < lo.roll ? off.roll : lo.roll};
    hi = {imax(hi.pitch, off.pitch), imax(hi.roll, off.roll)};
    m.span_us = s.at_us - first->at_us;
  }
  m.a16 = imax(hi.pitch - lo.pitch, hi.roll - lo.roll);
  return m;
}

bool Stillness::calm(uint64_t at_us, uint64_t window_us) const {
  const Moved m = moved(at_us, window_us);
  return m.readings >= 2 && (double)m.span_us >= n_.calm_span * (double)window_us && m.a16 < (int32_t)(n_.calm_deg * 16);
}

}  // namespace perception
}  // namespace kilo
