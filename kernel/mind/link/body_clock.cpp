#include "link/body_clock.h"

namespace kilo {

void BodyClock::reset() {
  head_ = n_ = 0;
  has_raw_ = false;
  max_ = 0;
  below_ = 0;
  tick_ = 0;
  resets_ = 0;
}

int64_t BodyClock::add(uint16_t raw_tick, uint64_t rx_us, int behind_ticks, int reset_frames) {
  if (!has_raw_) {
    tick_ = raw_tick;
  } else {
    uint16_t d = (uint16_t)(raw_tick - raw_);
    if (d >= 0x8000) {  // backwards: a restart (the stream ends on the reboot anyway)
      head_ = n_ = 0;
      below_ = 0;
      tick_ = raw_tick;
    } else {
      tick_ += d;
    }
  }
  has_raw_ = true;
  raw_ = raw_tick;
  int64_t off = tick_ * (int64_t)kTickUs - (int64_t)rx_us;
  bool full = n_ == kClockWindow;
  int64_t dropped = full ? offs_[head_] : 0;
  if (full) {
    offs_[head_] = off;
    head_ = (head_ + 1) % kClockWindow;
  } else {
    offs_[(head_ + n_) % kClockWindow] = off;
    n_++;
  }
  if (full && dropped >= max_) {
    max_ = offs_[0];
    for (int i = 1; i < n_; i++) max_ = offs_[i] > max_ ? offs_[i] : max_;
  } else if (off > max_ || n_ == 1) {
    max_ = off;
  }
  if (off < max_ - behind_ticks * (int64_t)kTickUs) {
    if (++below_ >= reset_frames) {  // the body's tick fell back: start again from these
      const int kept = below_ < n_ ? below_ : n_;
      int64_t recent[kClockWindow] = {};
      for (int i = 0; i < kept; i++)
        recent[i] = offs_[(head_ + n_ - kept + i) % kClockWindow];
      head_ = 0;
      n_ = kept;
      max_ = recent[0];
      for (int i = 0; i < kept; i++) {
        offs_[i] = recent[i];
        max_ = recent[i] > max_ ? recent[i] : max_;
      }
      below_ = 0;
      resets_++;
    }
  } else {
    below_ = 0;
  }
  return tick_;
}

bool BodyClock::now(uint64_t t_us, double* tick) const {
  if (n_ == 0) return false;
  *tick = ((double)t_us + (double)max_) / (double)kTickUs;
  return true;
}

}  // namespace kilo
