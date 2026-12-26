#include "camera/frames.h"

namespace kilo {
namespace camera {

int FrameKeeper::frame_start() {
  if (next_ != kNone) return next_;  // promised already
  for (int b = 0; b < kBuffers; b++) {
    if (b == cur_ || b == latest_ || holds_[b] != 0) continue;
    next_ = b;
    break;
  }
  return next_;
}

void FrameKeeper::frame_end(bool whole, uint64_t t_us) {
  count_++;
  if (cur_ == kNone) {
    if (frames_ + broken_ != 0) dropped_++;  // before the first buffer was taken up there was none to have
  } else if (!whole) {
    broken_++;
  } else {
    seq_[cur_] = count_;
    t_us_[cur_] = t_us;
    latest_ = cur_;
    if (frames_++ == 0) first_us_ = t_us;
  }
  cur_ = next_;  // the receiver takes the promised one when the next frame starts
  next_ = kNone;
}

int FrameKeeper::hold(uint32_t after) {
  if (latest_ == kNone || seq_[latest_] <= after || held_ >= kHolds) return kNone;
  holds_[latest_]++;
  held_++;
  return latest_;
}

void FrameKeeper::release(int buffer) {
  if (buffer < 0 || buffer >= kBuffers || holds_[buffer] == 0) return;
  holds_[buffer]--;
  held_--;
}

}  // namespace camera
}  // namespace kilo
