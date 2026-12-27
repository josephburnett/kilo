// A camera made of code, in the ribbon camera's place (mind/camera/camera.h): a test pattern at 15 frames a
// second of the clock it is given. Red grows from left to right, green from top to bottom, blue with the seq
// (16 steps of 1023 a frame, round and round), so a picture shows at once whether the colours, the rows or
// the frames are mixed up. pattern_pixel() is the whole definition; mind/tests/test_camera.py has the same.
#ifndef KILO_HOST_PATTERN_CAMERA_H
#define KILO_HOST_PATTERN_CAMERA_H
#include <vector>
#include "camera/camera.h"
#include "platform.h"

namespace kilo {

inline uint16_t pattern_pixel(uint32_t x, uint32_t y, uint32_t seq) {
  bool odd_row = y & 1, odd_col = x & 1;
  if (odd_row && !odd_col) return (uint16_t)(x * 1023 / 639);  // R
  if (!odd_row && odd_col) return (uint16_t)(seq * 16 % 1024);  // B
  return (uint16_t)(y * 1023 / 479);                            // G
}

class PatternCamera final : public camera::Camera {
 public:
  static constexpr uint16_t kWidth = camera::kWidth, kHeight = camera::kHeight;
  static constexpr int kHolds = 2;  // as the real one's (camera/frames.h)
  static constexpr uint32_t kFps = 15;

  PatternCamera(Clock& clock, bool present) : clock_(clock), start_us_(clock.now_us()) {
    if (!present) return;  // ABSENT, no error: nothing was looked for
    found_.state = KILO_CAMERA_STATE_STARTING;
    found_.sensor = 0x5647;
    found_.format = KILO_CAMERA_FORMAT_GBRG10P;
    found_.fps = (uint8_t)kFps;
    found_.width = kWidth;
    found_.height = kHeight;
  }

  bool silent = false;  // a test's: it started, but sends nothing from now on
  uint32_t held = 0;    // frames held now

  const kilo_now_camera_t& found() const override { return found_; }
  void counters(camera::Counters* out) override {
    *out = camera::Counters();
    out->started_us = start_us_;
    out->seq = out->frames = seq();
    out->t_us = out->seq != 0 ? end_us(out->seq) : 0;
    out->first_us = out->seq != 0 ? end_us(1) : 0;
  }
  bool hold(uint32_t after, camera::Frame* out) override {
    uint32_t s = seq();
    int b = !busy_[0] ? 0 : 1;
    if (s == 0 || s <= after || busy_[b]) return false;
    std::vector<uint16_t>& px = pixels_[b];
    px.resize((size_t)kWidth * kHeight);
    for (uint32_t y = 0; y < kHeight; y++)
      for (uint32_t x = 0; x < kWidth; x++) px[y * kWidth + x] = pattern_pixel(x, y, s);
    held++;
    busy_[b] = true;
    out->pixels = px.data();
    out->stride = kWidth;
    out->width = kWidth;
    out->height = kHeight;
    out->seq = s;
    out->t_us = end_us(s);
    out->buffer = b;
    return true;
  }
  void release(const camera::Frame& f) override {
    held--;
    busy_[f.buffer] = false;
  }

 private:
  uint32_t seq() {
    if (found_.state != KILO_CAMERA_STATE_STARTING) return 0;
    if (!silent) last_ = (uint32_t)((clock_.now_us() - start_us_) * kFps / 1000000u);
    return last_;
  }
  uint64_t end_us(uint32_t s) const { return start_us_ + ((uint64_t)s * 1000000u + kFps - 1) / kFps; }

  Clock& clock_;
  uint64_t start_us_;
  kilo_now_camera_t found_ = {};
  uint32_t last_ = 0;
  std::vector<uint16_t> pixels_[kHolds];
  bool busy_[kHolds] = {};
};

}  // namespace kilo

#endif
