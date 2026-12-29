// Pictures made of numbers, in the place of the camera's: no picture from Kilo's camera is in the repository.
//
//   pattern()       a raw frame's test pattern: red grows from left to right, green from top to bottom, blue with
//                   the seq (16 steps of 1023 a frame, round and round), so a picture shows at once whether the
//                   colours, the rows or the frames are mixed up (mind/tests/test_camera.py has the same)
//   picture()       a reduced picture of a scene that has a brightness at every point of a plane, looked at with a
//                   known shift and turn, with noise, a change of light, and a thing that moves by itself
//   MadeCamera      the ribbon camera's stand-in (mind/camera/camera.h), 15 frames a second of the clock it is given:
//                   of the pattern (kilo-mind-host --camera), or of what a test paints
#ifndef KILO_HOST_MADE_PICTURES_H
#define KILO_HOST_MADE_PICTURES_H
#include <math.h>
#include <stdint.h>

#include <functional>
#include <vector>

#include "camera/camera.h"
#include "platform.h"
#include "vision/stages.h"

namespace made {

inline uint16_t pattern(uint32_t x, uint32_t y, uint32_t seq) {
  bool odd_row = y & 1, odd_col = x & 1;
  if (odd_row && !odd_col) return (uint16_t)(x * 1023 / 639);  // R
  if (!odd_row && odd_col) return (uint16_t)(seq * 16 % 1024);  // B
  return (uint16_t)(y * 1023 / 479);                            // G
}

// Places, sizes and shifts are in 1/160 of the picture's width, whatever its size in pixels.
constexpr int kW = 160, kH = 120;
constexpr double kPi = 3.14159265358979323846;

// One number in 0..1 for a lattice point.
inline double lattice(int x, int y, uint32_t seed) {
  uint32_t h = uint32_t(x) * 0x9E3779B1u ^ uint32_t(y) * 0x85EBCA77u ^ seed * 0xC2B2AE3Du;
  h = (h ^ h >> 15) * 0x2C1B3C6Du;
  h = (h ^ h >> 12) * 0x297A2D39u;
  return double((h ^ h >> 15) & 0xFFFFFF) / 0xFFFFFF;
}

// Smooth noise with detail of about `size`, -1..1.
inline double noise(double x, double y, double size, uint32_t seed) {
  x /= size;
  y /= size;
  const int ix = int(floor(x)), iy = int(floor(y));
  double fx = x - ix, fy = y - iy;
  fx = fx * fx * (3 - 2 * fx);
  fy = fy * fy * (3 - 2 * fy);
  const double a = lattice(ix, iy, seed), b = lattice(ix + 1, iy, seed), c = lattice(ix, iy + 1, seed),
               d = lattice(ix + 1, iy + 1, seed);
  return 2 * ((a + (b - a) * fx) * (1 - fy) + (c + (d - c) * fx) * fy) - 1;
}

enum class Plane { ROOM, FLAT, SHADED, TILES, SQUARES, STRIPES };

// The scene's brightness at a point, from the middle.
inline double brightness(Plane s, double x, double y, uint32_t seed) {
  switch (s) {
    case Plane::ROOM:  // detail at every size, as rooms have
      return 120 + 45 * noise(x, y, 40, seed) + 30 * noise(x, y, 17, seed + 1) + 20 * noise(x, y, 7, seed + 2);
    case Plane::FLAT: return 90;
    case Plane::SHADED: return 90 + 0.2 * x + 0.1 * y;
    case Plane::TILES: return 120 + 50 * sin(2 * kPi * x / 16) * sin(2 * kPi * y / 16);
    case Plane::SQUARES: return (int(floor(x / 10)) + int(floor(y / 10))) & 1 ? 60 : 180;
    case Plane::STRIPES: return 120 + 45 * noise(x, 0, 12, seed) + 30 * noise(x, 0, 30, seed + 1);
  }
  return 0;
}

struct Motion {
  double dx = 0, dy = 0, deg = 0;  // degrees clockwise as seen
};

struct Look {
  Plane scene = Plane::ROOM;
  uint32_t seed = 1;
  Motion at;           // how far the scene has moved in this picture
  double gain = 1, offset = 0;
  double noise = 0;    // grey levels, rms
  uint32_t grain = 0;  // which noise
  // A thing that moves by itself: a rectangle of another texture, its middle and half size (from the
  // picture's middle) in this picture; none: half size 0.
  double thing_x = 0, thing_y = 0, thing_w = 0, thing_h = 0;
};

using Reduced = kilo::vision::Reduced;

// The picture, `width` px across (80 or 160).
inline Reduced picture(const Look& l, int width) {
  const int f = kW / width, w = width, h = kH / f, n = 3 * f;
  Reduced out = {};
  out.width = uint16_t(w);
  out.height = uint16_t(h);
  const double c = cos(l.at.deg * kPi / 180), s = sin(l.at.deg * kPi / 180);
  for (int j = 0; j < h; ++j)
    for (int i = 0; i < w; ++i) {
      double sum = 0;  // a pixel is the light over its square: points of it, a third apart
      for (int v = 0; v < n; ++v)
        for (int u = 0; u < n; ++u) {
          const double x = f * i + (u + 0.5) / 3 - kW / 2, y = f * j + (v + 0.5) / 3 - kH / 2;
          const double tx = x - l.thing_x, ty = y - l.thing_y;
          if (fabs(tx) < l.thing_w && fabs(ty) < l.thing_h) {
            sum += brightness(Plane::ROOM, tx, ty, l.seed + 1000);
            continue;
          }
          const double px = x - l.at.dx, py = y - l.at.dy;
          sum += brightness(l.scene, c * px + s * py, -s * px + c * py, l.seed);
        }
      double g = 0;  // twelve even numbers less six: near enough a bell curve of width 1
      if (l.noise > 0) {
        for (int k = 0; k < 12; ++k) g += lattice(i + 1000 * k, j, l.grain * 7919 + 17);
        g -= 6;
      }
      const double b = l.gain * sum / (n * n) + l.offset + l.noise * g;
      out.px[j * w + i] = uint8_t(b < 0 ? 0 : b > 255 ? 255 : lround(b));
    }
  return out;
}

class MadeCamera final : public kilo::camera::Camera {
 public:
  static constexpr uint16_t kWidth = kilo::camera::kWidth, kHeight = kilo::camera::kHeight;
  static constexpr int kHolds = 2;  // as the real one's (camera/frames.h)
  static constexpr uint32_t kFps = 15;

  using Paint = std::function<uint16_t(uint32_t x, uint32_t y, uint32_t seq)>;  // a raw pixel

  MadeCamera(kilo::Clock& clock, bool present, Paint paint = pattern)
      : clock_(clock), paint_(std::move(paint)), start_us_(clock.now_us()) {
    if (!present) return;  // ABSENT, no error: nothing was looked for
    found_.state = KILO_CAMERA_STATE_STARTING;
    found_.sensor = 0x5647;
    found_.format = KILO_CAMERA_FORMAT_GBRG10P;
    found_.fps = (uint8_t)kFps;
    found_.width = kWidth;
    found_.height = kHeight;
  }

  // How the sensor says it exposes: another way every kExposedFrames frames, as if the light changed (or as a test says).
  static constexpr uint32_t kExposedFrames = 30;
  std::function<kilo::camera::Exposure(uint32_t seq)> exposes = [](uint32_t seq) {
    const uint32_t k = seq / kExposedFrames;
    return kilo::camera::Exposure{(200 + 100 * (k % 5)) * 16, (uint16_t)(16 + 8 * (k % 3)), 31749};
  };

  uint32_t broken = 0;  // short frames its receiver says it had
  bool silent = false;  // a test's: it started, but sends nothing from now on
  uint32_t held = 0;    // frames held now

  const kilo_now_camera_t& found() const override { return found_; }
  void counters(kilo::camera::Counters* out) override {
    *out = kilo::camera::Counters();
    out->started_us = start_us_;
    out->short_frames = broken;
    out->seq = out->frames = seq();
    out->t_us = out->seq != 0 ? end_us(out->seq) : 0;
    out->first_us = out->seq != 0 ? end_us(1) : 0;
  }
  bool hold(uint32_t after, kilo::camera::Frame* out) override {
    uint32_t s = seq();
    int b = !busy_[0] ? 0 : 1;
    if (s == 0 || s <= after || busy_[b]) return false;
    std::vector<uint16_t>& px = pixels_[b];
    px.resize((size_t)kWidth * kHeight);
    for (uint32_t y = 0; y < kHeight; y++)
      for (uint32_t x = 0; x < kWidth; x++) px[y * kWidth + x] = paint_(x, y, s);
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
  bool exposure(uint32_t, kilo::camera::Exposure* out) override {
    *out = exposes(seq());
    return out->lines_q4 != 0;
  }
  void release(const kilo::camera::Frame& f) override {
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

  kilo::Clock& clock_;
  Paint paint_;
  uint64_t start_us_;
  kilo_now_camera_t found_ = {};
  uint32_t last_ = 0;
  std::vector<uint16_t> pixels_[kHolds];
  bool busy_[kHolds] = {};
};

}  // namespace made

#endif
