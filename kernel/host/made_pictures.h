// Pictures made of numbers, in the place of the camera's: no picture from Kilo's camera is in the repository.
//
//   pattern()       a raw frame's test pattern: red grows from left to right, green from top to bottom, blue with
//                   the seq (16 steps of 1023 a frame, round and round), so a picture shows at once whether the
//                   colours, the rows or the frames are mixed up (tools/tests/test_camera.py has the same)
//   picture()       a reduced picture of a scene that has a brightness at every point of a plane, looked at with a
//                   known shift and turn, with noise, a change of light, and a thing that moves by itself
//   MadeCamera      the ribbon camera's stand-in (mind/camera/camera.h): frames of the pattern (kilo-mind-host --camera), or
//                   of what a test paints, and the sensor's registers (mind/camera/sensor.h). As made, 15 frames a second
//                   of the clock it is given, its registers read only (`takes` false): what its pictures are does not go
//                   by them, and the mind leaves it to its own automatics. With `takes` its registers are written as the
//                   real sensor's, a write is in force `delay` frames later, and a frame lasts as long as its lines say:
//                   whoever paints asks made(seq) how each frame is to be exposed
#ifndef KILO_HOST_MADE_PICTURES_H
#define KILO_HOST_MADE_PICTURES_H
#include <math.h>
#include <stdint.h>

#include <functional>
#include <vector>

#include "camera/camera.h"
#include "camera/sensor.h"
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
  static constexpr uint16_t kLineNs = 29397, kFrameLines = 2099;  // the real sensor's, as the model has them
  static constexpr uint16_t kOwnLines = 2268;  // the frame's length its registers say while they are read only: kFps frames a second of such lines
  using Exposure = kilo::camera::Exposure;

  using Paint = std::function<uint16_t(uint32_t x, uint32_t y, uint32_t seq)>;  // a raw pixel

  MadeCamera(kilo::Clock& clock, bool present, Paint paint = pattern)
      : clock_(clock), paint_(std::move(paint)), start_us_(clock.now_us()) {
    registers_.lines_q4 = 502 * 16, registers_.gain_q4 = 32, registers_.frame_lines = kFrameLines, registers_.line_ns = kLineNs;
    if (!present) return;  // ABSENT, no error: nothing was looked for
    found_.state = KILO_CAMERA_STATE_STARTING;
    found_.sensor = 0x5647;
    found_.format = KILO_CAMERA_FORMAT_GBRG10P;
    found_.fps = (uint8_t)kFps;
    found_.width = kWidth;
    found_.height = kHeight;
  }

  // ---- the sensor's control ----
  bool takes = false;      // its registers take writes, and its frames go by them
  bool answers = true;     // false: its control bus is silent
  bool garbles = false;    // a write lands as another value: a register that is not what the mind takes it for
  uint32_t delay = 2;      // frames from a write to the first frame made so
  uint32_t bus_us = 110;   // what one register read or written takes
  uint32_t writes = 0;     // register writes taken so far
  // Its own automatics: how they have it exposed at a frame (the registers while nobody has set them by hand); null: as it
  // stands. As made: another way every kOwnFrames frames, as if the light changed.
  static constexpr uint32_t kOwnFrames = 30;
  std::function<Exposure(uint32_t seq)> own = [](uint32_t seq) {
    const uint32_t k = seq / kOwnFrames;
    Exposure e;
    e.lines_q4 = (200 + 100 * (k % 5)) * 16, e.gain_q4 = (uint16_t)(16 + 8 * (k % 3));
    return e;
  };
  // How frame `seq` is, or will be, exposed (with `takes`: the registers as they stood `delay` frames before it began).
  Exposure made(uint32_t seq) {
    seq_now();
    if (!takes) return registers();
    return seq <= ends_.size() && seq >= 1 ? made_[seq - 1] : pipe_.empty() ? registers_ : pipe_.front();
  }
  uint64_t end_us(uint32_t s) {
    seq_now();
    if (!takes) return start_us_ + ((uint64_t)s * 1000000u + kFps - 1) / kFps;
    return s >= 1 && s <= ends_.size() ? ends_[s - 1] : 0;
  }

  uint32_t broken = 0;  // short frames its receiver says it had
  bool silent = false;  // a test's: it started, but sends nothing from now on
  uint32_t held = 0;    // frames held now

  const kilo_now_camera_t& found() const override { return found_; }
  void counters(kilo::camera::Counters* out) override {
    *out = kilo::camera::Counters();
    out->started_us = start_us_;
    out->short_frames = broken;
    out->seq = out->frames = seq_now();
    out->t_us = out->seq != 0 ? end_us(out->seq) : 0;
    out->first_us = out->seq != 0 ? end_us(1) : 0;
  }
  bool hold(uint32_t after, kilo::camera::Frame* out) override {
    uint32_t s = seq_now();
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
  void release(const kilo::camera::Frame& f) override {
    held--;
    busy_[f.buffer] = false;
  }
  bool reg_read(uint16_t reg, uint8_t* value, uint32_t* left_us) override {
    uint8_t* at = bus(reg, left_us);
    if (at == nullptr) return false;
    *value = *at;
    return true;
  }
  bool reg_write(uint16_t reg, uint8_t value, uint32_t* left_us) override {
    uint8_t* at = bus(reg, left_us);
    if (at == nullptr || !takes) return false;
    *at = garbles && reg != kilo::camera::sensor::kOwn ? (uint8_t)(value ^ 0x10) : value;
    writes++;
    unpack();
    return true;
  }

 private:
  // The registers as bytes, the way camera/sensor.h reads them: of the automatics' choice while they have it.
  Exposure registers() {
    if (!takes) registers_.frame_lines = kOwnLines;
    if (own && registers_.by_hand == 0) {
      const Exposure e = own(last_);
      registers_.lines_q4 = e.lines_q4, registers_.gain_q4 = e.gain_q4;
    }
    return registers_;
  }
  uint8_t* bus(uint16_t reg, uint32_t* left_us) {
    namespace sensor = kilo::camera::sensor;
    seq_now();
    if (*left_us < bus_us || !answers) {
      *left_us = 0;
      return nullptr;
    }
    *left_us -= bus_us;
    const Exposure e = registers();
    if (e.lines_q4 == 0) return nullptr;  // (a test's: it does not answer)
    const uint8_t now[8] = {uint8_t(e.lines_q4 >> 16), uint8_t(e.lines_q4 >> 8), uint8_t(e.lines_q4), e.by_hand,
                            uint8_t(e.gain_q4 >> 8), uint8_t(e.gain_q4), uint8_t(e.frame_lines >> 8), uint8_t(e.frame_lines)};
    for (int i = 0; i < 8; i++) bytes_[i] = now[i];
    if (reg >= sensor::kExposure && reg <= sensor::kOwn) return &bytes_[reg - sensor::kExposure];
    if (reg >= sensor::kGain && reg < sensor::kGain + 2) return &bytes_[4 + reg - sensor::kGain];
    if (reg >= sensor::kFrameLines && reg < sensor::kFrameLines + 2) return &bytes_[6 + reg - sensor::kFrameLines];
    return nullptr;
  }
  void unpack() {
    registers_.lines_q4 = (uint32_t)bytes_[0] << 16 | (uint32_t)bytes_[1] << 8 | bytes_[2];
    registers_.by_hand = bytes_[3] & 3;
    registers_.gain_q4 = (uint16_t)(bytes_[4] << 8 | bytes_[5]);
    registers_.frame_lines = (uint16_t)(bytes_[6] << 8 | bytes_[7]);
  }
  // The newest whole frame. With `takes`: each frame as long as the lines it was made with, the registers taken at each
  // frame's end for the frame `delay` later.
  uint32_t seq_now() {
    if (found_.state != KILO_CAMERA_STATE_STARTING) return 0;
    if (silent) return last_;
    const uint64_t now = clock_.now_us();
    if (!takes) return last_ = (uint32_t)((now - start_us_) * kFps / 1000000u);
    for (;;) {
      while (pipe_.size() < (delay != 0 ? delay : 1)) pipe_.push_back(registers_);
      const Exposure e = pipe_.front();
      const uint64_t end = (ends_.empty() ? start_us_ : ends_.back()) + (uint64_t)e.frame_lines * kLineNs / 1000u;
      if (end > now) break;
      ends_.push_back(end);
      made_.push_back(e);
      pipe_.erase(pipe_.begin());
      pipe_.push_back(registers_);
    }
    return last_ = (uint32_t)ends_.size();
  }

  kilo::Clock& clock_;
  Paint paint_;
  uint64_t start_us_;
  kilo_now_camera_t found_ = {};
  uint32_t last_ = 0;
  Exposure registers_;
  uint8_t bytes_[8] = {};
  std::vector<uint64_t> ends_;
  std::vector<Exposure> made_, pipe_;  // of each frame so far; of the frame under way and those after it, `delay` in all
  std::vector<uint16_t> pixels_[kHolds];
  bool busy_[kHolds] = {};
};

}  // namespace made

#endif
