// Pictures made of numbers, for the tests of what is worked out from the camera (test_self_motion.cpp,
// bench_self_motion.cpp): a scene that has a brightness at every point of a plane, looked at with a known
// shift and turn, with noise, a change of light, and things that move by themselves. No picture from Kilo's
// camera is in the repository.
#ifndef KILO_HOST_TESTS_MADE_PICTURES_H
#define KILO_HOST_TESTS_MADE_PICTURES_H
#include <math.h>
#include <stdint.h>

#include <vector>

namespace made {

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

enum class Scene { ROOM, FLAT, SHADED, TILES, SQUARES, STRIPES };

// The scene's brightness at a point, from the middle.
inline double brightness(Scene s, double x, double y, uint32_t seed) {
  switch (s) {
    case Scene::ROOM:  // detail at every size, as rooms have
      return 120 + 45 * noise(x, y, 40, seed) + 30 * noise(x, y, 17, seed + 1) + 20 * noise(x, y, 7, seed + 2);
    case Scene::FLAT: return 90;
    case Scene::SHADED: return 90 + 0.2 * x + 0.1 * y;
    case Scene::TILES: return 120 + 50 * sin(2 * kPi * x / 16) * sin(2 * kPi * y / 16);
    case Scene::SQUARES: return (int(floor(x / 10)) + int(floor(y / 10))) & 1 ? 60 : 180;
    case Scene::STRIPES: return 120 + 45 * noise(x, 0, 12, seed) + 30 * noise(x, 0, 30, seed + 1);
  }
  return 0;
}

struct Motion {
  double dx = 0, dy = 0, deg = 0;  // degrees clockwise as seen
};

struct Look {
  Scene scene = Scene::ROOM;
  uint32_t seed = 1;
  Motion at;           // how far the scene has moved in this picture
  double gain = 1, offset = 0;
  double noise = 0;    // grey levels, rms
  uint32_t grain = 0;  // which noise
  // A thing that moves by itself: a rectangle of another texture, its middle and half size (from the
  // picture's middle) in this picture; none: half size 0.
  double thing_x = 0, thing_y = 0, thing_w = 0, thing_h = 0;
};

using Pixels = std::vector<uint8_t>;

// The picture, `width` px across (80 or 160).
inline Pixels picture(const Look& l, int width) {
  const int f = kW / width, w = width, h = kH / f, n = 3 * f;
  Pixels out(size_t(w * h));
  const double c = cos(l.at.deg * kPi / 180), s = sin(l.at.deg * kPi / 180);
  for (int j = 0; j < h; ++j)
    for (int i = 0; i < w; ++i) {
      double sum = 0;  // a pixel is the light over its square: points of it, a third apart
      for (int v = 0; v < n; ++v)
        for (int u = 0; u < n; ++u) {
          const double x = f * i + (u + 0.5) / 3 - kW / 2, y = f * j + (v + 0.5) / 3 - kH / 2;
          const double tx = x - l.thing_x, ty = y - l.thing_y;
          if (fabs(tx) < l.thing_w && fabs(ty) < l.thing_h) {
            sum += brightness(Scene::ROOM, tx, ty, l.seed + 1000);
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
      out[size_t(j * w + i)] = uint8_t(b < 0 ? 0 : b > 255 ? 255 : lround(b));
    }
  return out;
}

}  // namespace made

#endif
