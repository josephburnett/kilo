// Working pictures of a far wall of random patches, seen by a camera that only turns and zooms, with the gyro's samples
// to go with them: the stand-in for the made scenes (made_scene.h) where a test of points and follow needs nothing
// nearer than far. The truth is exact: the wall's point behind any place of any picture.
#ifndef KILO_HOST_TESTS_TURNED_PICTURES_H
#define KILO_HOST_TESTS_TURNED_PICTURES_H
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

#include "cross/samples.h"
#include "made_pictures.h"
#include "state/view.h"
#include "vision/working.h"

namespace turned {

using kilo::vision::Working;
constexpr int kW = kilo::vision::kWorkingW, kH = kilo::vision::kWorkingH;
constexpr double kFrameUs = 1e6 / 15;

struct M3 {
  double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  M3 operator*(const M3& o) const {
    M3 r;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
    return r;
  }
};
// What he sees goes to the right by `right` degrees, down by `down`, clockwise by `cw`: the camera's axes are x right,
// y down, z ahead, and the turn is one about one axis.
inline M3 turn(double right, double down, double cw) {
  const double k = made::kPi / 180, w[3] = {-down * k, right * k, cw * k}, a = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  M3 r;
  if (a < 1e-12) return r;
  const double x = w[0] / a, y = w[1] / a, z = w[2] / a, c = std::cos(a), s = std::sin(a), t = 1 - c;
  const double m[3][3] = {{t * x * x + c, t * x * y - s * z, t * x * z + s * y},
                          {t * x * y + s * z, t * y * y + c, t * y * z - s * x},
                          {t * x * z - s * y, t * y * z + s * x, t * z * z + c}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) r.m[i][j] = m[i][j];
  return r;
}

struct View {
  M3 R;             // a direction of the wall's frame, in the camera's
  double zoom = 1;  // the wall is this many times nearer
};

// The wall's brightness at a point of it (px of the picture at zoom 1): patches of a random grey and finer ones on them,
// set askew so that their edges are along no row.
inline double wall(double x, double y, uint32_t seed) {
  const double c = 0.8660254, s = 0.5, u = c * x + s * y, v = -s * x + c * y;
  return 125 + 75 * (2 * made::lattice(int(std::floor(u / 26)), int(std::floor(v / 26)), seed) - 1) +
         30 * (2 * made::lattice(int(std::floor(u / 6.5)), int(std::floor(v / 6.5)), seed + 7) - 1);
}

struct Scene {
  const kilo::state::Body& body;
  uint32_t seed = 1;

  // The wall's point behind a place of the picture (px from its top left corner), and the other way.
  void behind(const View& v, double px, double py, double* x, double* y) const {
    const kilo::state::P3 r = kilo::state::looks_along(body, px / kW, py / kH);
    const double d[3] = {v.R.m[0][0] * r.x + v.R.m[1][0] * r.y + v.R.m[2][0] * r.z,
                         v.R.m[0][1] * r.x + v.R.m[1][1] * r.y + v.R.m[2][1] * r.z,
                         v.R.m[0][2] * r.x + v.R.m[1][2] * r.y + v.R.m[2][2] * r.z};
    const double f = kilo::state::px_per_deg(body, kW) * 180 / made::kPi / v.zoom;
    *x = f * d[0] / d[2], *y = f * d[1] / d[2];
  }
  bool seen(const View& v, double x, double y, double* px, double* py) const {
    const double f = kilo::state::px_per_deg(body, kW) * 180 / made::kPi / v.zoom, d[3] = {x / f, y / f, 1};
    kilo::state::P3 c;
    c.x = v.R.m[0][0] * d[0] + v.R.m[0][1] * d[1] + v.R.m[0][2] * d[2];
    c.y = v.R.m[1][0] * d[0] + v.R.m[1][1] * d[1] + v.R.m[1][2] * d[2];
    c.z = v.R.m[2][0] * d[0] + v.R.m[2][1] * d[1] + v.R.m[2][2] * d[2];
    double u, w;
    if (!kilo::state::seen_at(body, c, &u, &w)) return false;
    *px = u * kW, *py = w * kH;
    return true;
  }
  // Where the place (px, py) of picture `a` is in picture `b`.
  bool truth(const View& a, const View& b, double px, double py, double* qx, double* qy) const {
    double x, y;
    behind(a, px, py, &x, &y);
    return seen(b, x, y, qx, qy);
  }

  // The picture: each pixel the wall's mean over its square, over the views given (the light is gathered while he turns
  // from one to the next), with noise of `noise` grey levels rms.
  Working picture(const std::vector<View>& views, uint32_t seq, double noise = 0, double gain = 1) const {
    Working out = {};
    out.seq = seq;
    out.width = kW, out.height = kH;
    out.t_us = uint64_t(seq * kFrameUs);
    constexpr int n = 3;
    for (int j = 0; j < kH; j++)
      for (int i = 0; i < kW; i++) {
        double sum = 0;
        for (const View& v : views)
          for (int b = 0; b < n; b++)
            for (int a = 0; a < n; a++) {
              double x, y;
              behind(v, i + (a + 0.5) / n, j + (b + 0.5) / n, &x, &y);
              sum += wall(x, y, seed);
            }
        double g = 0;
        if (noise > 0) {
          for (int k = 0; k < 12; k++) g += made::lattice(i + 1000 * k, j, seq * 7919 + 17);
          g -= 6;
        }
        const double v = gain * sum / (n * n * views.size()) + noise * g;
        out.px[j * kW + i] = uint8_t(v < 0 ? 0 : v > 255 ? 255 : std::lround(v));
      }
    return out;
  }
};

// A way the camera turns: how fast what he sees goes to the right, down and clockwise (deg/s) at each moment, and from
// it the view at any millisecond and the gyro's samples, one every 10 ms. (TELEMETRY's rates: pitch nose down +, roll
// right side up +, yaw + left; his head straight ahead.)
struct Path {
  std::function<void(double t_s, double rate[3])> rates;
  std::function<double(double t_s)> zoom = [](double) { return 1.0; };
  std::vector<M3> at_ms = {M3()};
  kilo::cross::Samples samples;
  int64_t heard_us = -10000;

  View at(double t_us) {
    const size_t ms = size_t(t_us / 1000 + 0.5);
    while (at_ms.size() <= ms) {
      double r[3];
      rates((at_ms.size() - 0.5) / 1000, r);
      at_ms.push_back(turn(r[0] / 1000, r[1] / 1000, r[2] / 1000) * at_ms.back());
    }
    return {at_ms[ms], zoom(t_us / 1e6)};
  }
  View view(uint32_t seq) { return at(seq * kFrameUs); }
  // The samples the mind has heard by `t_us`.
  void hear(double t_us) {
    for (int64_t t = heard_us + 10000; t <= int64_t(t_us); t += 10000) {
      double r[3];
      rates(t / 1e6, r);
      kilo::cross::Sample x;
      x.at_us = t;
      x.tick = t / 20000;
      x.rate[0] = -r[1], x.rate[1] = r[2], x.rate[2] = r[0];
      samples.push_back(x);
      heard_us = t;
    }
  }
};

}  // namespace turned

#endif
