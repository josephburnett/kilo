// match: how two pieces of picture are held against each other, once for every stage of sight that does it
// (self_motion's blocks, follow's points): how alike they are whatever the light (cost_of), where one lies in
// the other to a fraction of a pixel (align), and where he sees past his own face (View). Whole numbers only:
// the same pictures give the same answer, bit for bit, on the Pi and on the laptop.
#ifndef KILO_MIND_VISION_MATCH_H
#define KILO_MIND_VISION_MATCH_H
#include <stdint.h>

namespace kilo {
namespace vision {

constexpr int kSubPx = 256;     // shifts and places are in 1/256 of a pixel
constexpr int kCostFull = 200;  // a cost: 0 the same, 200 nothing alike
constexpr int kAlignCols = 20;  // the widest window align() takes

inline int max_i(int a, int b) { return a > b ? a : b; }
inline int min_i(int a, int b) { return a < b ? a : b; }
inline int abs_i(int a) { return a < 0 ? -a : a; }

// Division rounded to the nearest, halves away from zero; den > 0.
inline int64_t div_round(int64_t num, int64_t den) { return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den); }

inline uint32_t isqrt(uint64_t v) {
  uint64_t r = 0, bit = uint64_t(1) << 62;
  while (bit > v) bit >>= 2;
  for (; bit; bit >>= 2) {
    if (v >= r + bit) {
      v -= r + bit;
      r = (r >> 1) + bit;
    } else {
      r >>= 1;
    }
  }
  return uint32_t(r);
}

// The cost of two windows of n pixels, from their sums (the covariance and each one's variance, x n^2):
// 1 - correlation^2, so neither brightness nor contrast counts.
inline int cost_of(int64_t cov, uint64_t va, uint64_t vb) {
  if (cov <= 0 || vb == 0) return kCostFull;
  // Each below 2^31, so the squares hold in 64 bits; then the quotient in 32 (the A7 divides those itself).
  const int top = 64 - __builtin_clzll(va | vb);
  if (top > 31) {
    const int down = (top - 30) / 2 * 2;
    va >>= down;
    vb >>= down;
    cov >>= down;
  }
  uint64_t num = uint64_t(cov) * uint64_t(cov), den = va * vb;
  if (den == 0) return kCostFull;
  const int size = 64 - __builtin_clzll(den);
  if (size > 24) {
    num >>= size - 24;
    den >>= size - 24;
  }
  const uint32_t alike = uint32_t(num) * kCostFull / uint32_t(den);
  return alike >= uint32_t(kCostFull) ? 0 : kCostFull - int(alike);
}

struct Rect {
  int x0, y0, x1, y1;  // x1, y1 not in it
  int w() const { return x1 - x0; }
  int h() const { return y1 - y0; }
};

// His face is in the picture's lower left corner, below a straight edge from its left side to its bottom.
class View {
 public:
  template <class Camera>  // the model's: [model.camera], shares of the picture
  View(const Camera& c, int w, int h)
      : w_(w), h_(h), up_(int(h * c.hidden_left_pct / 100)), along_(int(w * c.hidden_bottom_pct / 100)) {}
  // The whole rectangle is in the picture and none of it under his face: its lower left corner is not.
  bool clear(const Rect& r) const {
    return r.x0 >= 0 && r.y0 >= 0 && r.x1 <= w_ && r.y1 <= h_ && r.x0 * up_ + (h_ - r.y1) * along_ >= along_ * up_;
  }

 private:
  int w_, h_, up_, along_;  // px: the picture; how far up its left side and along its bottom his face reaches
};

// A window's texture: its gradients (twice them: right less left, below less above) and the sums of their
// products and of its levels. The window needs a pixel around it.
struct Texture {
  int32_t gxx = 0, gxy = 0, gyy = 0, sum = 0, sum2 = 0;
  // The mean squared gradient in the weakest direction, x 4 x n: a corner has it, an edge and a flat place do not.
  int64_t weakest() const {
    const int64_t apart = int64_t(gxx) - gyy;
    return (int64_t(gxx) + gyy - isqrt(uint64_t(apart * apart) + 4 * uint64_t(int64_t(gxy) * gxy))) / 2;
  }
};
inline Texture texture(const uint8_t* a, int stride, int cols, int rows, int16_t* to_x, int16_t* to_y) {
  Texture t;
  for (int y = 0; y < rows; ++y, to_x += cols, to_y += cols) {
    const uint8_t* p = a + y * stride;
    for (int x = 0; x < cols; ++x) {
      const int gx = p[x + 1] - p[x - 1], gy = p[x + stride] - p[x - stride], v = p[x];
      to_x[x] = int16_t(gx);
      to_y[x] = int16_t(gy);
      t.gxx += gx * gx;
      t.gxy += gx * gy;
      t.gyy += gy * gy;
      t.sum += v;
      t.sum2 += v * v;
    }
  }
  return t;
}

// Where window `a` (cols x rows, its texture t and gradients gx, gy) lies in picture `b`, to a fraction of a pixel, by
// its brightness gradients (Lucas-Kanade), brightness and contrast taken out at every step. b: the pixel of the second
// picture under a's first; (dx, dy), 1/256 px: where to start from that, and the answer; it may go `room` from the start,
// in at most `rounds` steps. The pixels read of b: the window at the place, and one more to the right and below.
// patch: cols x rows of working memory. cost: how unlike the two are there. False: it cannot be told.
inline bool align(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride, int cols, int rows, const Texture& t,
                  const int16_t* gx, const int16_t* gy, int16_t* patch, int rounds, int room, int* at_x, int* at_y,
                  int* cost_out) {
  const int n = cols * rows;
  const int32_t gxx = t.gxx, gxy = t.gxy, gyy = t.gyy, sum = t.sum, sum2 = t.sum2;
  const int64_t va = int64_t(sum2) * n - int64_t(sum) * sum;
  const int64_t det = int64_t(gxx) * gyy - int64_t(gxy) * gxy;
  if (va <= 0 || det <= 0) return false;
  const int start_x = *at_x, start_y = *at_y;
  int dx = start_x, dy = start_y, cost = kCostFull;
  for (int step = 0; step <= rounds; ++step) {
    // The second picture under the window at (dx, dy), 1/16 grey level.
    const int ix = dx >> 8, iy = dy >> 8, fx = dx & 255, fy = dy & 255;
    // A row of it between the columns, 1/256; then between two such rows.
    uint16_t two[2][kAlignCols];
    const auto between = [&](int y, uint16_t* row) {
      const uint8_t* p = b + y * b_stride + ix;
      for (int x = 0; x < cols; ++x) row[x] = uint16_t(p[x] * (256 - fx) + p[x + 1] * fx);
    };
    between(iy, two[0]);
    int32_t sb = 0, sab = 0;
    int64_t sbb = 0;
    int16_t* q = patch;
    for (int y = 0; y < rows; ++y, q += cols) {
      const uint8_t* pa = a + y * a_stride;
      const uint16_t* r0 = two[y & 1];
      uint16_t* r1 = two[(y + 1) & 1];
      between(y + iy + 1, r1);
      uint32_t row2 = 0;
      for (int x = 0; x < cols; ++x) {
        const int v = int((r0[x] * uint32_t(256 - fy) + r1[x] * uint32_t(fy) + 2048) >> 12);
        q[x] = int16_t(v);
        sb += v;
        row2 += uint32_t(v * v);
        sab += v * pa[x];
      }
      sbb += row2;
    }
    const int64_t vb = sbb * n - int64_t(sb) * sb;
    if (vb < 256) return false;
    cost = cost_of(int64_t(sab) * n - int64_t(sum) * sb, uint64_t(va), uint64_t(vb));
    if (step == rounds) break;
    // Contrast: the first picture's over the second's, 1/4096 (vb is x 256: 16 squared).
    const int gain = int(isqrt((uint64_t(va) << 24) / uint64_t(vb / 256)));
    if (gain < 1024 || gain > 16384) return false;
    const int mean_a = (16 * sum + n / 2) / n, mean_b = (sb + n / 2) / n;
    int64_t ex = 0, ey = 0;
    q = patch;
    const int16_t *px = gx, *py = gy;
    for (int y = 0; y < rows; ++y, q += cols, px += cols, py += cols) {
      const uint8_t* pa = a + y * a_stride;
      int32_t rx = 0, ry = 0;
      for (int x = 0; x < cols; ++x) {
        const int e = (((q[x] - mean_b) * gain) >> 12) - (16 * pa[x] - mean_a);
        rx += px[x] * e;
        ry += py[x] * e;
      }
      ex += rx;
      ey += ry;
    }
    // Newton's step: twice the gradient, 1/16 grey: x 2 / 16 x 256.
    const int mx = int(div_round(-32 * (gyy * ex - gxy * ey), det));
    const int my = int(div_round(-32 * (gxx * ey - gxy * ex), det));
    if (mx == 0 && my == 0) break;
    dx += max_i(-kSubPx, min_i(kSubPx, mx));
    dy += max_i(-kSubPx, min_i(kSubPx, my));
    if (abs_i(dx - start_x) > room || abs_i(dy - start_y) > room) return false;
    if (abs_i(mx) + abs_i(my) <= 8) step = rounds - 1;  // under 1/32 px: only the match there
  }
  *at_x = dx;
  *at_y = dy;
  *cost_out = cost;
  return true;
}

}  // namespace vision
}  // namespace kilo

#endif
