#include "vision/points.h"
#include "cross/checks.h"
#include "state/kilo.h"
#include "state/view.h"
#include "util/dmath.h"
#include "vision/follow.h"
#include "vision/match.h"

namespace kilo {
namespace vision {
namespace {

// The patch a score is of sizes the memory, so it is the compiled model's.
constexpr int kSide = int(Numbers<float>().model.points.patch_px), kHalf = kSide / 2;
static_assert(kSide % 2 == 1, "a patch has a middle pixel");
constexpr int kCellMost = PointsWork::kCellMost, kWide = PointsWork::kWide, kAsked = PointsWork::kAsked;
static_assert(kPointEdge >= kHalf + 3, "the score of a place and of the places around it stays in the picture");
static_assert(kWide >= kCellMost + 2 + 2 * kHalf && kAsked == kCellMost + 2, "a cell, a place around it, and their patches");

struct Settings {
  int cell_px, cells_most, blur_16;
  template <class P>
  explicit Settings(const P& p) : cell_px(int(p.cell_px)), cells_most(int(p.cells_most)), blur_16(int(16 * p.blur_px)) {}
};

// The gradient matrix's three sums over the patch about each place of a rectangle (x0, y0, cols x rows, at most kAsked
// a side): what match.h Texture has of one patch (the gradients twice over, so the weakest is x 4 x the patch's pixels),
// for every place at once.
void sums(const Working& p, int x0, int y0, int cols, int rows, PointsWork& k) {
  const int wide = cols + 2 * kHalf, high = rows + 2 * kHalf, stride = p.width;
  // each pixel's three products
  for (int y = 0; y < high; ++y) {
    const uint8_t* q = p.px + (y0 - kHalf + y) * stride + x0 - kHalf;
    int32_t *xx = k.product[0] + y * kWide, *xy = k.product[1] + y * kWide, *yy = k.product[2] + y * kWide;
    for (int x = 0; x < wide; ++x) {
      const int gx = q[x + 1] - q[x - 1], gy = q[x + stride] - q[x - stride];
      xx[x] = gx * gx, xy[x] = gx * gy, yy[x] = gy * gy;
    }
  }
  for (int c = 0; c < 3; ++c) {
    // down the columns: the sum of kSide rows, a row at a time
    int32_t column[kWide] = {};
    const int32_t* from = k.product[c];
    for (int y = 0; y < kSide - 1; ++y)
      for (int x = 0; x < wide; ++x) column[x] += from[y * kWide + x];
    for (int y = 0; y < rows; ++y) {
      const int32_t *in = from + (y + kSide - 1) * kWide, *gone = from + (y - 1) * kWide;
      for (int x = 0; x < wide; ++x) column[x] += in[x];
      if (y > 0)
        for (int x = 0; x < wide; ++x) column[x] -= gone[x];
      // along the row: the sum of kSide columns
      int32_t* to = k.sum[c] + y * kAsked;
      int32_t s = 0;
      for (int x = 0; x < kSide; ++x) s += column[x];
      to[0] = s;
      for (int x = 1; x < cols; ++x) to[x] = s += column[x + kSide - 1] - column[x - 1];
    }
  }
}

inline int32_t weakest(const PointsWork& k, int at) {
  Texture t;
  t.gxx = k.sum[0][at], t.gxy = k.sum[1][at], t.gyy = k.sum[2][at];
  const int64_t w = t.weakest();
  return int32_t(w < 0 ? 0 : w);
}
// The weakest is more than `than`: without the root.
inline bool weaker_than(const PointsWork& k, int at, int32_t than) {
  const int64_t a = int64_t(k.sum[0][at]) - than, c = int64_t(k.sum[2][at]) - than, b = k.sum[1][at];
  return a > 0 && c > 0 && a * c > b * b;
}

// The top of a curve through three values a step apart, from the middle one, 1/16 of a step; within half a step.
inline int top(int32_t before, int32_t at, int32_t after) {
  const int64_t bend = int64_t(before) - 2 * int64_t(at) + after;
  if (bend >= 0) return 0;
  const int64_t off = div_round((int64_t(before) - after) * (kPlace / 2), bend);
  return int(off < -kPlace / 2 ? -kPlace / 2 : off > kPlace / 2 ? kPlace / 2 : off);
}

}  // namespace

double smeared_px(const state::Body& body, const double way[3]) {
  const double corner = d_sqrt(double(kWorkingW) * kWorkingW + double(kWorkingH) * kWorkingH) / 2 * (3.14159265358979323846 / 180);
  return d_sqrt(way[0] * way[0] + way[1] * way[1]) * state::px_per_deg(body, kWorkingW) + d_fabs(way[2]) * corner;
}

double corner_least(const state::Body& body, const Light& light) {
  const auto& p = body.numbers.model.points;
  const double spread = d_max(double(light.bright) - light.dark, 0) / p.corner_spread, noise = light.noise_held_q4 / 16.0;
  // (noise alone: each gradient is two pixels' difference, so its square is twice the noise's, and the score a quarter of that)
  return d_max(p.corner_min * d_min(spread * spread, 1), p.corner_noise * noise * noise / 2);
}

bool too_dark(const state::Body& body, const Light& light) {
  return double(light.bright) - light.dark < body.numbers.model.points.dark_spread * light.noise_held_q4 / 16.0;
}

void points(const state::Body& body, const Working& picture, const Followed& before, const cross::Samples& raw,
            const state::Sent& sent, const Light& light, PointsWork& work, Points* out) {
  const Settings set(body.numbers.model.points);
  const int w = picture.width, h = picture.height;
  out->seq = picture.seq;
  out->t_us = picture.t_us;
  out->say = TracksSay::NO_PICTURE;
  out->n = 0;
  out->level = 0;
  out->blur = 0xFFFF;
  if (w != kWorkingW || h != kWorkingH) return;

  if (!light.any || light.seq != picture.seq) return;
  out->level = light.level;
  // Smeared: how far the picture turned while the sensor gathered light for it (the gyro and the head, as follow has the
  // turn from one picture to the next).
  const camera::Exposure& exposure = light.exposed;
  double way[3], from_us, to_us;
  gathered_over(body, picture.t_us, exposure, &from_us, &to_us);
  if (exposure.lines_q4 != 0 && cross::picture_turned(body, raw, sent, from_us, to_us, body.numbers.model.follow.hold_ms * 1000.0, way))
    out->blur = uint16_t(d_min(smeared_px(body, way) * kPlace + 0.5, 0xFFFE));
  if (too_dark(body, light)) {
    out->say = TracksSay::DARK;
    return;
  }
  if (out->blur != 0xFFFF && out->blur > set.blur_16) {
    out->say = TracksSay::BLURRED;
    return;
  }
  out->say = TracksSay::OK;

  const View view(body.numbers.model.camera, w, h);
  const int cols = (w + set.cell_px - 1) / set.cell_px, rows = (h + set.cell_px - 1) / set.cell_px, cells = cols * rows;
  if (set.cell_px <= 0 || set.cell_px > kCellMost || cells > PointsWork::kCells) return;
  // The cells that have a track: a point is not asked for there.
  bool* taken = work.taken;
  for (int i = 0; i < cells; ++i) taken[i] = false;
  for (int i = 0; i < before.n; ++i) {
    const int cx = (before.kept[i].x >> 8) / set.cell_px, cy = (before.kept[i].y >> 8) / set.cell_px;
    if (cx >= 0 && cy >= 0 && cx < cols && cy < rows) taken[cy * cols + cx] = true;
  }
  // The score is x 4 x the patch's pixels, the bound in 1/16: the same thing when the score is at least this.
  const int32_t least = int32_t(int64_t(16 * corner_least(body, light)) * (kSide * kSide) / 4);
  // So many of the others a picture, from where the picture before left off: each cell has its turn.
  int n = 0;
  const int first = int((uint64_t)picture.seq * (uint32_t)set.cells_most % (uint32_t)cells);
  for (int i = 0, asked = 0; i < cells && asked < set.cells_most; ++i) {
    const int cell = (first + i) % cells;
    if (taken[cell]) continue;
    // the cell's places, those a point may be at
    const int x0 = max_i(cell % cols * set.cell_px, kPointEdge), y0 = max_i(cell / cols * set.cell_px, kPointEdge);
    const int x1 = min_i((cell % cols + 1) * set.cell_px, w - kPointEdge), y1 = min_i((cell / cols + 1) * set.cell_px, h - kPointEdge);
    if (x1 <= x0 || y1 <= y0 || !view.clear({x1 - 1 - kPointEdge, y0 - kPointEdge, x1 + kPointEdge, y0 + kPointEdge + 1})) continue;
    ++asked;
    // ... and one more around, for the places beside the best
    const int across = x1 - x0 + 2, down = y1 - y0 + 2;
    sums(picture, x0 - 1, y0 - 1, across, down, work);
    int32_t best = least - 1;
    int at = -1;
    for (int y = 1; y < down - 1; ++y)
      for (int x = 1; x < across - 1; ++x)
        if (weaker_than(work, y * kAsked + x, best)) best = weakest(work, at = y * kAsked + x);
    if (at < 0) continue;
    int32_t s[3][3];
    bool top_of_all = true;
    for (int v = -1; v <= 1; ++v)
      for (int u = -1; u <= 1; ++u) top_of_all = (s[v + 1][u + 1] = weakest(work, at + v * kAsked + u)) <= best && top_of_all;
    if (!top_of_all) continue;  // the top is in the next cell: that cell's, or its track's
    const int x = x0 - 1 + at % kAsked, y = y0 - 1 + at / kAsked;
    if (!view.clear({x - kPointEdge, y - kPointEdge, x + kPointEdge + 1, y + kPointEdge + 1})) continue;
    Point p;
    p.x = uint16_t(x * kPlace + kPlace / 2 + top(s[1][0], s[1][1], s[1][2]));
    p.y = uint16_t(y * kPlace + kPlace / 2 + top(s[0][1], s[1][1], s[2][1]));
    const int64_t score = int64_t(best) * 4 / (kSide * kSide);
    p.score = uint16_t(score > 65535 ? 65535 : score);
    // Kept in order, the strongest first; the weakest goes when there is one too many.
    if (n == int(Tracks::kMost) && p.score <= out->of[n - 1].score) continue;
    int to = n < int(Tracks::kMost) ? n++ : n - 1;
    for (; to > 0 && out->of[to - 1].score < p.score; --to) out->of[to] = out->of[to - 1];
    out->of[to] = p;
  }
  out->n = uint8_t(n);
}

}  // namespace vision
}  // namespace kilo
