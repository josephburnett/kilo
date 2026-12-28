#include "vision/self_motion.h"
#include "state/kilo.h"

namespace kilo {
namespace vision {
namespace {

using Work = SelfMotionWork;

// The model's numbers for this stage (spec [model.camera_motion]) in the whole numbers it works in.
struct Settings {
  int search_deg, search_turns, contrast_min, texture_min_16, match_pct;
  int agree_width_e5;  // 1/100000 of the width
  int blocks[2], fit_pct[2], margin_pct[2], agree_pct[2], lead_pct[2];
  template <class Motion>
  explicit Settings(const Motion& m)
      : search_deg(int(m.search_deg)), search_turns(int(m.search_turns)), contrast_min(int(m.contrast_min)),
        texture_min_16(int(16 * m.texture_min)), match_pct(int(m.match_pct)),
        agree_width_e5(int(1000 * m.agree_width_pct + (decltype(m.agree_width_pct))0.5)) {
    for (int i = 0; i < 2; ++i) {
      blocks[i] = int(m.blocks[i]);
      fit_pct[i] = int(m.fit_pct[i]);
      margin_pct[i] = int(m.margin_pct[i]);
      agree_pct[i] = int(m.agree_pct[i]);
      lead_pct[i] = int(m.lead_pct[i]);
    }
  }
};

constexpr int kReach = Work::kReach;
constexpr int kSide = Work::kSide;
constexpr int kRivalApart = 2;   // small-picture pixels: a shift this far from the best is another one, not its slope
constexpr int kCostFull = 200;   // a cost: 0 the same, 200 nothing alike
constexpr int kCostCap = 100;    // the search cuts each block's cost off here
constexpr int kRefine = 2;       // the search around the first answer, middle-picture pixels each way
constexpr int kGroupMin = 3;     // any two blocks can agree on a motion: from three on it says something
constexpr int kProposals = 300;  // about so many pairs of blocks propose a motion, spread evenly over all pairs
constexpr int kAlignSteps = 6;
constexpr int kDegQ16 = 1144;    // a degree in radians, 1/65536

static_assert(kSmallW % kCols == 0 && kSmallH % kRows == 0, "a block is whole pixels of the small picture");
static_assert(kCostCap * 2 == kCostFull, "the search skips the division from half the full cost");
static_assert(kSmallW * kSmallH <= 25 * kBlocks, "a small block's sums fit 32 bits");
static_assert(kBlocks <= 255, "block counts are bytes");

struct Rect {
  int x0, y0, x1, y1;  // x1, y1 not in it
  int w() const { return x1 - x0; }
  int h() const { return y1 - y0; }
};

int max_i(int a, int b) { return a > b ? a : b; }
int min_i(int a, int b) { return a < b ? a : b; }
int abs_i(int a) { return a < 0 ? -a : a; }

// Division rounded to the nearest, halves away from zero; den > 0.
int64_t div_round(int64_t num, int64_t den) { return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den); }

uint32_t isqrt(uint64_t v) {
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

// 0 at range[0] or below, 100 at range[1] or above.
int score(int v, const int range[2]) {
  if (v <= range[0]) return 0;
  if (v >= range[1]) return 100;
  return max_i(1, (v - range[0]) * 100 / (range[1] - range[0]));
}

// The cost of two windows of n pixels, from their sums (and an's variance x n^2): 1 - correlation^2.
int cost_of(int64_t cov, uint64_t va, uint64_t vb) {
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

struct Sums {
  uint32_t s = 0, ss = 0;
};

// Window sums at 10 bits a pixel; a window is at most a middle-picture block (its pixels' squares fit 32 bits).
Sums sums(const uint16_t* a, int w, const Rect& r) {
  Sums t;
  for (int y = r.y0; y < r.y1; ++y)
    for (int x = r.x0; x < r.x1; ++x) {
      const uint32_t v = a[y * w + x];
      t.s += v;
      t.ss += v * v;
    }
  return t;
}

uint64_t spread_of(const Sums& t, int n) { return uint64_t(t.ss) * uint32_t(n) - uint64_t(t.s) * t.s; }

int window_cost(const uint16_t* a, const uint16_t* b, int w, const Rect& r, int dx, int dy, const Sums& sa) {
  const int n = r.w() * r.h(), cols = r.w();
  uint32_t sb = 0, sbb = 0, sab = 0;
  for (int y = r.y0; y < r.y1; ++y) {
    const uint16_t* pa = a + y * w + r.x0;
    const uint16_t* pb = b + (y + dy) * w + r.x0 + dx;
    for (int x = 0; x < cols; ++x) {
      const uint32_t v = pb[x];
      sb += v;
      sbb += v * v;
      sab += v * pa[x];
    }
  }
  return cost_of(int64_t(sab) * n - int64_t(sa.s) * int64_t(sb), spread_of(sa, n), spread_of({sb, sbb}, n));
}

// ---- the middle and the small picture, at 10 bits ---------------------------------------------------------
void shrink(const Reduced& p, int scale, uint16_t* mid, uint16_t* small) {
  for (int y = 0; y < kMidH; ++y) {
    const uint8_t* r0 = p.px + scale * y * p.width;
    uint16_t* to = mid + y * kMidW;
    if (scale == 1) {
      for (int x = 0; x < kMidW; ++x) to[x] = uint16_t(4 * r0[x]);
      continue;
    }
    const uint8_t* r1 = r0 + p.width;
    for (int x = 0; x < kMidW; ++x) to[x] = uint16_t(r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]);
  }
  for (int y = 0; y < kSmallH; ++y) {
    const uint16_t* r0 = mid + 2 * y * kMidW;
    const uint16_t* r1 = r0 + kMidW;
    for (int x = 0; x < kSmallW; ++x)
      small[y * kSmallW + x] = uint16_t((r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1] + 2) >> 2);
  }
}

// ---- where he sees past himself ---------------------------------------------------------------------------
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

// ---- 1. the search ----------------------------------------------------------------------------------------
struct Guess {
  int dx = 0, dy = 0;  // px
  int turn_q16 = 0;    // radians, 1/65536
  int cost = kCostCap * 256;
  int rival = kCostCap * 256;
  bool found = false;
  // Each block's own best place, small-picture pixels; own_cost at the cap: it has none.
  int8_t own_dx[kBlocks] = {}, own_dy[kBlocks] = {};
  uint8_t own_cost[kBlocks];
  Guess() {
    for (uint8_t& c : own_cost) c = kCostCap;
  }
};

// Where a turn takes a point (px), beyond the shift; small angles, for the search only.
int turned_x(int turn_q16, int y) { return int(div_round(-int64_t(turn_q16) * y, 65536)); }
int turned_y(int turn_q16, int x) { return int(div_round(int64_t(turn_q16) * x, 65536)); }

Guess search(const Settings& set, Work& k, int scale, const View& view) {
  constexpr int bw = kSmallW / kCols, bh = kSmallH / kRows, n = bw * bh;
  const int f = 2 * scale, w = f * kSmallW, h = f * kSmallH;  // px in a small one's side; the picture
  // sum over the block of (level - mean)^2, x n, at 10 bits: contrast_min^2 x 16 x n^2
  const uint64_t least = uint64_t(16 * set.contrast_min * set.contrast_min) * (n * n);
  Guess g;
  // Of every place a block can go to in the second picture: its sum and variance, once for all blocks.
  constexpr int kAcross = kSmallW - bw + 1, kDown = kSmallH - bh + 1;
  for (int y = 0; y < kDown; ++y)
    for (int x = 0; x < kAcross; ++x) {
      Work::Place& p = k.place[y * kSmallW + x];
      p.clear = view.clear({f * x, f * y, f * (x + bw), f * (y + bh)});
      if (!p.clear) continue;
      const Sums t = sums(k.small[1], kSmallW, {x, y, x + bw, y + bh});
      p.sum = t.s;
      p.var = uint32_t(spread_of(t, n));
    }
  int voter[kBlocks], voters = 0;
  for (int b = 0; b < kBlocks; ++b) {
    const int x0 = b % kCols * bw, y0 = b / kCols * bh;
    const Rect r{x0, y0, x0 + bw, y0 + bh};
    if (!view.clear({f * r.x0, f * r.y0, f * r.x1, f * r.y1})) continue;
    const Sums sa = sums(k.small[0], kSmallW, r);
    const uint32_t va = uint32_t(spread_of(sa, n));
    if (va < least) continue;
    voter[voters++] = b;
    uint8_t* c = k.cost[b];
    for (int dy = -kReach; dy <= kReach; ++dy)
      for (int dx = -kReach; dx <= kReach; ++dx, ++c) {
        const int x = x0 + dx, y = y0 + dy;
        const bool inside = x >= 0 && y >= 0 && x < kAcross && y < kDown;
        *c = Work::kNowhere;
        if (!inside || !k.place[y * kSmallW + x].clear) continue;
        const Work::Place& p = k.place[y * kSmallW + x];
        uint32_t sab = 0;
        for (int v = 0; v < bh; ++v) {
          const uint16_t* pa = k.small[0] + (y0 + v) * kSmallW + x0;
          const uint16_t* pb = k.small[1] + (y + v) * kSmallW + x;
          for (int u = 0; u < bw; ++u) sab += uint32_t(pa[u]) * pb[u];
        }
        // At 10 bits and 25 pixels all of these are below 2^31.
        const int32_t cov = int32_t(sab * n) - int32_t(sa.s * p.sum);
        // Past the cap (correlation^2 below a half) no division is needed.
        *c = cov <= 0 || 2 * int64_t(cov) * cov <= int64_t(uint64_t(va) * p.var) ? uint8_t(kCostCap)
                                                                               : uint8_t(cost_of(cov, va, p.var));
        if (*c < g.own_cost[b]) {
          g.own_cost[b] = *c;
          g.own_dx[b] = int8_t(dx);
          g.own_dy[b] = int8_t(dy);
        }
      }
  }
  if (voters < set.blocks[0]) return g;

  // The best turn of every shift, then the best shift, then the best one that is not beside it.
  uint16_t best[kSide * kSide];
  int8_t best_turn[kSide * kSide];
  for (int i = 0; i < kSide * kSide; ++i) best[i] = 0xFFFF;
  const int turn_step = set.search_deg * kDegQ16 / max_i(set.search_turns, 1);
  for (int t = -set.search_turns; t <= set.search_turns; ++t) {
    const int turn = t * turn_step;
    int ox[kBlocks], oy[kBlocks];  // each voter's own part of the motion, small-picture pixels
    for (int i = 0; i < voters; ++i) {
      const int cx = f * bw * (voter[i] % kCols) + scale * bw - w / 2;
      const int cy = f * bh * (voter[i] / kCols) + scale * bh - h / 2;
      ox[i] = int(div_round(turned_x(turn, cy), f));
      oy[i] = int(div_round(turned_y(turn, cx), f));
    }
    // Each voter's table of costs laid over the shifts, moved by its own part.
    uint16_t sum[kSide * kSide] = {}, seen[kSide * kSide] = {};
    for (int i = 0; i < voters; ++i) {
      const int x0 = max_i(0, -ox[i]), x1 = min_i(kSide, kSide - ox[i]);
      const int y0 = max_i(0, -oy[i]), y1 = min_i(kSide, kSide - oy[i]);
      for (int y = y0; y < y1; ++y) {
        const uint8_t* c = k.cost[voter[i]] + (y + oy[i]) * kSide + ox[i];
        uint16_t* to = sum + y * kSide;
        uint16_t* count = seen + y * kSide;
        for (int x = x0; x < x1; ++x) {
          const bool there = c[x] != Work::kNowhere;
          to[x] = uint16_t(to[x] + (there ? c[x] : 0));
          count[x] = uint16_t(count[x] + there);
        }
      }
    }
    for (int i = 0; i < kSide * kSide; ++i) {
      if (3 * seen[i] < voters || seen[i] < set.blocks[0]) continue;
      const uint16_t mean = uint16_t(sum[i] * 256 / seen[i]);
      if (mean < best[i]) {
        best[i] = mean;
        best_turn[i] = int8_t(t);
      }
    }
  }
  int at = -1;
  for (int i = 0; i < kSide * kSide; ++i)
    if (best[i] < g.cost) {
      g.cost = best[i];
      at = i;
    }
  if (at < 0) return g;
  g.found = true;
  const int sx = at % kSide, sy = at / kSide;
  g.dx = f * (sx - kReach);
  g.dy = f * (sy - kReach);
  g.turn_q16 = best_turn[at] * turn_step;
  for (int i = 0; i < kSide * kSide; ++i)
    if (max_i(abs_i(i % kSide - sx), abs_i(i / kSide - sy)) >= kRivalApart && best[i] < g.rival) g.rival = best[i];
  return g;
}

// ---- 2. one block's displacement --------------------------------------------------------------------------
// Block b, looked for around (hx, hy) middle-picture pixels from where it was.
void measure(const Settings& set, const Reduced& before, const Reduced& after, const View& view, Work& k, int hx,
             int hy, int b, Block& out) {
  const int scale = before.width / kMidW;  // px in a middle one's side
  // The alignment starts within half a middle pixel of the place and may go this far, 1/256 px.
  const int room = 64 + 192 * scale;
  // Every pixel read stays inside the picture: the search around, the alignment, one to interpolate.
  const int margin = (kRefine + 1) * scale + 1;
  const int w = before.width, h = before.height, bw = w / kCols, bh = h / kRows;
  out = {0, 0, 0, 0, 0, 0, KILO_BLOCK_STATE_OUTSIDE};
  Rect r{b % kCols * bw, b / kCols * bh, 0, 0};
  r.x1 = r.x0 + bw;
  r.y1 = r.y0 + bh;
  // The part of it that stays in the picture, whole middle-picture pixels.
  const int gone_x = scale * hx, gone_y = scale * hy;
  const auto up = [scale](int v) { return (v + scale - 1) / scale * scale; };
  const auto down = [scale](int v) { return v <= 0 ? 0 : v / scale * scale; };
  r.x0 = up(max_i(r.x0, max_i(1, margin - gone_x)));
  r.y0 = up(max_i(r.y0, max_i(1, margin - gone_y)));
  r.x1 = down(min_i(r.x1, min_i(w - 1, w - margin - gone_x)));
  r.y1 = down(min_i(r.y1, min_i(h - 1, h - margin - gone_y)));
  if (r.w() <= 0 || r.h() <= 0 || 5 * r.w() * r.h() < 2 * bw * bh) return;
  if (!view.clear({r.x0 - 1, r.y0 - 1, r.x1 + 1, r.y1 + 1})) return;
  if (!view.clear({r.x0 + gone_x - margin, r.y0 + gone_y - margin, r.x1 + gone_x + margin, r.y1 + gone_y + margin}))
    return;

  // Its texture: the gradients (twice them: right less left) and their products.
  const int n = r.w() * r.h();
  int32_t gxx = 0, gxy = 0, gyy = 0, sum = 0, sum2 = 0;
  const int cols = r.w(), stride = before.width;
  int16_t *to_x = k.gx, *to_y = k.gy;
  for (int y = r.y0; y < r.y1; ++y, to_x += cols, to_y += cols) {
    const uint8_t* p = before.px + y * stride + r.x0;
    for (int x = 0; x < cols; ++x) {
      const int gx = p[x + 1] - p[x - 1], gy = p[x + stride] - p[x - stride], v = p[x];
      to_x[x] = int16_t(gx);
      to_y[x] = int16_t(gy);
      gxx += gx * gx;
      gxy += gx * gy;
      gyy += gy * gy;
      sum += v;
      sum2 += v * v;
    }
  }
  const int64_t apart = int64_t(gxx) - gyy;
  const int64_t weakest =
      (int64_t(gxx) + gyy - isqrt(uint64_t(apart * apart) + 4 * uint64_t(int64_t(gxy) * gxy))) / 2;
  const int64_t texture = 4 * weakest / n;  // twice the gradient, squared: x 4; and 1/16
  out.texture = uint16_t(texture > 65535 ? 65535 : texture);
  if (texture < set.texture_min_16) {
    out.state = KILO_BLOCK_STATE_FLAT;
    return;
  }
  // The middle of its pixels, from the picture's middle (pixel centres are half a pixel in).
  out.x = int16_t((r.x0 + r.x1 - w) * (kSubPx / 2));
  out.y = int16_t((r.y0 + r.y1 - h) * (kSubPx / 2));
  out.state = KILO_BLOCK_STATE_NO_MATCH;

  // The middle picture, whole pixels.
  const Rect hr{r.x0 / scale, r.y0 / scale, r.x1 / scale, r.y1 / scale};
  const Sums sa = sums(k.mid[0], kMidW, hr);
  int best = kCostFull + 1, bx = 0, by = 0;
  for (int dy = -kRefine; dy <= kRefine; ++dy)
    for (int dx = -kRefine; dx <= kRefine; ++dx) {
      const int c = window_cost(k.mid[0], k.mid[1], kMidW, hr, hx + dx, hy + dy, sa);
      if (c < best) {
        best = c;
        bx = hx + dx;
        by = hy + dy;
      }
    }

  // The picture itself, fractions of a pixel: brightness and contrast are taken out at every step.
  const int64_t va = int64_t(sum2) * n - int64_t(sum) * sum;
  const int64_t det = int64_t(gxx) * gyy - int64_t(gxy) * gxy;
  if (va <= 0 || det <= 0) return;
  const int start_x = scale * bx * kSubPx, start_y = scale * by * kSubPx;
  int dx = start_x, dy = start_y, cost = kCostFull;
  for (int step = 0; step <= kAlignSteps; ++step) {
    // The second picture under the block at (dx, dy), 1/16 grey level.
    const int ix = dx >> 8, iy = dy >> 8, fx = dx & 255, fy = dy & 255;
    // A row of it between the columns, 1/256; then between two such rows.
    uint16_t rows[2][kMaxWidth / kCols];
    const auto between = [&](int y, uint16_t* row) {
      const uint8_t* p = after.px + y * after.width + r.x0 + ix;
      for (int x = 0; x < cols; ++x) row[x] = uint16_t(p[x] * (256 - fx) + p[x + 1] * fx);
    };
    between(r.y0 + iy, rows[0]);
    int32_t sb = 0, sab = 0;
    int64_t sbb = 0;
    int16_t* q = k.patch;
    for (int y = r.y0; y < r.y1; ++y, q += cols) {
      const uint8_t* a = before.px + y * stride + r.x0;
      const uint16_t* r0 = rows[(y - r.y0) & 1];
      uint16_t* r1 = rows[(y - r.y0 + 1) & 1];
      between(y + iy + 1, r1);
      uint32_t row2 = 0;
      for (int x = 0; x < cols; ++x) {
        const int v = int((r0[x] * uint32_t(256 - fy) + r1[x] * uint32_t(fy) + 2048) >> 12);
        q[x] = int16_t(v);
        sb += v;
        row2 += uint32_t(v * v);
        sab += v * a[x];
      }
      sbb += row2;
    }
    const int64_t vb = sbb * n - int64_t(sb) * sb;
    if (vb < 256) return;
    cost = cost_of(int64_t(sab) * n - int64_t(sum) * sb, uint64_t(va), uint64_t(vb));
    if (step == kAlignSteps) break;
    // Contrast: the first picture's over the second's, 1/4096 (vb is x 256: 16 squared).
    const int gain = int(isqrt((uint64_t(va) << 24) / uint64_t(vb / 256)));
    if (gain < 1024 || gain > 16384) return;
    const int mean_a = (16 * sum + n / 2) / n, mean_b = (sb + n / 2) / n;
    int64_t ex = 0, ey = 0;
    q = k.patch;
    const int16_t *px = k.gx, *py = k.gy;
    for (int y = r.y0; y < r.y1; ++y, q += cols, px += cols, py += cols) {
      const uint8_t* a = before.px + y * stride + r.x0;
      int32_t rx = 0, ry = 0;
      for (int x = 0; x < cols; ++x) {
        const int e = (((q[x] - mean_b) * gain) >> 12) - (16 * a[x] - mean_a);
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
    if (abs_i(dx - start_x) > room || abs_i(dy - start_y) > room) return;
    if (abs_i(mx) + abs_i(my) <= 8) step = kAlignSteps - 1;  // under 1/32 px: only the match there
  }
  out.match = uint8_t((kCostFull - cost) * 100 / kCostFull);
  if (out.match < set.match_pct) return;
  out.dx = int16_t(dx);
  out.dy = int16_t(dy);
  out.state = KILO_BLOCK_STATE_DIFFERS;
}

// ---- 3. the consensus -------------------------------------------------------------------------------------
struct Rigid {
  int c = 1 << 14, s = 0;  // cosine and sine, 1/16384
  int px = 0, py = 0;      // a point of the first picture and where it goes, 1/256 px
  int qx = 0, qy = 0;
  // How far a block is from where this motion puts it, squared, 1/65536 px^2.
  // The displacements are some tens of pixels at most, so it fits.
  uint32_t off2(const Block& b) const {
    const int x = b.x - px, y = b.y - py;
    const int ex = b.x + b.dx - qx - ((c * x - s * y + 8192) >> 14);
    const int ey = b.y + b.dy - qy - ((s * x + c * y + 8192) >> 14);
    return uint32_t(ex * ex) + uint32_t(ey * ey);
  }
};

// Least squares over the blocks that agree with m; how many they were.
int refit(const Block* blocks, const int* use, int n, uint32_t agree2, Rigid& m) {
  const Rigid old = m;
  int64_t px = 0, py = 0, qx = 0, qy = 0;
  int k = 0;
  for (int i = 0; i < n; ++i) {
    const Block& b = blocks[use[i]];
    if (old.off2(b) > agree2) continue;
    px += b.x;
    py += b.y;
    qx += b.x + b.dx;
    qy += b.y + b.dy;
    ++k;
  }
  if (k < 2) return k;
  m.px = int(div_round(px, k));
  m.py = int(div_round(py, k));
  m.qx = int(div_round(qx, k));
  m.qy = int(div_round(qy, k));
  int64_t dot = 0, cross = 0;
  for (int i = 0; i < n; ++i) {
    const Block& b = blocks[use[i]];
    if (old.off2(b) > agree2) continue;
    const int64_t x = b.x - m.px, y = b.y - m.py, u = b.x + b.dx - m.qx, v = b.y + b.dy - m.qy;
    dot += x * u + y * v;
    cross += x * v - y * u;
  }
  dot /= 64;  // so the squares hold in 64 bits: at most 255 blocks 100 px out make 2^38
  cross /= 64;
  const int64_t len = isqrt(uint64_t(dot * dot) + uint64_t(cross * cross));
  if (dot <= 0 || len == 0) return 0;
  m.c = int(div_round(dot * 16384, len));
  m.s = int(div_round(cross * 16384, len));
  return k;
}

// The motion most of the n blocks in `use` agree on, and how many do; those get the state AGREES if `mark`.
// Pairs at least two blocks apart propose one each; what a block is off it by counts up to agree_width_pct.
int consensus(const Settings& set, Block* blocks, const int* use, int n, int scale, bool mark, Rigid& best,
              uint16_t& spread) {
  const int apart = 2 * kSubPx * scale * min_i(kMidW / kCols, kMidH / kRows);
  const uint32_t agree = uint32_t(kMidW * scale * kSubPx) * uint32_t(set.agree_width_e5) / 100000;
  const uint32_t agree2 = agree * agree;
  const int max_sin = set.search_deg * kDegQ16 / 4 * 4 / 3;  // 1/16384; a third more than was searched
  uint32_t best_off = UINT32_MAX;
  const int every = 1 + n * (n - 1) / 2 / kProposals;
  int pair = 0;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      if (pair++ % every) continue;
      const Block &a = blocks[use[i]], &b = blocks[use[j]];
      const int x = b.x - a.x, y = b.y - a.y, u = x + b.dx - a.dx, v = y + b.dy - a.dy;
      const int64_t len2 = int64_t(x) * x + int64_t(y) * y;
      if (len2 < int64_t(apart) * apart) continue;
      Rigid t;
      t.c = int(div_round((int64_t(x) * u + int64_t(y) * v) * 16384, len2));
      t.s = int(div_round((int64_t(x) * v - int64_t(y) * u) * 16384, len2));
      if (abs_i(t.s) > max_sin) continue;
      t.px = a.x;
      t.py = a.y;
      t.qx = a.x + a.dx;
      t.qy = a.y + a.dy;
      if (abs_i(t.c - 16384) > 16384 / 8 || t.off2(b) > agree2) continue;
      uint32_t off = 0;
      for (int q = 0; q < n && off < best_off; ++q) {
        const uint32_t o = t.off2(blocks[use[q]]);
        off += o < agree2 ? o : agree2;
      }
      if (off < best_off) {
        best_off = off;
        best = t;
      }
    }
  if (best_off == UINT32_MAX) return 0;
  refit(blocks, use, n, agree2, best);
  refit(blocks, use, n, agree2, best);
  uint32_t off = 0;
  int agreeing = 0;
  for (int i = 0; i < n; ++i) {
    const uint32_t o = best.off2(blocks[use[i]]);
    if (o > agree2) continue;
    if (mark) blocks[use[i]].state = KILO_BLOCK_STATE_AGREES;
    off += o;
    ++agreeing;
  }
  spread = agreeing ? uint16_t(isqrt(off / uint32_t(agreeing))) : 0;
  return agreeing;
}

// The angle whose sine is s / 16384, 1/256 degree: the series, for turns of a few degrees.
int angle(int s) {
  const int64_t s3 = int64_t(s) * s * s / (int64_t(6) << 28);
  return int(div_round((s + s3) * 14668, 16384));  // 180 / pi x 256 = 14667.7
}

}  // namespace

void self_motion(const state::Body& body, const Reduced& after, const Reduced& before, Work& k,
                 SelfMotionResult* result) {
  SelfMotionResult& out = *result;
  const int w = before.width, h = before.height;
  SelfMotion& m = out.motion;
  out.t_us = after.t_us;
  out.before_us = before.t_us;
  m = {after.seq, before.seq, 0, 0, 0, 0, KILO_MOTION_DOUBT_BAD_INPUT, 0, 0, 0, 0, 0, 0};
  for (Block& b : out.blocks) b = {0, 0, 0, 0, 0, 0, KILO_BLOCK_STATE_OUTSIDE};
  if ((w != kMidW && w != 2 * kMidW) || h != w / kMidW * kMidH || after.width != w || after.height != h)
    return;
  const Settings set(body.numbers.model.camera_motion);
  const View view(body.numbers.model.camera, w, h);
  const int scale = w / kMidW;
  shrink(before, scale, k.mid[0], k.small[0]);
  shrink(after, scale, k.mid[1], k.small[1]);
  const Guess g = search(set, k, scale, view);
  m.fit = uint8_t((kCostCap * 256 - g.cost) * 100 / (kCostCap * 256));
  m.margin = uint8_t((g.rival - g.cost) * 100 / (kCostCap * 256));

  const int bw = w / kCols, bh = h / kRows;
  int use[kBlocks], n = 0;
  for (int i = 0; i < kBlocks; ++i) {
    Block& b = out.blocks[i];
    const int cx = i % kCols * bw + bw / 2 - w / 2, cy = i / kCols * bh + bh / 2 - h / 2;
    measure(set, before, after, view, k, int(div_round(g.dx + turned_x(g.turn_q16, cy), scale)),
            int(div_round(g.dy + turned_y(g.turn_q16, cx), scale)), i, b);
    if (b.state != KILO_BLOCK_STATE_DIFFERS && b.state != KILO_BLOCK_STATE_FLAT && g.own_cost[i] < kCostCap) {
      // Not where the picture went: where it went by itself.
      Block own;
      measure(set, before, after, view, k, 2 * g.own_dx[i], 2 * g.own_dy[i], i, own);
      if (own.state == KILO_BLOCK_STATE_DIFFERS) b = own;
    }
    if (b.state == KILO_BLOCK_STATE_DIFFERS) use[n++] = i;
    if (b.state == KILO_BLOCK_STATE_DIFFERS || b.state == KILO_BLOCK_STATE_NO_MATCH) ++m.textured;
  }
  Rigid best;
  uint16_t spread;
  const int agreeing = consensus(set, out.blocks, use, n, scale, true, best, spread);
  m.spread = spread;
  m.agreeing = uint8_t(agreeing);
  // Among those left: is there another motion that several share?
  int rest = 0;
  for (int i = 0; i < n; ++i)
    if (out.blocks[use[i]].state == KILO_BLOCK_STATE_DIFFERS) use[rest++] = use[i];
  Rigid second;
  uint16_t second_spread;
  const int others = consensus(set, out.blocks, use, rest, scale, false, second, second_spread);
  m.others = uint8_t(others >= kGroupMin ? others : 0);

  // The quality is the worst test's. In the order of what comes first: with no texture nothing else means much.
  m.quality = 100;
  m.doubt = KILO_MOTION_DOUBT_NONE;
  const auto test = [&m](int v, uint8_t d) {
    if (v >= m.quality) return;
    m.quality = uint8_t(v);
    m.doubt = d;
  };
  test(score(m.textured, set.blocks), KILO_MOTION_DOUBT_FLAT);
  test(g.found ? score(m.fit, set.fit_pct) : 0, KILO_MOTION_DOUBT_NO_MATCH);
  test(score(m.margin, set.margin_pct), KILO_MOTION_DOUBT_REPEATED);
  test(m.textured ? score(agreeing * 100 / m.textured, set.agree_pct) : 0, KILO_MOTION_DOUBT_DISAGREE);
  test(score(agreeing, set.blocks), KILO_MOTION_DOUBT_DISAGREE);
  if (m.others) test(score((agreeing - m.others) * 100 / max_i(agreeing, 1), set.lead_pct), KILO_MOTION_DOUBT_TWO_MOTIONS);
  if (m.quality == 0) return;
  // The motion of the picture's middle.
  m.shift_x = int16_t(best.qx - ((best.c * best.px - best.s * best.py + 8192) >> 14));
  m.shift_y = int16_t(best.qy - ((best.s * best.px + best.c * best.py + 8192) >> 14));
  m.roll = int16_t(angle(best.s));
}

void record_of(const SelfMotionResult& r, kilo_rec_blocks_t* out) {
  static_assert(sizeof out->state == kBlocks, "a value for every block");
  out->seq = r.motion.seq;
  out->before = r.motion.before;
  for (int i = 0; i < kBlocks; ++i) {
    const Block& b = r.blocks[i];
    out->x[i] = b.x;
    out->y[i] = b.y;
    out->dx[i] = b.dx;
    out->dy[i] = b.dy;
    out->texture[i] = b.texture;
    out->match[i] = b.match;
    out->state[i] = b.state;
  }
}

}  // namespace vision
}  // namespace kilo
