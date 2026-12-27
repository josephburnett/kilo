// The picture's own motion (vision/self_motion.h) on made pictures (made_pictures.h) that moved by known
// amounts, at both sizes of the reduced picture. The limits are what was measured, with room: they are the
// method's accuracy on pictures that are sharp and move as one plane. Nothing here is from Kilo's camera.
#include <cmath>
#include <cstring>

#include "check.h"
#include "made_pictures.h"
#include "vision/self_motion.h"

using namespace kilo::vision;
using made::Look;
using made::Motion;
using made::Pixels;
using made::Scene;

namespace {

SelfMotionWork work;
SelfMotionResult res;
const Settings set;  // the model's

SelfMotion run(const Pixels& a, const Pixels& b, int width, const uint8_t* mask = nullptr) {
  const int h = width * 3 / 4;
  self_motion({a.data(), width, h, width}, {b.data(), width, h, width}, mask, width, set, work, res);
  return res.motion;
}

bool same(const SelfMotionResult& a, const SelfMotionResult& b) {
  const SelfMotion &p = a.motion, &q = b.motion;
  bool ok = p.shift_x == q.shift_x && p.shift_y == q.shift_y && p.roll == q.roll && p.quality == q.quality &&
            p.doubt == q.doubt && p.textured == q.textured && p.agreeing == q.agreeing && p.others == q.others &&
            p.fit == q.fit && p.margin == q.margin && p.spread == q.spread;
  for (int i = 0; i < kBlocks; ++i) {
    const Block &x = a.blocks[i], &y = b.blocks[i];
    ok = ok && x.x == y.x && x.y == y.y && x.dx == y.dx && x.dy == y.dy && x.texture == y.texture &&
         x.match == y.match && x.state == y.state;
  }
  return ok;
}

// The n-th motion of a kind: any direction, 0.6 to 1 of the size given.
Motion pick(double shift, double deg, int n) {
  const double way = 2 * made::kPi * made::lattice(n, 1, 5), size = shift * (0.6 + 0.4 * made::lattice(n, 2, 5));
  return {size * cos(way), size * sin(way),
          (made::lattice(n, 3, 5) > 0.5 ? deg : -deg) * (0.6 + 0.4 * made::lattice(n, 4, 5))};
}

struct Error {
  double px, deg;  // px of the picture itself
};
Error error(const SelfMotion& m, const Motion& t, int width) {
  const double f = double(made::kW) / width;
  return {hypot(m.shift_x / 256.0 - t.dx / f, m.shift_y / 256.0 - t.dy / f), fabs(m.roll / 256.0 - t.deg)};
}

void pair(Look l, const Motion& m, Pixels& a, Pixels& b, int width) {
  a = made::picture(l, width);
  l.at = m;
  l.grain++;
  b = made::picture(l, width);
}

constexpr int kEach = 10;

// Shift and turn, whole and part pixels, with noise and a change of light.
void test_accuracy(int width) {
  struct Case {
    const char* name;
    double shift, deg, noise, gain, offset;  // shift in 1/160 of the width
    double px, turn;                         // the largest error allowed, px of the picture and degrees
    int quality;                             // the least
  };
  const Case cases[] = {
      {"still", 0, 0, 1, 1, 0, 0.05, 0.08, 95},
      {"under a pixel", 0.9, 0.3, 0, 1, 0, 0.05, 0.05, 95},
      {"small", 3, 1, 1, 1, 0, 0.06, 0.10, 80},
      {"medium", 10, 3, 1.5, 1, 0, 0.10, 0.15, 70},
      {"medium, darker and flatter", 10, 3, 1.5, 0.8, 15, 0.10, 0.15, 70},
      {"large", 22, 5, 1.5, 1, 0, 0.12, 0.15, 60},
      {"noisy", 6, 2, 5, 1, 0, 0.20, 0.60, 20},
  };
  for (const Case& c : cases) {
    double px2 = 0, deg2 = 0;
    for (int i = 0; i < kEach; ++i) {
      Look l;
      l.seed = uint32_t(100 + i);
      l.noise = c.noise;
      l.grain = uint32_t(2 * i);
      const Motion t = pick(c.shift, c.deg, i);
      const Pixels a = made::picture(l, width);
      l.at = t;
      l.grain++;
      l.gain = c.gain;
      l.offset = c.offset;
      const SelfMotion m = run(a, made::picture(l, width), width);
      const Error e = error(m, t, width);
      CHECKF(e.px <= c.px && e.deg <= c.turn && m.quality >= c.quality,
             "%s at %d, %d: off %.3f px %.3f deg, quality %d", c.name, width, i, e.px, e.deg, m.quality);
      px2 += e.px * e.px;
      deg2 += e.deg * e.deg;
    }
    std::printf("  %3d px wide, %-27s rms error %.3f px, %.3f deg\n", width, c.name, sqrt(px2 / kEach),
                sqrt(deg2 / kEach));
  }
}

// What is under the mask changes nothing at all; and without the mask the garbage does matter.
void test_mask(int width) {
  const int h = width * 3 / 4;
  Pixels mask(size_t(width * h));
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < width; ++x) mask[size_t(y * width + x)] = x < width / 2 && y > h / 2 + x * 3 / 4 ? 1 : 0;
  int told = 0;
  for (int i = 0; i < 6; ++i) {
    Look l;
    l.seed = uint32_t(200 + i);
    l.noise = 1;
    const Motion t = pick(8, 2, i);
    Pixels a, b;
    pair(l, t, a, b, width);
    const SelfMotion clean = run(a, b, width, mask.data());
    const SelfMotionResult first = res;
    const Error e = error(clean, t, width);
    CHECKF(clean.quality >= 60 && e.px < 0.12 && e.deg < 0.15, "%d: quality %d, off %.3f px %.3f deg", i, clean.quality,
           e.px, e.deg);
    for (size_t k = 0; k < mask.size(); ++k)
      if (mask[k]) {
        a[k] = uint8_t(255 * made::lattice(int(k), i, 1));
        b[k] = uint8_t(k % 7 < 3 ? 255 : 0);
      }
    run(a, b, width, mask.data());
    CHECKF(same(first, res), "garbage under the mask changed the answer (%d)", i);
    run(a, b, width);
    told += !same(first, res);
  }
  CHECK(told == 6);
}

// Pictures that cannot say how they moved: quality 0, no motion, and the reason.
void test_nothing_to_go_by(int width) {
  struct Case {
    const char* name;
    Scene scene;
    double gain;
    bool repeated;
  };
  const Case cases[] = {{"flat", Scene::FLAT, 1, false},      {"shaded", Scene::SHADED, 1, false},
                        {"dark", Scene::ROOM, 0.05, false},   {"stripes", Scene::STRIPES, 1, false},
                        {"tiles", Scene::TILES, 1, true},     {"squares", Scene::SQUARES, 1, true}};
  for (const Case& c : cases)
    for (int i = 0; i < 6; ++i) {
      Look l;
      l.scene = c.scene;
      l.seed = uint32_t(300 + i);
      l.gain = c.gain;
      l.noise = 1;
      Pixels a, b;
      pair(l, pick(6, 0, i), a, b, width);
      const SelfMotion m = run(a, b, width);
      CHECKF(m.quality == 0 && m.shift_x == 0 && m.shift_y == 0 && m.roll == 0, "%s at %d: quality %d", c.name, width,
             m.quality);
      // Repeats: which of the two tests speaks first depends on how the repeat falls on the pixels.
      CHECKF(c.repeated ? m.doubt == Doubt::REPEATED || m.doubt == Doubt::NO_MATCH : m.doubt == Doubt::FLAT,
             "%s at %d: doubt %d", c.name, width, int(m.doubt));
    }
}

// Too far, too much of a turn, or another view: either no motion, or the right one.
void test_too_large(int width) {
  int refused = 0, runs = 0;
  for (int i = 0; i < 3 * kEach; ++i) {
    Look l;
    l.seed = uint32_t(400 + i);
    l.noise = 1;
    Pixels a, b;
    const int kind = i % 3;
    const Motion t = kind == 0 ? pick(60, 0, i) : pick(0, 25, i);
    pair(l, t, a, b, width);
    if (kind == 2) {
      l.seed += 5000;
      b = made::picture(l, width);
    }
    const SelfMotion m = run(a, b, width);
    ++runs;
    refused += m.quality == 0;
    const Error e = error(m, t, width);
    CHECKF(m.quality == 0 || (kind != 2 && e.px < 1 && e.deg < 1.5), "%d at %d: quality %d, off %.2f px %.2f deg", i,
           width, m.quality, e.px, e.deg);
  }
  CHECKF(refused >= runs * 8 / 10, "refused %d of %d", refused, runs);
}

// A thing that moves by itself, over a share of the picture.
void test_moving_thing(int width) {
  struct Case {
    double w, h;   // half its size: 12, 25 and 40 % of the picture
    int answered;  // of kEach, the least with a quality above 0
    double px;
  };
  const Case cases[] = {{28, 21, 9, 0.10}, {40, 30, 5, 0.15}, {51, 38, 0, 0}};
  for (const Case& c : cases) {
    int answered = 0, seen = 0;
    for (int i = 0; i < kEach; ++i) {
      Look l;
      l.seed = uint32_t(500 + i);
      l.noise = 1;
      l.thing_w = c.w;
      l.thing_h = c.h;
      const Pixels a = made::picture(l, width);
      const Motion t = pick(3, 1, i);
      l.at = t;
      l.grain++;
      l.thing_x = 14;
      l.thing_y = -7;
      const SelfMotion m = run(a, made::picture(l, width), width);
      const Error e = error(m, t, width);
      answered += m.quality > 0;
      if (c.px > 0)
        CHECKF(m.quality == 0 || (e.px < c.px && e.deg < 0.15), "%.0f at %d, %d: quality %d, off %.2f px %.2f deg", c.w,
               width, i, m.quality, e.px, e.deg);
      else  // nearly as many blocks as the rest: it may win, but not with any trust
        CHECKF(m.quality <= 15 || e.px < 0.2, "%d at %d: quality %d, off %.2f px", i, width, m.quality, e.px);
      // Its own blocks say how it moved.
      const double f = double(made::kW) / width;
      for (const Block& b : res.blocks)
        seen += b.state == BlockState::DIFFERS && hypot(b.dx / 256.0 - 14 / f, b.dy / 256.0 + 7 / f) < 0.3;
    }
    std::printf("  %3d px wide, a thing over %2.0f %%: answered %d of %d; %d blocks saw its own motion\n", width,
                400 * c.w * c.h / (made::kW * made::kH), answered, kEach, seen);
    CHECKF(answered >= c.answered, "%.0f at %d: answered %d", c.w, width, answered);
    if (c.px > 0) CHECKF(seen >= kEach, "%.0f at %d: %d blocks saw the thing's motion", c.w, width, seen);
  }
}

// The same pictures give the same result whatever is left in the working memory and however rows are laid
// out; the same picture twice has not moved at all; sizes it does not take are refused.
void test_calls(int width) {
  const int h = width * 3 / 4, stride = width + 13;
  Look l;
  l.noise = 1;
  Pixels a, b;
  pair(l, {5, -4, 2}, a, b, width);
  run(a, b, width);
  const SelfMotionResult first = res;
  std::memset(static_cast<void*>(&work), 0xA5, sizeof work);
  std::memset(static_cast<void*>(&res), 0xA5, sizeof res);
  run(a, b, width);
  CHECK(same(first, res));
  Pixels wide(size_t(stride * h), 77);
  for (int y = 0; y < h; ++y) std::memcpy(&wide[size_t(y * stride)], &a[size_t(y * width)], size_t(width));
  self_motion({wide.data(), width, h, stride}, {b.data(), width, h, width}, nullptr, 0, set, work, res);
  CHECK(same(first, res));

  const SelfMotion still = run(a, a, width);
  CHECK(still.quality == 100 && still.shift_x == 0 && still.shift_y == 0 && still.roll == 0 && still.spread == 0);

  self_motion({a.data(), width, h - 1, width}, {b.data(), width, h - 1, width}, nullptr, 0, set, work, res);
  CHECK(res.motion.quality == 0 && res.motion.doubt == Doubt::BAD_INPUT);
  self_motion({a.data(), width, h, width}, {b.data(), width / 2, h / 2, width}, nullptr, 0, set, work, res);
  CHECK(res.motion.quality == 0 && res.motion.doubt == Doubt::BAD_INPUT);
}

}  // namespace

int main(int, char**) {
  for (int width : {80, 160}) {
    test_accuracy(width);
    test_mask(width);
    test_nothing_to_go_by(width);
    test_too_large(width);
    test_moving_thing(width);
    test_calls(width);
  }
  return report("self_motion");
}
