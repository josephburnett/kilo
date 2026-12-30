// The corners of a working picture (vision/points.h) on made rooms (made_scene.h), where the point of the room behind
// any place of any picture is known: how many of them are found again in a later picture and how near, how they are
// spread, whose turn each square of the grid has, and when a picture gives none. The bounds are what was measured,
// with room. Nothing here is from Kilo's camera.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>

#include "tests/check.h"
#include "tests/sight_rig.h"

using namespace kilo;
using kilo::vision::Followed;
using kilo::vision::kPlace;
using kilo::vision::kPointEdge;
using kilo::vision::kWorkingH;
using kilo::vision::kWorkingW;
using kilo::vision::Points;
using kilo::vision::Working;
using Say = kilo::vision::TracksSay;

namespace {

state::Body* body_with(const ModelNumbers& n) {
  static std::vector<std::unique_ptr<state::Body>> kept;
  kept.push_back(std::make_unique<state::Body>(MindRig::kFreshPack, n));
  return kept.back().get();
}
// The model's body; one that asks every square of every picture; one whose face hides nothing.
const state::Body& body() {
  static const state::Body& b = *body_with(ModelNumbers());
  return b;
}
const state::Body& every() {
  static const state::Body& b = *[] {
    ModelNumbers n;
    n.model.points.cells_most = 1000;
    return body_with(n);
  }();
  return b;
}

kilo::vision::PointsWork work;
const cross::Samples no_samples;
const state::Sent unsent;
const Followed no_tracks = Followed();

Points found(const state::Body& b, const Working& w, const Followed& tracks = no_tracks, const cross::Samples& s = no_samples, double exposure_ms = 0) {
  Points p;
  kilo::vision::points(b, w, tracks, s, unsent, sight::lit(b, w, exposure_ms), work, &p);
  return p;
}

Working picture(made::Scene& scene, uint32_t seq) {
  Working w;
  sight::working_of(body(), scene.frame(seq), &w);
  return w;
}

int cell_of(const state::Body& b, const kilo::vision::Point& p) {
  const int cell = (int)b.numbers.model.points.cell_px;
  return p.y / kPlace / cell * 100 + p.x / kPlace / cell;
}

// ---- the same corners in two pictures --------------------------------------------------------------------------
struct Again {
  int can = 0, again = 0, half = 0;  // points of the first picture the second shows; with a point within 1.5 px there; 0.5 px
  double pct() const { return 100.0 * again / std::max(can, 1); }
  double half_pct() const { return 100.0 * half / std::max(can, 1); }
};
Again again(made::Scene& scene, uint32_t a, uint32_t b) {
  const Points pa = found(every(), picture(scene, a)), pb = found(every(), picture(scene, b));
  Again o;
  for (int i = 0; i < pa.n; i++) {
    const made::Hit h = scene.hit(a, pa.of[i].x / 16.0 / kWorkingW, pa.of[i].y / 16.0 / kWorkingH);
    double u, v;
    if (!h.any || scene.sees(b, h.at, &u, &v) != made::Seen::YES) continue;
    const double x = u * kWorkingW, y = v * kWorkingH;
    if (x < 2 * kPointEdge || y < 2 * kPointEdge || x > kWorkingW - 2 * kPointEdge || y > kWorkingH - 2 * kPointEdge) continue;
    if (state::his_face(every(), (x - 2 * kPointEdge) / kWorkingW, (y + 2 * kPointEdge) / kWorkingH)) continue;
    o.can++;
    double best = 1e9;
    for (int j = 0; j < pb.n; j++) best = std::min(best, std::hypot(pb.of[j].x / 16.0 - x, pb.of[j].y / 16.0 - y));
    o.again += best < 1.5;
    o.half += best < 0.5;
  }
  return o;
}

void test_found_again() {
  // "pan": he stands and looks left from the first second on, 40 degrees a second: 2.7 a picture, 15 px
  struct Case {
    const char* what;
    made::Seeing seeing;
    uint32_t apart;
    double least, least_half;
  };
  made::Seeing exact, noisy;
  noisy.noise = 8;  // of 1023: 2 grey levels
  const Case cases[] = {{"the next picture", exact, 1, 55, 35}, {"three on", exact, 3, 50, 30}, {"the next, with noise", noisy, 1, 50, 25}};
  for (const Case& c : cases) {
    made::Made m;
    CHECK(made::named("pan", 3, body(), &m, nullptr, &c.seeing));
    Again sum;
    for (uint32_t a : {20u, 24u, 28u, 60u, 64u}) {
      const Again o = again(*m.scene, a, a + c.apart);
      sum.can += o.can, sum.again += o.again, sum.half += o.half;
    }
    std::printf("  points, %-22s %d of %d found again within 1.5 px (%.0f %%), %.0f %% within 0.5\n", c.what, sum.again, sum.can, sum.pct(), sum.half_pct());
    CHECKF(sum.can > 150 && sum.pct() >= c.least && sum.half_pct() >= c.least_half, "%s: %.0f %% again, %.0f %% within half a pixel of %d", c.what, sum.pct(),
           sum.half_pct(), sum.can);
  }
}

// ---- how they are spread, and what they are ---------------------------------------------------------------------
void test_spread() {
  for (const char* name : {"pan", "walk", "table"}) {
    made::Made m;
    CHECK(made::named(name, 3, body(), &m));
    const Working w = picture(*m.scene, 30);
    const Points p = found(every(), w);
    std::set<int> cells;
    const int least = (int)(16 * kilo::vision::corner_least(every(), sight::lit(every(), w, 0)));  // (the picture's own bound)
    bool ordered = true, inside = true, strong = true, clear = true;
    for (int i = 0; i < p.n; i++) {
      cells.insert(cell_of(every(), p.of[i]));
      ordered = ordered && (i == 0 || p.of[i - 1].score >= p.of[i].score);
      strong = strong && p.of[i].score >= least;
      const double x = p.of[i].x / 16.0, y = p.of[i].y / 16.0;
      inside = inside && x >= kPointEdge && y >= kPointEdge && x <= kWorkingW - kPointEdge && y <= kWorkingH - kPointEdge;
      clear = clear && !state::his_face(every(), x / kWorkingW, y / kWorkingH);
    }
    std::printf("  points, %-6s %d in a picture, brightness %d\n", name, p.n, p.level);
    CHECKF(p.say == Say::OK && p.n >= 40 && p.blur == 0xFFFF, "%s: %d points", name, p.n);
    CHECKF((int)cells.size() == p.n, "%s: one a square: %zu squares for %d", name, cells.size(), p.n);
    CHECKF(ordered && strong && inside && clear, "%s: the strongest first %d, each a corner %d, in the picture %d, not on his face %d", name, ordered, strong, inside, clear);
    // the same picture, the same points
    const Points q = found(every(), w);
    CHECK(q.n == p.n && memcmp(q.of, p.of, p.n * sizeof p.of[0]) == 0);
  }
}

// ---- which squares are asked -------------------------------------------------------------------------------------
void test_turns() {
  made::Made m;
  CHECK(made::named("pan", 3, body(), &m));
  Working w = picture(*m.scene, 30);
  const Points all = found(every(), w);
  // so many squares a picture: each has its turn within as many pictures as that takes
  const int most = (int)body().numbers.model.points.cells_most, cell = (int)body().numbers.model.points.cell_px;
  const int squares = (kWorkingW / cell) * (kWorkingH / cell), rounds = (squares + most - 1) / most;
  std::set<int> seen;
  for (int k = 0; k < rounds; k++) {
    w.seq = 100 + (uint32_t)k;
    const Points p = found(body(), w);
    CHECKF(p.n <= most && p.n > 0, "picture %d: %d points of at most %d squares", k, p.n, most);
    for (int i = 0; i < p.n; i++) seen.insert(cell_of(body(), p.of[i]));
  }
  CHECKF((int)seen.size() == all.n, "in %d pictures every square had its turn: %zu of %d", rounds, seen.size(), all.n);

  // a square that holds a track is not asked
  Followed tracks;
  std::set<int> taken;
  for (int i = 0; i < all.n; i += 2) {
    kilo::vision::Kept& k = tracks.kept[tracks.n++];
    k = {};
    k.x = all.of[i].x * 16, k.y = all.of[i].y * 16;
    taken.insert(cell_of(every(), all.of[i]));
  }
  const Points rest = found(every(), w, tracks);
  bool none = true;
  for (int i = 0; i < rest.n; i++) none = none && !taken.count(cell_of(every(), rest.of[i]));
  CHECKF(none && rest.n == all.n - (int)taken.size(), "no point where a track is: %d of %d left with %zu squares taken", rest.n, all.n, taken.size());
}

// ---- when a picture gives none -----------------------------------------------------------------------------------
cross::Samples turning(uint64_t until_us, double dps) {
  cross::Samples s;
  for (int64_t t = (int64_t)until_us - 200000; t <= (int64_t)until_us; t += 10000) {
    cross::Sample x;
    x.at_us = t;
    x.tick = t / 20000;
    x.rate[2] = dps;
    s.push_back(x);
  }
  return s;
}

void test_says() {
  made::Made m;
  CHECK(made::named("pan", 3, body(), &m));
  const Working w = picture(*m.scene, 30);
  const double px_per_deg = state::px_per_deg(body(), kWorkingW), bound = body().numbers.model.points.blur_px;
  // 16 ms of light: smeared by as many pixels as he turned in that time
  for (double dps : {5.0, 0.8 * bound / 0.016 / px_per_deg, 1.3 * bound / 0.016 / px_per_deg, 120.0}) {
    const Points p = found(every(), w, no_tracks, turning(w.t_us, dps), 16);
    const double smear = dps * 0.016 * px_per_deg;
    CHECKF(std::fabs(p.blur / 16.0 - smear) < 0.1 + 0.01 * smear, "%.0f deg/s: smeared %.2f px, said %.2f", dps, smear, p.blur / 16.0);
    CHECKF((p.say == Say::BLURRED) == (smear > bound) && (p.n == 0) == (smear > bound), "%.0f deg/s, %.2f px: say %d, %d points", dps, smear, (int)p.say, p.n);
  }
  // the gyro silent, or the sensor: not known, and the picture is taken as it is
  CHECK(found(every(), w, no_tracks, no_samples, 16).blur == 0xFFFF);
  const Points unexposed = found(every(), w, no_tracks, turning(w.t_us, 120), 0);
  CHECK(unexposed.blur == 0xFFFF && unexposed.say == Say::OK && unexposed.n > 0);
  // samples from long ago say nothing of this picture
  CHECK(found(every(), w, no_tracks, turning(w.t_us - 500000, 120), 16).blur == 0xFFFF);

  // The same room at a tenth of the light: its corners are still there, where the lit room has them.
  const Points lit = found(every(), w);
  const auto near = [&lit](const Points& p) {
    int n = 0;
    for (int i = 0; i < p.n; i++) {
      bool any = false;
      for (int k = 0; k < lit.n && !any; k++) any = std::hypot((p.of[i].x - lit.of[k].x) / 16.0, (p.of[i].y - lit.of[k].y) / 16.0) <= 1.5;
      n += any;
    }
    return n;
  };
  made::Seeing dim;
  dim.light = 0.1;
  made::Made dark;
  CHECK(made::named("pan", 3, body(), &dark, nullptr, &dim));
  const Points d = found(every(), picture(*dark.scene, 30));
  CHECKF(d.say == Say::OK && d.level < 14 && d.n * 2 >= lit.n && near(d) * 10 >= d.n * 7, "dim: say %d, level %d, %d points (%d lit), %d where the lit room's are",
         (int)d.say, d.level, d.n, lit.n, near(d));
  // ... and his own dim room (b58) as his sensor has it with the frame's whole length of light: a gain of 15.5 and its noise.
  // Fewer, and still the room's.
  const double gain = body().numbers.model.camera.gain_most;
  camera::Exposure registers = sight::exposed(15);
  registers.gain_q4 = (uint16_t)(16 * gain);
  const auto found_at_gain = [&](const Working& p) {
    Points out;
    kilo::vision::points(every(), p, no_tracks, no_samples, unsent, sight::lit(every(), p, registers), work, &out);
    return out;
  };
  made::Seeing his_dim;
  const double longer = 61.6 / body().numbers.loops.light.turn_least_ms;  // (than the sensor's automatics gave it)
  his_dim.light = made::Seeing::kDim * gain * longer, his_dim.noise = 8 * kilo::vision::noise_at(body(), gain, 30);
  made::Made noisy;
  CHECK(made::named("pan", 3, body(), &noisy, nullptr, &his_dim));
  const Points n = found_at_gain(picture(*noisy.scene, 30));
  CHECKF(n.say == Say::OK && n.level < 40 && n.n >= 20 && near(n) * 10 >= n.n * 7, "his dim room: say %d, level %d, %d points, %d where the lit room's are", (int)n.say,
         n.level, n.n, near(n));
  // Nothing but that noise (a covered lens): too dark, and no corner of noise.
  made::Seeing covered = his_dim;
  covered.light = 0;
  made::Made black;
  CHECK(made::named("pan", 3, body(), &black, nullptr, &covered));
  const Points none_there = found_at_gain(picture(*black.scene, 30));
  CHECKF(none_there.say == Say::DARK && none_there.n == 0, "covered: say %d, %d points", (int)none_there.say, none_there.n);
  // ... nor when the bound for too dark is taken away: the corner's own bound keeps the noise out
  ModelNumbers loose = every().numbers;
  loose.model.points.dark_spread = 0;
  Points still_none;
  const Working blackness = picture(*black.scene, 30);
  kilo::vision::points(*body_with(loose), blackness, no_tracks, no_samples, unsent, sight::lit(*body_with(loose), blackness, registers), work, &still_none);
  CHECKF(still_none.say == Say::OK && still_none.n <= 2, "noise alone: %d points", still_none.n);

  Working small = w;
  small.width = 160, small.height = 120;
  const Points none = found(every(), small);
  CHECK(none.say == Say::NO_PICTURE && none.n == 0);
}

}  // namespace

int main() {
  test_found_again();
  test_spread();
  test_turns();
  test_says();
  return report("test_points");
}
