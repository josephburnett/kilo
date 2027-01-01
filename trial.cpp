#pragma GCC diagnostic ignored "-Wunused-function"
#define main explore_main
#include "tests/test_explore.cpp"
#undef main
#include "taken.h"
#ifdef WHY
namespace kilo { namespace map { extern int g_why[8]; } }
#endif
namespace {
bool ours(const ExploreRig& r) { return r.mind.walker().active() && r.mind.kilo().now.owner.asker() == (uint8_t)request::Asker::Behaviour; }
// a slide or carry in the furnished room
void carry(int state, double steep, uint32_t seed, double dist, double turn, uint32_t ms, bool felt, double after_s, double watch_s) {
  ExploreRig r(cfg());
  r.floor_steep = steep;
  furnished(r);
  r.build(seed);
  begin(r);
  Taken taken;
  const auto run = [&](double s) { for (uint32_t t = 0; t < s * 1000; t += 4) r.pass(), taken.look(r); };
  run(60);
  const auto& k = r.mind.kilo();
  if (state == 0) r.fall(40, -150, -50), run(2);
  const auto holds = [&] { return state == 0 ? k.around->here.lost && k.around->footing.n > 4 : !k.around->here.lost && k.around->footing.any() && k.around->footing.n > 4 && !r.mind.walker().active(); };
  for (uint32_t w = 0; w < 60000 && !holds(); w += 4) r.pass(), taken.look(r);
  run(after_s);
  const bool held = holds();
  double to_x = r.x, to_y = r.y, room = -1;
  for (double way = 0; way < 360; way += 45) {
    const double x = r.x + dist * std::cos(way * M_PI / 180), y = r.y + dist * std::sin(way * M_PI / 180);
    double clear = 0;
    while (clear < 600 && !r.blocked(x, y, clear + 20)) clear += 20;
    if (clear > room) room = clear, to_x = x, to_y = y;
  }
  const int had = k.around->footing.n;
  const uint32_t lg = r.worker->gridded().footed.let_go;
  if (dist > 0) { r.hand = {to_x, to_y, r.heading + turn, (double)ms, felt}; while (r.hand.left_ms > 0) r.pass(), taken.look(r); }
  const uint64_t down = r.body.clock.t;
  if (std::getenv("SH")) { const map::Estimate& e = r.worker->estimate(); const map::Footed& f = r.worker->gridded().footed;
    std::printf("S true %.1f %.1f %.2f est %.1f %.1f %.2f at %d %.1f %.1f %.1f held %.1f %.1f %.2f since %.1f unseen %u placed %d\n", r.x, r.y, r.heading, e.x*e.scale, e.y*e.scale, e.th*57.3, f.at.any, f.at.time_s, f.at.x*e.scale, f.at.y*e.scale, e.held.x*e.scale, e.held.y*e.scale, e.held.th*57.3, e.held_since_s>1e9?-1:e.held_since_s, f.unseen, e.last_placed); }
  const double g0 = r.gone_mm + r.turned_deg;
  double first = -1, old_s = -1; int old = 0;
  for (uint32_t t = 0; t < watch_s * 1000; t += 4) {
    r.pass(), taken.look(r);
    if (std::getenv("SH") && t % 2000 == 0) { const map::Estimate& e = r.worker->estimate(); const map::Footed& f = r.worker->gridded().footed;
std::printf("Z %2u s true %.0f est %.0f held %.0f since %.1f says %d lost %d placed %d | unseen %u at %d %.1f n %d handled %u let_go %u leg %.0f left %.0f act %d\n", t / 1000, r.x, e.x*e.scale, e.held.x*e.scale, e.held_since_s > 1e9 ? -1 : e.held_since_s, e.says_n, e.lost, e.last_placed, f.unseen, f.at.any, f.at.time_s, f.now.n, e.handled, f.let_go, map::footing_leg(k.body.numbers, f.now, 250).mm, map::footing_turn(k.body.numbers, f.now, 180), r.worker->chosen().now.act); }
    if (!ours(r)) continue;
    if (first < 0) first = t / 1000.0;
    const int o = taken.before(down);
    if (o > old && std::getenv("SH")) for (const auto& q : taken.of) if (q.in && q.at_us < down) std::printf("Z OLD kind %d at %.2f (down %.2f, now %.2f) %.1f %.1f | he %.1f %.1f %.2f carried %.1f\n", q.spot.kind, q.at_us / 1e6, down / 1e6, r.body.clock.t / 1e6, q.spot.x, q.spot.y, r.worker->gridded().footed.now.x, r.worker->gridded().footed.now.y, r.worker->gridded().footed.now.th, r.worker->gridded().footed.now.carried);
    if (o > old) { if (old == 0) old_s = t / 1000.0; old = o; }
  }
  std::printf("C | state %d steep %2.0f seed %2u %3.0f mm %3.0f deg %5u ms felt %d | held %d had %2d | let go %u | first %6.1f OLD %d at %.1f | gone %.0f bumps %d\n", state, steep, seed, dist, turn, ms, felt, held, had,
              r.worker->gridded().footed.let_go - lg, first, old, old_s, r.gone_mm + r.turned_deg - g0, r.bumps);
}
// a small table's top, slid towards where he faces
void table(double steep, uint32_t seed, double dist, double after_s) {
  ExploreRig r(cfg());
  r.floor = {-260, -220, (double)(190 + 15 * (seed % 5)), 220, false};
  r.floor_steep = steep;
  r.build(seed);
  begin(r);
  Taken taken;
  const auto one = [&] { r.pass(), taken.look(r); };
  for (uint32_t t = 0; t < 20000 + after_s * 1000; t += 4) one();
  const auto& k = r.mind.kilo();
  const auto& p = k.body.numbers.params;
  const auto inside = [&](double x, double y, double deg) {
    const double a = deg * M_PI / 180; double least = 1e9;
    for (int i = 0; i < 4; i++) {
      const double ahead = i < 2 ? 0 : -(double)p.leg_lb_mm, left = (i % 2 == 0 ? 0.5 : -0.5) * p.leg_w_mm;
      least = std::min(least, r.floor.inside(x + std::cos(a) * ahead - std::sin(a) * left, y + std::sin(a) * ahead + std::cos(a) * left));
    }
    return least;
  };
  const auto ready = [&] {
    const double a = r.heading * M_PI / 180;
    return !k.around->here.lost && k.around->footing.n > 6 && !r.mind.walker().active() && inside(r.x + dist * std::cos(a), r.y + dist * std::sin(a), r.heading) > 8 && map::footing_ahead(k.body.numbers, k.around->footing, 250) > 0;
  };
  for (uint32_t w = 0; w < 120000 && !ready(); w += 4) one();
  const bool ok = ready();
  const int d0 = r.drops;
  const double a = r.heading * M_PI / 180;
  if (ok && dist > 0) { r.hand = {r.x + dist * std::cos(a), r.y + dist * std::sin(a), r.heading, 1000, true}; while (r.hand.left_ms > 0) one(); }
  const uint64_t down = r.body.clock.t;
  const int d1 = r.drops; const double g0 = r.gone_mm;
  r.least_edge = 1e9;
  int old = 0;
  for (uint32_t t = 0; t < 90000; t += 4) { one(); if (std::getenv("SH") && t % 4000 == 0) { const map::Estimate& e = r.worker->estimate(); const map::Footed& f = r.worker->gridded().footed;
      std::printf("Z %2u s true %.0f est %.0f held %.0f since %.1f says %d lost %d placed %d | unseen %u at %d %.1f n %d answers %d let_go %u leg %.0f left %.0f act %d\n", t / 1000, r.x, e.x*e.scale, e.held.x*e.scale, e.held_since_s > 1e9 ? -1 : e.held_since_s, e.says_n, e.lost, e.last_placed, f.unseen, f.at.any, f.at.time_s, f.now.n, f.now.answers, f.let_go, map::footing_leg(k.body.numbers, f.now, 250).mm, map::footing_turn(k.body.numbers, f.now, 180), r.worker->chosen().now.act); }
    if (ours(r)) old = std::max(old, taken.before(down)); }
  std::printf("T | steep %2.0f seed %2u %3.0f mm after %.0f | ready %d | off before %d after %d nearest %.0f | OLD %d | gone %.0f\n", steep, seed, dist, after_s, ok, d0, r.drops - d1, r.least_edge, dist > 0 ? old : 0, r.gone_mm - g0);
}
// lifted (rocked) in a made room, or into another
void rooms(uint32_t seed, double steep, int kind, bool felt) {
  ExploreRig r(cfg());
  r.floor_steep = steep;
  made::Dice d(1000 + seed);
  const auto room = [&](uint32_t s) {
    r.floor = {-1000 - d.between(0, 600), -1000 - d.between(0, 600), 1000 + d.between(0, 900), 1000 + d.between(0, 600), true};
    r.things.clear();
    const int n = 2 + (int)(d.next() % 4);
    while ((int)r.things.size() < n) {
      Stands t{d.between(r.floor.x0 + 150, r.floor.x1 - 150), d.between(r.floor.y0 + 150, r.floor.y1 - 150), d.between(0, 90), d.between(100, 300), d.between(100, 300), d.between(100, 300)};
      if (std::hypot(t.x, t.y) > 480) r.things.push_back(t);
    }
    r.build(s);
  };
  room(seed + 200);
  begin(r);
  r.run_ms(40000 + (seed % 4) * 20000);
  const map::Estimate& e = r.worker->estimate();
  const double began = e.time_s; const uint32_t thrown0 = e.thrown;
  double said = -1;
  if (kind == 2) {
    r.lift(r.x, r.y, r.heading, felt);
    room(seed + 500);
    r.x = 0, r.y = 0, r.heading = d.between(-180, 180);
    r.followed.clear();
  } else if (kind == 1) r.fall(60, 80, d.between(-90, 90)), r.run_ms(12000);
  else {
    double tx = 0, ty = 0;
    for (int k = 0; k < 50; k++) { tx = r.x + d.between(-400, 400), ty = r.y + d.between(-400, 400); if (!r.blocked(tx, ty, 220)) break; tx = r.x, ty = r.y; }
    const double to = r.heading + d.between(-120, 120);
    r.lift(tx, ty, to, felt);
  }
  if (e.thrown != thrown0) said = 0;
  int in_hand_keys = 0;
  for (const map::Key& q : e.key) in_hand_keys += q.used && !q.adrift && q.time_s > began;
  const double at = r.gone_mm; const int b0 = r.bumps; const bool adrift0 = e.adrift;
  double first = -1, old_s = -1, off = 0, let_s = -1, found_key_age = 0; uint8_t lg = e.let_go; bool adr = e.adrift; double know_s = -1, know_off = -1;
  for (uint32_t t = 0; t < 180000; t += 4) {
    r.pass();
    if (first < 0 && r.gone_mm > at) first = t / 1000.0;
    if (e.let_go != lg) { lg = e.let_go; if (let_s < 0) let_s = t / 1000.0; }
    const double o = std::hypot(e.x * e.scale - r.x, e.y * e.scale - r.y);
    if (adr && !e.adrift && let_s < 0 && old_s < 0) old_s = t / 1000.0, off = o, found_key_age = e.ref < 0 ? 0 : e.key[e.ref].time_s - began;
    if (know_s < 0 && !e.astray() && !e.adrift && let_s < 0) know_s = t / 1000.0, know_off = o;
    adr = e.adrift;
  }
  // at the end: keyframes of both rooms in one map
  int before = 0, after = 0;
  for (const map::Key& q : e.key) if (q.used && !q.adrift) (q.time_s <= began ? before : after)++;
  std::printf("R | seed %2u steep %2.0f kind %d felt %d | said %d adrift %d, %d keyframes of the hand in his map | first %6.1f gone %5.0f | found %6.1f off %4.0f (keyframe %6.1f s from the hand's start) | let go %6.1f | end: %d keys before %d after, off %4.0f adrift %d | bumps %d\n",
              seed, steep, kind, felt, said == 0, adrift0, in_hand_keys, first, r.gone_mm - at, old_s, off, found_key_age, let_s, before, after, std::hypot(e.x * e.scale - r.x, e.y * e.scale - r.y), e.adrift, r.bumps - b0);
  (void)know_s, (void)know_off;
}
void far(double steep, uint32_t seed) {
  ExploreRig r(cfg());
  r.floor_steep = steep;
  furnished(r);
  r.build(seed);
  begin(r);
  const uint32_t lg = r.worker->gridded().footed.let_go;
  double lost = 0, first = -1;
  for (uint32_t t = 0; t < 600000; t += 4) { r.pass(); lost += r.worker->estimate().astray() ? 0.004 : 0; if (first < 0 && r.gone_mm > 0) first = t / 1000.0; }
#ifdef WHY
  std::printf("why ok %d few-in %d unsure %d | no6 chain %d, few placed of many %d, few at all %d\n", kilo::map::g_why[0], kilo::map::g_why[1], kilo::map::g_why[2], kilo::map::g_why[4], kilo::map::g_why[5], kilo::map::g_why[6]);
#endif
  std::printf("F | steep %2.0f seed %2u | gone %5.0f mm turned %5.0f deg in 10 min, first %5.1f | lost %3.0f s | let go %u | bumps %d\n", steep, seed, r.gone_mm, r.turned_deg, first, lost, r.worker->gridded().footed.let_go - lg, r.bumps);
}
}  // namespace
void trace(double steep, uint32_t seed, double secs, double slide_at, double dist) {
  ExploreRig r(cfg());
  r.floor_steep = steep;
  furnished(r);
  r.build(seed);
  begin(r);
  uint32_t n = 0;
  for (uint32_t t = 0; t < secs * 1000; t += 4) {
    if (slide_at > 0 && t == (uint32_t)(slide_at * 1000)) r.hand = {r.x + dist, r.y, r.heading, 1000, true};
    r.pass();
    const map::Estimate& e = r.worker->estimate(); const map::Footed& f = r.worker->gridded().footed;
    if (e.pictures == n) continue;
    n = e.pictures;
    int in = 0, foll = 0, pl = 0;
    for (int i = 0; i < e.last_n; i++) if (e.last[i].slot >= 0) { foll++; pl += e.landmark[e.last[i].slot].placed(); }
    (void)in;
    { int why = 0; const auto& u = f; double best = 1e9, late = 1e9; for (int i = 0; i < e.says_n; i++) { if (e.says[i].since_s <= u.at.time_s) best = std::min(best, e.says[i].sd_mm); else late = std::min(late, e.says[i].sd_mm); }
      why = !u.at.any ? 1 : e.says_n == 0 ? 2 : best > 1e8 ? 3 : best > 7.5 ? 4 : 5; int oldv = 0, olda = 0; { map::Camera cam = map::camera_at(e.x, e.y, e.th, e.last_view, e.scale); const state::Body& bd = r.mind.kilo().body;
      for (const map::Landmark& l : e.landmark) { if (!l.placed() || !e.by_now(l) || std::max(l.since_s, e.key[l.key].since_s) > f.at.time_s) continue; olda++; if (l.track != map::kNoTrack) continue; const map::Key& q = e.key[l.key]; map::Camera kc = map::camera_at(q.x, q.y, q.th, q.view, e.scale); float u, v; if (map::landing(bd, kc, cam, l.m, l.rho, &u, &v, nullptr, nullptr, nullptr) && u > 8 && v > 8 && u < map::kWide - 8 && v < map::kHigh - 8) oldv++; } }
      int ob = olda ? (oldv >= 10 ? 2 : oldv > 0 ? 1 : 0) : -1;
      std::printf("Y%d%s:%d oldall %d inview %d first %.1f sd %.1f late %.1f ", why, f.now.unseen ? "u" : "k", ob, olda, oldv, e.says_n ? e.says[0].since_s : -1, best, late); }
    std::printf("U%d un%u lg%.0f tk%d P %7.2f true %5.0f %5.0f %5.1f est %6.1f %6.1f %6.2f | pan %4.0f tilt %4.0f | tracks %2d followed %2d placed %2d held %2d | lost %d adr %d since %6.1f broke %6.1f at %d %6.1f | n %2d let_go %u | act %d walk %d\n", f.now.unseen, f.unseen, map::footing_leg(r.mind.kilo().body.numbers, f.now, 250).mm, (int)r.mind.kilo().now.off_feet.by, e.time_s, r.x, r.y, r.heading, e.x * e.scale, e.y * e.scale, e.th * 57.296,
                e.heard.head.pan, e.heard.head.tilt, e.last_n, foll, pl, e.last_placed, e.lost, e.adrift, e.held_since_s > 1e9 ? -1 : e.held_since_s, e.broke_s > 1e9 ? -1 : e.broke_s, f.at.any, f.at.time_s, f.now.n, f.let_go, r.worker->chosen().now.act, r.mind.walker().active());
  }
}
int main(int, char** v) {
  if (std::string(v[1]) == "trace") { trace(atof(v[4]), atoi(v[2]), atof(v[5]), atof(v[6]), atof(v[7])); return 0; }
  const auto f = [&](int i) { return atof(v[i]); };
  const std::string m = v[1];
  for (int s = atoi(v[2]); s <= atoi(v[3]); s++) {
    if (m == "carry") carry((int)f(4), f(5), s, f(6), f(7), (uint32_t)f(8), f(9) != 0, f(10), f(11));
    if (m == "table") table(f(4), s, f(5), f(6));
    if (m == "rooms") rooms(s, f(4), (int)f(5), f(6) != 0);
    if (m == "far") far(f(4), s);
    std::fflush(stdout);
  }
}
