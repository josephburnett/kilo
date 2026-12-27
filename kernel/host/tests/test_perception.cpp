// Perception: the ultrasonic's and the IMU's detectors on made-up traces of a quiet robot (attitude +-0.3 deg
// and gyro +-2 deg/s at 25 Hz, ranges +-5 mm at 12.5 Hz) that is approached, tilted, tapped, stroked, lifted
// and bumped: which events come, when, and what state is left. The one range and the one stillness are fed with
// them, as the mind feeds them. Then the flag view (Percepts), the stillness and the range by hand.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "perception/percepts.h"
#include "perception/range.h"
#include "perception/stillness.h"
#include "tests/check.h"
#include "util/seeded_random.h"

using namespace kilo;
using namespace kilo::perception;

namespace {

constexpr double kUsDt = 0.08, kImuDt = 0.04;
constexpr double kPi2 = 6.283185307179586;
constexpr double kNoEcho = -1;

using Events = std::vector<PerceptEvent>;

int count(const Events& ev, Percept k) {
  int n = 0;
  for (const PerceptEvent& e : ev) n += e.kind == k;
  return n;
}

bool are(const Events& ev, std::vector<Percept> want) {
  bool same = ev.size() == want.size();
  for (size_t i = 0; same && i < ev.size(); i++) same = ev[i].kind == want[i];
  if (!same) {
    std::printf("  events:");
    for (const PerceptEvent& e : ev) std::printf(" %s@%.2f", percept_name(e.kind), e.t);
    std::printf("\n");
  }
  return same;
}

void take(Events& out, const PerceptEvents& e) { out.insert(out.end(), e.e, e.e + e.n); }

const ModelNumbers kNumbers;
const double kAhead = kNumbers.loops.range.ahead_min_mm;  // the room of a slow walk

// The stillness fed an attitude sample, as its TELEMETRY.
void feed_still(Stillness& still, const ImuSample& s) {
  kilo_telemetry_t m = {};
  m.pitch = (int16_t)std::lround(s.pitch * 16);
  m.roll = (int16_t)std::lround(s.roll * 16);
  m.rate_pitch = (int16_t)std::lround(s.rates[0] * 16);
  m.rate_roll = (int16_t)std::lround(s.rates[1] * 16);
  m.rate_yaw = (int16_t)std::lround(s.rates[2] * 16);
  still.on_telemetry((uint64_t)std::llround(s.t * 1e6), m);
}

// ---- the ultrasonic ----------------------------------------------------------------------------

struct Ranges {
  SeededRandom rng;
  std::vector<double> d;
  explicit Ranges(uint64_t seed) : rng(seed) {}
  double noisy(double v) { return v + rng.uniform(-5, 5); }
  Ranges& hold(double mm, int n) {
    for (int i = 0; i < n; i++) d.push_back(noisy(mm));
    return *this;
  }
  Ranges& to(double from, double mm, double mm_s) {  // moving at mm_s
    double step = (mm > from ? 1 : -1) * mm_s * kUsDt;
    for (double v = from + step; step > 0 ? v < mm : v > mm; v += step) d.push_back(noisy(v));
    return *this;
  }
};

// The detector on the one range.
struct Us : UltrasonicDetector {
  Range range{kNumbers};
  Approach approach{kNumbers};
};

Events feed(Us& det, const std::vector<double>& d) {
  Events out;
  for (size_t i = 0; i < d.size(); i++) {
    PerceptEvents e;
    const double t = (double)i * kUsDt;
    det.range.feed(t, d[i] != kNoEcho ? (uint16_t)std::lround(d[i]) : 0, true, 0, kAhead);
    det.approach.feed(t, det.range, 0, 0, 0, 0);
    static_cast<UltrasonicDetector&>(det).feed(t, det.range, det.approach, e);
    take(out, e);
  }
  return out;
}

void test_ranges() {
  for (double base : {800.0, 300.0, 1500.0}) {  // nothing moves
    Ranges r(1);
    Us det;
    CHECK(feed(det, r.hold(base, 400).d).empty() && !det.approaching() && !det.near());
    CHECK(std::fabs(det.range.mm() - base) < 5);
  }
  {  // a hand comes at 400 mm/s, stays, and is withdrawn
    Ranges r(2);
    r.hold(1200, 30).to(1200, 100, 400).hold(100, 20).hold(800, 20);
    Us det;
    Events ev = feed(det, r.d);
    CHECK(are(ev, {Percept::Approaching, Percept::Near, Percept::Clear}));
    CHECK(ev[0].t < 30 * kUsDt + 1.0 && ev[0].has_b && ev[0].b > 250 && ev[0].b < 550);  // the speed
    CHECK(ev[1].has_a && ev[1].a < 150 && !ev[2].no_echo && ev[2].a > 400 && det.clear() && !det.near());
  }
  {  // slowly (50 mm/s): no approach
    Ranges r(3);
    Us det;
    CHECK(count(feed(det, r.to(1000, 400, 50).d), Percept::Approaching) == 0);
  }
  {  // somebody steps across: a jump, not an approach
    Ranges r(4);
    Us det;
    Events ev = feed(det, r.hold(2000, 30).hold(500, 8).hold(2000, 30).d);
    CHECK(count(ev, Percept::Approaching) == 0 && count(ev, Percept::Near) == 0);
  }
  {  // single dropouts and single short echoes
    Ranges r(5);
    r.hold(700, 200);
    for (int i = 0; i < 200; i++) r.d[i] = i % 17 == 0 ? kNoEcho : i % 23 == 0 ? 60 : r.d[i];
    Us det;
    CHECK(feed(det, r.d).empty());
  }
  {  // dropouts while near: near holds until a second without any echo
    std::vector<double> d(10, 100.0);
    d.insert(d.end(), {kNoEcho, 100, kNoEcho, kNoEcho, 100});
    d.insert(d.end(), 20, kNoEcho);
    Us det;
    Events ev = feed(det, d);
    CHECK(are(ev, {Percept::Near, Percept::Clear}));
    CHECK(ev[1].no_echo && !ev[1].has_a && ev[1].t - 14 * kUsDt >= 1.0 - 1e-9 && ev[1].t - 14 * kUsDt < 1.2);
  }
  {  // between near's two thresholds: no chatter
    Ranges r(6);
    Us det;
    CHECK(are(feed(det, r.hold(120, 10).hold(175, 100).d), {Percept::Near}) && det.near());
  }
  {  // three approaches in a row: an event each, no two within the cooldown
    Ranges r(7);
    for (int k = 0; k < 3; k++) r.hold(1500, 10).to(1500, 1050, 300);
    Us det;
    Events ev = feed(det, r.d);
    double last = -10;
    for (const PerceptEvent& e : ev)
      if (e.kind == Percept::Approaching) {
        CHECK(e.t - last >= 2.0);
        last = e.t;
      }
    CHECK(count(ev, Percept::Approaching) >= 2);
  }
}

// ---- the IMU -----------------------------------------------------------------------------------

using Shape = std::function<double(double)>;

struct Trace {
  SeededRandom rng;
  double t = 0, pitch0, roll0;
  std::vector<ImuSample> rows;
  explicit Trace(uint64_t seed, double pitch = 0.9, double roll = -2.7) : rng(seed), pitch0(pitch), roll0(roll) {}
  Trace& add(double seconds, Shape p = nullptr, Shape r = nullptr, uint16_t flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED,
             int mode = KILO_MODE_IDLE) {
    int n = (int)std::lround(seconds / kImuDt);
    for (int i = 0; i < n; i++, t += kImuDt) {
      double u = i * kImuDt;
      ImuSample s = {};
      s.t = t;
      s.pitch = pitch0 + (p ? p(u) : 0) + rng.uniform(-0.3, 0.3);
      s.roll = roll0 + (r ? r(u) : 0) + rng.uniform(-0.3, 0.3);
      s.has_rates = s.has_flags = true;
      for (double& g : s.rates) g = rng.uniform(-2, 2);
      s.flags = flags;
      s.mode = mode;
      rows.push_back(s);
    }
    return *this;
  }
  Events run(ImuDetector& det) const {
    Events out;
    Stillness still(kNumbers);
    for (const ImuSample& s : rows) {
      PerceptEvents e;
      feed_still(still, s);
      det.feed(s, still, e);
      take(out, e);
    }
    return out;
  }
};

Shape ramp(double target, double rise) {
  return [=](double u) { return target * std::fmin(1.0, u / rise); };
}
Shape level(double v) {
  return [=](double) { return v; };
}
// A tap: up within two samples, gone within four.
double tap(double u, double peak) { return u < 0 ? 0 : u < 0.04 ? peak * 0.6 : u < 0.08 ? peak : u < 0.12 ? peak * 0.4 : 0; }

// The tilts and levels among the events, with their directions.
std::vector<TiltDirection> tilts(const Events& ev) {
  std::vector<TiltDirection> out;
  for (const PerceptEvent& e : ev)
    if (e.kind == Percept::Tilted || e.kind == Percept::Level) out.push_back(e.direction);
  return out;
}
const std::vector<TiltDirection> kNoseThenLeft = {TiltDirection::NoseUp, TiltDirection::None, TiltDirection::LeftUp,
                                                  TiltDirection::None};

void test_quiet_and_tilts() {
  for (uint64_t seed = 0; seed < 5; seed++) {
    ImuDetector det;
    CHECK(Trace(seed).add(60).run(det).empty() && !det.tilted() && !det.picked_up() && !det.pet());
  }
  {  // held nose up, back, then left side up, back
    Trace tr(1);
    tr.add(5);
    tr.add(1.5, ramp(-75, 1)).add(3, level(-75)).add(1, [](double u) { return -75 + 75 * u; }).add(4);
    tr.add(1.5, nullptr, ramp(-85, 1)).add(3, nullptr, level(-85)).add(1, nullptr, [](double u) { return -85 + 85 * u; });
    tr.add(4);
    ImuDetector det;
    Events ev = tr.run(det);
    CHECK(tilts(ev) == kNoseThenLeft);
    CHECK(count(ev, Percept::PickedUp) == 2 && count(ev, Percept::PutDown) == 2 && !det.tilted() && !det.picked_up());
    // what level is was learned from the quiet start
    CHECK(std::fabs(det.ref_pitch() - 0.9) < 0.3 && std::fabs(det.ref_roll() + 2.7) < 0.3);
  }
  {  // sitting, nose 20 deg up: no tilt, told or learned
    ImuDetector told, learned;
    told.set_reference(-20, 0);
    CHECK(Trace(2, -20, 0).add(10).run(told).empty());
    CHECK(count(Trace(2, -20, 0).add(10).run(learned), Percept::Tilted) == 0);
  }
  {  // 0.3 s of tilt is not one
    ImuConfig cfg;
    cfg.pickup_deg = 90;
    ImuDetector det(cfg);
    CHECK(count(Trace(3).add(3).add(0.3, level(30)).add(3).run(det), Percept::Tilted) == 0);
  }
  {  // one sample a second, no rates, flags or mode: tilts alone
    ImuDetector det;
    Stillness still(kNumbers);
    Events ev;
    for (int i = 0; i < 40; i++) {
      ImuSample s = {};
      s.t = i;
      s.pitch = i >= 14 && i <= 19 ? -74 : 0.9;
      s.roll = i >= 24 && i <= 28 ? -88 : -2.7;
      s.mode = -1;
      PerceptEvents e;
      feed_still(still, s);
      det.feed(s, still, e);
      take(ev, e);
    }
    CHECK(tilts(ev) == kNoseThenLeft && ev.size() == 4);
  }
}

void test_touches() {
  {  // two taps, one each way
    Trace tr(4);
    tr.add(3).add(0.2, [](double u) { return tap(u, 3); }).add(2);
    tr.add(0.2, nullptr, [](double u) { return tap(u, -2.5); }).add(2);
    ImuDetector det;
    Events ev = tr.run(det);
    CHECK(are(ev, {Percept::Tap, Percept::Tap}));
    CHECK(ev[0].b >= 2.0 && ev[0].b <= 3.6 && ev[0].c > 0 && ev[0].c <= 0.35 && std::fabs(ev[0].a - 3) < 0.09);
  }
  {  // stroked: 1.5 deg of rocking at 1 Hz for 6 s
    ImuDetector det;
    Trace tr(5);
    tr.add(3).add(6, [](double u) { return 1.5 * std::sin(kPi2 * u); });
    Events ev = tr.run(det);
    CHECK(det.pet());
    int pets = count(ev, Percept::Pet);
    CHECKF(pets >= 1 && pets <= 2 && (int)ev.size() == pets, "%d pets of %zu events", pets, ev.size());
    ImuDetector over;
    tr.add(7).run(over);
    CHECK(!over.pet());
  }
  {  // lifted limp, handled, put down
    Shape wander = [](double u) { return 8 * std::sin(kPi2 * 0.4 * u) + 4 * std::sin(kPi2 * 1.1 * u); };
    Trace tr(6);
    tr.add(3, nullptr, nullptr, 0).add(4, wander, [&](double u) { return 0.5 * wander(u + 1); }, 0).add(4, nullptr, nullptr, 0);
    ImuDetector det;
    Events ev = tr.run(det);
    CHECK(!ev.empty() && ev[0].kind == Percept::PickedUp && !ev[0].servos_powered);
    CHECK(count(ev, Percept::PutDown) >= 1 && !det.picked_up());
  }
  {  // bumped over 20 deg in 0.12 s
    ImuConfig cfg;
    cfg.pickup_deg = 90;
    ImuDetector det(cfg);
    Trace tr(7);
    tr.add(3).add(0.5, nullptr, ramp(20, 0.12)).add(3, nullptr, [](double u) { return 20 - 20 * std::fmin(1, u / 2); });
    Events ev = tr.add(2).run(det);
    CHECK(count(ev, Percept::Startle) == 1 && count(ev, Percept::Tap) == 0);
  }
  {  // spun: the gyro alone
    ImuDetector det;
    Trace tr(8);
    tr.add(3.2);
    tr.rows[60].rates[2] = 300;
    CHECK(are(tr.run(det), {Percept::Startle}));
  }
  {  // the same shapes while he moves himself are his own
    ImuDetector det;
    Trace tr(9);
    tr.add(3).add(3, [](double u) { return 1.5 * std::sin(kPi2 * u) + tap(u - 1, 4); }, nullptr,
                  KILO_TELEMETRY_FLAGS_SERVOS_POWERED | KILO_TELEMETRY_FLAGS_STREAM, KILO_MODE_STREAM);
    CHECK(tr.add(0.5).run(det).empty());
  }
}

// ---- the flag view, from TELEMETRY -------------------------------------------------------------

void test_percepts() {
  {  // TELEMETRY's units
    kilo_telemetry_t m = {};
    m.pitch = 16 * 3;
    m.roll = -16 * 2;
    m.rate_pitch = 32;
    m.mode = KILO_MODE_IDLE;
    m.flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED | KILO_TELEMETRY_FLAGS_DIST_FRESH;
    Sample s = sample_from_telemetry(m, 1.0);
    CHECK(s.t == 1 && s.pitch == 3 && s.roll == -2 && s.has_rates && s.rates[0] == 2);
  }
  struct Fed : Percepts {
    Range range{kNumbers};
    Approach approach{kNumbers};
    Stillness still{kNumbers};
    const PerceptEvents& tell(const kilo_telemetry_t& m, double t) {
      range.feed(t, m.dist_mm, (m.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0, 0, kAhead);
      approach.feed(t, range, 0, 0, 0, 0);
      still.on_telemetry((uint64_t)std::llround(t * 1e6), m);
      return update(m, t, range, approach, still);
    }
  };
  Fed pc;
  CHECK(!pc.has_t() && !pc.near() && !pc.tap() && !pc.startle());
  // a hand comes to 80 mm; the board has a new range every second TELEMETRY
  Events ev;
  kilo_telemetry_t m = {};
  m.pitch = 14;
  m.roll = -43;
  m.mode = KILO_MODE_IDLE;
  int d = 1000;
  for (int i = 0; i < 200; i++) {
    bool fresh = i % 2 == 0;
    if (fresh && i > 50) d = d - 30 > 80 ? d - 30 : 80;
    m.dist_mm = (uint16_t)d;
    m.flags = (uint16_t)(KILO_TELEMETRY_FLAGS_SERVOS_POWERED | (fresh ? KILO_TELEMETRY_FLAGS_DIST_FRESH : 0));
    take(ev, pc.tell(m, i * kImuDt));
    CHECK(pc.update(m, i * kImuDt, pc.range, pc.approach, pc.still).n == 0);  // the same TELEMETRY again adds nothing
  }
  CHECK(are(ev, {Percept::Approaching, Percept::Near}) && pc.near() && !pc.clear());
  CHECK(pc.range.mm() == 80 && pc.recent_count() == 2 && pc.recent_event(1).kind == Percept::Near);
  double at;
  CHECK(pc.last_event_time(Percept::Near, &at) && at == ev[1].t && !pc.last_event_time(Percept::Tap, &at));
  // a startle reads true for a second
  Fed st;
  m.dist_mm = 0;
  for (int i = 0; i < 120; i++) {
    m.rate_yaw = i == 60 ? 300 * 16 : 0;
    m.batt_mv = (uint16_t)(7000 + i);  // (each a TELEMETRY of its own)
    const PerceptEvents& e = st.tell(m, i * kImuDt);
    CHECK((e.n == 1) == (i == 60));
    if (i == 60 || i == 80) CHECK(st.startle());
  }
  CHECK(!st.startle() && st.last_event_time(Percept::Startle, &at) && std::fabs(at - 60 * kImuDt) < 1e-9);
}

// ---- the stillness and the range by hand -------------------------------------------------------

// The one stillness: each bound on its own rates, runs that break and begin again, the floor's drift, and the
// attitude's movement over the window.
void test_stillness() {
  const auto& n = kNumbers.loops.still;
  const int16_t rest = (int16_t)(kNumbers.fall.still_dps * 16), floor = (int16_t)(n.floor_dps * 16),
                level = (int16_t)(n.level_dps * 16), calm = (int16_t)(n.calm_deg * 16);
  const uint64_t window = (uint64_t)n.window_ms * 1000u;
  const uint32_t enough = (uint32_t)n.window_min_readings;
  Stillness s(kNumbers);
  CHECK(!s.still(Still::Rest) && s.for_us(Still::Rest, 1000000) == 0);
  uint64_t t = 1000000;
  auto feed = [&](int16_t rp, int16_t rr, int16_t ry, int16_t pitch = 0, int16_t roll = 0) {
    kilo_telemetry_t tm{};
    tm.rate_pitch = rp, tm.rate_roll = rr, tm.rate_yaw = ry, tm.pitch = pitch, tm.roll = roll;
    s.on_telemetry(t += 40000, tm);
  };
  for (int i = 0; i < 5; i++) feed(0, 0, 0);
  for (int k = 0; k < (int)Still::kCount; k++)
    CHECKF(s.readings((Still)k) == 5 && s.for_us((Still)k, t) == 160000, "bound %d: %u", k, s.readings((Still)k));
  CHECK(s.for_us(Still::Rest, t + 7000) == 167000);  // up to when it is asked
  feed(0, 0, rest);  // turning only: neither at rest nor as on a floor; the roll and the level do not ask the yaw
  CHECK(!s.still(Still::Rest) && !s.still(Still::Floor) && s.readings(Still::Roll) == 6 && s.readings(Still::Level) == 6);
  CHECK(s.rate_a16() == rest);
  feed((int16_t)-rest, 0, 0);
  CHECK(!s.still(Still::Rest) && !s.still(Still::Level) && s.still(Still::Roll));
  feed(0, (int16_t)-rest, 0);
  CHECK(!s.still(Still::Roll));
  feed((int16_t)(rest - 1), 0, 0);  // at rest, not as on a floor
  CHECK(s.readings(Still::Rest) == 1 && s.for_us(Still::Rest, t) == 0 && !s.still(Still::Floor));
  feed((int16_t)(floor - 1), 0, 0);
  CHECK(s.still(Still::Floor) && (floor <= level || !s.still(Still::Level)));
  // a slow lean, every rate small: at rest all along, and no floor's stillness once it is past the drift
  Stillness fresh(kNumbers);
  s = fresh;
  int16_t step = (int16_t)(n.floor_drift_deg * 16 / 4);
  for (int i = 0; i < 4; i++) feed(0, 0, 0, (int16_t)(i * step));
  CHECK(s.readings(Still::Floor) == 4);
  feed(0, 0, 0, (int16_t)(4 * step));
  CHECK(!s.still(Still::Floor) && s.readings(Still::Rest) == 5);
  feed(0, 0, 0, (int16_t)(4 * step));  // from where he is now
  CHECK(s.readings(Still::Floor) == 1);
  // how far the attitude moved, over the window only
  s = fresh;
  feed(0, 0, 0, 500, 0);
  CHECK(s.moved(t, window).readings == 1 && !s.calm(t, window));  // too few to say
  t += window;
  for (uint32_t i = 0; i < enough; i++) feed(0, 0, 0, (int16_t)(i % 2 ? 10 : -10), (int16_t)(i == 1 ? 35 : 0));
  const Moved m1 = s.moved(t, window);
  CHECKF(m1.readings == enough && m1.a16 == 35 && m1.span_us == (enough - 1) * 40000u, "moved %d",
         (int)m1.a16);
  CHECK(s.moved(t + 2 * window, window).readings == 0);
  // calm: under the bound over nearly the whole of the time asked, not over a part of it nor at the bound
  s = fresh;
  for (int i = 0; i <= 25; i++) feed(0, 0, 0, (int16_t)(i % 2 ? calm - 1 : 0));
  CHECK(s.calm(t, 1000000) && !s.calm(t, 1500000));
  feed(0, 0, 0, (int16_t)calm);
  CHECK(!s.calm(t, 1000000));
}

// What of the closing is his own: the same ranges, by what he was doing.
void test_his_own_motion() {
  struct Own {
    double yaw_dps, pan, down, ahead_mm_s;  // pan, down: deg/s of their own
  };
  auto run = [](double closing, Own own, double* left) {
    Range r(kNumbers);
    Approach a(kNumbers);
    uint8_t worst = KILO_APPROACH_STATE_NO_RANGE;
    for (int i = 0; i < 50; i++) {
      const double t = i * kImuDt;
      r.feed(t, (uint16_t)std::lround(1500 - closing * t), i % 2 == 0, 0, kAhead);
      a.feed(t, r, own.yaw_dps, own.pan * t, own.down * t, own.ahead_mm_s * t);
      if (a.state() > worst) worst = a.state();
    }
    *left = a.left_mm_s();
    return worst;
  };
  const double limit = kNumbers.loops.range.approach_mm_s, turn = 3 * kNumbers.loops.range.own_sweep_deg;
  double left = 0;
  CHECK(run(2 * limit, {}, &left) == KILO_APPROACH_STATE_APPROACHING && std::fabs(left - 2 * limit) < 15);
  // he walks up to it as fast; something comes while he walks
  CHECK(run(2 * limit, {0, 0, 0, 2 * limit}, &left) == KILO_APPROACH_STATE_NONE && std::fabs(left) < 15);
  CHECK(run(4 * limit, {0, 0, 0, 2 * limit}, &left) == KILO_APPROACH_STATE_APPROACHING && std::fabs(left - 2 * limit) < 15);
  // backing off explains nothing, and makes nothing of a range that stays
  CHECK(run(0, {0, 0, 0, -2 * limit}, &left) == KILO_APPROACH_STATE_NONE && std::fabs(left) < 1);
  // his turn, his head's, his nose going down: not judged; the head held on it as he turns: judged
  for (const Own& o : {Own{turn, 0, 0, 0}, Own{0, turn, 0, 0}, Own{0, 0, turn, 0}})
    CHECK(run(4 * limit, o, &left) <= KILO_APPROACH_STATE_NONE);
  CHECK(run(4 * limit, {turn, -turn, 0, 0}, &left) == KILO_APPROACH_STATE_APPROACHING);
}

// Every echo's median beside the range: lying, the floor is no range and is read here; a lone echo is not
// enough, a missed one does not take it away, and it ages.
void test_the_floor_under_his_nose() {
  Range r(kNumbers);
  double mm = 0;
  r.feed(0, 57, true, -1, kAhead);
  CHECK(!r.echo(0, 2, &mm));
  r.feed(0.08, 59, true, -1, kAhead);
  CHECK(r.echo(0.08, 2, &mm) && mm == 59 && !r.has() && r.last() == Seen::Floor);
  r.feed(0.16, 300, true, -1, kAhead);  // one stray echo
  CHECK(r.echo(0.16, 2, &mm) && mm == 59);
  for (int i = 3; i < 13; i++) r.feed(i * 0.08, 0, true, -1, kAhead);
  CHECK(r.echo(0.96, 2, &mm) && mm > 0 && !r.echo(3.0, 2, &mm));
}

}  // namespace

int main() {
  test_ranges();
  test_quiet_and_tilts();
  test_touches();
  test_percepts();
  test_stillness();
  test_the_floor_under_his_nose();
  test_his_own_motion();
  return report("perception");
}
