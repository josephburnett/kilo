// Perception: the ultrasonic's and the IMU's detectors on made-up traces of a quiet robot (attitude +-0.3 deg
// and gyro +-2 deg/s at 25 Hz, ranges +-5 mm at 12.5 Hz) that is approached, tilted, tapped, stroked, lifted
// and bumped: which events come, when, and what state is left. Then the flag view (Percepts) and the derived
// values of link/body_state.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "link/body_state.h"
#include "perception/percepts.h"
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

Events feed(UltrasonicDetector& det, const std::vector<double>& d) {
  Events out;
  for (size_t i = 0; i < d.size(); i++) {
    PerceptEvents e;
    det.feed((double)i * kUsDt, d[i] != kNoEcho, d[i] != kNoEcho ? d[i] : 0, e);
    take(out, e);
  }
  return out;
}

void test_ranges() {
  for (double base : {800.0, 300.0, 1500.0}) {  // nothing moves
    Ranges r(1);
    UltrasonicDetector det;
    CHECK(feed(det, r.hold(base, 400).d).empty() && !det.approaching() && !det.near());
    CHECK(std::fabs(det.approach_mm_s()) < 60 && std::fabs(det.distance_mm() - base) < 5);
  }
  {  // a hand comes at 400 mm/s, stays, and is withdrawn
    Ranges r(2);
    r.hold(1200, 30).to(1200, 100, 400).hold(100, 20).hold(800, 20);
    UltrasonicDetector det;
    Events ev = feed(det, r.d);
    CHECK(are(ev, {Percept::Approaching, Percept::Near, Percept::Clear}));
    CHECK(ev[0].t < 30 * kUsDt + 1.0 && ev[0].has_b && ev[0].b > 250 && ev[0].b < 550);  // the speed
    CHECK(ev[1].has_a && ev[1].a < 150 && !ev[2].no_echo && ev[2].a > 400 && det.clear() && !det.near());
  }
  {  // slowly (50 mm/s): no approach
    Ranges r(3);
    UltrasonicDetector det;
    CHECK(count(feed(det, r.to(1000, 400, 50).d), Percept::Approaching) == 0);
  }
  {  // somebody steps across: a jump, not an approach
    Ranges r(4);
    UltrasonicDetector det;
    Events ev = feed(det, r.hold(2000, 30).hold(500, 8).hold(2000, 30).d);
    CHECK(count(ev, Percept::Approaching) == 0 && count(ev, Percept::Near) == 0);
  }
  {  // single dropouts and single short echoes
    Ranges r(5);
    r.hold(700, 200);
    for (int i = 0; i < 200; i++) r.d[i] = i % 17 == 0 ? kNoEcho : i % 23 == 0 ? 60 : r.d[i];
    UltrasonicDetector det;
    CHECK(feed(det, r.d).empty());
  }
  {  // dropouts while near: near holds until a second without any echo
    std::vector<double> d(10, 100.0);
    d.insert(d.end(), {kNoEcho, 100, kNoEcho, kNoEcho, 100});
    d.insert(d.end(), 20, kNoEcho);
    UltrasonicDetector det;
    Events ev = feed(det, d);
    CHECK(are(ev, {Percept::Near, Percept::Clear}));
    CHECK(ev[1].no_echo && !ev[1].has_a && ev[1].t - 14 * kUsDt >= 1.0 - 1e-9 && ev[1].t - 14 * kUsDt < 1.2);
  }
  {  // between near's two thresholds: no chatter
    Ranges r(6);
    UltrasonicDetector det;
    CHECK(are(feed(det, r.hold(120, 10).hold(175, 100).d), {Percept::Near}) && det.near());
  }
  {  // other thresholds
    UltrasonicConfig cfg;
    cfg.near_mm = 300;
    cfg.near_exit_mm = 350;
    UltrasonicDetector det(cfg);
    std::vector<double> d(5, 1000.0);
    d.insert(d.end(), 5, 250.0);
    CHECK(are(feed(det, d), {Percept::Near}));
  }
  {  // three approaches in a row: an event each, no two within the cooldown
    Ranges r(7);
    for (int k = 0; k < 3; k++) r.hold(1500, 10).to(1500, 1050, 300);
    UltrasonicDetector det;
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
    for (const ImuSample& s : rows) {
      PerceptEvents e;
      det.feed(s, e);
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
    Events ev;
    for (int i = 0; i < 40; i++) {
      ImuSample s = {};
      s.t = i;
      s.pitch = i >= 14 && i <= 19 ? -74 : 0.9;
      s.roll = i >= 24 && i <= 28 ? -88 : -2.7;
      s.mode = -1;
      PerceptEvents e;
      det.feed(s, e);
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
    CHECK(s.t == 1 && s.pitch == 3 && s.roll == -2 && s.has_rates && s.rates[0] == 2 && !s.has_dist && s.dist_fresh == 1);
  }
  Percepts pc;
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
    take(ev, pc.update(m, i * kImuDt));
    CHECK(pc.update(m, i * kImuDt).n == 0);  // the same TELEMETRY again adds nothing
  }
  CHECK(are(ev, {Percept::Approaching, Percept::Near}) && pc.near() && !pc.clear());
  CHECK(pc.ultrasonic().distance_mm() == 80 && pc.recent_count() == 2 && pc.recent_event(1).kind == Percept::Near);
  double at;
  CHECK(pc.last_event_time(Percept::Near, &at) && at == ev[1].t && !pc.last_event_time(Percept::Tap, &at));
  // a startle reads true for a second
  Percepts st;
  m.dist_mm = 0;
  for (int i = 0; i < 120; i++) {
    m.rate_yaw = i == 60 ? 300 * 16 : 0;
    m.batt_mv = (uint16_t)(7000 + i);  // (each a TELEMETRY of its own)
    const PerceptEvents& e = st.update(m, i * kImuDt);
    CHECK((e.n == 1) == (i == 60));
    if (i == 60 || i == 80) CHECK(st.startle());
  }
  CHECK(!st.startle() && st.last_event_time(Percept::Startle, &at) && std::fabs(at - 60 * kImuDt) < 1e-9);
}

// ---- body_state's derived values ---------------------------------------------------------------

void test_body_state_derived() {
  BodyState st;
  double v;
  CHECK(!st.distance_mm(&v) && !st.approach_mm_s(&v));
  kilo_telemetry_t t = {};
  int16_t prev;
  t.mode = KILO_MODE_IDLE;
  t.batt_mv = 7700;
  t.flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
  const uint16_t d[6] = {500, 0, 480, 900, 440, 420};  // 0 = no echo, skipped; 900 a spike
  for (int i = 0; i < 6; i++) {
    t.dist_mm = d[i];
    st.on_telemetry(t, 1000000u + i * 100000u, &prev);
  }
  CHECK(st.distance_mm(&v) && v == 440.0);  // median of 900, 440, 420
  // medians 500 (t 1.0), 490 (1.2), 500 (1.3), 480 (1.4), 440 (1.5): (500 - 440) / 0.5 s
  CHECK(st.approach_mm_s(&v) && std::fabs(v - 120.0) < 1e-9);
  st.reset_session();
  CHECK(!st.distance_mm(&v) && !st.approach_mm_s(&v));
}

}  // namespace

int main() {
  test_ranges();
  test_quiet_and_tilts();
  test_touches();
  test_percepts();
  test_body_state_derived();
  return report("perception");
}
