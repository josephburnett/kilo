// Perception: the loop of touch and what he sees, its stages run as the mind runs them on made-up readings of a quiet robot
// (attitude +-0.3 deg and gyro +-2 deg/s at 25 Hz, ranges +-5 mm at 12.5 Hz) that is approached, tilted, tapped,
// stroked, lifted and bumped: which events come, when, and what state is left. Then the stillness and the range by hand.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "power/battery.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"
#include "perception/range.h"
#include "perception/stillness.h"
#include "tests/check.h"
#include "tests/echo.h"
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

int16_t a16(double deg) { return (int16_t)std::lround(deg * 16); }

// The stages from a reading to what he feels.
struct He {
  state::Body body;
  state::Sensed sensed{body, body.numbers};
  state::Reading reading;
  OwnMove own;
  TouchExpected expected;
  TouchResidual residual;
  Percepts feels;
  Events events;
  explicit He(const ModelNumbers& n = kNumbers) : body(power::spec_moves(), n) { reading.settled = true; }
  const PerceptEvents& tell(const kilo_telemetry_t& m, double t) {
    reading.at_us = reading.heard_us = 1000000 + (uint64_t)std::llround(t * 1e6), reading.count++, reading.t = m;
    reading.t.tick = (uint16_t)std::llround((1 + t) * 1000 / KILO_TICK_MS);
    streams::StateEstimate::run(body, reading, state::Prior(), state::Sent(), &sensed);
    streams::TouchExpect::run(body, reading, sensed, own, feels, &expected);
    streams::TouchResidual::run(body, reading, sensed, expected, &residual);
    streams::Percepts::run(body, reading, sensed, expected, residual, &feels);
    take(events, feels.events());
    for (int i = 0; i < feels.events().n; i++) events[events.size() - 1 - (size_t)i].t -= 1;  // (from the trace's start)
    return feels.events();
  }
};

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

const Events& feed(He& he, const std::vector<double>& d) {
  for (size_t i = 0; i < d.size(); i++) he.tell(echo(d[i] != kNoEcho ? (uint16_t)std::lround(d[i]) : (uint16_t)0), (double)i * kUsDt);
  return he.events;
}

void test_ranges() {
  for (double base : {800.0, 300.0, 1500.0}) {  // nothing moves
    Ranges r(1);
    He det;
    CHECK(feed(det, r.hold(base, 400).d).empty() && !det.feels.approaching() && !det.feels.near());
    CHECK(std::fabs(det.sensed.range.mm() - base) < 5);
  }
  {  // a hand comes at 400 mm/s, stays, and is withdrawn
    Ranges r(2);
    r.hold(1200, 30).to(1200, 100, 400).hold(100, 20).hold(800, 20);
    He det;
    Events ev = feed(det, r.d);
    CHECK(are(ev, {Percept::Approaching, Percept::Near, Percept::Clear}));
    CHECK(ev[0].t < 30 * kUsDt + 1.0 && ev[0].has_b && ev[0].b > 250 && ev[0].b < 550);  // the speed
    CHECK(ev[1].has_a && ev[1].a < 150 && !ev[2].no_echo && ev[2].a > 400 && det.feels.clear() && !det.feels.near());
  }
  {  // slowly (50 mm/s): no approach
    Ranges r(3);
    He det;
    CHECK(count(feed(det, r.to(1000, 400, 50).d), Percept::Approaching) == 0);
  }
  {  // somebody steps across: a jump, not an approach
    Ranges r(4);
    He det;
    Events ev = feed(det, r.hold(2000, 30).hold(500, 8).hold(2000, 30).d);
    CHECK(count(ev, Percept::Approaching) == 0 && count(ev, Percept::Near) == 0);
  }
  {  // single dropouts and single short echoes
    Ranges r(5);
    r.hold(700, 200);
    for (int i = 0; i < 200; i++) r.d[i] = i % 17 == 0 ? kNoEcho : i % 23 == 0 ? 60 : r.d[i];
    He det;
    CHECK(feed(det, r.d).empty());
  }
  {  // dropouts while near: near holds until a second without any echo
    std::vector<double> d(10, 100.0);
    d.insert(d.end(), {kNoEcho, 100, kNoEcho, kNoEcho, 100});
    d.insert(d.end(), 20, kNoEcho);
    He det;
    Events ev = feed(det, d);
    CHECK(are(ev, {Percept::Near, Percept::Clear}));
    CHECK(ev[1].no_echo && !ev[1].has_a && ev[1].t - 14 * kUsDt >= 1.0 - 1e-9 && ev[1].t - 14 * kUsDt < 1.2);
  }
  {  // between near's two thresholds: no chatter
    Ranges r(6);
    He det;
    CHECK(are(feed(det, r.hold(120, 10).hold(175, 100).d), {Percept::Near}) && det.feels.near());
  }
  {  // three approaches in a row: an event each, no two within the cooldown
    Ranges r(7);
    for (int k = 0; k < 3; k++) r.hold(1500, 10).to(1500, 1050, 300);
    He det;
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
  struct Row {
    double t;
    kilo_telemetry_t m;
  };
  std::vector<Row> rows;
  explicit Trace(uint64_t seed, double pitch = 0.9, double roll = -2.7) : rng(seed), pitch0(pitch), roll0(roll) {}
  Trace& add(double seconds, Shape p = nullptr, Shape r = nullptr, uint16_t flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED,
             int mode = KILO_MODE_IDLE) {
    int n = (int)std::lround(seconds / kImuDt);
    for (int i = 0; i < n; i++, t += kImuDt) {
      double u = i * kImuDt;
      kilo_telemetry_t m = {};
      m.pitch = a16(pitch0 + (p ? p(u) : 0) + rng.uniform(-0.3, 0.3));
      m.roll = a16(roll0 + (r ? r(u) : 0) + rng.uniform(-0.3, 0.3));
      m.rate_pitch = a16(rng.uniform(-2, 2)), m.rate_roll = a16(rng.uniform(-2, 2)), m.rate_yaw = a16(rng.uniform(-2, 2));
      m.flags = flags;
      m.mode = (uint8_t)mode;
      rows.push_back({t, m});
    }
    return *this;
  }
  const Events& run(He& he) const {
    for (const Row& r : rows) he.tell(r.m, r.t);
    return he.events;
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
    He det;
    CHECK(Trace(seed).add(60).run(det).empty() && !det.feels.tilted() && !det.feels.picked_up() && !det.feels.pet());
  }
  {  // held nose up, back, then left side up, back
    Trace tr(1);
    tr.add(5);
    tr.add(1.5, ramp(-75, 1)).add(3, level(-75)).add(1, [](double u) { return -75 + 75 * u; }).add(4);
    tr.add(1.5, nullptr, ramp(-85, 1)).add(3, nullptr, level(-85)).add(1, nullptr, [](double u) { return -85 + 85 * u; });
    tr.add(4);
    He det;
    Events ev = tr.run(det);
    CHECK(tilts(ev) == kNoseThenLeft);
    CHECK(count(ev, Percept::PickedUp) == 2 && count(ev, Percept::PutDown) == 2 && !det.feels.tilted() && !det.feels.picked_up());
    // what level is was learned from the quiet start
    CHECK(std::fabs(det.expected.pitch - 0.9) < 0.3 && std::fabs(det.expected.roll + 2.7) < 0.3);
  }
  {  // sitting, nose 20 deg up: no tilt
    He learned;
    CHECK(count(Trace(2, -20, 0).add(10).run(learned), Percept::Tilted) == 0);
  }
  {  // 0.3 s of tilt is not one
    ModelNumbers n;
    n.loops.percepts.pickup_deg = 90;
    He det(n);
    CHECK(count(Trace(3).add(3).add(0.3, level(30)).add(3).run(det), Percept::Tilted) == 0);
  }
  {  // one reading a second: tilts alone
    He det;
    for (int i = 0; i < 40; i++) {
      kilo_telemetry_t m = {};
      m.pitch = a16(i >= 14 && i <= 19 ? -74 : 0.9);
      m.roll = a16(i >= 24 && i <= 28 ? -88 : -2.7);
      m.mode = KILO_MODE_IDLE;
      det.tell(m, i);
    }
    CHECK(tilts(det.events) == kNoseThenLeft && det.events.size() == 4);
  }
}

void test_touches() {
  {  // two taps, one each way
    Trace tr(4);
    tr.add(3).add(0.2, [](double u) { return tap(u, 3); }).add(2);
    tr.add(0.2, nullptr, [](double u) { return tap(u, -2.5); }).add(2);
    He det;
    Events ev = tr.run(det);
    CHECK(are(ev, {Percept::Tap, Percept::Tap}));
    CHECK(ev[0].b >= 2.0 && ev[0].b <= 3.6 && ev[0].c > 0 && ev[0].c <= 0.35 && std::fabs(ev[0].a - 1 - 3) < 0.09);
  }
  {  // stroked: 1.3 deg of rocking at 1 Hz for 6 s
    He det;
    Trace tr(5);
    tr.add(3).add(6, [](double u) { return 1.3 * std::sin(kPi2 * u); });
    Events ev = tr.run(det);
    CHECK(det.feels.pet());
    int pets = count(ev, Percept::Pet);
    std::string all;
    for (const PerceptEvent& e : ev) all += std::string(" ") + percept_name(e.kind) + "@" + std::to_string(e.t);
    CHECKF(pets >= 1 && pets <= 2 && (int)ev.size() == pets, "%d pets of%s", pets, all.c_str());
    He over;
    tr.add(7).run(over);
    CHECK(!over.feels.pet());
  }
  {  // lifted limp, handled, put down
    Shape wander = [](double u) { return 8 * std::sin(kPi2 * 0.4 * u) + 4 * std::sin(kPi2 * 1.1 * u); };
    Trace tr(6);
    tr.add(3, nullptr, nullptr, 0).add(4, wander, [&](double u) { return 0.5 * wander(u + 1); }, 0).add(4, nullptr, nullptr, 0);
    He det;
    Events ev = tr.run(det);
    CHECK(!ev.empty() && ev[0].kind == Percept::PickedUp && !ev[0].servos_powered);
    CHECK(count(ev, Percept::PutDown) >= 1 && !det.feels.picked_up());
  }
  {  // bumped over 20 deg in 0.12 s
    ModelNumbers n;
    n.loops.percepts.pickup_deg = 90;
    He det(n);
    Trace tr(7);
    tr.add(3).add(0.5, nullptr, ramp(20, 0.12)).add(3, nullptr, [](double u) { return 20 - 20 * std::fmin(1, u / 2); });
    Events ev = tr.add(2).run(det);
    CHECK(count(ev, Percept::Startle) == 1 && count(ev, Percept::Tap) == 0);
  }
  {  // spun: the gyro alone
    He det;
    Trace tr(8);
    tr.add(3.2);
    tr.rows[60].m.rate_yaw = a16(300);
    CHECK(are(tr.run(det), {Percept::Startle}));
  }
  {  // the same shapes while he moves himself are his own
    He det;
    Trace tr(9);
    tr.add(3).add(3, [](double u) { return 1.5 * std::sin(kPi2 * u) + tap(u - 1, 4); }, nullptr,
                  KILO_TELEMETRY_FLAGS_SERVOS_POWERED | KILO_TELEMETRY_FLAGS_STREAM, KILO_MODE_STREAM);
    CHECK(tr.add(0.5).run(det).empty());
  }
  {  // a move the mind says it makes is his own, for as long as it says and a second more; then the same is somebody's
    const auto jolted = [](double at) {
      He det;
      Trace tr(10);
      tr.add(3).add(6, nullptr, [&](double u) { return u >= at ? 20.0 : 0.0; });
      int n = 0;
      for (const Trace::Row& r : tr.rows) {
        if (r.t >= 3 && n++ == 0) det.own.comes(1 + r.t, 0.5);  // (He's clock begins at 1 s)
        det.tell(r.m, r.t);
      }
      return count(det.events, Percept::Startle);
    };
    CHECK(jolted(0.3) == 0 && jolted(1.2) == 0 && jolted(3) == 1);
  }
  {  // before the board's attitude has settled nothing is made of it, and what is learned is learned after
    He det;
    Trace tr(11, 35, 0);
    tr.add(3, [](double u) { return -30 * u / 3; });
    det.reading.settled = false;
    CHECK(tr.run(det).empty() && !det.expected.known() && !det.expected.judged);
    det.reading.settled = true;
    Trace after(12, 5, 0);
    CHECK(after.add(5).run(det).empty() && std::fabs(det.expected.pitch - 5) < 0.3 && det.expected.judged);
  }
}

// ---- a fall, and the seam at 180 degrees -----------------------------------------------------------

// One attitude's two readings beside each other, at his back, over a side and past the vertical; and plain differences
// where nothing is crossed.
void test_the_difference_of_two_attitudes() {
  struct {
    int pitch, roll, from_pitch, from_roll, by_pitch, by_roll;
  } const all[] = {{10, -5, 4, 3, 6, -8},          {179, -179, -179, 179, -2, 2}, {-172, 179, -174, -178, 2, -3},
                   {178, 91, 1, 89, 1, 2},         {-168, -92, -23, -88, 11, -4}, {1, 89, 178, 91, -1, -2},
                   {91, 178, 89, -1, 2, -1},       {-91, 3, -88, -178, -3, 1},    {0, 170, 0, -20, 0, -170}};
  for (const auto& a : all) {
    const PitchRoll<int32_t> d = tilt_off_a16(a.pitch * 16, a.roll * 16, a.from_pitch * 16, a.from_roll * 16);
    CHECKF(d.pitch == a.by_pitch * 16 && d.roll == a.by_roll * 16, "%d %d from %d %d: %g %g", a.pitch, a.roll, a.from_pitch, a.from_roll,
           d.pitch / 16.0, d.roll / 16.0);
    const PitchRoll<double> e = tilt_off_deg(a.pitch, a.roll, a.from_pitch, a.from_roll);
    CHECK(e.pitch == a.by_pitch && e.roll == a.by_roll);
  }
}

// As the board reads him turned about his length by `roll`: past a side his pitch is reflected, past his back it goes round.
Trace& over(Trace& tr, double seconds, Shape roll, uint16_t flags, int mode) {
  const size_t from = tr.rows.size();
  tr.add(seconds, nullptr, nullptr, flags, mode);
  for (size_t i = from; i < tr.rows.size(); i++) {
    const double r = std::remainder(roll((double)(i - from) * kImuDt) + tr.rng.uniform(-0.3, 0.3), 360), p = 2 + tr.rng.uniform(-0.3, 0.3);
    tr.rows[i].m.roll = a16(r), tr.rows[i].m.pitch = a16(std::fabs(r) > 90 ? 180 - p : p);
  }
  return tr;
}

void test_a_fall_is_not_a_hand() {
  const uint16_t held = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
  const auto tumbles = [&](Trace& tr) {  // over a side in 0.4 s, the board says so past [fall] deg, on to his back
    tr.add(4);
    over(tr, 0.4, [](double u) { return 200 * u; }, held, KILO_MODE_IDLE);
    over(tr, 1, [](double u) { return 80 + 108 * std::fmin(1, u / 0.5) + 6 * std::sin(kPi2 * 1.5 * u); }, held, KILO_MODE_FALLEN);
  };
  {  // the tumble, the rocking on his back across the seam, the legs laid down: nobody has him, and he lies limp then
    Trace tr(20);
    tumbles(tr);
    over(tr, 2, [](double u) { return 188 - 10 * std::sin(kPi2 * 0.8 * u) * std::exp(-u); }, held, KILO_MODE_FALLEN);
    over(tr, 4, [](double) { return 180.0; }, 0, KILO_MODE_LIMP);
    He det;
    CHECK(count(tr.run(det), Percept::PickedUp) == 0 && !det.feels.picked_up() && !det.expected.fall && det.sensed.still.calm(det.reading.at_us, 1000000));
  }
  {  // turned up again while the reflex holds him: a hand
    Trace tr(21);
    tumbles(tr);
    CHECK(tr.rows.size() > 0);
    over(tr, 2, [](double u) { return 188 * std::fmax(0, 1 - u); }, held, KILO_MODE_FALLEN);
    He det;
    CHECK(count(tr.run(det), Percept::PickedUp) == 1 && det.feels.picked_up());
  }
  {  // on his side, held up by his servos and nobody saying that he fell: the fall explains it no longer than the board takes
    Trace tr(22);
    tr.add(4);
    over(tr, 2, [](double u) { return std::fmin(80, 200 * u); }, held, KILO_MODE_IDLE);
    He det;
    CHECK(count(tr.run(det), Percept::PickedUp) == 1);
  }
}

// ---- what is so now, and the seconds' largest ------------------------------------------------------

void test_what_is_so_now() {
  He he;
  CHECK(!he.feels.has_t() && !he.feels.near() && !he.feels.tap() && !he.feels.startle());
  // a hand comes to 80 mm; the board has a new range every second TELEMETRY
  kilo_telemetry_t m = {};
  m.pitch = 14, m.roll = -43;
  m.mode = KILO_MODE_IDLE;
  int d = 1000;
  for (int i = 0; i < 200; i++) {
    const bool fresh = i % 2 == 0;
    if (fresh && i > 50) d = d - 30 > 80 ? d - 30 : 80;
    m.dist_mm = (uint16_t)d;
    m.flags = (uint16_t)(KILO_TELEMETRY_FLAGS_SERVOS_POWERED | (fresh ? KILO_TELEMETRY_FLAGS_DIST_FRESH : 0));
    he.tell(m, i * kImuDt);
  }
  CHECK(are(he.events, {Percept::Approaching, Percept::Near}) && he.feels.near() && !he.feels.clear());
  CHECK(he.sensed.range.mm() == 80 && he.feels.recent_count() == 2 && he.feels.recent_event(1).kind == Percept::Near);
  double at;
  CHECK(he.feels.last_event_time(Percept::Near, &at) && !he.feels.last_event_time(Percept::Tap, &at));
  // a startle reads true for a second; its turn is the second's largest
  He st;
  m.dist_mm = 0;
  int most = 0, seconds = 0;
  for (int i = 0; i < 120; i++) {
    m.rate_yaw = i == 60 ? 300 * 16 : 0;
    const PerceptEvents& e = st.tell(m, i * kImuDt);
    CHECK((e.n == 1) == (i == 60));
    if (i == 60 || i == 80) CHECK(st.feels.startle());
    if (st.residual.due) seconds++, most = std::max<int>(most, st.residual.second.turns);
  }
  CHECK(!st.feels.startle() && st.feels.last_event_time(Percept::Startle, &at) && std::fabs(at - 1 - 60 * kImuDt) < 1e-9);
  CHECKF(most == 300 && seconds == 4, "%d deg/s, %d seconds", most, seconds);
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
      r.feed(t, echo((uint16_t)std::lround(1500 - closing * t), i % 2 == 0), 0, kAhead);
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
  r.feed(0, echo(57), -1, kAhead);
  CHECK(!r.echo(0, 2, &mm));
  r.feed(0.08, echo(59), -1, kAhead);
  CHECK(r.echo(0.08, 2, &mm) && mm == 59 && !r.has() && r.last() == Seen::Floor);
  r.feed(0.16, echo(300), -1, kAhead);  // one stray echo
  CHECK(r.echo(0.16, 2, &mm) && mm == 59);
  for (int i = 3; i < 13; i++) r.feed(i * 0.08, echo(0), -1, kAhead);
  CHECK(r.echo(0.96, 2, &mm) && mm > 0 && !r.echo(3.0, 2, &mm));
}

}  // namespace

int main() {
  test_ranges();
  test_quiet_and_tilts();
  test_touches();
  test_the_difference_of_two_attitudes();
  test_a_fall_is_not_a_hand();
  test_what_is_so_now();
  test_stillness();
  test_the_floor_under_his_nose();
  test_his_own_motion();
  return report("perception");
}
