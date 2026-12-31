// The distance guard (guard/guard.h) and the alive layer (behaviour/alive.h).
//
// The guard's filter and zones on their own (that stop_way_mm() covers the planner's quick
// stop on Kilo's body is a requirement: test_requirements.cpp); then the whole Mind on
// a scripted body that walks toward a wall: the body's position is the sum
// of the support feet's travel in the FEET the mind streamed, delayed by the
// servos (kLagTicks), and the ultrasonic reads the wall's distance from
// there every 80 ms (DIST_FRESH every 4th TELEMETRY), with noise, outliers
// and dropouts from a fixed seed. Approaching at each gait's top speed
// (the remote's top level: the walk's, the crawl's and the trot's +5, the trot's +4), straight and steered (A6 / C6),
// Kilo must stop at least 100 mm short of the wall,
// sit and start the behaviour runner's sitting variant; a very close wall
// backs him off first; forward keys are refused while the guard holds,
// turning is not; a hand waved past and floor echoes with the head tilted
// down do not stop him; a steer or B7 out of a turn is a forward key while
// the guard holds; lying in light sleep (the floor at 55-63 mm) changes
// nothing; the eyes follow the zone when the body has them. Not walking
// forward the zones are closer (BLUE 120, RED 80): standing at 190 mm
// nothing happens, B6 next to something stays standing, and a forward key
// that would stop at once is refused.
// The alive layer: its standing poses inside the margin, its sitting
// tricks inside the joint limits, its choice seeded and never the same
// move twice in a row, and everything stopped by B6.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include "behaviour/alive.h"
#include "engine_access.h"
#include "guard/guard.h"
#include "mind.h"
#include "engine/paw.h"
#include "engine/pee.h"
#include "engine/skill.h"
#include "engine/solve.h"
#include "engine/stretch.h"
#include "power/battery.h"
#include "remote/client.h"
#include "remote/keys.h"
#include "engine/posture.h"
#include "state/kilo.h"
#include "state/view.h"
#include "tests/check.h"
#include "tests/echo.h"
#include "tests/mind_rig.h"
#include "tests/moves.h"
#include "tricks/model.h"
#include "util/str.h"

using namespace kilo;
using namespace kilo::guard;
using namespace kilo::perception;

static constexpr int kLevel = kilo::kSpec.loops.eyes.level;  // of the eyes' channels
static const kilo::state::Body kBody{kilo::power::MoveTable{nullptr, 0, 7400}};  // Kilo's body: the (frozen) model as built
static const kilo::ModelNumbers kNumbers;     // ... and its numbers
static const ModelNumbers::Loops::Range& kRange = kNumbers.loops.range;
static const int32_t kBacksMax = kNumbers.loops.guard.backs_max;
static const uint16_t kEmptyMv = (uint16_t)kNumbers.battery.curve_mv[0];

namespace {

// keys (remote/keys.h)
constexpr uint16_t A7 = 0xA2, C5 = 0x90;
constexpr uint16_t A4 = 0x68, B4 = 0x98, C4 = 0xB0, B7 = 0x62, B5 = 0xA8, A6 = 0x22, C6 = 0xC2, B6 = 0x02, A5 = 0xE0, C7 = 0xE2;
constexpr int kLagTicks = 6;  // the servos: 50 ms dead time + 70 ms (model.h), about 6 ticks

struct Lcg {
  uint32_t s;
  explicit Lcg(uint32_t seed) : s(seed) {}
  double u() {  // [0, 1)
    s = s * 1664525u + 1013904223u;
    return (double)(s >> 8) / 16777216.0;
  }
};

// ---- the filter and the zones ------------------------------------------------------------

void test_filter() {
  Range f(kNumbers);
  double t = 0;
  auto feed = [&](uint16_t mm, bool floor = false) {
    t += 0.08;
    f.feed(t, echo(mm), floor, kRange.ahead_min_mm);
  };
  feed(500);
  CHECK(!f.has());  // one reading is not enough
  feed(510);
  CHECK(f.has() && f.mm() == 510);  // two: the farther
  feed(120);  // one short echo (a hand waved past): the median ignores it
  CHECK(f.has() && f.mm() == 500);
  feed(505);
  feed(0);  // no echo: not a reading, the range holds
  CHECK(f.has() && f.dropouts() == 1);
  for (int i = 0; i < 6; i++) feed(0);  // 0.5 s of nothing: no range
  CHECK(!f.has());
  feed(230, true);  // the floor (the beam tilted down): not a reading
  feed(230, true);
  CHECK(!f.has() && f.floor_ignored() == 2);
  feed(300);
  feed(3000);  // beyond the range: as no echo
  CHECK(!f.has());
  // non-fresh telemetry between readings changes nothing
  feed(400);
  feed(410);
  f.feed(t + 0.02, echo(50, false), false, kRange.ahead_min_mm);
  CHECK(f.has() && f.mm() == 400);  // 300, 400, 410 in the window
}

void test_zones() {
  const ModelNumbers::Loops::Range& n = kRange;
  const double blue = 316, red = n.near_mm;
  Zone z = Zone::Green;
  z = next_zone(z, true, 400, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Green);
  z = next_zone(z, true, 300, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Blue);
  z = next_zone(z, true, 380, blue, red, n.ahead_exit_mm, n.near_exit_mm);  // inside the hysteresis
  CHECK(z == Zone::Blue);
  z = next_zone(z, true, 400, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Green);
  z = next_zone(z, true, 140, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Red);
  z = next_zone(z, true, 190, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Red);
  z = next_zone(z, true, 210, blue, red, n.ahead_exit_mm, n.near_exit_mm);
  CHECK(z == Zone::Blue);
  CHECK(next_zone(Zone::Red, false, 0, blue, red, n.ahead_exit_mm, n.near_exit_mm) == Zone::Green);  // nothing seen
  // not walking forward: BLUE below 120 (left above 160), RED below 80 (left above 120)
  auto still = [&n](Zone now, double mm) {
    return next_zone(now, true, mm, n.stand_blue_mm, n.stand_red_mm, n.stand_blue_exit_mm, n.stand_red_exit_mm);
  };
  CHECK(still(Zone::Green, 190) == Zone::Green && still(Zone::Green, 150) == Zone::Green);
  CHECK(still(Zone::Green, 121) == Zone::Green && still(Zone::Green, 119) == Zone::Blue);
  CHECK(still(Zone::Blue, 160) == Zone::Blue && still(Zone::Blue, 161) == Zone::Green);
  CHECK(still(Zone::Blue, 81) == Zone::Blue && still(Zone::Blue, 79) == Zone::Red);
  CHECK(still(Zone::Red, 120) == Zone::Red && still(Zone::Red, 121) == Zone::Blue);
  CHECK(still(Zone::Green, 60) == Zone::Red);
  // the thresholds: never below ahead_min_mm; faster is further
  CHECK(blue_mm(kBody, kNumbers, "trot", 0) == n.ahead_min_mm && blue_mm(kBody, kNumbers, "trot", 201.6) > blue_mm(kBody, kNumbers, "trot", 180.0));
  CHECK(blue_mm(kBody, kNumbers, "walk", 97) <= blue_mm(kBody, kNumbers, "trot", 201.6) && blue_mm(kBody, kNumbers, "crawl", 27) == n.ahead_min_mm);
  std::printf("guard: BLUE at walk 97 mm/s %.0f, trot 144 %.0f, trot 180 %.0f, trot 200 %.0f, crawl 27 %.0f mm\n",
              blue_mm(kBody, kNumbers, "walk", 97), blue_mm(kBody, kNumbers, "trot", 144), blue_mm(kBody, kNumbers, "trot", 180), blue_mm(kBody, kNumbers, "trot", 200),
              blue_mm(kBody, kNumbers, "crawl", 27));
}

// ---- the Mind walking at a wall ----------------------------------------------------------

// The floor's echo for a look as he stands, by the one rule the range, the grid and the made rooms go by
// (state/view.h floor_echo): the beam as the neck has it, the sensor as high as he stands.
state::FloorEcho floor_of(const Mind& mind, double pan, double tilt) {
  const state::Body& b = mind.kilo().body;
  const kilo_telemetry_t& t = mind.kilo().now.reading.t;
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  const state::Beam beam = state::beam_of(b, t.pitch / 16.0, t.roll / 16.0, {pan, tilt});
  state::Where w;
  state::body_attitude(b, t.pitch / 16.0, t.roll / 16.0, &w);
  return state::floor_echo(b, beam.down, beam.rise + state::height_of(b, m, w.pitch, w.roll));
}

struct WallRig : MindRig {
  double wall_mm = 2000;  // from the sensor at the start
  bool wall = true;
  double noise_mm = 0, outliers = 0, dropouts = 0;
  Lcg rng{12345};
  // the body's position: cumulative travel by POSE tick (a walk's four feet)
  std::map<uint32_t, double> pos;
  size_t seen = 0;
  bool have_prev = false;
  kilo_pose_t prev = {};
  double travel = 0, max_travel = 0, back_travel = 0;
  double override_mm = -1;  // a reading forced (a hand), for one fresh reading
  double fixed_mm = -1;     // every reading this (the floor, which moves with him), when >= 0
  uint64_t trick_end_at = 0;          // a trick's stream: played to its end 1 s after its first key
  uint32_t trick_play = 0;            // the player's play that started it
  std::vector<uint8_t> trick_speeds;  // the player's speed at each trick's start

  explicit WallRig(const MindConfig& cfg, bool eyes = true) : MindRig(cfg) {
    body.eyes = eyes;
    body.posture_pitch = true;
    start(200);
  }
  static MindConfig remote_cfg() {
    MindConfig c = MindRig::remote_cfg();
    c.seed = 7;
    return c;
  }
  double body_pos() const {  // the travel kLagTicks before the body's tick
    if (pos.empty()) return 0;
    auto it = pos.upper_bound((uint32_t)body.tick > (uint32_t)kLagTicks ? body.tick - kLagTicks : 0);
    if (it == pos.begin()) return 0;
    return std::prev(it)->second;
  }
  double gap() const { return wall_mm - max_travel; }
  void key(uint16_t k, uint32_t ms = 60) { MindRig::key(k, ms); }
  void pass() override {
    // the next TELEMETRY's range
    bool fresh = body.tick % 4 == 0;
    body.flags = (uint16_t)((body.flags & ~KILO_TELEMETRY_FLAGS_DIST_FRESH) | (fresh ? KILO_TELEMETRY_FLAGS_DIST_FRESH : 0));
    if (fresh && body.clock.t + 4000 >= body.next_tel) {
      double d = fixed_mm >= 0 ? fixed_mm : wall ? wall_mm - body_pos() : 0;
      if (wall && noise_mm > 0) d += (rng.u() * 2 - 1) * noise_mm;
      if (wall && outliers > 0 && rng.u() < outliers) d = rng.u() < 0.5 ? d + 600 : d * 0.4;
      if (dropouts > 0 && rng.u() < dropouts) d = 0;
      if (override_mm >= 0) {
        d = override_mm;
        override_mm = -1;
      }
      body.dist_mm = (uint16_t)(d < 0 ? 1 : d > 4000 ? 0 : d);
    }
    MindRig::pass();
    for (; seen < body.sent.size(); seen++) {
      const Sent& s = body.sent[seen];
      if (s.type != KILO_MSG_POSE || s.payload.size() != sizeof(kilo_pose_t)) continue;
      kilo_pose_t f;
      std::memcpy(&f, s.payload.data(), sizeof f);
      if (f.flags != 0) {  // joint angles: a trick
        if (mind.player().result().play != trick_play) {
          trick_play = mind.player().result().play;
          trick_end_at = body.clock.t + 1000000;
          trick_speeds.push_back(mind.player().speed());
        }
        continue;
      }
      if (have_prev && f.tick != prev.tick) {
        double sum = 0;
        int n = 0;
        for (int i = 0; i < 4; i++)
          if ((prev.support & f.support) & (1 << i)) {
            sum += (prev.leg[2 * i] - f.leg[2 * i]) / 4.0;
            n++;
          }
        double d = n ? sum / n : 0;
        travel += d;
        if (d < 0) back_travel -= d;
        if (travel > max_travel) max_travel = travel;
        pos[f.tick] = travel;
      }
      prev = f;
      have_prev = true;
    }
    if (trick_end_at != 0 && !mind.player().busy()) trick_end_at = 0;  // ended (a posture, a stop)
    if (trick_end_at != 0 && body.clock.t >= trick_end_at) {
      body.skip_ticks(1000);  // the rest of the trick at once: the player sees its last key reached
      trick_end_at = 0;
    }
  }
  // Run until the guard holds (or ms pass); true if it held.
  // the walk the remote's wish starts (from sitting: the planned stand first)
  bool run_until_walking(uint32_t ms) {
    for (uint32_t i = 0; i < ms && !(mind.walker().active() && !mind.remote().busy()); i += 4) pass();
    return mind.walker().active();
  }
  bool run_until_hold(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 4) {
      pass();
      if (mind.guard().action() == Action::Holding) return true;
    }
    return false;
  }
};

struct Approach {
  double gap, v, blue;
  bool held, sitting;
  bool early;  // a sitting move of the alive layer began while he was not sitting (during the back-off)
};

struct Run {
  int level = 5;  // the remote's speed level (the gait key starts at its 1x: the trot's +3, the others' +4; each B7 one more)
  int steer = 0;  // A6 (+, left) or C6 (-) presses once at speed: a steered forward walk
  double noise = 0, outliers = 0, dropouts = 0;
};

Approach approach(uint16_t gait_key, double wall_mm, const Run& run = Run()) {
  WallRig r(WallRig::remote_cfg());
  r.wall_mm = wall_mm;
  r.noise_mm = run.noise;
  r.outliers = run.outliers;
  r.dropouts = run.dropouts;
  r.key(gait_key);
  for (int l = gait_key == A4 ? 3 : 4; l < run.level; l++) r.key(B7);
  for (int i = 0; i < (run.steer < 0 ? -run.steer : run.steer); i++) r.key(run.steer > 0 ? A6 : C6);
  Approach a = {};
  for (int i = 0; i < 90000 / 4 && !a.held; i++) {
    r.pass();
    if (r.mind.guard().action() == Action::Stopping && a.v == 0) {
      a.v = r.mind.guard().speed_now();
      a.blue = r.mind.guard().blue_now();
    }
    a.held = r.mind.guard().action() == Action::Holding;
  }
  for (int i = 0; i < 1500 / 4; i++) {
    bool before = r.mind.player().busy();
    r.pass();
    // a small sitting move (not the guard's lean back) that starts while the walk back runs or before the
    // state estimate has him sitting
    if (!before && r.mind.alive().moves_from() == intent::State::Sitting &&
        r.mind.alive().last_move() != behaviour::AliveMove::Flinch &&
        (r.mind.walker().active() || r.mind.estimator().state() != intent::State::Sitting))
      a.early = true;
  }
  a.gap = r.gap();
  // SIT, and that is all: the guard's sit starts nothing of the behaviour (a key does that)
  a.sitting = r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active();
  return a;
}

void test_approach_each_gait_at_top_speed() {
  // each gait at its top: the walk and the crawl +5 (63.8 and 25.6 mm/s), the trot +4 and +5 (180 and
  // 201.6 mm/s: its long swing), straight and steered (A6 / C6 while walking: still a forward walk for
  // the guard; the trot at +4, +5 one level)
  struct G {
    const char* name;
    uint16_t key;
    double wall;
    int level, steer;
  } gaits[] = {{"walk", C4, 700, 5, 0},  {"trot", A4, 900, 4, 0},  {"trot", A4, 1000, 5, 0},
               {"crawl", B4, 420, 5, 0}, {"walk", C4, 700, 5, 3},  {"trot", A4, 900, 4, 1},
               {"trot", A4, 1000, 5, 1}, {"trot", A4, 1000, 5, -1}};
  for (const G& g : gaits) {
    for (int noisy = 0; noisy < 2; noisy++) {
      Run run;
      run.level = g.level;
      run.steer = g.steer;
      if (noisy) {
        run.noise = 12;
        run.outliers = 0.05;
        run.dropouts = 0.03;
      }
      Approach a = approach(g.key, g.wall, run);
      char what[48];
      if (g.steer == 0)
        std::snprintf(what, sizeof what, "%s +%d", g.name, g.level);
      else
        std::snprintf(what, sizeof what, "%s +%d steer %s %d", g.name, g.level, g.steer > 0 ? "left" : "right",
                      g.steer > 0 ? g.steer : -g.steer);
      CHECKF(a.held && a.sitting && !a.early, "%s%s: held %d sitting %d early %d", what, noisy ? " (noisy)" : "", a.held,
             a.sitting, a.early);
      CHECKF(a.gap >= 100, "%s%s: stopped %.0f mm from the wall", what, noisy ? " (noisy)" : "", a.gap);
      std::printf("guard: %-20s at %5.1f mm/s%s: BLUE below %3.0f mm, stopped %3.0f mm short of the wall\n", what,
                  a.v, noisy ? " (noise +-12 mm, 5 % outliers, 3 % dropouts)" : "", a.blue, a.gap);
    }
  }
}

void test_red_backs_off_then_sits() {  // the walk: the one gait that backs off (the trot and the crawl only stop)
  WallRig r(WallRig::remote_cfg());
  r.wall_mm = 5000;
  r.key(C4);
  r.run_ms(3000);
  CHECK(r.mind.walker().active());
  r.wall_mm = r.body_pos() + 130;  // a box put down right in front of him
  bool backed = false;
  for (int i = 0; i < 8000 / 4; i++) {
    r.pass();
    if (r.mind.guard().action() == Action::Backing) backed = true;
    if (r.mind.guard().action() == Action::Holding) break;
  }
  r.run_ms(1500);
  CHECK(backed && r.mind.guard().pullbacks() == 1 && r.mind.guard().action() == Action::Holding);
  CHECK(r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active());
  CHECKF(r.back_travel > 5 && r.back_travel < 120, "backed %.0f mm", r.back_travel);
  CHECK(r.mind.guard().hisses() == 1);
  // its walk back asked of the one request path as the guard's, and its sit as the guard's (request/request.h)
  CHECK(r.mind.requests().asked(request::Asker::Guard) >= 2 && r.mind.requests().refused(request::Asker::Guard) == 0);
  std::printf("guard: RED at walk: backed off %.0f mm, then sat (final gap %.0f mm)\n", r.back_travel,
              r.wall_mm - r.travel);
  // the zones he came through and what the guard did, as recorded: RED, and the walk back
  bool red = false, backing = false;
  for (const auto& g : all<kilo_rec_guard_t>(r.records(), KILO_WALK_RECORD_GUARD)) {
    red = red || (g.v.event == KILO_GUARD_EVENT_ZONE && g.v.zone == KILO_GUARD_ZONE_RED && g.v.range > 0 && g.v.range < 200);
    backing = backing || (g.v.event == KILO_GUARD_EVENT_ACTED && g.v.action == KILO_GUARD_ACTION_BACKING && !g.text.at(0).empty());
  }
  CHECK(red && backing);
  // nothing of the behaviour runs for it: no small move, no trick, no nap, until a key starts the mode (boot 58: the
  // guard's sit began the random mode with no key, and it laid him down for a nap)
  const uint32_t moves = r.mind.alive().moves(), played = r.mind.alive().tricks_played();
  r.run_ms(30000);
  CHECKF(!r.mind.behaviour_active() && r.mind.alive().moves() == moves && r.mind.alive().tricks_played() == played && r.posture_goal() == KILO_POSTURE_SIT,
         "with no key: behaviour %d, %u small moves, %u tricks, posture %d", (int)r.mind.behaviour_active(), r.mind.alive().moves() - moves,
         r.mind.alive().tricks_played() - played, r.posture_goal());
  r.key(A5);
  CHECK(r.recs().last("A5", KILO_KEY_OUTCOME_DONE) && r.mind.behaviour_active());
}

void test_hold_refuses_forward_allows_turning_and_releases() {
  WallRig r(WallRig::remote_cfg());
  r.wall_mm = 700;
  r.key(A4);
  CHECK(r.run_until_hold(20000));
  r.run_ms(1500);
  CHECK(!r.mind.behaviour_active() && r.posture_goal() == KILO_POSTURE_SIT);
  r.key(A4);  // forward: refused
  CHECK(r.recs().last("A4", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD) &&
        !r.mind.walker().active());
  CHECK(r.mind.guard().refused() == 1);
  r.key(A6);  // a turn: the guard's runner gives way, Kilo turns (he sits: the planned stand first)
  CHECK(r.run_until_walking(20000));
  CHECK(r.recs().wished("A6", KILO_WANT_STEP_STANDING_UP) && r.recs().last("A6", KILO_KEY_OUTCOME_DONE) &&
        r.mind.walker().goal().direction == engine::Direction::Left);
  CHECK(r.mind.walker().active() && !r.mind.behaviour_active());
  r.key(B5);  // out of the turn: straight backward (away from the wall: allowed)
  r.key(B6);  // stand
  r.run_ms(3000);
  CHECK(!r.mind.walker().active());
  r.wall = false;  // turned away: nothing ahead
  r.run_ms(1500);
  CHECK(r.mind.guard().action() == Action::Watch && !r.mind.guard().holds());
  r.key(A4);
  r.run_ms(800);
  CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Forward);
  CHECK(r.metric("guard", "on") == "1" && r.metric("guard", "stops") == "1" && r.metric("guard", "refused") == "1");
}

// Steering and the guard: a steer key (A6 / C6 while walking forward) keeps the walk forward, so
// while the guard stops or holds it is a forward key; so is B7 out of a turn in place (straight
// forward). Without that, A6 pressed during the guard's stop restarted the forward walk at the wall.
void test_steering_while_the_guard_acts() {
  {  // A6 during the guard's planned stop: refused, the stop goes on
    WallRig r(WallRig::remote_cfg());
    r.wall_mm = 1000;
    r.key(A4);
    r.key(B7);
    r.key(B7);
    bool pressed = false;
    for (int i = 0; i < 30000 / 4 && r.mind.guard().action() != Action::Holding; i++) {
      r.pass();
      if (!pressed && r.mind.guard().action() == Action::Stopping) {
        pressed = true;
        r.key(A6);
      }
    }
    r.run_ms(3000);
    CHECKF(pressed && r.mind.guard().action() == Action::Holding, "action %s decision %s", action_name(r.mind.guard().action()), r.mind.guard().decision());
    CHECKF(r.recs().last("A6", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD), "A6 not refused");
    CHECKF(!r.mind.walker().active() && r.gap() >= 100, "walking %d, gap %.0f mm", r.mind.walker().active(), r.gap());
    std::printf("guard: A6 (steer) during the stop at trot +5: refused, stopped %.0f mm short of the wall\n", r.gap());
  }
  {  // B5 during the guard's stop (+5 to +4: still forward) restarts a forward walk: the guard stops it again
    WallRig r(WallRig::remote_cfg());
    r.wall_mm = 1000;
    r.key(A4);
    r.key(B7);
    r.key(B7);
    bool pressed = false;
    for (int i = 0; i < 30000 / 4 && !(pressed && r.mind.guard().action() == Action::Holding); i++) {
      r.pass();
      if (!pressed && r.mind.guard().action() == Action::Stopping) {
        pressed = true;
        r.key(B5);
      }
    }
    r.run_ms(3000);
    CHECKF(!r.mind.walker().active() && r.gap() >= 100 && r.mind.guard().stops() >= 2,
           "walking %d, gap %.0f mm", r.mind.walker().active(), r.gap());
    std::printf("guard: B5 (+5 to +4) during the stop: stopped again, %.0f mm short of the wall\n", r.gap());
  }
  {  // holding: A6 from standing turns in place (allowed); B7 then would walk straight forward: refused
    WallRig r(WallRig::remote_cfg());
    r.wall_mm = 700;
    r.key(A4);
    CHECK(r.run_until_hold(20000));
    r.run_ms(1500);
    r.key(A6);
    CHECK(r.run_until_walking(20000));
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Left);
    uint32_t refused = r.mind.guard().refused();
    r.key(B7);
    r.run_ms(1000);
    CHECK(r.mind.guard().refused() == refused + 1 && r.mind.walker().goal().direction == engine::Direction::Left);
    r.key(B5);  // out of the turn backward: allowed
    r.run_ms(1000);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Back);
  }
  {  // holding, not walking: B7 would start a forward walk: refused; B5 starts one backward: allowed
    WallRig r(WallRig::remote_cfg());
    r.wall_mm = 700;
    r.key(A4);
    CHECK(r.run_until_hold(20000));
    r.run_ms(1500);
    uint32_t refused = r.mind.guard().refused();
    r.key(B7);
    r.run_ms(1000);
    CHECK(r.mind.guard().refused() == refused + 1 && !r.mind.walker().active());
    CHECK(r.recs().last("B7", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD));
    r.key(B5);
    CHECK(r.run_until_walking(20000));
    CHECK(r.mind.guard().refused() == refused + 1 && r.mind.walker().active() &&
          r.mind.walker().goal().direction == engine::Direction::Back);
  }
}

// Light sleep (power/sleep.h): after A7 Kilo lies in REST, then LIMP, the head down, and the sensor
// reads the floor at 55-63 mm (the recordings), with the odd dropout and outlier. The
// guard must not act, wake him or count refusals, and the eyes must not flap between colours.
void test_light_sleep_floor() {
  MindConfig c = WallRig::remote_cfg();
  c.light_sleep = true;
  WallRig r(c, true);
  r.wall_mm = 1500;  // standing: something far ahead
  r.run_ms(2000);
  r.key(0xA2);  // A7: rest, light sleep in 30 s
  r.wall_mm = 59;  // lying: the floor under his nose, +-4 mm, 5 % outliers, 3 % dropouts
  r.noise_mm = 4;
  r.outliers = 0.05;
  r.dropouts = 0.03;
  size_t eyes_before = r.body.count(KILO_MSG_SET_EYES);
  uint32_t changes_before = 0;
  {
    kilo_host_guard_status_t s;
    r.mind.guard().fill(s);
    changes_before = s.zone_changes;
  }
  r.run_ms(60000);
  kilo_host_guard_status_t s;
  r.mind.guard().fill(s);
  CHECKF(r.mind.sleep().asleep() && r.mind.sleep().wakes() == 0, "asleep %d wakes %u", r.mind.sleep().asleep(),
         (unsigned)r.mind.sleep().wakes());
  CHECK(r.mind.guard().action() == Action::Watch && s.stops == 0 && s.pullbacks == 0 && s.refused == 0);
  CHECKF(s.zone_changes == changes_before && r.mind.guard().zone() == Zone::Green, "zone changes %u while lying",
         (unsigned)(s.zone_changes - changes_before));
  // green until he sleeps, then dark with the dim green blink (signal/signal.h): never blue or red
  const Goal* g = r.mind.link().goal(KILO_MSG_SET_EYES);
  CHECK(g != nullptr && g->payload[1] == 0 && g->payload[3] == 0 &&
        (g->payload[2] == 0 || g->payload[2] == kLevel / 3));
  CHECK(r.posture_goal() == KILO_POSTURE_LIMP);
  std::vector<Sent> sent = r.body.of(KILO_MSG_SET_EYES);
  size_t eyes = sent.size() - eyes_before, other = 0;
  for (size_t i = eyes_before; i < sent.size(); i++)
    if (sent[i].payload.size() != 4 || sent[i].payload[1] != 0 || sent[i].payload[3] != 0) other++;
  CHECK(other == 0);
  std::printf("guard: light sleep, the floor at 55-63 mm for 60 s: zone %s, %u zone changes, %zu SET_EYES (green, then "
              "asleep: dark and the dim blink), %u floor readings ignored\n",
              zone_name(r.mind.guard().zone()), (unsigned)(s.zone_changes - changes_before), eyes,
              (unsigned)r.mind.guard().range().floor_ignored());
}

void test_hand_and_floor_do_not_stop() {
  WallRig r(WallRig::remote_cfg());
  r.wall_mm = 100000;  // nothing ahead
  r.key(A4);
  r.run_ms(2500);
  for (int i = 0; i < 5; i++) {  // a hand waved past: one short reading at a time
    r.override_mm = 120;
    r.run_ms(500);
  }
  CHECK(r.mind.guard().action() == Action::Watch && r.mind.walker().active() && r.mind.guard().stops() == 0);
  // the head held tilted down, told 25 deg: the floor's echo, from where the rule has it answer, is ignored
  CHECK(client_look(r.mind.link(), 0, -25));
  r.run_ms(500);  // (the head is down before the floor answers it: nearer than a walk's blue, level it would be a thing)
  r.fixed_mm = floor_of(r.mind, 0, -25).at;  // the floor stays that far ahead as he walks
  uint32_t floor_before = r.mind.guard().range().floor_ignored();
  r.run_ms(1000);
  r.fixed_mm = -1;
  CHECKF(r.mind.guard().action() == Action::Watch && r.mind.guard().range().floor_ignored() > floor_before, "action %s decision %s floor %u/%u", action_name(r.mind.guard().action()), r.mind.guard().decision(), (unsigned)r.mind.guard().range().floor_ignored(), (unsigned)floor_before);
  r.wall_mm = 100000;
  // a hand held there: stops
  CHECK(client_look(r.mind.link(), 0, 0));
  r.wall_mm = r.body_pos() + 280;
  bool held = r.run_until_hold(15000);  // 280 mm at 144 mm/s: inside BLUE's way, so RED and a back-off first
  CHECKF(held, "a hand held: zone %s action %s mm %.0f walking %d", zone_name(r.mind.guard().zone()),
         action_name(r.mind.guard().action()), r.mind.guard().range().mm(), r.mind.walker().active());
}

void test_backward_trick_pickup_and_off_do_not_trigger() {
  {  // walking backward toward something "ahead" (the sensor looks forward): nothing
    WallRig r(WallRig::remote_cfg());
    r.key(B5);  // from standing: backward at the slowest level (-1) ...
    r.key(B5);
    r.key(B5);  // ... to -3 (the walk, 58 mm/s)
    r.run_ms(1500);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Back);
    r.wall_mm = 160 - r.travel;
    r.run_ms(1500);
    CHECK(r.mind.guard().stops() == 0 && r.mind.guard().pullbacks() == 0 && r.mind.walker().active());
  }
  {  // the guard off (kilo guard off --host): nothing; on again: it acts
    MindConfig c = WallRig::remote_cfg();
    c.guard = false;
    WallRig r(c);
    r.wall_mm = 600;
    r.key(A4);
    r.run_ms(6000);
    CHECK(r.mind.guard().stops() == 0 && r.mind.walker().active() && r.mind.guard().zone() != Zone::Green);
    r.mind.guard().set_enabled(true);
    CHECK(r.run_until_hold(3000));
  }
}

void test_eyes() {
  {  // a body with eyes: green (once ready), then blue at the stop, the colour latched as SET_EYES
    WallRig r(WallRig::remote_cfg(), true);
    r.run_ms(1000);
    const Goal* g = r.mind.link().goal(KILO_MSG_SET_EYES);
    CHECK(g != nullptr && g->payload[0] == 0x3F && g->payload[2] == kLevel && g->payload[1] == 0 &&
          g->payload[3] == 0);
    CHECK(r.mind.guard().eyes_driven());
    r.wall_mm = 700;
    r.key(A4);
    CHECK(r.run_until_hold(20000));
    g = r.mind.link().goal(KILO_MSG_SET_EYES);
    CHECK(g != nullptr && g->payload[3] == kLevel && r.mind.guard().eyes() == Eyes::Blue);
    r.wall_mm = r.travel + 60;  // closer: red (the walk has ended: the still thresholds)
    r.run_ms(600);
    g = r.mind.link().goal(KILO_MSG_SET_EYES);
    CHECK(g != nullptr && g->payload[1] == kLevel && r.mind.guard().eyes() == Eyes::Red);
  }
  {  // the old firmware (no EYES in HELLO caps): no SET_EYES, the colour kept in the mind only
    WallRig r(WallRig::remote_cfg(), false);
    r.run_ms(500);
    CHECK(r.body.count(KILO_MSG_SET_EYES) == 0 && !r.mind.guard().eyes_driven());
    kilo_host_guard_status_t s;
    r.mind.guard().fill(s);
    CHECK(s.enabled == 1 && s.eyes_driven == 0 && s.eyes == KILO_GUARD_EYES_GREEN);
  }
}

// ---- a hand in his face, in every state ("he should always react") -------------

// Run until pred (or ms pass); the time it took, or -1.
template <typename P>
double run_until(WallRig& r, uint32_t ms, P pred) {
  for (uint32_t i = 0; i < ms; i += 4) {
    if (pred()) return i / 1000.0;
    r.pass();
  }
  return pred() ? ms / 1000.0 : -1;
}

void test_hand_in_face_walking_every_gait() {
  struct G {
    const char* name;
    uint16_t key;
    int steer;
  } gaits[] = {{"trot", A4, 0}, {"walk", C4, 0}, {"crawl", B4, 0}, {"trot", A4, 2}, {"walk", C4, -1}};
  for (const G& g : gaits) {
    for (int red = 0; red < 2; red++) {
      WallRig r(WallRig::remote_cfg());
      r.wall = false;  // nothing ahead: no echo
      r.key(g.key);
      for (int i = 0; i < (g.steer < 0 ? -g.steer : g.steer); i++) r.key(g.steer > 0 ? A6 : C6);
      r.run_ms(3000);
      CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Forward);
      r.fixed_mm = red ? 100 : 180;  // a hand put in front of his face, held there as he comes
      uint32_t hisses = r.mind.guard().hisses();
      double t_act = run_until(r, 3000, [&] { return r.mind.guard().action() != Action::Watch; });
      // the crawl and the trot, very close: they stop (reversing takes 4 s, 0.7 to 1.5 s)
      bool slow = std::strcmp(g.name, "crawl") == 0 || std::strcmp(g.name, "trot") == 0;
      bool backs = red && !slow;
      double t_halt = run_until(r, 3000, [&] { return r.mind.walker().solver().halting() || backs; });
      CHECKF(t_act >= 0 && t_act < 0.45, "%s steer %d %s: reacted after %.2f s", g.name, g.steer, red ? "RED" : "BLUE",
             t_act);
      CHECK(backs ? r.mind.guard().action() == Action::Backing : t_halt >= 0);
      double t_held = run_until(r, 12000, [&] { return r.mind.guard().action() == Action::Holding; });
      bool held = t_held >= 0;
      r.run_ms(1500);
      CHECKF(held && r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active(), "%s steer %d: held %d (%s, %s)", g.name,
             g.steer, held, action_name(r.mind.guard().action()), r.mind.guard().decision());
      CHECK(!red || (r.mind.guard().hisses() == hisses + 1 && r.mind.guard().pullbacks() == (backs ? 1u : 0u)));
      std::printf("guard: a hand in his face (%s, %3.0f mm) walking %-5s%s: acts after %.2f s, sits %.1f s later\n",
                  red ? "RED " : "BLUE", r.fixed_mm, g.name, g.steer ? " steering" : "", t_act, t_held);
    }
  }
}

void test_hand_in_face_turning_backward_standing_sitting_lying() {
  {  // turning in place: BLUE keeps turning (a wall seen as he turns), RED stops him, he sits and hisses
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(A6);
    r.run_ms(2000);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Left);
    r.fixed_mm = 180;  // closer than a forward walk stops for: not while turning (green)
    r.run_ms(1500);
    CHECK(r.mind.walker().active() && !r.mind.walker().solver().stopping() && r.mind.guard().zone() == Zone::Green);
    r.fixed_mm = 100;
    r.run_ms(1500);
    CHECK(r.mind.walker().active() && !r.mind.walker().solver().stopping() && r.mind.guard().zone() == Zone::Blue);
    r.fixed_mm = 60;
    double t = run_until(r, 3000, [&] { return r.mind.walker().solver().halting(); });
    CHECKF(t >= 0 && t < 0.45, "turning: halted after %.2f s", t);
    CHECK(r.run_until_hold(6000) && r.mind.guard().hisses() == 1 && r.mind.guard().pullbacks() == 0);
    std::printf("guard: a hand in his face (RED) turning in place: the quick stop after %.2f s, sits\n", t);
  }
  {  // walking backward: away from it already, nothing but the eyes
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(B5);  // from standing: backward (the walk), then faster backward to -3
    r.key(B5);
    r.key(B5);
    r.run_ms(1500);
    CHECK(r.mind.walker().goal().direction == engine::Direction::Back);
    r.fixed_mm = 60;
    r.run_ms(1500);
    CHECK(r.mind.walker().active() && !r.mind.walker().solver().stopping() && r.mind.guard().zone() == Zone::Red &&
          r.mind.guard().action() == Action::Watch && r.mind.guard().eyes() == Eyes::Red);
  }
  {  // standing (B6): BLUE (110 mm): he looks at it and sits; then RED while sitting: he leans back and hisses
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(B6);
    r.run_ms(1500);
    r.fixed_mm = 110;
    double t = run_until(r, 2000, [&] { return r.mind.guard().action() == Action::Holding; });
    CHECKF(t >= 0 && t < 0.4, "standing BLUE: %.2f s", t);
    r.run_ms(200);
    const Goal* h = r.mind.link().goal(KILO_MSG_SET_HEAD);
    CHECK(h != nullptr && !r.mind.behaviour_active());
    CHECK(r.until_posture(KILO_POSTURE_SIT, 3000) || r.mind.alive().sitting());  // (the engine's move down)
    r.run_ms(300);
    size_t tricks_before = r.body.streams;
    r.fixed_mm = 60;
    t = run_until(r, 2000, [&] { return r.mind.guard().hisses() == 1; });
    r.run_ms(1500);
    CHECKF(t >= 0 && t < 0.4, "sitting RED: %.2f s", t);
    CHECK(r.body.streams > tricks_before &&
          r.mind.alive().moves_of(behaviour::AliveMove::Flinch) == 1);  // (the next sitting move may follow it)
    std::printf("guard: standing, a hand (BLUE): looks and sits after %.2f s; sitting, closer (RED): leans back\n", t);
  }
  {  // standing, RED at once: a short back-off, then he sits
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(B6);
    r.run_ms(1500);
    r.fixed_mm = 60;
    double t = run_until(r, 2000, [&] { return r.mind.guard().action() == Action::Backing; });
    CHECKF(t >= 0 && t < 0.4, "standing RED: %.2f s", t);
    CHECK(run_until(r, 3000, [&] { return r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Back; }) >= 0);
    CHECK(r.run_until_hold(10000) && r.mind.guard().pullbacks() == 1 && r.mind.guard().hisses() == 1);
    r.run_ms(1500);
    CHECK(r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active());
    std::printf("guard: standing, a hand very close (RED): backs off after %.2f s (%.0f mm), sits\n", t, r.back_travel);
  }
  {  // the release rule: a hand that comes and goes while he sits backs him off at most kBacksMax times
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    CHECK(test::latch_posture(r.mind.link(), "sit"));
    r.run_ms(1500);
    for (int i = 0; i < 5; i++) {
      r.fixed_mm = 60;
      r.run_ms(700);
      r.fixed_mm = 140;  // the hand pulled back a little: blue, not green
      r.run_ms(2500);
    }
    CHECKF(r.mind.guard().hisses() == (uint32_t)kBacksMax, "%u hisses (%s)", (unsigned)r.mind.guard().hisses(),
           r.mind.guard().decision());
    CHECK(r.mind.guard().backs() == kBacksMax);
    r.fixed_mm = -1;  // gone: green for a second releases it
    r.run_ms(2500);
    CHECK(r.mind.guard().action() == Action::Watch && r.mind.guard().backs() == 0);
    r.fixed_mm = 60;
    r.run_ms(700);
    CHECK(r.mind.guard().hisses() == (uint32_t)kBacksMax + 1);
  }
  {  // lying (A7, REST): the floor under his nose and a hand alike are the floor: the eyes stay green
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(0xA2);
    r.run_ms(1500);
    r.fixed_mm = 60;
    r.run_ms(2000);
    CHECKF(r.mind.guard().action() == Action::Watch && r.mind.guard().zone() == Zone::Green &&
               !r.mind.guard().range().has() && r.mind.guard().range().last() == perception::Seen::Floor,
           "%s %s %s", action_name(r.mind.guard().action()), zone_name(r.mind.guard().zone()), r.mind.guard().decision());
  }
  {  // the head held tilted down while standing: the floor's echo is ignored, a hand nearer than the floor answers is not
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(B6);
    r.run_ms(1000);
    CHECK(client_look(r.mind.link(), 0, -25));
    const state::FloorEcho floor = floor_of(r.mind, 0, -25);
    CHECKF(floor.looks() && floor.from < floor.at && floor.at < floor.far, "the floor's echo from %.0f mm, expected at %.0f, to %.0f", floor.from, floor.at, floor.far);
    r.run_ms(500);  // (the head is down first)
    r.fixed_mm = floor.at;
    r.run_ms(2000);
    CHECK(r.mind.guard().zone() == Zone::Green && r.mind.guard().action() == Action::Watch &&
          r.mind.guard().range().floor_ignored() > 10);
    // (the guard holds the same number: GUARD floor_from)
    CHECKF(std::fabs(r.mind.kilo().now.sensed.floor_mm - floor.from) < 3, "the guard has the floor from %.0f mm, the rule %.0f", r.mind.kilo().now.sensed.floor_mm, floor.from);
    r.fixed_mm = floor.from - 15;
    CHECK(run_until(r, 1500, [&] { return r.mind.guard().action() != Action::Watch; }) >= 0);
  }
  {  // no echo right after very close (a hand closer than the sensor measures): still red for a second
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    CHECK(test::latch_posture(r.mind.link(), "sit"));
    r.run_ms(1500);
    r.fixed_mm = 70;
    r.run_ms(500);
    CHECK(r.mind.guard().zone() == Zone::Red);
    r.fixed_mm = 0;  // no echo
    r.run_ms(700);
    CHECK(r.mind.guard().zone() == Zone::Red && r.mind.guard().range().close_hold());
    r.run_ms(800);
    CHECK(r.mind.guard().zone() == Zone::Green);
  }
}

// ---- not walking forward: the closer thresholds ("maybe the threshold can be lowered
// when he's not moving forward"), and the moves between them and the walking ones -------------

// What he already knows stands there (the exploring mode's grid has it where the reading is: GuardHost::known_thing): a
// walk at it is stopped as for anything, but he is not sat down for it, and standing before it he does not react;
// something that is not that thing gets the whole reaction. The guard's host says which it is: here the test does.
struct KnowingHost final : guard::GuardHost {
  guard::GuardHost& mind;
  bool known = false;
  int sits = 0, noticed = 0;
  explicit KnowingHost(guard::GuardHost& m) : mind(m) {}
  void sit_and_behave() override { sits++, mind.sit_and_behave(); }
  const char* not_now() override { return mind.not_now(); }
  intent::State still() override { return mind.still(); }
  void notice() override { noticed++, mind.notice(); }
  bool flinch() override { return mind.flinch(); }
  bool may_back(double mm) override { return mind.may_back(mm); }
  bool known_thing() override { return known; }
  void guard_did(const kilo_rec_guard_t& g, const char* why, const char* gait) override { mind.guard_did(g, why, gait); }
};

void test_what_he_knows_stands_there() {
  for (const bool known : {true, false}) {
    {  // walking at it: the walk is stopped either way; he sits only for what he does not know
      WallRig r(WallRig::remote_cfg());
      KnowingHost host(r.mind);
      host.known = known;
      r.mind.guard().set_host(&host);
      r.key(A4);
      r.run_ms(2500);
      r.wall_mm = r.body_pos() + 600;
      const bool held = r.run_until_hold(15000);
      r.run_ms(3000);
      CHECKF(held && r.mind.guard().stops() >= 1 && !r.mind.walker().active(), "%s: held %d, stops %u, walking %d", known ? "known" : "new", held, (unsigned)r.mind.guard().stops(),
             r.mind.walker().active());
      CHECKF((host.sits == 0) == known && (r.posture_goal() == KILO_POSTURE_SIT) == !known, "%s: he was sat down %d times, posture %d", known ? "known" : "new", host.sits, r.posture_goal());
      r.mind.guard().set_host(&r.mind);
    }
    {  // standing, it comes into blue: no reaction to what he knows, the look and the sit for what he does not
      WallRig r(WallRig::remote_cfg());
      KnowingHost host(r.mind);
      host.known = known;
      r.mind.guard().set_host(&host);
      r.wall = false;
      r.key(B6);
      r.run_ms(1500);
      r.fixed_mm = 110;
      r.run_ms(3000);
      CHECKF((r.mind.guard().reactions() == 0) == known && (host.sits == 0) == known && (host.noticed == 0) == known && r.mind.guard().zone() == Zone::Blue,
             "%s: %u reactions, sat %d times, looked %d times", known ? "known" : "new", (unsigned)r.mind.guard().reactions(), host.sits, host.noticed);
      r.mind.guard().set_host(&r.mind);
    }
  }
}

void test_still_thresholds() {
  {  // standing (B6) with something at 190 mm: nothing; at 110: looks at it and sits
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    r.key(B6);
    r.run_ms(1500);
    r.fixed_mm = 190;
    r.run_ms(3000);
    CHECKF(r.mind.guard().action() == Action::Watch && r.mind.guard().reactions() == 0 &&
               r.mind.guard().zone() == Zone::Green && r.mind.guard().eyes() == Eyes::Green &&
               r.posture_goal() == KILO_POSTURE_STAND,
           "standing at 190: %s %s posture %d", action_name(r.mind.guard().action()), zone_name(r.mind.guard().zone()),
           r.posture_goal());
    CHECK(r.mind.guard().walk_zone() == Zone::Blue && r.mind.guard().blue_now() == kRange.stand_blue_mm &&
          r.mind.guard().red_now() == kRange.stand_red_mm);
    r.fixed_mm = 110;
    double t = run_until(r, 2000, [&] { return r.mind.guard().action() == Action::Holding; });
    r.run_ms(1500);
    CHECKF(t >= 0 && t < 0.4 && r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active(), "standing at 110: %.2f s", t);
    std::printf("guard: standing at 190 mm: nothing; at 110 mm: looks and sits after %.2f s\n", t);
  }
  {  // sitting with something at 150 mm: B6 stands him up, and he stays standing; a forward key is refused
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    CHECK(test::latch_posture(r.mind.link(), "sit"));
    r.run_ms(1500);
    r.fixed_mm = 150;
    r.run_ms(1000);
    r.key(B6);
    r.run_ms(5000);
    CHECKF(r.posture_goal() == KILO_POSTURE_STAND && r.mind.guard().action() == Action::Watch &&
               r.mind.guard().reactions() == 0 && !r.mind.behaviour_active(),
           "B6 at 150: posture %d %s reactions %u", r.posture_goal(), action_name(r.mind.guard().action()),
           (unsigned)r.mind.guard().reactions());
    r.key(A4);  // (a): a walk would stop at once (BLUE below 200): it does not start
    r.run_ms(1000);
    CHECKF(r.recs().last("A4", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD) &&
               r.mind.guard().action() == Action::Watch,
           "A4 at 150 not refused as expected");
    CHECK(!r.mind.walker().active() && r.mind.guard().refused() == 1 && r.mind.guard().stops() == 0);
    r.key(A6);  // turning is allowed
    r.run_ms(1000);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Left);
    r.key(B6);
    r.run_ms(2000);
    r.fixed_mm = 300;  // moved away: forward walking again
    r.run_ms(500);
    r.key(A4);
    r.run_ms(800);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Forward);
    std::printf("guard: B6 with something at 150 mm: stands and stays standing; A4 refused\n");
  }
  {  // (b): the quick stop at the walking distance, then B6: he stands and stays standing, forward keys stay
     // refused until the way is clear for walking, and then the hold releases
    WallRig r(WallRig::remote_cfg());
    r.wall_mm = 700;
    r.key(A4);
    CHECK(r.run_until_hold(20000));
    double gap = r.gap();
    r.run_ms(1500);
    CHECK(r.posture_goal() == KILO_POSTURE_SIT && !r.mind.behaviour_active());
    CHECKF(gap > kRange.stand_blue_mm && gap < kRange.ahead_min_mm, "stopped %.0f mm short", gap);
    CHECK(r.mind.guard().zone() == Zone::Green && r.mind.guard().walk_zone() != Zone::Green);
    r.key(B6);
    r.run_ms(5000);
    CHECKF(r.posture_goal() == KILO_POSTURE_STAND && r.mind.guard().action() == Action::Holding &&
               r.mind.guard().reactions() == 0 && !r.mind.behaviour_active(),
           "after the stop, B6: posture %d %s reactions %u (%s)", r.posture_goal(), action_name(r.mind.guard().action()),
           (unsigned)r.mind.guard().reactions(), r.mind.guard().decision());
    CHECK(r.mind.guard().eyes() == Eyes::Green);
    r.key(A4);
    r.run_ms(500);
    CHECKF(r.recs().last("A4", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_DISTANCE_GUARD) &&
               r.mind.guard().action() == Action::Holding,
           "A4 after the stop not refused as expected");
    CHECK(!r.mind.walker().active());
    r.wall = false;  // taken away: the hold releases, forward walking again
    r.run_ms(1500);
    CHECK(r.mind.guard().action() == Action::Watch && !r.mind.guard().holds());
    r.key(A4);
    r.run_ms(800);
    CHECK(r.mind.walker().active() && r.mind.walker().goal().direction == engine::Direction::Forward);
    std::printf("guard: stopped %.0f mm short at trot +3, then B6: stands, stays standing, A4 refused until clear\n",
                gap);
  }
  {  // through the guard: the still hysteresis, BLUE from 119 to 160, RED from 79 to 120 (sitting: the eyes only
     // after the first look and lean)
    WallRig r(WallRig::remote_cfg());
    r.wall = false;
    CHECK(test::latch_posture(r.mind.link(), "sit"));
    r.run_ms(1500);
    struct S {
      double mm;
      Zone z;
    } steps[] = {{125, Zone::Green}, {115, Zone::Blue}, {155, Zone::Blue}, {165, Zone::Green}, {115, Zone::Blue},
                 {85, Zone::Blue},   {75, Zone::Red},   {115, Zone::Red},  {125, Zone::Blue},  {170, Zone::Green}};
    for (const S& st : steps) {
      r.fixed_mm = st.mm;
      r.run_ms(600);
      CHECKF(r.mind.guard().zone() == st.z, "sitting at %.0f mm: zone %s", st.mm, zone_name(r.mind.guard().zone()));
    }
  }
}

// ---- the battery at rest, and the eyes' orange --------------------------------------------

// Tables the battery tests state for themselves (MindConfig::battery_moves), never the spec's, which is
// written from the recordings after every run: one where every move needs only empty, and one shaped as the
// pack's table stood when the orange came on at 6981 mV with nothing refused (every key's move learned under
// empty; designs taken as they are now).
constexpr power::MoveTable kNoLimits = {nullptr, 0, 0};
power::MoveTable low_limits_table() {
  static power::MoveLimit t[] = {{"handshake", 5387, 3, 0}, {"kick", 5382, 4, 0},    {"pop", 5340, 6, 0},
                                 {"rear_up", 6046, 1, 0},   {"scratch", 5420, 3, 0}, {"table", 5660, 2, 0},
                                 {"come_here", 5637, 2, 0}};
  for (power::MoveLimit& m : t) m.design = tricks::move_design(m.name);
  return power::MoveTable{t, sizeof t / sizeof t[0]};
}
MindConfig battery_cfg(const power::MoveTable& table) {
  MindConfig c = WallRig::remote_cfg();
  c.battery_moves = table;
  return c;
}

// At a wall: the legs' load sags the reading far below the tired mark while he walks and for a moment
// after; at rest the pack holds above it. The guard stops him and he sits: he is not taken for tired and
// laid down for it, and the eyes stay the zone's. (Untried moves need 7400 mV: tired under
// 7500; at rest 7600, under load 6900.)
void test_sag_does_not_send_the_runner_to_rest() {
  WallRig r(battery_cfg(MindRig::kFreshPack), true);
  r.body.batt_mv = 7600;
  r.run_ms(21000);  // the rig's first 8000 mV out of the window
  r.wall_mm = r.travel + 1000;
  r.key(A4);
  uint64_t walked_until = 0;
  bool held = false;
  for (int i = 0; i < 20000 / 4 && !held; i++) {
    bool loaded = r.mind.walker().active() || r.body.mode == KILO_MODE_STREAM;
    if (loaded) walked_until = r.body.clock.t;
    r.body.batt_mv = loaded || r.body.clock.t < walked_until + 1500000 ? 6900 : 7600;  // the sag, 1.5 s after too
    r.pass();
    held = r.mind.guard().action() == Action::Holding;
  }
  CHECK(held);
  for (int i = 0; i < 4000 / 4; i++) {
    r.body.batt_mv = r.body.clock.t < walked_until + 1500000 ? 6900 : 7600;
    r.pass();
  }
  CHECK(!r.mind.behaviour_active());
  CHECKF(r.posture_goal() == KILO_POSTURE_SIT, "posture %d", r.posture_goal());
  CHECK(!r.mind.tired());
  for (const kilo_rec_pack_state_t& b : r.recs().batteries) CHECK(!b.tired);
  // the raw reading is still what the metrics and kilo status show
  CHECK(r.metric("battery", "mv") == "7600" && r.metric("battery", "min_mv") == "6900" &&
        r.metric("battery", "rested_mv") == "7600");
}

// Tired (power/battery.h tired): what every move on a key needs (the highest move_min_mv of them), and the
// margin above it and the hysteresis past that (spec [battery] tired_margin_mv, tired_clear_mv).
void test_tired_marks() {
  CHECK(power::keys_need_mv(kNoLimits, kEmptyMv) == kEmptyMv);
  CHECK(power::keys_need_mv(MindRig::kFreshPack, kEmptyMv) == 7400);  // every key's move untried: the table's untried limit
  CHECK(power::keys_need_mv(low_limits_table(), kEmptyMv) == kEmptyMv);  // learned under empty: empty
  // a learned limit on a key's move (A3's hi, B1's get-up) moves it; one on a move no key asks for, or of an
  // older design, does not
  CHECK(remote::on_a_key("hi") && !remote::on_a_key("dig") && remote::on_a_key("rear_up"));
  static power::MoveLimit t[] = {{"hi", 7300, 2, 0}, {"dig", 7900, 1, 0}, {"rear_up", 8000, 1, 0}, {"pop", 7350, 6, 0}};
  t[0].design = tricks::move_design("hi");
  t[1].design = tricks::move_design("dig");
  t[2].design = (uint16_t)(tricks::move_design("rear_up") + 1);  // not its current design
  t[3].design = tricks::move_design("pop");
  CHECK(power::keys_need_mv(power::MoveTable{t, 3}, kEmptyMv) == 7300);
  CHECK(power::keys_need_mv(power::MoveTable{t, 4}, kEmptyMv) == 7350);
  // ... as do a gait key's and B6's way to standing; the way to sitting, on no key, does not
  for (const char* move : {"walk", "crawl", "trot", "be_standing", "be_sitting"}) {
    const power::MoveLimit one = {move, 7300, 1, tricks::move_design(move)};
    CHECKF(power::keys_need_mv(power::MoveTable{&one, 1}, kEmptyMv) == (std::strcmp(move, "be_sitting") != 0 ? 7300 : kEmptyMv), "%s",
           move);
  }
  // the marks: tired under need + margin; once tired, until need + margin + clear
  const power::BatteryMarks need = power::battery_marks(kNumbers, power::MoveTable{t, 3});
  const uint16_t under = (uint16_t)(7300 + kNumbers.battery.tired_margin_mv);
  const uint16_t clear = (uint16_t)(under + kNumbers.battery.tired_clear_mv);
  CHECK(need.need_mv == 7300 && need.tired_mv == under && need.clear_mv == clear);
  CHECK(!power::tired(false, false, true, under, need) && power::tired(false, false, true, under - 1, need));
  CHECK(power::tired(true, false, true, clear - 1, need) && !power::tired(true, false, true, clear, need));
  CHECK(power::tired(false, true, true, 8400, need) && power::tired(true, true, false, 0, need));  // LOW_BATT
  CHECK(!power::tired(true, false, false, 0, need) && !power::tired(false, false, false, 0, need));  // no reading
}

// The eyes and the behaviour's rest on the one mark: with the pack's table as it stood (every key's move
// needs only empty), green at 6981 mV at rest; just under the margin above it orange, and the runner rests
// on the same tick; orange through the hysteresis; green again past it, the runner out of its rest on the
// same tick. A table with a higher learned limit on a key's move moves the mark with it.
void test_low_at_rest_rests_and_the_eyes_are_orange() {
  auto rgb = [](WallRig& r) {
    const Goal* g = r.mind.link().goal(KILO_MSG_SET_EYES);
    return g == nullptr ? -1 : (g->payload[1] << 16) | (g->payload[2] << 8) | g->payload[3];
  };
  const int green = kLevel << 8, orange = (kLevel << 16) | (kLevel / 3 << 8), blue = kLevel,
            red = kLevel << 16;
  // each runner tick: it rests (low_battery) exactly while the Mind is tired
  auto run_watching = [](WallRig& r, int ms, uint32_t& mismatches) {
    uint32_t ticks = r.mind.runner().ticks();
    for (int i = 0; i < ms / 4; i++) {
      r.pass();
      if (!r.mind.behaviour_active() || r.mind.runner().ticks() == ticks) continue;
      ticks = r.mind.runner().ticks();
      const behaviour::Choice* c = r.mind.runner().record().choice;
      bool rests = c != nullptr && c->name != nullptr && std::strcmp(c->name, "low_battery") == 0;
      if (rests != r.mind.tired()) mismatches++;
    }
  };
  {
    power::MoveTable table = low_limits_table();
    const power::BatteryMarks marks = power::battery_marks(kNumbers, table);
    const uint16_t under = marks.tired_mv, clear = marks.clear_mv;
    WallRig r(battery_cfg(table), true);
    r.wall = false;
    r.body.batt_mv = 6981;
    r.run_ms(22000);  // the rig's first 8000 mV out of the window
    CHECKF(!r.mind.tired() && rgb(r) == green, "6981 mV at rest, the keys' moves need %u", (unsigned)marks.need_mv);
    r.key(A5);  // the behaviour on
    uint32_t mismatches = 0;
    run_watching(r, 3000, mismatches);
    CHECK(r.mind.behaviour_active() && !r.mind.tired());
    // just under the margin
    r.body.batt_mv = (uint16_t)(under - 1);
    run_watching(r, 500, mismatches);  // the higher readings before still in the window: not yet
    CHECK(!r.mind.tired());
    run_watching(r, 21000, mismatches);
    CHECK(r.mind.tired() && r.mind.guard().eyes() == Eyes::Orange && rgb(r) == orange);
    const kilo_rec_pack_state_t b = r.recs().batteries.back();
    CHECKF(b.tired == 1 && b.rested_mv == under - 1, "tired %u at %u, under %u", b.tired, b.rested_mv, under);
    kilo_host_guard_status_t st;
    r.mind.guard().fill(st);
    CHECK(st.eyes == KILO_GUARD_EYES_ORANGE && st.zone == KILO_GUARD_ZONE_GREEN);
    CHECK(r.metric("guard", "zone") == "green" && r.metric("guard", "eyes") == "orange");
    run_watching(r, 3000, mismatches);  // the runner: the low-battery branch, REST
    CHECKF(r.posture_goal() == KILO_POSTURE_REST, "posture %d", r.posture_goal());
    // within the hysteresis: still tired
    r.body.batt_mv = (uint16_t)(clear - 1);
    run_watching(r, 1000, mismatches);
    CHECK(r.mind.tired() && rgb(r) == orange);
    r.body.batt_mv = clear;
    run_watching(r, 1000, mismatches);
    CHECK(!r.mind.tired() && rgb(r) == green && r.recs().batteries.back().tired == 0 &&
          r.recs().batteries.back().rested_mv == clear);
    run_watching(r, 3000, mismatches);
    CHECKF(mismatches == 0, "%u runner ticks rested while the Mind was not tired, or the other way",
           (unsigned)mismatches);
    r.key(B6);
  }
  {  // a higher learned limit on a key's move (A3's hi) moves the mark with it
    static power::MoveLimit t[] = {{"hi", 7300, 2, 0}};
    t[0].design = tricks::move_design("hi");
    const power::MoveTable table = {t, 1};
    CHECK(power::keys_need_mv(table, kEmptyMv) == 7300);
    WallRig r(battery_cfg(table), true);
    r.wall = false;
    r.body.batt_mv = 6981;
    r.run_ms(22000);
    CHECK(r.mind.tired() && rgb(r) == orange);
    r.body.batt_mv = power::battery_marks(kNumbers, table).tired_mv;  // at the margin, but tired until the hysteresis
    r.run_ms(500);
    CHECK(r.mind.tired());
    r.body.batt_mv = power::battery_marks(kNumbers, table).clear_mv;
    r.run_ms(500);
    CHECK(!r.mind.tired() && rgb(r) == green);
  }
  {  // tired, then a wall: blue and red win over orange, and orange comes back when clear
    WallRig r(battery_cfg(MindRig::kFreshPack), true);
    r.body.batt_mv = 7450;  // untried moves need 7400: tired under 7500
    r.run_ms(21000);
    CHECK(r.mind.tired() && rgb(r) == orange);
    // (a tired Kilo that stops at a wall then lies down in the runner's REST, and lying the range is the
    // floor's: so blue and red are checked while he walks)
    r.wall_mm = r.travel + 900;
    r.key(A4);
    bool blue_seen = false, red_seen = false, ok = true;
    for (int i = 0; i < 20000 / 4 && !red_seen; i++) {
      r.pass();
      Zone z = r.mind.guard().zone();
      if (z == Zone::Blue && !blue_seen) {
        blue_seen = true;
        ok = ok && rgb(r) == blue && r.mind.guard().eyes() == Eyes::Blue;
        r.wall_mm = r.travel + 100;  // then very close
      }
      if (z == Zone::Red) {
        red_seen = true;
        ok = ok && rgb(r) == red && r.mind.guard().eyes() == Eyes::Red;
      }
    }
    CHECK(blue_seen && red_seen && ok);
    r.wall = false;  // gone: no echo (held as very close for kCloseHoldS), then green
    r.run_ms(2000);
    CHECKF(r.mind.guard().zone() == Zone::Green && rgb(r) == orange, "zone %s", zone_name(r.mind.guard().zone()));
  }
  {  // the body's LOW_BATT mode: tired whatever the reading
    WallRig r(battery_cfg(kNoLimits), true);
    r.wall = false;
    r.body.mode = KILO_MODE_LOW_BATT;
    r.run_ms(1000);  // (and ready)
    CHECK(r.mind.tired() && rgb(r) == orange && r.recs().batteries.back().tired == 1 && r.mind.kilo().now.battery.now().board_low);
    r.body.mode = KILO_MODE_IDLE;
    r.run_ms(200);
    CHECK(!r.mind.tired() && rgb(r) == green);
  }
  {  // USB power: no reading, never tired
    WallRig r(battery_cfg(kNoLimits), true);
    r.wall = false;
    r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
    r.body.batt_mv = 5000;
    r.run_ms(2000);
    uint16_t mv;
    CHECK(!r.mind.tired() && !r.mind.kilo().now.battery.rested_mv(&mv) &&
          r.mind.kilo().now.battery.level() == KILO_PACK_LEVEL_USB);
  }
}

void test_rested_battery() {
  power::RestedBattery b((uint32_t)kNumbers.loops.battery.rested_window_s);
  uint16_t mv = 0;
  CHECK(!b.mv(0, &mv));
  uint64_t t = 1000000;
  for (int i = 0; i < 100; i++, t += 40000) b.add(t, i % 10 == 0 ? 7450 : 7150, false);  // a reading high every 0.4 s
  CHECK(b.mv(t, &mv) && mv == 7450);
  for (int i = 0; i < 600; i++, t += 40000) b.add(t, 7150, false);  // 24 s of sag only: the window forgets the high
  CHECK(b.mv(t, &mv) && mv == 7150);
  CHECK(!b.mv(t + 21000000, &mv));  // nothing for 21 s: none
  b.add(t, 7300, false);
  b.add(t + 40000, 0, true);  // USB power: forgotten
  CHECK(!b.mv(t + 40000, &mv));
}

// ---- the alive layer ---------------------------------------------------------------------

// The four feet's places on the floor at joints j (as the rest finder sets him down), each less the four's
// middle: the same for two poses means the feet did not move against each other (the body only moved over
// them: no foot slid or left the floor). *lift: the highest foot above the lowest (mm).
void feet_on_floor(const planner::BodyModel& m, const engine::Joints& j, double xy[4][2], double* lift) {
  engine::Rest r = engine::rest(m, engine::Servos::Calibrated, j);
  double w[4][3], cx = 0, cy = 0, lo = 1e9, hi = -1e9;
  for (int leg = 0; leg < 4; leg++) {
    planner::V3 h, k, f;
    engine::leg_at(m, engine::Servos::Calibrated, j, leg, &h, &k, &f);
    for (int a = 0; a < 3; a++)
      w[leg][a] = (double)(r.R[a][0] * f.x + r.R[a][1] * f.y + r.R[a][2] * f.z);
    cx += w[leg][0] / 4;
    cy += w[leg][1] / 4;
    lo = w[leg][2] < lo ? w[leg][2] : lo;
    hi = w[leg][2] > hi ? w[leg][2] : hi;
  }
  for (int leg = 0; leg < 4; leg++) {
    xy[leg][0] = w[leg][0] - cx;
    xy[leg][1] = w[leg][1] - cy;
  }
  *lift = hi - lo;
}

void test_alive_moves() {
  FakeBody body;
  CaptureLog log;
  SerialLink link(body.serial, body.clock, log);
  LogRing ring(body.clock, &log);
  const state::Sensed sensed{kBody, kBody.numbers};
  WatchRig watch(body.clock, kBody);
  tricks::TrickPlayer player(link, body.clock, ring, kBody, sensed.still, watch);
  engine::Walker walker(link, body.clock, ring, kBody, sensed, watch.runner, watch);
  RequestRig asks(link, walker, player, watch, ring);
  request::Requests& req = asks.req;
  behaviour::Alive a(link, req, ring, 3);
  planner::BodyModel model;
  engine::Joints stand;
  engine::posture_joints(KILO_POSTURE_STAND, &stand);
  double stand_xy[4][2], lift0;
  feet_on_floor(model, stand, stand_xy, &lift0);
  double ang[KILO_JOINT_COUNT];
  CHECK(behaviour::stand_legs(model, {0, 0, 0, 0}, ang));
  for (int k = 3; k < (int)KILO_JOINT_COUNT; k++) CHECKF(ang[k] == stand.a[k], "joint %d: %.0f", k, ang[k]);
  // every standing move the layer can draw: no foot moves (each foot's place on the floor within a millimetre
  // of STAND's, every foot on the floor), the centre of mass stand_margin_mm inside the feet, no servo past a
  // light move's load, the head within the look's range; and
  // every move carries the head and the tail, most of them move the head or
  // the tail clearly, and the body's poses are small
  double worst_feet = 0, worst_lift = 0, worst_margin = 1e9, worst_load = 0, most_roll = 0, most_dh = 0;
  int looks = 0, lively = 0, n_moves = 0;
  double most_pan = 0, most_tail = 0;
  for (int i = 0; i < 600; i++) {
    behaviour::AliveMove m = (behaviour::AliveMove)(i % (int)behaviour::AliveMove::kCount);
    behaviour::BodyPose pose;
    const tricks::Trick& t = a.plan_stand_move(m, &pose);
    const char* why = tricks::trick_problem(t);
    CHECKF(why == nullptr && t.end_posture == KILO_POSTURE_STAND, "%s: %s", behaviour::alive_move_name(m), why ? why : "");
    CHECKF((t.joint_mask & 0x7u) == 0x7u, "%s: the head and the tail in every move", behaviour::alive_move_name(m));
    n_moves++;
    double pan = 0, tilt = 0, tail = 0;
    for (int f = 0; f < t.n_frames; f++) {
      pan = std::max(pan, std::fabs((double)t.frames[f].ang[0]));
      tilt = std::max(tilt, std::fabs((double)t.frames[f].ang[1]));
      tail = std::max(tail, std::fabs((double)t.frames[f].ang[2]));
    }
    CHECKF(t.frames[t.n_frames - 1].ang[0] == 0 && t.frames[t.n_frames - 1].ang[2] == 0, "%s: back to STAND's head and tail",
           behaviour::alive_move_name(m));
    if (pan >= 10 || tilt >= 8 || tail >= 10) lively++;
    looks += pan >= 10 ? 1 : 0;
    most_pan = std::max(most_pan, pan);
    most_tail = std::max(most_tail, tail);
    most_roll = std::max(most_roll, std::fabs(pose.roll));
    most_dh = std::min(most_dh, pose.dh);
    CHECKF(std::fabs(pose.roll) <= 2.0 && std::fabs(pose.pitch) <= 3.0 && pose.dh >= -4.0, "%s: the body only a little",
           behaviour::alive_move_name(m));
    for (int f = 0; f < t.n_frames; f++) {
      engine::Joints j = stand;
      for (int k = 0; k < (int)KILO_JOINT_COUNT; k++)
        if (t.frames[f].ang[k] != tricks::kAngleUnchanged) j.a[k] = t.frames[f].ang[k];
      CHECK(j.a[0] >= -kNumbers.loops.alive.stand_look_pan_deg - 0.5 && j.a[0] <= kNumbers.loops.alive.stand_look_pan_deg + 0.5 &&
            j.a[1] >= kNumbers.loops.alive.stand_look_tilt_lo_deg - 0.5 && j.a[1] <= kNumbers.loops.alive.stand_look_tilt_hi_deg + 0.5 &&
            j.a[2] >= -kNumbers.loops.alive.tail_side_deg - 0.5 && j.a[2] <= kNumbers.loops.alive.tail_side_deg + 0.5);
      double xy[4][2], lift;
      feet_on_floor(model, j, xy, &lift);
      for (int leg = 0; leg < 4; leg++)
        for (int c = 0; c < 2; c++) worst_feet = std::max(worst_feet, std::fabs(xy[leg][c] - stand_xy[leg][c]));
      worst_lift = std::max(worst_lift, lift);
      engine::Rest r = engine::rest(model, engine::Servos::Calibrated, j);
      worst_margin = std::min(worst_margin, (double)engine::support_margin(model, engine::Servos::Calibrated, j, r));
      worst_load = std::max(worst_load, (double)engine::worst_load(model, engine::Servos::Calibrated, j, r).kgcm);
    }
    if (i < 24) {  // the one predictor (as the player has it) from STAND: never tips, on his four feet
      static engine::Predictor p;
      state::Moment from;
      CHECK(engine::posture_moment(KILO_POSTURE_STAND, &from) && p.build(model, t, false, &from) && !p.result().tips);
    }
  }
  CHECKF(worst_feet <= 1.0 && worst_lift <= 1.0, "a foot moved %.2f mm, lifted %.2f mm (STAND %.2f)", worst_feet,
         worst_lift, lift0);
  CHECKF(worst_margin >= (double)kNumbers.loops.alive.stand_margin_mm - 0.5, "margin %.1f", worst_margin);
  CHECKF(worst_load <= kNumbers.alive.stand_load_kgcm, "load %.2f", worst_load);
  CHECK(looks > 0 && most_roll >= 1.0 && most_dh <= -2 && most_pan >= 40 && most_tail >= 35);
  CHECKF(lively == n_moves, "%d of %d moves turn the head or the tail clearly", lively, n_moves);
  std::printf("alive: standing moves: the feet within %.2f mm of STAND's, %.2f mm off the floor at most, the least margin %.1f mm (at least %.0f), "
              "the most load %.2f kg cm (at most %.2f), roll up to %.1f deg, down to %.1f mm, the head to %.0f deg, the tail to %.0f\n",
              worst_feet, worst_lift, worst_margin, (double)kNumbers.loops.alive.stand_margin_mm, worst_load, kNumbers.alive.stand_load_kgcm, most_roll,
              -most_dh, most_pan, most_tail);
  // every sitting trick inside the limits, never the head
  for (int i = 0; i < 400; i++) {
    behaviour::AliveMove m = (behaviour::AliveMove)(i % (int)behaviour::AliveMove::kCount);
    if (m == behaviour::AliveMove::Flinch) continue;  // (the guard's, with the head: never drawn)
    const tricks::Trick& t = a.plan_sit_move(m);
    const char* why = tricks::trick_problem(t);
    CHECKF(why == nullptr, "%s: %s", behaviour::alive_move_name(m), why ? why : "");
    CHECK(t.end_posture == KILO_POSTURE_SIT && (t.joint_mask & 0x3u) == 0);  // never the head
    uint32_t ticks = 0;
    CHECK(tricks::total_ticks(t, tricks::kSpeedUnity, &ticks) && ticks >= 50 && ticks <= 400);
  }
}

// The guard's quick stop latched SIT for the runner's sitting variant and its back-off
// started a walk back; the body was still standing (IDLE between the two), and the layer played a sitting
// move from there: 28 degrees off the model. A small move waits for the state estimate to have him in the
// posture (or for its own move before to have ended there).
struct AliveRig : LinkListener {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  LogRing ring{body.clock, &log};
  state::Sensed sensed{kBody, kBody.numbers};
  WatchRig watch{body.clock, kBody};
  tricks::TrickPlayer player{link, body.clock, ring, kBody, sensed.still, watch};
  engine::Walker walker{link, body.clock, ring, kBody, sensed, watch.runner, watch};
  RequestRig asks{link, walker, player, watch, ring};
  request::Requests& req = asks.req;
  behaviour::Alive a{link, req, ring, 5};
  state::Asking asked;  // as the Mind keeps it
  double pushed = 0;    // deg nose up: somebody holds him this far off the posture's own attitude
  AliveRig() {
    req.set_posture(nullptr, &asked);
    link.set_listener(this);
    link.connect();
    for (int i = 0; i < 15; i++) pass(behaviour::Alive::Mode::Off, 0);
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    asks.heard(link);
    sensed.still.on_telemetry(link.state().telemetry_at_us, t);
    player.on_telemetry(watch.reading, watch.board.clock);
  }
  void on_event(const kilo_event_t& e) override { player.on_event(e); }
  // lies: the posture he reads the attitude of, settled in it (0: in none, he moves).
  void feel(uint8_t lies) {
    kilo_telemetry_t t = {};
    for (const intent::Row& row : sensed.estimator.table().rows)
      if (lies != 0 && intent::posture_of(row.state) == lies) t.pitch = (int16_t)(row.pitch - pushed * 16), t.roll = row.roll;
    sensed.estimator.feed({body.clock.t, t.pitch, t.roll, lies != 0 ? 1000000u : 0u, KILO_MODE_IDLE, intent::cmd_of_posture(lies)});
  }
  void pass(behaviour::Alive::Mode mode, uint8_t lies) {
    engine::begin_pass((uint32_t)kSpec.loops.mind.slice_steps);
    body.step();
    link.mark_alive();
    link.poll();
    player.poll();
    req.poll();
    req.maker().poll();
    const Goal* g = link.goal(KILO_MSG_SET_POSTURE);
    const uint8_t goal[2] = {g != nullptr ? g->payload[1] : (uint8_t)0, g != nullptr ? g->payload[3] : (uint8_t)0};
    asked.ask(g != nullptr ? goal : nullptr, player.busy() || walker.active());
    feel(lies);
    a.poll((double)body.clock.t / 1e6, mode, false, hold, true, 0, 0, asked.now().posture, sensed);
    body.react();
  }
  bool hold = false;  // an act of the exploring mode is under way or due: the layer begins nothing
};

// The exploring mode's acts and the layer's small moves: while an act is under way or due the layer begins nothing, and
// a move of its own that plays when that begins is played to its end, not cut (boot 58: 33 of 49 were, 14 within 0.4 s).
void test_alive_begins_nothing_while_an_act_is_due() {
  AliveRig r;
  CHECK(test::latch_posture(r.link, "stand"));
  const behaviour::Alive::Mode mode = behaviour::Alive::Mode::Standing;  // (its small moves alone: no tricks)
  r.hold = true;
  for (int i = 0; i < 30000 / 4; i++) r.pass(mode, KILO_POSTURE_STAND);
  CHECKF(r.a.standing() && r.a.moves() == 0 && !r.player.busy(), "%u moves begun while an act was due", r.a.moves());
  r.hold = false;
  for (int i = 0; i < 30000 / 4 && !r.player.busy(); i++) r.pass(mode, KILO_POSTURE_STAND);
  CHECKF(r.a.moves() == 1 && r.player.busy(), "a pause: %u moves", r.a.moves());
  // the pause ends while the move plays: it goes on to its end
  r.hold = true;
  int passes = 0;
  for (; passes < 10000 / 4 && r.player.busy(); passes++) r.pass(mode, KILO_POSTURE_STAND);
  CHECKF(!r.player.busy() && r.player.result().state == tricks::PlayState::Done && r.player.result().reason == tricks::kDone,
         "the move that played as the pause ended: state %d reason %d after %d ms", (int)r.player.result().state, (int)r.player.result().reason, passes * 4);
  for (int i = 0; i < 20000 / 4; i++) r.pass(mode, KILO_POSTURE_STAND);
  CHECKF(r.a.moves() == 1, "%u moves: none begun after it while the act is due", r.a.moves());
}

void test_alive_waits_for_the_posture() {
  AliveRig r;
  CHECK(test::latch_posture(r.link, "sit"));
  for (int i = 0; i < 6000 / 4; i++) r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_STAND);  // still standing
  CHECKF(r.a.moves() == 0 && !r.player.busy(), "%u moves while standing", r.a.moves());
  for (int i = 0; i < 6000 / 4 && r.a.moves() == 0; i++) r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_SIT);
  CHECK(r.a.moves() == 1 && r.a.moves_from() == intent::State::Sitting);
}

// Boot 51: a hand held him 5.6 to 6.9 degrees nose down off STAND, still enough to be taken for standing, and a small
// move began; every other of the 172 recorded ones that began in its posture began within 3. Held off the posture he
// starts nothing by himself; the trick asked for plays.
void test_alive_waits_while_he_is_held() {
  AliveRig r;
  CHECK(test::latch_posture(r.link, "stand"));
  r.pushed = -5.6;
  for (int i = 0; i < 30000 / 4; i++) r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_STAND);
  CHECK(r.sensed.where() == KILO_POSTURE_STAND && !r.sensed.as_held(intent::State::Standing));
  CHECKF(r.a.standing() && r.a.moves() == 0 && r.a.tricks_played() == 0 && !r.player.busy(), "%u moves, %u tricks while held", r.a.moves(),
         r.a.tricks_played());
  const char* what = "";
  CHECKF(r.a.request_trick((double)r.body.clock.t / 1e6, &what), "%s", what);
  for (int i = 0; i < 10000 / 4 && r.a.tricks_played() == 0; i++) r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_STAND);
  CHECKF(r.a.tricks_played() == 1 && r.a.moves() == 0, "%u tricks, %u moves", r.a.tricks_played(), r.a.moves());
}

void test_alive_moves_once_let_go() {
  AliveRig r;
  CHECK(test::latch_posture(r.link, "stand"));
  r.pushed = -5.6;
  for (int i = 0; i < 12000 / 4; i++) r.pass(behaviour::Alive::Mode::Standing, KILO_POSTURE_STAND);
  CHECK(r.a.moves() == 0);
  r.pushed = -3;
  for (int i = 0; i < 12000 / 4 && r.a.moves() == 0; i++) r.pass(behaviour::Alive::Mode::Standing, KILO_POSTURE_STAND);
  CHECK(r.a.moves() == 1);
}

// A play refused after one that ended (its end posture taken, the goal it latched cleared at its end): no
// posture is latched and the player's last result is not a play that ended. The layer goes by where the
// state estimate has him then, as the keys' tricks do: standing, its standing moves and no sitting looks;
// sitting, its sitting moves from a sitting it has entered; neither, nothing.
void test_alive_after_a_refusal() {
  AliveRig r;
  CHECK(test::latch_posture(r.link, "sit"));
  for (int i = 0; i < 8000 / 4 && !(r.a.moves() == 1 && !r.player.busy()); i++)
    r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_SIT);
  CHECKF(r.a.moves() == 1 && !r.player.busy() && r.player.result().state == tricks::PlayState::Done &&
             r.link.goal(KILO_MSG_SET_POSTURE) == nullptr,
         "moves %u busy %d state %d", r.a.moves(), (int)r.player.busy(), (int)r.player.result().state);
  static const tricks::Trick pee = test::old_pee();
  CHECK(r.req.ask(request::Request::play(request::Asker::Idle, pee)).accepted);
  r.body.telemetry_on = false;  // the board falls silent before a key goes out: the play fails
  r.body.clock.advance_ms(5000);
  for (int i = 0; i < 6000 / 4 && r.player.busy(); i++) r.pass(behaviour::Alive::Mode::Off, KILO_POSTURE_SIT);
  r.body.telemetry_on = true;
  for (int i = 0; i < 400 / 4; i++) r.pass(behaviour::Alive::Mode::Off, KILO_POSTURE_SIT);
  CHECKF(r.player.result().state == tricks::PlayState::Failed &&
             r.link.goal(KILO_MSG_SET_POSTURE) == nullptr,
         "state %d refused %d", (int)r.player.result().state, (int)r.player.result().check.refused);
  // not settled in either: nothing
  uint32_t looks = r.a.looks(), moves = r.a.moves();
  for (int i = 0; i < 4000 / 4; i++) r.pass(behaviour::Alive::Mode::Random, 0);
  CHECKF(r.a.looks() == looks && r.a.moves() == moves && !r.a.sitting() && !r.a.standing(),
         "looks %u -> %u, moves %u -> %u, sitting %d standing %d", looks, r.a.looks(), moves, r.a.moves(),
         (int)r.a.sitting(), (int)r.a.standing());
  // standing by the estimate: standing moves, no sitting look
  bool sat = false;
  for (int i = 0; i < 12000 / 4 && r.a.moves() == moves; i++) {
    r.pass(behaviour::Alive::Mode::Random, KILO_POSTURE_STAND);
    sat = sat || (r.a.moves_from() == intent::State::Sitting);
  }
  CHECKF(r.a.standing() && r.a.moves() == moves + 1 && r.a.moves_from() == intent::State::Standing && !sat &&
             r.a.looks() == looks,
         "standing %d moves %u looks %u sat %d", (int)r.a.standing(), r.a.moves(), r.a.looks(), (int)sat);
}

// The share of the standing moves the body's come to, drawn by their weights among all but the last one.
double body_share() {
  constexpr int n = (int)behaviour::AliveMove::kCount;
  const double* w = behaviour::alive_weights(kNumbers.loops.alive, true);
  double total = 0, at[n], next[n];
  for (int i = 0; i < n; i++) total += w[i];
  for (int i = 0; i < n; i++) at[i] = w[i] / total;
  for (int round = 0; round < 50; round++) {
    for (int i = 0; i < n; i++) next[i] = 0;
    for (int last = 0; last < n; last++)
      for (int i = 0; i < n; i++)
        if (i != last) next[i] += at[last] * w[i] / (total - w[last]);
    for (int i = 0; i < n; i++) at[i] = next[i];
  }
  double body = 0;
  for (int i = 0; i < n; i++)
    if (!behaviour::head_move((behaviour::AliveMove)i) && !behaviour::tail_move((behaviour::AliveMove)i)) body += at[i];
  return body;
}

// Standing idle (behaviour/alive.h, the Standing mode): after B6 he stands, and once
// nothing has been asked of him for a few seconds the small standing moves begin by themselves, each an
// engine move (alive_stand, the player's, predicted and watched), none in the calibration
// posture, lying, or while the guard acts; a walk key stops the one playing at once and walks; the state
// estimate still finds him standing between them (what waits for him to stand still).
void test_alive_standing_idle() {
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 13;
  WallRig r(cfg);
  r.wall = false;
  r.key(B6);
  CHECK(r.until_posture(KILO_POSTURE_STAND, 6000));
  bool standing_seen = false;
  for (int i = 0; i < 60000 / 4 && r.mind.alive().moves() < 3; i++) {
    r.pass();
    standing_seen = standing_seen || (r.mind.estimator().state() == intent::State::Standing && r.mind.alive().moves() > 0);
  }
  CHECKF(r.mind.alive().moves() >= 3 && r.mind.alive().mode() == behaviour::Alive::Mode::Standing &&
             !r.mind.behaviour_active(),
         "moves %u mode %d", r.mind.alive().moves(), (int)r.mind.alive().mode());
  CHECK(standing_seen && r.mind.alive().tricks_played() == 0);
  // the mix: over twelve minutes the body's moves come as often as their weights say, within three standard
  // deviations of that many draws; none the model says tips him reached the player
  for (int i = 0; i < 720000 / 4; i++) r.pass();
  {
    uint32_t head = 0, tail = 0, all = r.mind.alive().moves();
    for (int k = 0; k < (int)behaviour::AliveMove::kCount; k++) {
      behaviour::AliveMove m = (behaviour::AliveMove)k;
      if (behaviour::head_move(m)) head += r.mind.alive().moves_of(m);
      if (behaviour::tail_move(m)) tail += r.mind.alive().moves_of(m);
    }
    uint32_t body = all - head - tail;
    std::printf("alive: standing idle, 12 minutes: %u moves, %u the head's, %u the tail's, %u the body's (each with a look)\n",
                (unsigned)all, (unsigned)head, (unsigned)tail, (unsigned)body);
    double share = body_share(), sd = std::sqrt(all * share * (1 - share));
    CHECKF(all >= 78 && std::fabs(body - all * share) <= 3 * sd && head >= body && tail >= body,
           "%u moves: head %u tail %u body %u, want %.1f +- %.1f", all, head, tail, body, all * share, 3 * sd);
    CHECKF(share > 0.15 && share < 0.18, "the body's share by the weights: %.3f", share);  // about one in six
    CHECK(r.recs().ended(nullptr, KILO_PLAY_END_REFUSED) == 0);
  }
  // not before he has stood idle idle_stand_s: B6 again, the moves wait
  for (int i = 0; i < 10000 && !r.mind.alive().move_playing(); i++) r.pass();
  CHECK(r.mind.alive().move_playing());
  uint32_t moves = r.mind.alive().moves();
  // a walk key while a move plays: it stops at once and the walk starts from STAND
  r.key(A4, 0);
  uint64_t t0 = r.body.clock.t;
  for (int i = 0; i < 2000 && !r.mind.walker().active(); i++) r.pass();
  double waited = (double)(r.body.clock.t - t0) / 1e6;
  CHECKF(r.mind.walker().active() && waited < 1.0, "the walk after %.2f s", waited);
  CHECK(!r.mind.alive().move_playing() && r.mind.alive().mode() == behaviour::Alive::Mode::Off);
  std::printf("alive: a walk key during a standing move: walking after %.2f s\n", waited);
  r.key(B6);  // stop the walk: standing again
  r.run_ms(3000);
  moves = r.mind.alive().moves();
  r.run_ms(15000);
  CHECK(r.mind.alive().moves() > moves);
  // lying (A7): none
  r.key(A7);
  r.run_ms(4000);
  moves = r.mind.alive().moves();
  r.run_ms(15000);
  CHECK(r.mind.alive().moves() == moves);
  // the calibration posture (C5): none
  r.key(B6);
  r.run_ms(15000);
  r.key(C5);
  r.run_ms(2000);
  moves = r.mind.alive().moves();
  r.run_ms(15000);
  CHECKF(r.mind.alive().moves() == moves, "%u -> %u", moves, r.mind.alive().moves());
  // the guard acting (something close while standing: it looks at it and sits him down): no standing moves
  r.key(B6);
  r.run_ms(15000);
  for (int i = 0; i < 10000 && r.mind.alive().move_playing(); i++) r.pass();  // (a look away does not see it)
  r.fixed_mm = 100;  // a hand held in front of him, between two moves
  r.run_ms(400);
  CHECK(r.mind.guard().action() != guard::Action::Watch);
  CHECK(r.mind.alive().mode() != behaviour::Alive::Mode::Standing && !r.mind.alive().standing());
  r.fixed_mm = -1;
  // very close while a standing move plays: the move gives way, he backs off as standing
  WallRig r2(cfg);
  r2.wall = false;
  r2.key(B6);
  CHECK(r2.until_posture(KILO_POSTURE_STAND, 6000));
  for (int i = 0; i < 30000 / 4 && !r2.mind.alive().move_playing(); i++) r2.pass();
  CHECK(r2.mind.alive().move_playing());
  r2.fixed_mm = 60;
  for (int i = 0; i < 1500 / 4 && r2.mind.guard().action() != Action::Backing; i++) r2.pass();
  r2.fixed_mm = -1;
  r2.run_ms(300);
  CHECKF(r2.mind.guard().pullbacks() == 1 && !r2.mind.alive().move_playing() &&
             r2.mind.walker().active(),
         "playing %d walking %d", (int)r2.mind.alive().move_playing(), (int)r2.mind.walker().active());
  uint32_t moves2 = r2.mind.alive().moves();
  r2.run_ms(3000);  // backing off, then sitting (the guard's sitting variant): no standing move meanwhile
  CHECK(r2.mind.alive().moves() == moves2 || r2.mind.behaviour_active());
}

// A look down while standing (the head's lowest tilt): the floor the beam meets is beyond the still guard's
// BLUE, and a reading of it does not make the guard act.
void test_alive_look_does_not_fool_the_guard() {
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 13;
  WallRig r(cfg);
  r.wall = false;
  r.key(B6);
  CHECK(r.until_posture(KILO_POSTURE_STAND, 6000));
  // the floor's echo at the lowest look, by the one rule (floor_of)
  const double floor_mm = floor_of(r.mind, 0, kNumbers.loops.alive.stand_look_tilt_lo_deg).at;
  // (by the neck as measured the floor answers that look from nearer than blue's way out; it is still beyond blue itself)
  CHECKF(floor_mm > kRange.stand_blue_mm, "the floor at %.0f mm", floor_mm);
  r.fixed_mm = floor_mm;  // every reading the floor (as if he looked down all the time)
  uint32_t looks = 0;
  bool held = false;
  for (int i = 0; i < 90000 / 4; i++) {
    r.pass();
    held = held || r.mind.guard().holds();
    looks = r.mind.alive().moves_of(behaviour::AliveMove::Look);
  }
  CHECKF(looks >= 1 && r.mind.guard().action() == guard::Action::Watch && !held,
         "%u looks", looks);
}

// Through the Mind: A5, the tree sits (idle), the alive layer plays sitting moves, seeded and
// never twice the same in a row; with the tree standing (explore) the body pose eases; B6 ends it all.
void test_alive_through_the_mind() {
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 11;
  WallRig r(cfg);
  r.wall = false;
  r.key(A5);
  behaviour::AliveMove last = behaviour::AliveMove::kCount;
  uint32_t moves = 0;
  bool repeat = false;
  for (int i = 0; i < 60000 / 4; i++) {
    r.pass();
    if (r.mind.alive().moves() != moves) {
      moves = r.mind.alive().moves();
      if (r.mind.alive().last_move() == last) repeat = true;
      last = r.mind.alive().last_move();
    }
  }
  CHECKF(moves >= 6 && !repeat, "%u moves in 60 s, repeat %d", moves, repeat);
  CHECK(r.body.streams >= 3 && r.mind.alive().sitting());
  // standing: put the tree's posture to STAND (as explore does) and let the layer take it: its standing moves
  // (alive_stand, the player's), the head and the tail in every one (the tree's hold between them)
  CHECK(r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted);  // (the engine's move up; a direct latch would race an intent under way)
  uint32_t before = r.mind.alive().moves();
  bool stood = false;
  for (int i = 0; i < 30000 / 4; i++) {
    if (i % 1000 == 999 && !r.mind.intent().active() && !r.mind.player().busy() &&
        r.posture_goal() != KILO_POSTURE_STAND)
      r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted;
    r.pass();
    if (r.mind.alive().moves_from() == intent::State::Standing) {
      stood = true;
      CHECK((r.mind.player().trick()->joint_mask & 0x7u) == 0x7u);
    }
  }
  CHECKF(stood && r.mind.alive().moves() > before, "stood %d", (int)stood);
  r.key(B6);  // stops it: B6's stand
  r.run_ms(200);
  CHECK(!r.mind.behaviour_active() && r.until_posture(KILO_POSTURE_STAND, 2000));
  // A7 during a sitting move: the mode ended, the move's trick stopped
  r.key(A5);
  r.run_ms(12000);
  r.key(A7);
  CHECK(!r.mind.behaviour_active());
  // the same seed: the same moves
  WallRig r2(cfg);
  r2.wall = false;
  r2.key(A5);
  r2.run_ms(30000);
  WallRig r3(cfg);
  r3.wall = false;
  r3.key(A5);
  r3.run_ms(30000);
  CHECK(r2.mind.alive().moves() == r3.mind.alive().moves() && r2.mind.alive().last_move() == r3.mind.alive().last_move());
}

// The random mode's tricks (behaviour/alive.h): (a) now and then
// one of them among the small moves, rare next to them, never twice the same in a row, at the
// personality's speed, the sitting variant while sitting and the standing one (STANCE again
// after) while standing; (b) A5 while the runner runs plays one at once, a press while one plays
// queues the next, a press beyond that is refused; B6 stops the one playing with the runner.
void test_alive_tricks_through_the_mind() {
  const behaviour::Personality& p = behaviour::kPersonality;
  CHECK(p.alive_trick_every_s >= 20 && p.alive_trick_speed > 0 && p.alive_trick_speed <= 1);
  const uint8_t q6 = (uint8_t)(p.alive_trick_speed * 64 + 0.5);
  auto plays_at = [](WallRig& r, uint8_t speed) -> uint32_t {  // tricks played at this speed (the small moves: 1x)
    uint32_t k = 0;
    for (uint8_t s : r.trick_speeds) k += s == speed ? 1 : 0;
    return k;
  };
  // (a) five minutes in the random mode (sitting, and standing when the tree explores)
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 5;
  WallRig r(cfg);
  r.wall = false;
  r.key(A5);
  std::string last;
  bool repeat = false, wrong = false;
  uint32_t originals = 0;
  uint32_t n = 0;
  double first_at = 0;
  for (int i = 0; i < 300000 / 4; i++) {
    r.pass();
    if (r.mind.alive().tricks_played() != n) {
      n = r.mind.alive().tricks_played();
      if (first_at == 0) first_at = (double)r.body.clock.t / 1e6;
      std::string now = r.mind.alive().last_trick();
      if (now == last) repeat = true;
      originals += engine::find_skill(now.c_str()) >= 0;
      if (engine::find_trick(tricks::move_of(now.c_str()).move) < 0) wrong = true;
      last = now;
    }
  }
  uint32_t moves = r.mind.alive().moves(), looks = r.mind.alive().looks();
  std::printf("alive: %u tricks (%u of the original's), %u small moves and %u looks in 300 s (the first trick at %.0f s)\n",
              n, originals, moves, looks, first_at);
  CHECKF(n >= 3 && n <= 15 && !repeat && !wrong, "%u tricks, repeat %d, wrong %d", n, repeat, wrong);
  CHECKF(moves >= 5 * n && moves + looks >= 15 * n, "%u moves, %u looks, %u tricks: the tricks are not rare", moves,
         looks, n);
  CHECKF(r.mind.alive().trick_failures() == 0, "%u failures", r.mind.alive().trick_failures());
  // every one the engine's (the stretch, the pee, the paw wash, the original's skills): their tempo is in
  // their frames, made at the personality's pace (q6), and they play at 1x
  CHECKF(q6 != tricks::kSpeedUnity && plays_at(r, q6) == 0 && plays_at(r, tricks::kSpeedUnity) >= n,
         "%u plays at %u/64, %u at 1x, %u tricks", plays_at(r, q6), (unsigned)q6, plays_at(r, tricks::kSpeedUnity), n);
  // (b) A5 while it runs: a trick now (the next pass that the player is free)
  while (r.mind.player().busy()) r.pass();
  uint32_t before = r.mind.alive().tricks_played();
  r.key(A5, 200);
  for (int i = 0; i < 750 && r.mind.alive().tricks_played() == before; i++) r.pass();  // (made a slice a pass)
  CHECKF(r.recs().last("A5", KILO_KEY_OUTCOME_DONE) && r.mind.alive().tricks_played() == before + 1 &&
             r.mind.alive().trick_playing(),
         "%u -> %u", before, r.mind.alive().tricks_played());
  CHECK(r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery) == 0);  // taken and played: no refusal
  std::string first = r.mind.alive().last_trick();
  r.key(A5);  // while it plays: queued behind it
  CHECK(r.mind.alive().trick_waiting() && r.mind.alive().tricks_played() == before + 1);
  r.key(A5);  // one plays and one is next already: refused
  CHECK(r.recs().last("A5", KILO_KEY_OUTCOME_REFUSED) && r.mind.remote().last_failed() && r.mind.behaviour_active());
  // the first ends (the rig plays a trick to its end 1 s after its first key): the queued one plays, once
  // the engine has made it and followed it (a slice a pass)
  for (int i = 0; i < 200 && r.mind.alive().tricks_played() < before + 2; i++) r.run_ms(100);

  CHECKF(r.mind.alive().tricks_played() == before + 2 && !r.mind.alive().trick_waiting() &&
             first != r.mind.alive().last_trick(),
         "%u, %s then %s", r.mind.alive().tricks_played(), first.c_str(), r.mind.alive().last_trick());
  // the queued one played too: the one refused signal is the third press's own
  CHECKF(r.signals(signals::Signal::Refused) == 1 && r.signals(signals::Signal::RefusedBattery) == 0 &&
             r.recs().refused(KILO_REQUEST_ASKER_IDLE) == 0,
         "%u refused signals", (unsigned)r.signals(signals::Signal::Refused));
  // B6 while one plays: stopped (its end posture), the runner stopped, standing
  CHECK(r.mind.alive().trick_playing());
  for (int i = 0; i < 750 && !r.mind.player().playing(); i++) r.pass();  // (its prediction made first)
  r.key(B6, 300);
  const std::string stopped = r.mind.alive().last_trick();
  for (int i = 0; i < 750 && r.mind.alive().trick_playing(); i++) r.pass();  // (its way back, streamed)
  r.run_ms(40);
  CHECK(r.recs().ended(stopped.c_str(), KILO_PLAY_END_STOPPED) == 1 && !r.mind.behaviour_active());
  r.run_ms(2500);  // then B6's stand (the engine's move up)
  CHECK(!r.mind.alive().trick_playing() && r.posture_goal() == KILO_POSTURE_STAND);
  CHECK(r.recs().last("B6", KILO_KEY_OUTCOME_DONE));
  // standing (the tree's explore): A5 plays the standing variant, then STANCE again
  r.key(A5, 2000);
  CHECK(r.mind.behaviour_active());
  if (!r.mind.alive().standing()) CHECK(r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted);
  r.run_ms(4000);
  for (int i = 0; i < 15000 && (r.mind.player().busy() || !r.mind.alive().standing()); i++) {
    if (i % 1000 == 999 && !r.mind.intent().active() && !r.mind.player().busy() && !r.mind.alive().standing())
      r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted;
    r.pass();
  }
  // (STAND latched, or cleared by the trick that ended in it)
  CHECKF(r.mind.alive().standing() && (r.posture_goal() == KILO_POSTURE_STAND || r.posture_goal() < 0), "standing %d posture %d intent %d phase %d trick %d", (int)r.mind.alive().standing(), r.posture_goal(), (int)r.mind.intent().active(), (int)r.mind.intent().phase(), (int)r.mind.player().busy());
  while (r.mind.player().busy()) r.pass();
  while (r.mind.player().busy()) r.pass();
  before = r.mind.alive().tricks_played();
  r.key(A5, 200);
  for (int i = 0; i < 750 && r.mind.alive().tricks_played() == before; i++) r.pass();  // (made a slice a pass)
  CHECKF(r.mind.alive().tricks_played() == before + 1 &&
             (std::strstr(r.mind.alive().last_trick(), "_stand") != nullptr ||
              std::strcmp(r.mind.alive().last_trick(), "paw_wash") == 0 ||
              engine::find_skill(r.mind.alive().last_trick()) >= 0),
         "%s", r.mind.alive().last_trick());
  // done (in STAND): the layer goes on standing (looked at as soon as the trick is over: the tree may decide
  // on a nap or a sit soon after, which is going on too)
  const uint32_t tree_asked = r.mind.requests().asked(request::Asker::Behaviour);
  auto tree_moved = [&] { return r.mind.requests().asked(request::Asker::Behaviour) > tree_asked; };
  for (int i = 0; i < 15000 / 4; i++) {  // (a trick at the tricks' pace takes up to about 10 s)
    r.pass();
    if (!r.mind.alive().trick_playing() && (r.posture_goal() == KILO_POSTURE_STAND || tree_moved())) break;
  }
  CHECKF(!r.mind.alive().trick_playing() &&
             ((r.mind.alive().standing() && r.posture_goal() == KILO_POSTURE_STAND) || tree_moved()),
         "standing %d, posture %d", r.mind.alive().standing(), r.posture_goal());
  r.key(A7);  // A7: the runner stopped
  CHECK(!r.mind.behaviour_active() && !r.mind.alive().trick_playing());
}

// The random mode on a pack under the named moves' limit (Requests::battery_allows, the maker judges every ask):
// the idle layer's tricks are refused, one refusal a drawn trick (a refusal is a draw: the layer waits its
// 0.5 to 1.5 x alive.trick_every_s before the next), the same why in its log line, no signal; its small moves
// and the postures go on (they are not named moves: not judged). The worst case: the personality's energy not
// capped by the battery (drives.energy.battery_*_mv), so the tree stays awake and the layer draws as often
// as it ever does (with the personality's own cap he naps most of the time at this charge).
void test_random_mode_on_a_low_battery() {
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 5;
  cfg.battery_moves = MindRig::keys_played_pack();
  WallRig r(cfg);
  uint16_t low = (uint16_t)(r.mind.requests().move_min_mv("stretch") - 100);  // above the tired mark: the keys' moves need empty
  CHECK(low >= power::battery_marks(kNumbers, cfg.battery_moves).clear_mv);
  r.wall = false;
  r.body.batt_mv = low;
  r.run_ms(21000);  // the battery at rest follows (power/battery.h RestedBattery)
  r.key(0xE0);      // A5
  const double secs = 300;
  for (int i = 0; i < (int)(secs * 1000 / 4); i++) r.pass();
  const behaviour::Alive& al = r.mind.alive();
  const Records recs = r.recs();
  const size_t refused = recs.refused(-1, KILO_KEY_REASON_BATTERY);
  const size_t idle_refused = recs.refused(KILO_REQUEST_ASKER_IDLE, KILO_KEY_REASON_BATTERY);
  std::printf("random mode at %u mV for %.0f s: %zu battery refusals (%zu of the idle layer's), %u tricks failed, "
              "%u played, %u small moves (%.2f refusals a minute, %.2f a failed trick)\n",
              (unsigned)low, secs, refused, idle_refused, (unsigned)al.trick_failures(), (unsigned)al.tricks_played(),
              (unsigned)al.moves(), refused * 60.0 / secs,
              al.trick_failures() > 0 ? (double)idle_refused / al.trick_failures() : 0.0);
  bool of_keys = true;  // (the keys' own moves may play on this pack, and come in the draw as the others do)
  for (const Records::Ask& x : recs.asks)
    if (x.r.asker == KILO_REQUEST_ASKER_IDLE && x.r.what == KILO_REQUEST_WHAT_PLAY && x.r.accepted && x.name.rfind("alive_", 0) != 0)
      of_keys = of_keys && remote::on_a_key(tricks::move_of(x.name.c_str()).move);
  CHECKF(of_keys && idle_refused >= 2 && idle_refused == al.trick_failures(),
         "%u played, %zu refused, %u failed", (unsigned)al.tricks_played(), idle_refused, (unsigned)al.trick_failures());
  // one a draw, and the draws at most one per half of alive.trick_every_s
  double every = behaviour::kPersonality.alive_trick_every_s;
  CHECKF(idle_refused <= (size_t)(secs / (0.5 * every)) + 1, "%zu refusals in %.0f s", idle_refused, secs);
  CHECKF(al.moves() >= 10, "%u small moves", (unsigned)al.moves());  // the small moves are not judged
  CHECK(r.signals(signals::Signal::RefusedBattery) == 0);
}

// A trick A5 asked for that the battery refuses (the maker's judge, as for a trick key): the key's refusal,
// three orange flashes once, the remote's line naming the trick and why; the tricks the layer draws itself on
// the same pack afterwards are refused without a signal.
void test_asked_trick_refused_for_the_battery() {
  MindConfig cfg = WallRig::remote_cfg();
  cfg.seed = 5;
  cfg.battery_moves = MindRig::keys_played_pack();
  WallRig r(cfg);
  r.wall = false;
  r.body.batt_mv = (uint16_t)(r.mind.requests().move_min_mv("stretch") - 100);
  r.run_ms(21000);  // the battery at rest follows (power/battery.h RestedBattery)
  r.key(A5);        // the random mode
  r.run_ms(3000);
  CHECK(r.mind.behaviour_active() && r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery) == 0);
  r.key(A5, 200);  // one of its tricks
  CHECK(r.recs().key("A5", KILO_KEY_OUTCOME_DONE) == 2 && !r.mind.remote().last_failed());  // taken...
  for (int i = 0; i < 15000 && r.signals(signals::Signal::RefusedBattery) == 0; i++) r.pass();
  r.run_ms(500);
  CHECK(r.recs().last("A5", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BATTERY));  // ...then refused
  CHECKF(r.signals(signals::Signal::RefusedBattery) == 1 && r.signals(signals::Signal::Refused) == 0 &&
             r.recs().refused(KILO_REQUEST_ASKER_IDLE, KILO_KEY_REASON_BATTERY) == 1,
         "%u orange", (unsigned)r.signals(signals::Signal::RefusedBattery));
  // the layer's own draws on the same pack: refused, silent
  uint32_t failures = r.mind.alive().trick_failures();
  for (int i = 0; i < 120000 / 4; i++) r.pass();
  CHECKF(r.mind.alive().trick_failures() > failures && r.mind.alive().tricks_played() == 0 &&
             r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery) == 1,
         "%u -> %u failures, %u refused signals", (unsigned)failures, (unsigned)r.mind.alive().trick_failures(),
         (unsigned)(r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery)));
}

// The random mode's draw is over every trick he has: from standing each one comes, from sitting each but those that begin
// standing only; never the same twice in a row; one on no key oftener than one on a key, one seldom played oftener than
// one played often, and one he failed in as any other.
void test_the_draw_covers_every_trick() {
  const uint16_t design = tricks::move_design("hi");
  const limits::BalanceRow played[] = {{"hi", KILO_POSTURE_STAND, design, 20, 0, 0}, {"dig", KILO_POSTURE_STAND, tricks::move_design("dig"), 0, 1, 3},
                                       {"nod", KILO_POSTURE_STAND, tricks::move_design("nod"), 4, 0, 0}};
  for (uint8_t from : {KILO_POSTURE_STAND, KILO_POSTURE_SIT}) {
    AliveRig r;
    r.player.set_evidence({nullptr, 0, played, 3});
    std::map<std::string, int> times;
    int last = -1, repeats = 0;
    for (int i = 0; i < 20000; i++) {
      const int k = r.a.pick_trick(last, from);
      repeats += k == last;
      last = k;
      times[engine::trick_name(k)]++;
    }
    CHECK(repeats == 0);
    for (int k = 0; k < engine::kTricks; k++) {
      const char* name = engine::trick_name(k);
      CHECKF((times[name] > 0) == engine::Maker::starts_from(name, from), "%s from %u: %d times", name, (unsigned)from, times[name]);
    }
    CHECKF(times["kick"] > 3 * times["hi"] && times["sniff"] > 2 * times["kick"], "hi %d kick %d sniff %d", times["hi"], times["kick"], times["sniff"]);
    CHECKF(times["dig"] > 0 && std::abs(times["dig"] - times["nod"]) < times["nod"] / 3, "failed in %d, held %d", times["dig"], times["nod"]);
  }
  CHECK(!engine::Maker::starts_from("come_here", KILO_POSTURE_SIT) && !engine::Maker::starts_from("rear_up", KILO_POSTURE_SIT));
}

}  // namespace

int main() {
  return run_cases("guard", {
      CASE(test_filter),
      CASE(test_zones),
      CASE(test_approach_each_gait_at_top_speed),
      CASE(test_red_backs_off_then_sits),
      CASE(test_hold_refuses_forward_allows_turning_and_releases),
      CASE(test_steering_while_the_guard_acts),
      CASE(test_light_sleep_floor),
      CASE(test_hand_and_floor_do_not_stop),
      CASE(test_backward_trick_pickup_and_off_do_not_trigger),
      CASE(test_hand_in_face_walking_every_gait),
      CASE(test_hand_in_face_turning_backward_standing_sitting_lying),
      CASE(test_still_thresholds),
      CASE(test_what_he_knows_stands_there),
      CASE(test_eyes),
      CASE(test_rested_battery),
      CASE(test_sag_does_not_send_the_runner_to_rest),
      CASE(test_tired_marks),
      CASE(test_low_at_rest_rests_and_the_eyes_are_orange),
      CASE(test_alive_moves),
      CASE(test_alive_waits_for_the_posture),
      CASE(test_alive_begins_nothing_while_an_act_is_due),
      CASE(test_alive_waits_while_he_is_held),
      CASE(test_alive_moves_once_let_go),
      CASE(test_alive_after_a_refusal),
      CASE(test_alive_standing_idle),
      CASE(test_alive_look_does_not_fool_the_guard),
      CASE(test_alive_through_the_mind),
      CASE(test_alive_tricks_through_the_mind),
      CASE(test_random_mode_on_a_low_battery),
      CASE(test_asked_trick_refused_for_the_battery),
      CASE(test_the_draw_covers_every_trick),
  });
}
