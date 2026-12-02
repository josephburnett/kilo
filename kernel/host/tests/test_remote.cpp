// The IR remote: the key table and map, and
// RemoteControl on the real link, walker and trick player over a scripted
// body: the posture keys (B6, A7, C5), the gait keys (A4, B4, C4), the turn
// keys (A6, C6: in place from standing, steering while walking, through
// neutral), out of a turn straight on (B7, B5), the speed keys (B7, B5) by the
// owner's driving rules (never through zero; from standing B7 forward and B5
// backward; the steer back to neutral), the freeze (C7), the behaviour key (A5) on a fake runner, C5
// twice (the calibration posture, then the self-measurement on a fake
// routine) and the rear-up key (A1 since 2026-11-22, A2 and B2 before: off
// by default, like rows 1-3; switched on: start, the toggle, the slow stop,
// the battery guard).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include "link/serial_link.h"
#include "engine/walker.h"
#include "remote/client.h"
#include "remote/remote.h"
#include "tests/body_rig.h"
#include "tests/check.h"
#include "tricks/library.h"
#include "tricks/player.h"

using namespace kilo;
using namespace kilo::remote;

namespace {

uint8_t cmd_of(const char* grid) {
  for (const Key& k : kKeyTable)
    if (std::strcmp(k.grid, grid) == 0) return k.command;
  return 0;
}

void test_key_table(uint8_t stage) {
  // the rear-up key's stage: 0 off, 1-3 the trick A1 starts (rear_up, rear_up_2, rear_up_3)
  static const char* const kStageTrick[] = {"", "rear_up", "rear_up_2", "rear_up_3"};
  static const char* const kStageLabel[] = {"none", "rear up", "rear up 2", "rear up 3"};
  set_rear_up_key(stage);
  CHECK(rear_up_key() == stage);
  const bool rear_up = stage != 0;
  std::set<int> cmds;
  std::set<std::string> grids;
  for (int i = 0; i < kKeys; i++) {
    const Key& k = kKeyTable[i];
    cmds.insert(k.command);
    grids.insert(k.grid);
    // row by row from the top: A7 B7 C7, A6 ...
    char want[3] = {(char)('A' + i % 3), (char)('0' + 7 - i / 3), 0};
    CHECKF(std::strcmp(k.grid, want) == 0, "%s at %d", k.grid, i);
    // A1 with the rear-up key off: an Ignore entry; at stage 2 or 3 another Trick entry
    const bool off_a1 = k.kind == Kind::Trick && stage != 1;
    CHECK((action_for(k.command) == &k) != off_a1 && action_for((uint16_t)(k.command | kRepeat)) == nullptr);
    if (k.kind == Kind::Trick) {
      const Key* a1 = action_for(k.command);
      CHECK(a1->kind == (rear_up ? Kind::Trick : Kind::Ignore) && std::strcmp(a1->label, kStageLabel[stage]) == 0 &&
            std::strcmp(a1->name, kStageTrick[stage]) == 0 && std::strcmp(a1->grid, "A1") == 0);
      if (rear_up) CHECKF(tricks::find_trick(a1->name) != nullptr, "trick %s", a1->name);
    }
    if (k.kind == Kind::Posture) CHECKF(posture_code(k.name) >= 0, "posture %s", k.name);
    if (k.kind == Kind::Gait) CHECKF(engine::find_gait(k.name) != nullptr, "gait %s", k.name);
    if (k.kind == Kind::Trick) CHECKF(tricks::find_trick(k.name) != nullptr, "trick %s", k.name);
    // rows 1-3 do nothing, but A1 (the rear-up), B1 (the righting experiment) and B2 (the meow)
    CHECKF((k.grid[1] <= '3' && std::strcmp(k.grid, "A1") != 0 && std::strcmp(k.grid, "B1") != 0 &&
            std::strcmp(k.grid, "B2") != 0) ==
               (k.kind == Kind::Ignore),
           "%s", k.grid);
  }
  CHECK(cmds.size() == 21 && grids.size() == 21);
  CHECK(action_for(0x45) == nullptr);
  // the owner's map by grid (keys.h)
  struct {
    const char* grid;
    Kind kind;
    const char* name;
  } want[] = {{"A7", Kind::Posture, "rest"},  {"B7", Kind::Speed, "faster"},  {"C7", Kind::Freeze, ""},
              {"A6", Kind::Turn, "left"},     {"B6", Kind::Posture, "stand"}, {"C6", Kind::Turn, "right"},
              {"A5", Kind::Behaviour, ""},    {"B5", Kind::Speed, "slower"},  {"C5", Kind::Posture, "calib"},
              {"A4", Kind::Gait, "trot"},     {"B4", Kind::Gait, "crawl"},    {"C4", Kind::Gait, "walk"},
              {"A1", rear_up ? Kind::Trick : Kind::Ignore, kStageTrick[stage]},  // A2 until 2026-11-22
              {"B2", Kind::Sound, "meow"},  // the rear-up key until 2026-11-17; a meow since 2026-11-19 (docs/sound.md)
              {"A2", Kind::Ignore, ""},     // the rear-up until 2026-11-22
              {"B1", Kind::Righting, "righting"}};  // the righting experiment (the self-measurement until 2026-11-22, now C5 twice)
  for (const auto& w : want) {
    const Key* k = action_for(cmd_of(w.grid));
    CHECKF(k != nullptr && k->kind == w.kind && std::strcmp(k->name, w.name) == 0, "%s", w.grid);
  }
  char d[48];
  describe(0x02, d, sizeof d);
  CHECK(std::strcmp(d, "B6 (0x02, stand)") == 0);
  describe(0x102, d, sizeof d);
  CHECK(std::strcmp(d, "B6 (0x02, stand) repeat") == 0);
  describe(0xA2, d, sizeof d);
  CHECK(std::strcmp(d, "A7 (0xA2, sleep)") == 0);
  describe(0x90, d, sizeof d);
  CHECK(std::strcmp(d, "C5 (0x90, calibration posture)") == 0);
  describe(0x18, d, sizeof d);
  CHECK(std::strcmp(d, "B3 (0x18, none)") == 0);
  describe(0x45, d, sizeof d);
  CHECK(std::strcmp(d, "? (0x45)") == 0);
  describe(0x42, d, sizeof d);
  char want_a1[32];
  std::snprintf(want_a1, sizeof want_a1, "A1 (0x42, %s)", kStageLabel[stage]);
  CHECKF(std::strcmp(d, want_a1) == 0, "%s", d);
  describe(0x10, d, sizeof d);
  CHECKF(std::strcmp(d, "A2 (0x10, none)") == 0, "%s", d);
  describe(0x38, d, sizeof d);
  CHECKF(std::strcmp(d, "B2 (0x38, meow)") == 0, "%s", d);
  set_rear_up_key(0);
}

// The Mind's self-measurement as the remote sees it: refuses until the body has been in STAND for
// `ready_after` passes of start() (as the routine refuses while he settles), then runs until stopped.
struct FakeMeasure : MeasureHook {
  bool on = false;
  int asks = 0, ready_after = 3, stops = 0;
  const char* refusal = "not level and still";
  bool active() override { return on; }
  const char* start() override {
    if (++asks < ready_after) return refusal;
    on = true;
    return nullptr;
  }
  void stop(const char* /*why*/) override {
    on = false;
    stops++;
  }
};

// The Mind's runner as the remote sees it.
struct FakeRunner : BehaviourHook {
  bool on = false, refuse_trick = false;
  int starts = 0, stops = 0, tricks = 0;
  bool active() override { return on; }
  bool start(const char** what) override {
    *what = nullptr;
    on = true;
    starts++;
    return true;
  }
  void stop() override {
    on = false;
    stops++;
  }
  bool trick(const char** what) override {
    if (refuse_trick) {
      *what = "random mode: pee is next already";
      return false;
    }
    tricks++;
    *what = "random mode: pee now";
    return true;
  }
};

struct Rig : LinkListener {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  engine::Walker walker{link, body.clock, log};
  tricks::TrickPlayer player{link, body.clock, log};
  RemoteControl remote{link, walker, player, body.clock, log};
  FakeRunner runner;
  FakeMeasure measure;

  explicit Rig(uint8_t mode = KILO_MODE_IDLE) {
    body.mode = mode;
    link.set_listener(this);
    remote.set_behaviour(&runner);
    remote.set_measure(&measure);
    link.connect();
    run_ms(80);
    body.sent.clear();
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    walker.on_telemetry(t);
    player.on_telemetry(t);
  }
  void on_event(const kilo_event_t& e) override {
    walker.on_event(e);
    player.on_event(e);
  }
  // A trick playing (the behaviour runner's, say): its keys going out.
  void playing(const char* name = "hi") {
    player.start(*tricks::find_trick(name));
    run_ms(100);
    body.sent.clear();
  }
  // The transition of the last SET_POSTURE that took `posture` (a trick's stop to its end posture).
  uint8_t posture_ticks(uint8_t posture) const {
    uint8_t t = 0xFF;
    for (const Sent& s : body.of(KILO_MSG_SET_POSTURE))
      if (s.payload[1] == posture) t = s.payload[2];
    return t;
  }
  bool stopped() const {
    return player.result().state == tricks::PlayState::Done && player.result().reason == tricks::kStopped;
  }
  void pass() {
    body.step();
    link.mark_alive();
    link.poll();
    walker.poll();
    player.poll();
    remote.poll();
    body.react();
  }
  void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 4) pass();
  }
  const char* key(const char* grid, uint32_t settle_ms = 40) {
    const Key* k = action_for(cmd_of(grid));
    remote.perform(*k, k->command);
    run_ms(settle_ms);
    return remote.last();
  }
  // the key, then until the remote is done (a planned stop takes seconds)
  const char* key_done(const char* grid) {
    key(grid, 8);
    for (int i = 0; i < 3000 && remote.busy(); i++) pass();
    return remote.last();
  }
  int posture_goal() const {
    const Goal* g = const_cast<SerialLink&>(link).goal(KILO_MSG_SET_POSTURE);
    return g == nullptr ? -1 : g->payload[1];
  }
  engine::Direction dir() { return walker.solver().direction(); }
  double speed() { return (double)walker.solver().timing().speed_mm_s; }
};

#define LAST_IS(r, grid, want)                                                            \
  do {                                                                                    \
    const char* got_ = (r).key(grid);                                                     \
    CHECKF(std::strcmp(got_, want) == 0, "%s: got \"%s\", want \"%s\"", grid, got_, want); \
  } while (0)

void test_posture_keys() {
  {
    Rig r;
    CHECK(std::strcmp(r.key("B6"), "posture stand") == 0 && r.posture_goal() == KILO_POSTURE_STAND);
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && r.log.has("remote B6 (0x02, stand): posture stand"));
    CHECK(std::strcmp(r.key("A7"), "posture rest") == 0 && r.posture_goal() == KILO_POSTURE_REST);
    CHECK(r.log.has("remote A7 (0xA2, sleep): posture rest"));
    // C5: the body's calibration posture
    CHECK(std::strcmp(r.key("C5"), "posture calib (C5 again: measure himself)") == 0 && r.posture_goal() == KILO_POSTURE_CALIB);
    CHECK(r.log.has("remote C5 (0x90, calibration posture): posture calib (C5 again: measure himself)"));
  }
  {  // C5 twice, no key between: the calibration posture, then STAND and the self-measurement
    Rig r;
    CHECK(std::strcmp(r.key("C5"), "posture calib (C5 again: measure himself)") == 0);
    CHECK(r.measure.asks == 0);
    r.key("C5", 8);
    CHECK(r.remote.busy() && r.posture_goal() == KILO_POSTURE_STAND && !r.measure.on);
    for (int i = 0; i < 3000 && r.remote.busy(); i++) r.pass();
    CHECKF(std::strcmp(r.remote.last(), "standing, measuring (about 80 s; any key stops it)") == 0, "%s",
           r.remote.last());
    CHECK(r.measure.on && r.measure.asks == 3 && !r.remote.last_failed());
    // a key while it runs: stops it; C5 only that, and no calibration posture
    LAST_IS(r, "C5", "measurement stopped: standing");
    CHECK(!r.measure.on && r.measure.stops == 1 && r.posture_goal() == KILO_POSTURE_STAND);
    // C5 again now: the calibration posture (the last key was not its posture)
    LAST_IS(r, "C5", "posture calib (C5 again: measure himself)");
  }
  {  // another key between: the second C5 is a first one again
    Rig r;
    r.key("C5");
    r.key("B3");  // row 3: nothing here (the Mind logs it), but it is a key between
    LAST_IS(r, "C5", "posture calib (C5 again: measure himself)");
    r.key("B6");
    LAST_IS(r, "C5", "posture calib (C5 again: measure himself)");
    CHECK(r.measure.asks == 0);
  }
  {  // never ready: refused after the wait, he stands
    Rig r;
    r.measure.ready_after = 1000000;
    r.key("C5");
    r.key("C5", 8);
    for (int i = 0; i < 4000 && r.remote.busy(); i++) r.pass();
    CHECKF(std::strcmp(r.remote.last(), "standing, measure refused: not level and still") == 0, "%s",
           r.remote.last());
    CHECK(r.remote.last_failed() && !r.measure.on && r.posture_goal() == KILO_POSTURE_STAND);
  }
  {  // a key during the wait cancels it, then acts
    Rig r;
    r.measure.ready_after = 1000000;
    r.key("C5");
    r.key("C5", 200);
    CHECK(r.remote.busy());
    CHECK(std::strcmp(r.key("A7"), "posture rest") == 0 && !r.remote.busy() && r.posture_goal() == KILO_POSTURE_REST);
    CHECK(r.log.has("remote C5 (0x90, calibration posture): measure cancelled (a key was pressed): standing"));
  }
  {  // a playing trick is stopped first (its end posture), then the posture
    Rig r;
    r.playing("hi");
    CHECK(std::strcmp(r.key("B6", 100), "posture stand") == 0 && r.stopped());
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
  }
  {  // a walk is stopped the planned way first, also by C5
    Rig r;
    r.key("A4", 800);
    CHECK(r.walker.active());
    r.key("C5", 40);
    CHECK(r.remote.busy() && r.walker.active());
    for (int i = 0; i < 2000 && r.remote.busy(); i++) r.pass();
    CHECK(!r.walker.active() && r.walker.ended_ok() && std::strcmp(r.remote.last(), "posture calib (C5 again: measure himself)") == 0);
    CHECK(r.posture_goal() == KILO_POSTURE_CALIB);
  }
}

// The gait keys (A4, B4, C4): from standing forward at +3; while walking the direction kept (it
// changes only through a stop), the level kept (into the trot backward at most -3), the steer back to
// neutral.
void test_gait_keys() {
  Rig r;
  // not walking: a gait key starts walking forward in it at 1x
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s");
  r.run_ms(800);
  CHECK(r.walker.active() && r.dir() == engine::Direction::Forward && r.remote.level() == 3);
  CHECK(std::strcmp(r.walker.solver().gait().name, "walk") == 0);
  CHECK(r.log.has("remote C4 (0xB0, walk): walk forward (walk) 58.0 mm/s"));
  // the same gait again: nothing (no restart, the speed kept)
  size_t feet = r.body.count(KILO_MSG_POSE);
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s: unchanged");
  CHECK(r.walker.active() && r.body.count(KILO_MSG_POSE) > feet);
  // the walk's top is +3: B7 there changes nothing
  LAST_IS(r, "B7", "speed 1x (walk 58.0 mm/s forward): already the fastest forward");
  // another gait while walking: changed, the level kept; the trot's +4 into the crawl: its top, +3
  LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");
  r.key("B7");  // +4
  CHECK(r.remote.level() == 4 && std::strcmp(r.remote.pattern(), "trot") == 0);
  LAST_IS(r, "B4", "walk forward (crawl) 22.2 mm/s");
  CHECK(r.remote.level() == 3);
  // steering, then a gait key (another, or the one in use): the steer back to neutral
  r.key("A6");
  CHECK(r.remote.steer() == 1);
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  r.key("C6");
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s");
  CHECK(r.remote.steer() == 0 && r.remote.level() == 3 && r.walker.goal().steer == 0);
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s: unchanged");
  // backward (B6, then B5): the gait keys keep him going backward
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
  CHECK(r.remote.level() == 3 && r.remote.heading() == Heading::Straight);  // every stop puts the level back
  LAST_IS(r, "B5", "walk back (walk) 23.2 mm/s");
  for (int i = 0; i < 2; i++) r.key("B5");
  CHECK(r.remote.level() == -3);
  LAST_IS(r, "A4", "walk back (trot) 144.0 mm/s");  // the trot's backward cap: -3
  CHECK(r.remote.level() == -3 && r.walker.goal().direction == engine::Direction::Back);
  LAST_IS(r, "C4", "walk back (walk) 58.0 mm/s");
  CHECK(r.remote.level() == -3 && r.walker.goal().direction == engine::Direction::Back);
  r.key("A6");
  LAST_IS(r, "C4", "walk back (walk) 58.0 mm/s");  // the gait in use: the steer back to neutral, still backward
  CHECK(r.remote.steer() == 0 && r.walker.goal().direction == engine::Direction::Back);
  r.run_ms(2000);  // the solver takes the gait change at its own moment: backward all along
  CHECK(r.dir() == engine::Direction::Back && std::strcmp(r.walker.solver().gait().name, "walk") == 0);
  LAST_IS(r, "C4", "walk back (walk) 58.0 mm/s: unchanged");
  // every stop puts the level back: B6, then a gait key starts at 1x
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
  LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");
  r.run_ms(800);
  CHECK(r.walker.active() && std::fabs(r.speed() - 144.0) < 0.05);
  // a walk that ended by itself (the body left GAIT): the next gait key starts again at 1x
  r.key("B7");
  r.walker.abort();
  LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");
  CHECK(r.remote.level() == 3);
}

// The owner's driving rules (2026-12-01) for B7 and B5: never through zero; from a still posture B7
// forward and B5 backward at the slowest level, in the gait last used (the walk if none yet); a press
// at a clamp is no error.
void test_speed_ladder() {
  {  // forward
    Rig r;
    // not walking, no gait used yet: B7 starts the walk forward at the slowest level
    LAST_IS(r, "B7", "walk forward (walk) 23.2 mm/s");
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Forward && r.remote.level() == 1);
    CHECK(std::strcmp(r.walker.solver().gait().name, "walk") == 0 && std::fabs(r.speed() - 23.2) < 0.05);
    CHECK(r.log.has("remote B7 (0x62, faster): walk forward (walk) 23.2 mm/s"));
    // B5 at the slowest forward: stays there, walking forward, not an error (boot 18: five B5 took a
    // forward walk down through zero to walking backward)
    const uint32_t failures = r.remote.failures();
    for (int i = 0; i < 5; i++) {
      LAST_IS(r, "B5", "speed 0.4x (walk 23.2 mm/s forward): already the slowest forward");
      CHECK(!r.remote.last_failed() && r.remote.level() == 1 && r.walker.active() && !r.walker.solver().stopping());
      CHECK(r.dir() == engine::Direction::Forward);
    }
    CHECK(r.remote.failures() == failures);
    CHECK(r.log.has("remote B5 (0xA8, slower): speed 0.4x (walk 23.2 mm/s forward): already the slowest forward"));
    // up to the top, clamped there
    LAST_IS(r, "B7", "speed 0.7x (walk 40.6 mm/s forward)");
    LAST_IS(r, "B7", "speed 1x (walk 58.0 mm/s forward)");
    LAST_IS(r, "B7", "speed 1x (walk 58.0 mm/s forward): already the fastest forward");
    CHECK(r.remote.level() == 3 && !r.remote.last_failed() && r.remote.failures() == failures);
    // and down again, never below +1
    for (int i = 0; i < 2; i++) r.key("B5");
    LAST_IS(r, "B5", "speed 0.4x (walk 23.2 mm/s forward): already the slowest forward");
    CHECK(r.remote.level() == 1 && r.dir() == engine::Direction::Forward && r.walker.active());
  }
  {  // backward
    Rig r;
    // not walking: B5 starts walking backward at the slowest level
    LAST_IS(r, "B5", "walk back (walk) 23.2 mm/s");
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Back && r.remote.level() == -1);
    // B7 at the slowest backward: stays there, never forward
    for (int i = 0; i < 3; i++) {
      LAST_IS(r, "B7", "speed -0.4x (walk 23.2 mm/s back): already the slowest back");
      CHECK(!r.remote.last_failed() && r.remote.level() == -1 && r.dir() == engine::Direction::Back);
    }
    // B5 faster backward, to the walk's top
    LAST_IS(r, "B5", "speed -0.7x (walk 40.6 mm/s back)");
    LAST_IS(r, "B5", "speed -1x (walk 58.0 mm/s back)");
    LAST_IS(r, "B5", "speed -1x (walk 58.0 mm/s back): already the fastest back");
    CHECK(r.remote.level() == -3 && !r.remote.last_failed());
    // B7 slower backward
    LAST_IS(r, "B7", "speed -0.7x (walk 40.6 mm/s back)");
    CHECK(r.remote.level() == -2 && r.dir() == engine::Direction::Back);
  }
  {  // the gait last used; the trot backward capped at -3; direction only through a stop
    Rig r;
    r.key("A4", 800);
    CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
    LAST_IS(r, "B5", "walk back (trot) 57.6 mm/s");
    LAST_IS(r, "B5", "speed -0.7x (trot 100.8 mm/s back)");
    LAST_IS(r, "B5", "speed -1x (trot 144.0 mm/s back)");
    LAST_IS(r, "B5", "speed -1x (trot 144.0 mm/s back): already the fastest back");
    CHECK(r.remote.level() == -3 && std::fabs(r.speed() - 144.0) < 0.05);
    CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
    LAST_IS(r, "B7", "walk forward (trot) 57.6 mm/s");
    CHECK(r.remote.level() == 1 && r.dir() == engine::Direction::Forward);
    for (int i = 0; i < 3; i++) r.key("B7");
    LAST_IS(r, "B7", "speed 1.4x (trot 201.6 mm/s forward)");
    LAST_IS(r, "B7", "speed 1.4x (trot 201.6 mm/s forward): already the fastest forward");
    r.run_ms(2500);  // the long swing built up a tick a step
    CHECK(r.walker.solver().swing_ticks() == 11);
    LAST_IS(r, "B5", "speed 1.25x (trot 180.0 mm/s forward)");
    LAST_IS(r, "B5", "speed 1x (trot 144.0 mm/s forward)");
    CHECK(r.log.has("remote B5 (0xA8, slower): speed 1.25x (trot 180.0 mm/s forward)"));
  }
  {  // from another still posture (lying in REST) and from a trick playing: a walk starts as a gait key's
    Rig r;
    r.key("A7");
    CHECK(r.posture_goal() == KILO_POSTURE_REST);
    LAST_IS(r, "B7", "walk forward (walk) 23.2 mm/s");
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Forward);
    Rig t;
    t.playing("hi");
    t.key("B5", 2000);
    CHECK(t.stopped() && t.walker.active() && t.dir() == engine::Direction::Back && t.remote.level() == -1);
    CHECK(std::strcmp(t.remote.last(), "walk back (walk) 23.2 mm/s") == 0);
  }
}

void test_turn_keys() {
  Rig r;
  // from standing: the turn in place in the gait last used (the walk if none yet) at 1x
  LAST_IS(r, "A6", "walk left (walk) 58.0 mm/s");
  r.run_ms(800);
  CHECK(r.walker.active() && r.dir() == engine::Direction::Left);
  LAST_IS(r, "A6", "walk left (walk) 58.0 mm/s: unchanged");
  LAST_IS(r, "C6", "walk right (walk) 58.0 mm/s");  // turning in place: the other key turns the other way
  CHECK(r.dir() == engine::Direction::Right);
  // B7 while turning: straight forward at the slowest level at once, the walk going on (no planned stop)
  LAST_IS(r, "B7", "turn ended: walk forward (walk) 23.2 mm/s");
  CHECK(r.walker.active() && !r.walker.solver().stopping() && r.dir() == engine::Direction::Forward);
  CHECK(r.remote.level() == 1 && r.remote.heading() == Heading::Straight);
  CHECK(r.log.has("remote B7 (0x62, faster): turn ended: walk forward (walk) 23.2 mm/s"));
  LAST_IS(r, "B7", "speed 0.7x (walk 40.6 mm/s forward)");  // then the ladder as ever
  // B5 while turning: straight backward at the slowest level
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("A4", 800);
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C6", 800);
  LAST_IS(r, "B5", "turn ended: walk back (trot) 57.6 mm/s");
  CHECK(r.remote.level() == -1 && r.dir() == engine::Direction::Back && r.walker.active());
  // the gait in use during a turn: straight forward; another gait: the turn goes on in it
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C6", 800);
  LAST_IS(r, "C4", "walk right (walk) 58.0 mm/s");
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s");
  CHECK(r.remote.heading() == Heading::Straight && r.dir() == engine::Direction::Forward);
}

// A6 / C6 while walking: one step each press, through neutral and out the other side, clamped at the
// limits; B7 and B5 set it back to neutral (also at a speed clamp).
void test_steering() {
  Rig r;
  r.key("A4", 800);
  CHECK(r.walker.active());
  // A6 while walking forward: steer a level more to the left, without stopping (kSteerLevels)
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 1");
  CHECK(r.dir() == engine::Direction::Forward && std::fabs(r.walker.solver().steer() - 0.25) < 1e-6);
  CHECK(r.walker.goal().steer == (planner::real)0.25 && !r.walker.solver().stopping());
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 2");
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 3");
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 3: already the tightest");
  CHECK(r.remote.steer() == 3 && std::fabs(r.walker.solver().steer() - 1.0) < 1e-6 && !r.remote.last_failed());
  r.run_ms(2000);  // the inner (left) side steps in place, the outer at the 8-tick swing's longest: 37.5 mm
  const planner::real* s = r.walker.solver().strides();
  CHECKF(std::fabs(s[0]) < 1e-4 && std::fabs(s[1] - 37.5) < 1e-3, "%g %g", (double)s[0], (double)s[1]);
  CHECK(r.log.has("remote A6 (0x22, turn left): walk forward (trot) 144.0 mm/s, steering left 3"));
  // C6 back through neutral and out to the right, clamped there
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering left 2");
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering left 1");
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s");
  CHECK(r.walker.solver().steer() == 0);
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering right 1");
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering right 2");
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering right 3");
  LAST_IS(r, "C6", "walk forward (trot) 144.0 mm/s, steering right 3: already the tightest");
  CHECK(r.remote.steer() == -3);
  // B7: one level faster and the steer back to neutral
  LAST_IS(r, "B7", "speed 1.25x (trot 180.0 mm/s forward)");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // B5: the same
  r.key("A6");
  CHECK(r.remote.steer() == 1);
  LAST_IS(r, "B5", "speed 1x (trot 144.0 mm/s forward)");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // at a speed clamp the steer still goes back to neutral (the walk restarted with it, the level kept)
  r.key("B5");
  r.key("B5");
  r.key("C6");
  r.key("C6");
  CHECK(r.remote.level() == 1 && r.remote.steer() == -2 && r.walker.goal().steer < 0);
  LAST_IS(r, "B5", "speed 0.4x (trot 57.6 mm/s forward): already the slowest forward");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0 && r.remote.level() == 1 && !r.remote.last_failed());
  // backward: A6 / C6 steer the same way; B7 (slower backward, at its clamp here) straightens it
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && r.remote.steer() == 0);  // a stop forgets it
  r.key("B5", 800);
  LAST_IS(r, "C6", "walk back (trot) 57.6 mm/s, steering right 1");
  LAST_IS(r, "C6", "walk back (trot) 57.6 mm/s, steering right 2");
  CHECK(std::fabs(r.walker.solver().steer() + 0.5) < 1e-6);
  LAST_IS(r, "B7", "speed -0.4x (trot 57.6 mm/s back): already the slowest back");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0 && r.dir() == engine::Direction::Back);
  r.key("A6");
  LAST_IS(r, "B5", "speed -0.7x (trot 100.8 mm/s back)");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // a walk B7 starts from standing starts straight
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  LAST_IS(r, "B7", "walk forward (trot) 57.6 mm/s");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
}

// The trot's long swing (remote.h): +4 and +5 steer one level at most; B7 into it sets the steer
// back to neutral anyway; backward only to -3.
void test_trot_long_swing() {
  Rig r;
  r.key("A4", 800);
  r.key("A6");
  r.key("A6");
  CHECK(r.remote.steer() == 2);
  LAST_IS(r, "B7", "speed 1.25x (trot 180.0 mm/s forward)");
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  LAST_IS(r, "A6", "walk forward (trot) 180.0 mm/s, steering left 1");
  LAST_IS(r, "A6", "walk forward (trot) 180.0 mm/s, steering left 1: already the tightest at this speed");
  CHECK(!r.remote.last_failed());
  LAST_IS(r, "B7", "speed 1.4x (trot 201.6 mm/s forward)");
  r.run_ms(3000);
  CHECK(r.walker.solver().swing_ticks() == 11);
  for (int i = 0; i < 2; i++) r.key("B5");
  CHECK(r.remote.level() == 3);
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 1");
  LAST_IS(r, "A6", "walk forward (trot) 144.0 mm/s, steering left 2");
  // from the walk at its top (+3) steering hard, into the trot: the steer back to neutral with the change
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C4", 800);
  r.key("B7");
  for (int i = 0; i < 3; i++) r.key("C6");
  CHECK(r.remote.level() == 3 && r.remote.steer() == -3);
  LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");
  CHECK(r.remote.steer() == 0);
  // B6: the quick stop, then stand
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active() && r.walker.ended_ok());
  CHECK(r.remote.level() == 3);
}

void test_freeze() {
  {  // walking: the quick stop (the feet down where they are, squared up, STANCE), then only B6 / A7 act
    Rig r;
    r.key("A4", 800);
    CHECK(r.walker.active() && r.body.mode == KILO_MODE_STREAM);
    LAST_IS(r, "C7", "frozen (walk: the quick stop): only B6 or A7 act now");
    CHECK(r.walker.active() && r.walker.solver().halting() && r.remote.frozen());
    r.run_ms(2000);
    CHECKF(!r.walker.active() && r.walker.ended_ok() && std::strcmp(r.walker.ended(), "stopped") == 0, "ended %s",
           r.walker.ended() ? r.walker.ended() : "-");
    CHECK(r.remote.frozen() && r.posture_goal() == -1 && r.body.count(KILO_MSG_POSE) > 0);
    // every key but B6 and A7: ignored
    const char* others[] = {"B7", "B5", "A4", "B4", "C4", "A6", "C6", "C5", "A5", "C7"};
    for (const char* g : others) {
      LAST_IS(r, g, "ignored (frozen: B6 or A7 to go on)");
      CHECK(!r.walker.active() && r.posture_goal() == -1 && r.runner.starts == 0);
    }
    CHECK(r.log.has("remote C5 (0x90, calibration posture): ignored (frozen: B6 or A7 to go on)"));
    CHECK(std::strcmp(r.key_done("B6"), "unfrozen, posture stand") == 0 && !r.remote.frozen());
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");  // and the keys act again, from 1x
  }
  {  // standing: holds the posture; A7 goes on too
    Rig r;
    r.key("B6");
    LAST_IS(r, "C7", "frozen (holding the posture): only B6 or A7 act now");
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "C5", "ignored (frozen: B6 or A7 to go on)");
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "A7", "unfrozen, posture rest");
  }
  {  // a trick playing (the behaviour runner's): stopped
    Rig r;
    r.playing("hi");
    LAST_IS(r, "C7", "frozen (trick stopped): only B6 or A7 act now");
    r.run_ms(100);
    CHECK(r.stopped());
  }
  {  // ahead of a stop under way: that key is cancelled, the ones behind it dropped
    Rig r;
    r.key("A4", 800);
    r.key("B6", 40);
    r.key("A7", 8);
    CHECK(r.remote.busy() && r.walker.active());
    LAST_IS(r, "C7", "frozen (walk: the quick stop): only B6 or A7 act now");
    CHECK(!r.remote.busy() && r.walker.solver().halting());
    r.run_ms(2000);
    CHECK(!r.walker.active() && r.posture_goal() == -1);
    CHECK(r.log.has("remote B6 (0x02, stand): cancelled (C7 froze Kilo)") &&
          r.log.has("remote A7 (0xA2, sleep): dropped (C7 froze Kilo)"));
    r.run_ms(500);
    CHECK(r.posture_goal() == -1 && r.remote.frozen());
  }
}

void test_behaviour_key() {
  Rig r;
  r.key("A4", 800);
  CHECK(r.walker.active());
  // A5: the walk stopped the planned way first, then the runner
  CHECK(std::strcmp(r.key_done("A5"), "behaviour runner started") == 0 && r.runner.on && r.runner.starts == 1);
  CHECK(!r.walker.active() && r.walker.ended_ok());
  // A5 again: one of the random mode's tricks, each press another; the runner is not started again
  LAST_IS(r, "A5", "random mode: pee now");
  LAST_IS(r, "A5", "random mode: pee now");
  CHECK(r.runner.starts == 1 && r.runner.tricks == 2 && r.runner.on && r.runner.stops == 0);
  r.runner.refuse_trick = true;  // refused (one under way and one next): a failed key, the runner left alone
  LAST_IS(r, "A5", "random mode: pee is next already");
  CHECK(r.remote.last_failed() && r.runner.on && r.runner.tricks == 2);
  r.runner.refuse_trick = false;
  const char* others[] = {"B7", "B5", "A4", "C4", "A6", "C5"};
  for (const char* g : others) LAST_IS(r, g, "ignored (behaviour runner active)");
  CHECK(!r.walker.active() && r.runner.on);
  // B6: stops it, then stands
  CHECK(std::strcmp(r.key_done("B6"), "behaviour runner stopped, posture stand") == 0 && !r.runner.on);
  CHECK(r.posture_goal() == KILO_POSTURE_STAND);
  // A7 likewise
  r.key_done("A5");
  CHECK(std::strcmp(r.key_done("A7"), "behaviour runner stopped, posture rest") == 0 && !r.runner.on);
  // C7: stops it and freezes
  r.key_done("A5");
  CHECK(r.runner.starts == 3);
  LAST_IS(r, "C7", "frozen (behaviour runner stopped): only B6 or A7 act now");
  CHECK(!r.runner.on && r.runner.stops == 3 && r.remote.frozen());
  CHECK(r.log.has("remote A5 (0xE0, behaviour): behaviour runner started"));
}

uint8_t stop_ticks_sent(const Rig& r) { return r.posture_ticks(KILO_POSTURE_SIT); }  // the rear-up ends in SIT

void test_rear_up_key_off() {
  // the default until the owner's staged trials: A1 is a row 1-3 key
  CHECK(!rear_up_key());
  Rig r;
  const Key* k = action_for(cmd_of("A1"));
  CHECK(k != nullptr && k->kind == Kind::Ignore);
  r.remote.perform(*k, k->command);
  r.run_ms(40);
  CHECK(r.body.count(KILO_MSG_POSE) == 0 && !r.player.busy());
}

void test_rear_up_key() {
  set_rear_up_key(true);
  const tricks::Trick* t = tricks::find_trick("rear_up");
  CHECK(t != nullptr && t->stop_ticks == 75 && t->legacy[0] == '\0' && tricks::find_trick("") == nullptr);
  {
    Rig r;
    LAST_IS(r, "A1", "trick rear_up started (6 s; A1 again, B6 or C7 bring it down)");
    CHECK(r.body.count(KILO_MSG_POSE) >= 1 && r.player.busy());
    CHECK(r.log.has("remote A1 (0x42, rear up): trick rear_up started"));
    r.run_ms(40);
    // pressed again while it plays: down, over the trick's stop_ticks
    LAST_IS(r, "A1", "trick stopped: coming down");
    r.run_ms(40);
    CHECK(r.stopped() && stop_ticks_sent(r) == 75);
  }
  {  // B6 while it plays: the end posture over 75 ticks, the transition (to SIT) waited for, then STAND
    Rig r;
    r.key("A1");
    r.run_ms(40);
    r.key("B6", 40);
    CHECK(stop_ticks_sent(r) == 75 && r.remote.busy());
    r.run_ms(1400);  // the 1.5 s transition (+0.1 s) is not over yet
    CHECK(r.remote.busy() && r.posture_goal() != KILO_POSTURE_STAND);
    r.run_ms(400);
    CHECK(!r.remote.busy() && r.posture_goal() == KILO_POSTURE_STAND && std::strcmp(r.remote.last(), "posture stand") == 0);
  }
  {  // C7 while it plays: stopped the same way (it comes down), frozen; A1 does not unfreeze
    Rig r;
    r.key("A1");
    r.run_ms(40);
    LAST_IS(r, "C7", "frozen (trick stopped): only B6 or A7 act now");
    CHECK(stop_ticks_sent(r) == 75);
    LAST_IS(r, "A1", "ignored (frozen: B6 or A7 to go on)");
  }
  {  // walking: the quick stop first, then the trick
    Rig r;
    r.key("A4", 800);
    CHECK(r.walker.active());
    CHECK(std::strncmp(r.key_done("A1"), "trick rear_up started", 21) == 0 && !r.walker.active());
    r.run_ms(100);  // the player's first keys
    CHECKF(r.player.playing() && r.player.trick() == t && r.remote.level() == 3, "playing %d level %d",
           (int)r.player.playing(), r.remote.level());
  }
  {  // a flat pack, USB power: refused, nothing moves
    Rig r;
    r.body.batt_mv = 7300;
    r.run_ms(40);
    LAST_IS(r, "A1", "rear_up refused: battery 7300 mV (needs 7400)");
    r.body.batt_mv = 0;
    r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
    r.run_ms(40);
    LAST_IS(r, "A1", "rear_up refused: on USB power (no battery)");
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && !r.player.busy());
  }
  // the higher stages (KILO_REAR_UP=2, 3): the same key, the stage's trick, its own slower stop
  for (uint8_t stage = 2; stage <= kRearUpStages; stage++) {
    set_rear_up_key(stage);
    const char* name = stage == 2 ? "rear_up_2" : "rear_up_3";
    const uint8_t stop = stage == 2 ? 100 : 125;
    const tricks::Trick* ts = tricks::find_trick(name);
    CHECKF(ts != nullptr && ts->stop_ticks == stop, "%s", name);
    Rig r;
    char want[40];
    std::snprintf(want, sizeof want, "trick %s started", name);
    CHECKF(std::strncmp(r.key_done("A1"), want, std::strlen(want)) == 0, "%s", r.remote.last());
    std::snprintf(want, sizeof want, "remote A1 (0x42, rear up %u): %s", (unsigned)stage, "trick");
    CHECKF(r.log.has(want), "%s", want);
    r.run_ms(40);
    LAST_IS(r, "A1", "trick stopped: coming down");
    r.run_ms(40);
    CHECK(stop_ticks_sent(r) == stop);
  }
  set_rear_up_key(0);
}

void test_keys_queue() {
  Rig r;
  r.key("A4", 800);
  r.key("B6", 8);  // the quick stop takes a moment: the keys behind it queue
  r.key("C4", 8);
  r.key("B7", 8);
  CHECK(r.remote.busy());
  for (int i = 0; i < 3000 && r.remote.busy(); i++) r.pass();
  CHECK(r.log.has("remote B6 (0x02, stand): posture stand") &&
        r.log.has("remote C4 (0xB0, walk): walk forward (walk) 58.0 mm/s") &&
        std::strcmp(r.remote.last(), "speed 1x (walk 58.0 mm/s forward): already the fastest forward") == 0);  // the walk's levels
}

}  // namespace

int main() {
  for (uint8_t stage = 0; stage <= kRearUpStages; stage++) test_key_table(stage);
  set_rear_up_key(4);  // past the last stage: off
  CHECK(rear_up_key() == 0);
  test_posture_keys();
  test_gait_keys();
  test_speed_ladder();
  test_turn_keys();
  test_steering();
  test_trot_long_swing();
  test_freeze();
  test_behaviour_key();
  test_rear_up_key_off();
  test_rear_up_key();
  test_keys_queue();
  return report("remote");
}
