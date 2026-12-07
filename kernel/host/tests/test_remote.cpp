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
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include "link/serial_link.h"
#include "engine/walker.h"
#include "remote/client.h"
#include "power/battery.h"
#include "remote/remote.h"
#include "engine/work.h"
#include "tests/body_rig.h"
#include "tests/check.h"
#include "tests/moves.h"
#include "tricks/player.h"

using namespace kilo;
using namespace kilo::remote;

namespace {

uint8_t cmd_of(const char* grid) {
  for (const Key& k : kKeyTable)
    if (std::strcmp(k.grid, grid) == 0) return k.command;
  return 0;
}


void test_key_table(bool rear_up) {
  // the rear-up key: off, or A1 plays the engine's rear-up (engine/rear.h)
  const char* trick = rear_up ? "rear_up" : "";
  const char* label = rear_up ? "rear up" : "none";
  set_rear_up_key(rear_up ? 1 : 0);
  CHECK(rear_up_key() == (rear_up ? 1 : 0));
  std::set<int> cmds;
  std::set<std::string> grids;
  for (int i = 0; i < kKeys; i++) {
    const Key& k = kKeyTable[i];
    cmds.insert(k.command);
    grids.insert(k.grid);
    // row by row from the top: A7 B7 C7, A6 ...
    char want[3] = {(char)('A' + i % 3), (char)('0' + 7 - i / 3), 0};
    CHECKF(std::strcmp(k.grid, want) == 0, "%s at %d", k.grid, i);
    // A1 with the rear-up key off: an Ignore entry
    const bool is_a1 = std::strcmp(k.grid, "A1") == 0;
    const bool off_a1 = is_a1 && !rear_up;
    CHECK((action_for(k.command) == &k) != off_a1 && action_for((uint16_t)(k.command | kRepeat)) == nullptr);
    if (is_a1) {
      const Key* a1 = action_for(k.command);
      CHECK(a1->kind == (rear_up ? Kind::Trick : Kind::Ignore) && std::strcmp(a1->label, label) == 0 &&
            std::strcmp(a1->name, trick) == 0 && std::strcmp(a1->grid, "A1") == 0);
    }
    if (k.kind == Kind::Posture) CHECKF(posture_code(k.name) >= 0, "posture %s", k.name);
    if (k.kind == Kind::Gait) CHECKF(engine::find_gait(k.name) != nullptr, "gait %s", k.name);
    // every trick key is the engine's: the rear-up (A1), or one of the original's (rows 2 and 3,
    // engine/skill.h), none from the library
    if (k.kind == Kind::Trick)
      CHECKF((is_a1 ? std::strcmp(k.name, "rear_up") == 0 : engine::find_skill(k.name) >= 0) &&
                 on_a_key(k.name),
             "trick %s", k.name);
    CHECKF((k.grid[1] == '2' || k.grid[1] == '3') == (k.kind == Kind::Trick && !is_a1), "%s", k.grid);
    // only C1 does nothing (and A1 with its switch off)
    CHECKF((std::strcmp(k.grid, "C1") == 0) == (k.kind == Kind::Ignore), "%s", k.grid);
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
              {"A1", rear_up ? Kind::Trick : Kind::Ignore, trick},  // A2 until 2026-11-22
              // rows 3 and 2 (2026-12-02): the original's tricks; push_up and boxing, which the owner named
              // for B3 and C2, the model tips, so the two safest others are there (docs/tricks.md)
              {"A3", Kind::Trick, "hi"},      {"B3", Kind::Trick, "table"},   {"C3", Kind::Trick, "handshake"},
              {"A2", Kind::Trick, "scratch"}, {"B2", Kind::Trick, "kick"},    {"C2", Kind::Trick, "come_here"},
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
  CHECK(std::strcmp(d, "B3 (0x18, table)") == 0);
  describe(0x45, d, sizeof d);
  CHECK(std::strcmp(d, "? (0x45)") == 0);
  describe(0x42, d, sizeof d);
  char want_a1[32];
  std::snprintf(want_a1, sizeof want_a1, "A1 (0x42, %s)", label);
  CHECKF(std::strcmp(d, want_a1) == 0, "%s", d);
  describe(0x10, d, sizeof d);
  CHECKF(std::strcmp(d, "A2 (0x10, scratch)") == 0, "%s", d);
  describe(0x38, d, sizeof d);
  CHECKF(std::strcmp(d, "B2 (0x38, kick)") == 0, "%s", d);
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
    body.follow_model = false;  // these tests script the attitude themselves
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
  void playing(const char* name = "sniff") {
    player.start(test::skill(name));
    for (int i = 0; i < 500 && !player.playing(); i++) run_ms(4);  // (the model's prediction first)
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
    engine::begin_pass();  // the planners' slice (engine/work.h), as the Mind's loop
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

// The rear-up stopped where it has no landing: its last key, SIT's joints with the model's attitude there, at
// least its stop's ticks on (tricks/player.h stop_stream); SIT latched once he is there.
bool stopped_to_sit(Rig& r, uint8_t stop) {
  const char* a = "trick rear_up: stopping: back to sit over ";
  for (const std::string& l : r.log.lines) {
    size_t i = l.find(a);
    if (i != std::string::npos) return std::atoi(l.c_str() + i + std::strlen(a)) >= (int)stop;
  }
  return false;
}
void until_free(Rig& r, uint32_t ms = 4000) {
  for (uint32_t t = 0; t < ms && r.player.busy(); t += 4) r.pass();
}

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
    CHECKF(std::strcmp(r.remote.last(), "standing, measuring (about 2 minutes; any key stops it)") == 0, "%s",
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
    r.key("C1");  // nothing here (the Mind logs it), but it is a key between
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
    r.playing("sniff");
    CHECK(std::strcmp(r.key("B6", 1000), "posture stand") == 0 && r.stopped());  // (its stop: 0.8 s to SIT)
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

// The gait keys (A4, B4, C4): from standing forward at the gait's 1x (the walk and the crawl +4, the
// trot +3); while walking the direction kept (it changes only through a stop), the level the new gait's
// nearest in factor (a tie: the slower; into the trot backward at most -3), the steer back to neutral.
void test_gait_keys() {
  Rig r;
  // not walking: a gait key starts walking forward in it at 1x
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s");
  r.run_ms(800);
  CHECK(r.walker.active() && r.dir() == engine::Direction::Forward && r.remote.level() == 4);
  CHECK(std::strcmp(r.walker.solver().gait().name, "walk") == 0);
  CHECK(r.log.has("remote C4 (0xB0, walk): walk forward (walk) 58.0 mm/s"));
  // the same gait again: nothing (no restart, the speed kept)
  size_t feet = r.body.count(KILO_MSG_POSE);
  LAST_IS(r, "C4", "walk forward (walk) 58.0 mm/s: unchanged");
  CHECK(r.walker.active() && r.body.count(KILO_MSG_POSE) > feet);
  // the walk's top is +5 (1.1x): B7 there changes nothing
  LAST_IS(r, "B7", "speed 1.1x (walk 63.8 mm/s forward)");
  LAST_IS(r, "B7", "speed 1.1x (walk 63.8 mm/s forward): already the fastest forward");
  // another gait while walking: changed, the level the nearest in factor: the walk's 1.1x into the
  // trot's 1x (+3); the trot's 1.25x (+4) into the crawl's 1.15x (+5)
  LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");
  CHECK(r.remote.level() == 3);
  r.key("B7");  // +4
  CHECK(r.remote.level() == 4 && std::strcmp(r.remote.pattern(), "trot") == 0);
  LAST_IS(r, "B4", "walk forward (crawl) 25.6 mm/s");
  CHECK(r.remote.level() == 5);
  // steering, then a gait key (another, or the one in use): the steer back to neutral
  r.key("A6");
  CHECK(r.remote.steer() == 1);
  LAST_IS(r, "C4", "walk forward (walk) 63.8 mm/s");  // the crawl's 1.15x: the walk's 1.1x
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  r.key("C6");
  LAST_IS(r, "C4", "walk forward (walk) 63.8 mm/s");
  CHECK(r.remote.steer() == 0 && r.remote.level() == 5 && r.walker.goal().steer == 0);
  LAST_IS(r, "C4", "walk forward (walk) 63.8 mm/s: unchanged");
  // backward (B6, then B5): the gait keys keep him going backward
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
  CHECK(r.remote.level() == 4 && r.remote.heading() == Heading::Straight);  // every stop puts the level back
  LAST_IS(r, "B5", "walk back (walk) 23.2 mm/s");
  for (int i = 0; i < 4; i++) r.key("B5");
  CHECK(r.remote.level() == -5);
  LAST_IS(r, "A4", "walk back (trot) 144.0 mm/s");  // the trot's backward cap: -3 (1x)
  CHECK(r.remote.level() == -3 && r.walker.goal().direction == engine::Direction::Back);
  LAST_IS(r, "C4", "walk back (walk) 58.0 mm/s");  // 1x: the walk's -4
  CHECK(r.remote.level() == -4 && r.walker.goal().direction == engine::Direction::Back);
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
    LAST_IS(r, "B7", "speed 0.6x (walk 34.8 mm/s forward)");
    LAST_IS(r, "B7", "speed 0.8x (walk 46.4 mm/s forward)");
    LAST_IS(r, "B7", "speed 1x (walk 58.0 mm/s forward)");
    LAST_IS(r, "B7", "speed 1.1x (walk 63.8 mm/s forward)");
    LAST_IS(r, "B7", "speed 1.1x (walk 63.8 mm/s forward): already the fastest forward");
    CHECK(r.remote.level() == 5 && !r.remote.last_failed() && r.remote.failures() == failures);
    // and down again, never below +1
    for (int i = 0; i < 4; i++) r.key("B5");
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
    LAST_IS(r, "B5", "speed -0.6x (walk 34.8 mm/s back)");
    LAST_IS(r, "B5", "speed -0.8x (walk 46.4 mm/s back)");
    LAST_IS(r, "B5", "speed -1x (walk 58.0 mm/s back)");
    LAST_IS(r, "B5", "speed -1.1x (walk 63.8 mm/s back)");
    LAST_IS(r, "B5", "speed -1.1x (walk 63.8 mm/s back): already the fastest back");
    CHECK(r.remote.level() == -5 && !r.remote.last_failed());
    // B7 slower backward
    LAST_IS(r, "B7", "speed -1x (walk 58.0 mm/s back)");
    CHECK(r.remote.level() == -4 && r.dir() == engine::Direction::Back);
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
    t.playing("sniff");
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
  LAST_IS(r, "B7", "speed 0.6x (walk 34.8 mm/s forward)");  // then the ladder as ever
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
  // from the walk at its top (+5) steering hard, into the trot: the steer back to neutral with the change
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C4", 800);
  r.key("B7");
  for (int i = 0; i < 3; i++) r.key("C6");
  CHECK(r.remote.level() == 5 && r.remote.steer() == -3);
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
    // every key but B6 and A7: refused (the refused signal: a failed key, Mind::signal_events); C7 holds on
    const char* others[] = {"B7", "B5", "A4", "B4", "C4", "A6", "C6", "C5", "A5", "A3", "C2"};
    for (const char* g : others) {
      uint32_t failed = r.remote.failures();
      LAST_IS(r, g, "refused: frozen (C7): only B6 or A7 act now");
      CHECK(r.remote.last_failed() && r.remote.failures() == failed + 1);
      CHECK(!r.walker.active() && r.posture_goal() == -1 && r.runner.starts == 0 && !r.player.busy());
    }
    LAST_IS(r, "C7", "frozen already: only B6 or A7 act now");
    CHECK(!r.remote.last_failed());
    CHECK(r.log.has("remote C5 (0x90, calibration posture): refused: frozen (C7): only B6 or A7 act now"));
    CHECK(std::strcmp(r.key_done("B6"), "unfrozen, posture stand") == 0 && !r.remote.frozen());
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "A4", "walk forward (trot) 144.0 mm/s");  // and the keys act again, from 1x
  }
  {  // standing: holds the posture; A7 goes on too
    Rig r;
    r.key("B6");
    LAST_IS(r, "C7", "frozen (holding the posture): only B6 or A7 act now");
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "C5", "refused: frozen (C7): only B6 or A7 act now");
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    LAST_IS(r, "A7", "unfrozen, posture rest");
  }
  {  // a trick playing (the behaviour runner's): stopped
    Rig r;
    r.playing("sniff");
    LAST_IS(r, "C7", "frozen (trick stopped): only B6 or A7 act now");
    until_free(r);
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
  // a trick key: its trick, and the random mode goes on (the runner is not stopped; the Mind pauses its tree
  // while the trick is under way: trick_under_way())
  const char* got = r.key_done("B3");
  CHECKF(std::strncmp(got, "trick table started", 19) == 0 && r.runner.on && r.runner.stops == 0, "%s", got);
  CHECK(r.remote.trick_under_way());
  until_free(r, 12000);
  CHECK(!r.remote.trick_under_way() && r.runner.on);
  // a walk key: ends the random mode and walks (as B6 ends it and stands)
  got = r.key_done("C4");
  CHECKF(std::strcmp(got, "behaviour runner stopped, walk forward (walk) 58.0 mm/s") == 0 && !r.runner.on &&
             r.walker.active(),
         "%s", got);
  r.key_done("B6");
  r.key_done("A5");
  CHECK(r.runner.on);
  // B6: stops it, then stands
  CHECK(std::strcmp(r.key_done("B6"), "behaviour runner stopped, posture stand") == 0 && !r.runner.on);
  CHECK(r.posture_goal() == KILO_POSTURE_STAND);
  // A7 likewise
  r.key_done("A5");
  CHECK(std::strcmp(r.key_done("A7"), "behaviour runner stopped, posture rest") == 0 && !r.runner.on);
  // C7: stops it and freezes
  r.key_done("A5");
  CHECK(r.runner.starts == 4);
  LAST_IS(r, "C7", "frozen (behaviour runner stopped): only B6 or A7 act now");
  CHECK(!r.runner.on && r.runner.stops == 4 && r.remote.frozen());
  CHECK(r.log.has("remote A5 (0xE0, behaviour): behaviour runner started"));
}



void test_rear_up_key_off() {
  // the default: A1 is a row 1-3 key
  CHECK(!rear_up_key());
  Rig r;
  const Key* k = action_for(cmd_of("A1"));
  CHECK(k != nullptr && k->kind == Kind::Ignore);
  r.remote.perform(*k, k->command);
  r.run_ms(40);
  CHECK(r.body.count(KILO_MSG_POSE) == 0 && !r.player.busy());
}

// The rear-up plays as the model predicts: every pass the fake body's pitch is set to what the trick's
// own path watch predicts then (tricks/model.h GuardWatch::predicted), its roll to `roll_a16`.
void follow_path(Rig& r, int ms, int16_t roll_a16 = 0, tricks::GuardWatch* w = nullptr, int16_t nose_down_a16 = 0) {
  static tricks::GuardWatch own;
  tricks::GuardWatch& g = w != nullptr ? *w : own;
  for (int i = 0; i < ms; i += 4) {  // a pass is 4 ms
    const tricks::Trick* t = r.player.trick();
    if (r.player.playing() && t != nullptr && r.player.played_at_us() != 0) {
      uint64_t now = r.body.clock.now_us(), at = now > r.player.played_at_us() ? now - r.player.played_at_us() : 0;
      if (i == 0 || at < 30000) {
        g.reset(*t, tricks::kSpeedUnity);
        g.feed(0, r.body.pitch, 0);  // the start's reading
      }
      int16_t pred = 0;
      uint8_t f = 0;
      if (g.predicted(at, &pred, &f)) r.body.pitch = (int16_t)(-pred + nose_down_a16);
      r.body.roll = roll_a16;
    }
    r.pass();
  }
}

void test_rear_up_key() {
  set_rear_up_key(1);
  const uint8_t stop = (uint8_t)engine::kRearStopTicks;
  {
    Rig r;
    const char* d = r.key_done("A1");
    CHECKF(std::strncmp(d, "rear_up started: up to ", 23) == 0, "%s", d);
    // the player's first keys, once the model's prediction of the move is made (a slice a pass)
    for (int i = 0; i < 200 && r.body.count(KILO_MSG_POSE) == 0; i++) r.run_ms(4);
    CHECK(r.body.count(KILO_MSG_POSE) >= 1 && r.player.busy() && r.player.trick()->track_a16 != nullptr);
    CHECK(r.log.has("remote A1 (0x42, rear up): rear_up started: up to"));
    r.run_ms(40);
    // pressed again while it plays: one press is one action, the rear-up goes on (boots 26 and 27: a
    // second press queued while the trick was made stopped it the moment it started)
    LAST_IS(r, "A1", "rear_up is playing already (B6 or C7 stop it)");
    CHECK(r.player.busy() && !r.remote.last_failed());
    // C7 (in the look still): down, the straight line to SIT over its stop_ticks
    r.key("C7", 40);
    CHECK(stopped_to_sit(r, stop));
    until_free(r);
    CHECK(r.stopped() && r.posture_ticks(KILO_POSTURE_SIT) != 0xFF);
  }
  {  // B6 while it plays: the end posture over the stop's ticks, the transition (to SIT) waited for, then STAND
    Rig r;
    r.key("A1");
    for (int i = 0; i < 200 && !r.player.playing(); i++) r.pass();
    r.run_ms(40);
    r.key("B6", 40);
    CHECK(stopped_to_sit(r, stop) && r.remote.busy());
    r.run_ms(stop * 20 - 200);
    CHECK(r.remote.busy() && r.posture_goal() != KILO_POSTURE_STAND);
    r.run_ms(800);
    CHECK(!r.remote.busy() && r.posture_goal() == KILO_POSTURE_STAND && std::strcmp(r.remote.last(), "posture stand") == 0);
  }
  {  // C7 while it plays: stopped the same way (it comes down), frozen; A1 does not unfreeze
    Rig r;
    r.key("A1");
    for (int i = 0; i < 200 && !r.player.playing(); i++) r.pass();
    r.run_ms(40);
    LAST_IS(r, "C7", "frozen (trick stopped): only B6 or A7 act now");
    CHECK(stopped_to_sit(r, stop));
    LAST_IS(r, "A1", "refused: frozen (C7): only B6 or A7 act now");
  }
  {  // walking: the quick stop first, then the rear-up
    Rig r;
    r.key("A4", 800);
    CHECK(r.walker.active());
    CHECK(std::strncmp(r.key_done("A1"), "rear_up started", 15) == 0 && !r.walker.active());
    r.run_ms(100);  // the player's first keys
    CHECKF(r.player.playing() && std::strcmp(r.player.trick()->name, "rear_up") == 0 && r.remote.level() == 3,
           "playing %d level %d", (int)r.player.playing(), r.remote.level());
  }
  {  // a flat pack, USB power: refused, nothing moves. The battery is judged once the move is made, by the
     // servo load the model predicts for it (power/battery.h move_min_mv): the rear-up's (1.01 kg cm) needs
     // 7400 mV, never less (the margin it had), a paw wave's (hi) far less: it plays where the rear-up is
     // refused (boot 24 refused both)
    Rig r;
    r.body.batt_mv = 7300;
    r.run_ms(40);
    const char* got = r.key_done("A1");
    CHECKF(std::strncmp(got, "rear_up refused: battery 7300 mV (needs 74", 42) == 0 && std::strstr(got, " kg cm)"),
           "%s", got);
    CHECKF(power::move_min_mv((double)r.remote.rear().load_peak()) >= 7400, "the rear-up's %.2f kg cm",
           (double)r.remote.rear().load_peak());
    CHECK(r.remote.battery_refusals() == 1 && r.remote.failures() == 1);
    CHECK(power::move_min_mv(1.01) == 7400 && power::move_min_mv(0.44) == 6600 && power::move_min_mv(0.2) == 6600);
    CHECK(power::move_min_mv(0.61) > 6820 && power::move_min_mv(0.61) < 6860);
    got = r.key_done("A3");
    CHECKF(std::strncmp(got, "trick hi started", 16) == 0, "%s", got);
    CHECK(r.remote.battery_refusals() == 1);
    LAST_IS(r, "A3", "hi is playing already (B6 or C7 stop it)");  // again: it goes on
    r.key_done("B6");  // B6 stops it (and stands)
    r.run_ms(3000);
    r.body.batt_mv = 6650;  // under what hi needs (about 6690 mV since boot 25's haunches), above table's (6600)
    r.run_ms(40);
    got = r.key_done("A3");
    CHECKF(std::strncmp(got, "hi refused: battery 6650 mV (needs 66", 37) == 0, "%s", got);
    CHECK(r.remote.battery_refusals() == 2);
    until_free(r);
    r.body.batt_mv = 0;
    r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
    r.run_ms(40);
    r.body.sent.clear();
    LAST_IS(r, "A1", "rear_up refused: on USB power (no battery)");
    CHECK(r.remote.battery_refusals() == 2);  // not a battery refusal
    CHECK(r.body.count(KILO_MSG_POSE) == 0);
  }
  {  // a body that stays level (pushed down, or the model wrong): off the path in "up", the planned way down
    Rig r;
    r.key_done("A1");
    r.run_ms(4000);
    CHECKF(r.log.has("trick rear_up: off the path in "), "the path watch");
    CHECK(r.log.has(" the planned way down"));
  }
  {  // a body that follows the model: the whole move, up, the hold at the top, down, ends DONE in SIT
    Rig r;
    r.key_done("A1");
    uint32_t ticks = 0;
    tricks::total_ticks(*r.player.trick(), tricks::kSpeedUnity, &ticks);
    follow_path(r, (int)(ticks * 20) + 1500);
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kDone && r.player.result().guard == nullptr,
           "reason %u guard %s", (unsigned)r.player.result().reason,
           r.player.result().guard != nullptr ? r.player.result().guard : "-");
    CHECK(r.log.has("trick rear_up: ") && r.log.has("up: nose up"));  // the path's log
    // the stand on the hind feet and the tail plays (Kilo's model, 2026-12-06): the rise, the bats, the way
    // down through the gather and the haunches
    bool rise = false;
    for (int f = 0; r.player.trick() != nullptr && f < r.player.trick()->n_frames; f++)
      rise = rise || std::strcmp(r.player.trick()->frame_names[f], "rise") == 0;
    CHECKF(!r.log.has("rear_up stand not made") && rise && r.log.has(" rise: nose up"), "the stand");
    // the servo loads the model predicts, logged when it starts (engine/rear.h load_peak)
    CHECK(r.log.has("rear_up loads (the model): at most 1.") && r.log.has("(hind shoulders, in "));
  }
  {  // up on his haunches (the stand's tail swing under way), C7: the landing, down the way he went up (not
     // the straight line), STOPPED
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_top = 20;  // into the top's hold
    for (int f = 0; f < 4; f++) to_top += t->frames[f].dur + (f < 3 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_top * 20));
    r.key("C7", 4);  // the stop key
    // (with the stand the keys sent ahead are already the gather's: its landing is the way down from it)
    CHECK(r.log.has("trick rear_up: landing: from up") || r.log.has("trick rear_up: landing: from tail_in") ||
          r.log.has("trick rear_up: landing: from gather the planned way down, from lower"));
    CHECK(r.posture_ticks(KILO_POSTURE_SIT) != stop);  // no straight line: the planned way down
    follow_path(r, 9000);
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kStopped, "reason %u",
           (unsigned)r.player.result().reason);
  }
  {  // a roll that grows up on his haunches: the roll watch stops it, and he lands the planned way
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_rise = 20;
    for (int f = 0; f < 4; f++) to_rise += t->frames[f].dur + (f < 3 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_rise * 20));
    follow_path(r, 200, (int16_t)(12 * 16));
    CHECKF(r.log.has("trick rear_up: roll 12.0 deg past 9.0: stopping"), "the roll watch");
    CHECK(r.log.has("trick rear_up: landing: from"));
  }
  {  // a tilted start (his left side 10 deg down): the roll watch stops it at once, the straight line to SIT
    Rig r;
    r.body.roll = 10 * 16;
    r.run_ms(40);
    r.key_done("A1");
    r.run_ms(300);
    until_free(r);
    CHECKF(r.log.has("trick rear_up: roll 10.0 deg past 9.0: stopping") && r.stopped() && stopped_to_sit(r, stop),
           "the roll watch at the start");
  }
  {  // pushed: his nose 6 deg further down all along than the model has it (a hand on his back, a soft
     // floor): inside the band, the whole move plays
    Rig r;
    r.key_done("A1");
    uint32_t ticks = 0;
    tricks::total_ticks(*r.player.trick(), tricks::kSpeedUnity, &ticks);
    follow_path(r, (int)(ticks * 20) + 1500, 0, nullptr, (int16_t)(6 * 16));
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kDone, "reason %u", (unsigned)r.player.result().reason);
  }
  {  // pushed harder, 12 deg: off the path once it is watched ("up"), the planned way down
    Rig r;
    r.key_done("A1");
    follow_path(r, 6000, 0, nullptr, (int16_t)(12 * 16));
    CHECKF(r.log.has("trick rear_up: off the path in ") && r.log.has(" the planned way down"), "pushed 12");
  }
  {  // the hind legs give way at the top (boots 20 and 21: the nose sank 18 deg/s): off the path, he lands
     // the planned way
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_rise = 20;
    for (int f = 0; f < 4; f++) to_rise += t->frames[f].dur + (f < 3 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_rise * 20));
    for (int ms = 0; ms < 1200 && !r.log.has("off the path"); ms += 20) {
      r.body.pitch = (int16_t)(r.body.pitch + 18 * 16 / 50);  // the nose sinking 18 deg/s
      r.run_ms(20);
    }
    CHECKF(r.log.has("trick rear_up: off the path in ") && r.log.has("trick rear_up: landing: from ") &&
               r.log.has(" the planned way down"), "slump");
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
        std::strcmp(r.remote.last(), "speed 1.1x (walk 63.8 mm/s forward)") == 0);  // the walk's levels
}

}  // namespace

int main() {
  test_key_table(false);
  test_key_table(true);
  set_rear_up_key(2);  // anything but 1: off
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
