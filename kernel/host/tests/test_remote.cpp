// The IR remote: the key table and map, and
// RemoteControl on the real link, walker and trick player over a scripted
// body: the posture keys (B6, A7, C5), the gait keys (A4, B4, C4), the turn
// keys (A6, C6: in place from standing, steering while walking, through
// neutral), out of a turn straight on (B7, B5), the speed keys (B7, B5) by the
// driving rules (never through zero; from standing B7 forward and B5
// backward; the steer back to neutral), the freeze (C7), the behaviour key (A5) on a fake runner, C5
// twice (the calibration posture, then the self-measurement on a fake
// routine) and the rear-up key (A1: start, the toggle, the slow stop, the
// battery guard).
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include "link/serial_link.h"
#include "engine_access.h"
#include "engine/walker.h"
#include "remote/client.h"
#include "remote/remote.h"
#include "engine/work.h"
#include "state/kilo.h"
#include "tests/body_rig.h"
#include "tests/check.h"
#include "tests/moves.h"
#include "tests/records.h"
#include "tricks/player.h"

using namespace kilo;
using namespace kilo::remote;

static const kilo::state::Body kBody{kilo::power::MoveTable{nullptr, 0, 7400}};  // Kilo's body: the (frozen) model as built

namespace {

uint8_t cmd_of(const char* grid) {
  for (const Key& k : kKeyTable)
    if (std::strcmp(k.grid, grid) == 0) return k.command;
  return 0;
}


void test_key_table() {
  std::set<int> cmds;
  std::set<std::string> grids;
  for (int i = 0; i < kKeys; i++) {
    const Key& k = kKeyTable[i];
    cmds.insert(k.command);
    grids.insert(k.grid);
    // row by row from the top: A7 B7 C7, A6 ...
    char want[3] = {(char)('A' + i % 3), (char)('0' + 7 - i / 3), 0};
    CHECKF(std::strcmp(k.grid, want) == 0, "%s at %d", k.grid, i);
    // A1: the engine's rear-up (engine/rear.h)
    const bool is_a1 = std::strcmp(k.grid, "A1") == 0;
    CHECK(action_for(k.command) == &k && action_for((uint16_t)(k.command | kRepeat)) == nullptr);
    if (is_a1)
      CHECK(k.kind == Kind::Trick && std::strcmp(k.label, "rear up") == 0 && std::strcmp(k.name, "rear_up") == 0);
    if (k.kind == Kind::Posture) CHECKF(posture_code(k.name) >= 0, "posture %s", k.name);
    if (k.kind == Kind::Gait) CHECKF(engine::find_gait(k.name) != nullptr, "gait %s", k.name);
    // every trick key is the engine's: the rear-up (A1), or one of the original's (rows 2 and 3,
    // engine/skill.h), none from the library
    if (k.kind == Kind::Trick)
      CHECKF((is_a1 ? std::strcmp(k.name, "rear_up") == 0 : engine::find_skill(k.name) >= 0) &&
                 on_a_key(k.name),
             "trick %s", k.name);
    CHECKF((k.grid[1] == '2' || k.grid[1] == '3') == (k.kind == Kind::Trick && !is_a1), "%s", k.grid);
    // only C1 does nothing
    CHECKF((std::strcmp(k.grid, "C1") == 0) == (k.kind == Kind::Ignore), "%s", k.grid);
  }
  CHECK(cmds.size() == 21 && grids.size() == 21);
  CHECK(action_for(0x45) == nullptr);
  // the key map by grid (keys.h)
  struct {
    const char* grid;
    Kind kind;
    const char* name;
  } want[] = {{"A7", Kind::Posture, "rest"},  {"B7", Kind::Speed, "faster"},  {"C7", Kind::Freeze, ""},
              {"A6", Kind::Turn, "left"},     {"B6", Kind::Posture, "stand"}, {"C6", Kind::Turn, "right"},
              {"A5", Kind::Behaviour, ""},    {"B5", Kind::Speed, "slower"},  {"C5", Kind::Posture, "calib"},
              {"A4", Kind::Gait, "trot"},     {"B4", Kind::Gait, "crawl"},    {"C4", Kind::Gait, "walk"},
              {"A1", Kind::Trick, "rear_up"},
              // rows 3 and 2: the original's tricks; push_up and boxing, asked
              // for B3 and C2, the model tips, so the two safest others are there
              {"A3", Kind::Trick, "hi"},      {"B3", Kind::Trick, "table"},   {"C3", Kind::Trick, "handshake"},
              {"A2", Kind::Trick, "scratch"}, {"B2", Kind::Trick, "kick"},    {"C2", Kind::Trick, "come_here"},
              {"B1", Kind::Righting, "righting"}};  // the get-up by hand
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
  CHECKF(std::strcmp(d, "A1 (0x42, rear up)") == 0, "%s", d);
  describe(0x10, d, sizeof d);
  CHECKF(std::strcmp(d, "A2 (0x10, scratch)") == 0, "%s", d);
  describe(0x38, d, sizeof d);
  CHECKF(std::strcmp(d, "B2 (0x38, kick)") == 0, "%s", d);
}

// The Mind's self-measurement as the remote sees it: refuses until the body has been in STAND for
// `ready_after` passes of start() (as the routine refuses while he settles), then runs until stopped.
struct FakeMeasure : MeasureHook {
  request::Requests* req = nullptr;
  uint32_t grant = 0;
  bool on = false;
  int asks = 0, ready_after = 3, stops = 0;
  const char* refusal = "not level and still";
  const char* start() override {
    if (++asks < ready_after) return refusal;
    grant = req->ask(request::Request::measuring(request::Asker::Measure)).id;
    on = true;
    return nullptr;
  }
  void stop(const char* why) override {
    on = false;
    req->release(grant, KILO_KEY_REASON_STOPPED, why);
    stops++;
  }
};

// The Mind's runner as the remote sees it.
struct FakeRunner : BehaviourHook {
  request::Requests* req = nullptr;
  bool on = false, refuse_trick = false;
  int starts = 0, stops = 0, tricks = 0;
  bool start(request::Asker, const char** what) override {
    *what = nullptr;
    on = true;
    req->mode(KILO_ACTIVITY_BEHAVIOUR, true);
    starts++;
    return true;
  }
  void stop() override {
    on = false;
    req->mode(KILO_ACTIVITY_BEHAVIOUR, false);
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

// The Mind's postures as the remote sees them: he is in each at once, and that is where he stays.
struct FakePostures : PostureHook {
  request::Requests* req = nullptr;
  uint8_t at = 0;
  request::Answer posture(request::Asker who, const char* name, int8_t, const char*) override {
    const uint8_t code = (uint8_t)posture_code(name);
    request::Answer a = req->ask(request::Request::goal(who, code, request::Check::Held));
    if (a.accepted) at = code <= KILO_POSTURE_STAND ? code : (uint8_t)0;
    return a;
  }
  uint8_t where() override { return at; }
};

struct Rig : LinkListener {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  state::Sensed sensed{kBody, kBody.numbers};
  WatchRig watch{body.clock, kBody};
  engine::Walker walker{link, body.clock, log, kBody, sensed, watch.runner, watch};
  tricks::TrickPlayer player{link, body.clock, log, kBody, sensed.still, watch};
  RequestRig asks{link, walker, player, watch, log};
  state::Want& want = asks.want;
  const state::Owner& owner = asks.owner;
  request::Requests& req = asks.req;
  RemoteControl remote{link, req, body.clock, log};
  FakeRunner runner;
  FakeMeasure measure;
  FakePostures postures;
  EventTap tap;
  const Records& recs = tap.recs;

  explicit Rig(uint8_t mode = KILO_MODE_IDLE) {
    body.mode = mode;
    body.follow_model = false;  // these tests script the attitude themselves
    link.set_listener(this);
    runner.req = measure.req = postures.req = &req;
    remote.set_posture_hook(&postures);
    remote.set_want(&want);
    remote.set_behaviour(&runner);
    remote.set_measure(&measure);
    remote.set_events(&tap);
    req.set_events(&tap);
    link.connect();
    run_ms(80);
    body.sent.clear();
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    asks.heard(link);
    sensed.still.on_telemetry(link.state().telemetry_at_us, t);
    walker.on_telemetry(t);
    player.on_telemetry(t);
  }
  void on_event(const kilo_event_t& e) override {
    walker.on_event(e);
    player.on_event(e);
  }
  // A trick playing (the behaviour runner's, say): its keys going out.
  void playing(const char* name = "sniff") {
    req.ask(request::Request::play(request::Asker::Behaviour, test::skill(name)));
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
    req.board(link.connected());
    walker.poll();
    player.poll();
    req.poll();
    req.maker().poll();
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

// The rear-up stopped where it has no landing: its last key, STAND's joints, at least its stop's ticks on
// from the stop, just asked (tricks/player.h stop_stream).
bool stopped_to_stand(Rig& r, uint8_t stop) {
  uint8_t from = 0, to = 0;
  const std::vector<Sent> k = r.body.of(KILO_MSG_POSE);
  engine::Joints end;
  if (r.player.landing(&from, &to) || k.empty() || !engine::posture_joints(KILO_POSTURE_STAND, &end)) return false;
  kilo_pose_t last;
  std::memcpy(&last, k.back().payload.data(), sizeof last);
  return last.leg[0] == (int16_t)(end.a[3] * 16) && last.leg[1] == (int16_t)(end.a[7] * 16) &&
         (int16_t)(last.tick - r.body.tick) >= (int)stop - (int)KILO_POSE_LOOKAHEAD_TICKS;
}
// Stopped on the planned way down.
bool landed(Rig& r) {
  uint8_t from = 0, to = 0;
  return r.player.landing(&from, &to);
}
void until_free(Rig& r, uint32_t ms = 4000) {
  for (uint32_t t = 0; t < ms && r.player.busy(); t += 4) r.pass();
}

// The key does it, and he walks so: the gait, the direction, the speed asked (mm/s), the steer's level (+ left).
#define WALKS(r, grid, gait_name, way, mm_s, steer_level)                                          \
  do {                                                                                             \
    r.key(grid);                                                                                   \
    const engine::WalkGoal& g = r.walker.goal();                                                   \
    CHECKF(r.recs.last(grid, KILO_KEY_OUTCOME_DONE) && r.walker.active() &&                        \
               std::strcmp(g.gait->name, gait_name) == 0 && g.direction == engine::Direction::way && \
               std::fabs((double)g.speed_mm_s - mm_s) < 0.1 && r.remote.steer() == steer_level &&  \
               g.steer == (planner::real)r.remote.steer_value(),                                   \
           "%s: %s %s %.1f mm/s, steer %d", grid, engine::direction_name(g.direction), g.gait->name, \
           (double)g.speed_mm_s, r.remote.steer());                                                \
  } while (0)
#define LAST_IS(r, grid, want)                                                            \
  do {                                                                                    \
    const char* got_ = (r).key(grid);                                                     \
    CHECKF(std::strcmp(got_, want) == 0, "%s: got \"%s\", want \"%s\"", grid, got_, want); \
  } while (0)

void test_posture_keys() {
  {
    Rig r;
    CHECK(std::strcmp(r.key("B6"), "posture stand") == 0 && r.posture_goal() == KILO_POSTURE_STAND);
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && r.recs.done("B6"));
    CHECK(std::strcmp(r.key("A7"), "posture rest") == 0 && r.posture_goal() == KILO_POSTURE_REST);
    CHECK(r.recs.done("A7"));
    // C5: the body's calibration posture
    CHECK(std::strcmp(r.key("C5"), "posture calib (C5 again: measure himself)") == 0 && r.posture_goal() == KILO_POSTURE_CALIB);
    CHECK(r.recs.done("C5"));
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
    CHECK(r.recs.last("C5", KILO_KEY_OUTCOME_REPLACED));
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
  WALKS(r, "C4", "walk", Forward, 58.0, 0);
  r.run_ms(800);
  CHECK(r.walker.active() && r.dir() == engine::Direction::Forward && r.remote.level() == 4);
  CHECK(std::strcmp(r.walker.solver().gait().name, "walk") == 0);
  CHECK(r.recs.last("C4", KILO_KEY_OUTCOME_DONE));
  // the same gait again: nothing (no restart, the speed kept)
  size_t feet = r.body.count(KILO_MSG_POSE);
  WALKS(r, "C4", "walk", Forward, 58.0, 0);
  CHECK(r.walker.active() && r.body.count(KILO_MSG_POSE) > feet);
  // the walk's top is +5 (1.1x): B7 there changes nothing
  WALKS(r, "B7", "walk", Forward, 63.8, 0);
  WALKS(r, "B7", "walk", Forward, 63.8, 0);
  // another gait while walking: changed, the level the nearest in factor: the walk's 1.1x into the
  // trot's 1x (+3); the trot's 1.25x (+4) into the crawl's 1.15x (+5)
  WALKS(r, "A4", "trot", Forward, 144.0, 0);
  CHECK(r.remote.level() == 3);
  r.key("B7");  // +4
  CHECK(r.remote.level() == 4 && std::strcmp(r.remote.pattern(), "trot") == 0);
  WALKS(r, "B4", "crawl", Forward, 25.6, 0);
  CHECK(r.remote.level() == 5);
  // steering, then a gait key (another, or the one in use): the steer back to neutral
  r.key("A6");
  CHECK(r.remote.steer() == 1);
  WALKS(r, "C4", "walk", Forward, 63.8, 0);  // the crawl's 1.15x: the walk's 1.1x
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  r.key("C6");
  WALKS(r, "C4", "walk", Forward, 63.8, 0);
  CHECK(r.remote.steer() == 0 && r.remote.level() == 5 && r.walker.goal().steer == 0);
  WALKS(r, "C4", "walk", Forward, 63.8, 0);
  // backward (B6, then B5): the gait keys keep him going backward
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
  CHECK(r.remote.level() == 4 && r.remote.heading() == Heading::Straight);  // every stop puts the level back
  WALKS(r, "B5", "walk", Back, 23.2, 0);
  for (int i = 0; i < 4; i++) r.key("B5");
  CHECK(r.remote.level() == -5);
  WALKS(r, "A4", "trot", Back, 144.0, 0);  // the trot's backward cap: -3 (1x)
  CHECK(r.remote.level() == -3 && r.walker.goal().direction == engine::Direction::Back);
  WALKS(r, "C4", "walk", Back, 58.0, 0);  // 1x: the walk's -4
  CHECK(r.remote.level() == -4 && r.walker.goal().direction == engine::Direction::Back);
  r.key("A6");
  WALKS(r, "C4", "walk", Back, 58.0, 0);  // the gait in use: the steer back to neutral, still backward
  CHECK(r.remote.steer() == 0 && r.walker.goal().direction == engine::Direction::Back);
  r.run_ms(2000);  // the solver takes the gait change at its own moment: backward all along
  CHECK(r.dir() == engine::Direction::Back && std::strcmp(r.walker.solver().gait().name, "walk") == 0);
  WALKS(r, "C4", "walk", Back, 58.0, 0);
  // every stop puts the level back: B6, then a gait key starts at 1x
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
  WALKS(r, "A4", "trot", Forward, 144.0, 0);
  r.run_ms(800);
  CHECK(r.walker.active() && std::fabs(r.speed() - 144.0) < 0.05);
  // a walk that ended by itself (the body left GAIT): the next gait key starts again at 1x
  r.key("B7");
  r.walker.abort();
  WALKS(r, "A4", "trot", Forward, 144.0, 0);
  CHECK(r.remote.level() == 3);
}

// The driving rules for B7 and B5: never through zero; from a still posture B7
// forward and B5 backward at the slowest level, in the gait last used (the walk if none yet); a press
// at a clamp is no error.
void test_speed_ladder() {
  {  // forward
    Rig r;
    // not walking, no gait used yet: B7 starts the walk forward at the slowest level
    WALKS(r, "B7", "walk", Forward, 23.2, 0);
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Forward && r.remote.level() == 1);
    CHECK(std::strcmp(r.walker.solver().gait().name, "walk") == 0 && std::fabs(r.speed() - 23.2) < 0.05);
    CHECK(r.recs.last("B7", KILO_KEY_OUTCOME_DONE));
    // B5 at the slowest forward: stays there, walking forward, not an error (five B5 took a
    // forward walk down through zero to walking backward)
    const uint32_t failures = r.remote.failures();
    for (int i = 0; i < 5; i++) {
      WALKS(r, "B5", "walk", Forward, 23.2, 0);
      CHECK(!r.remote.last_failed() && r.remote.level() == 1 && r.walker.active() && !r.walker.solver().stopping());
      CHECK(r.dir() == engine::Direction::Forward);
    }
    CHECK(r.remote.failures() == failures);
    CHECK(r.recs.last("B5", KILO_KEY_OUTCOME_DONE));
    // up to the top, clamped there
    WALKS(r, "B7", "walk", Forward, 34.8, 0);
    WALKS(r, "B7", "walk", Forward, 46.4, 0);
    WALKS(r, "B7", "walk", Forward, 58.0, 0);
    WALKS(r, "B7", "walk", Forward, 63.8, 0);
    WALKS(r, "B7", "walk", Forward, 63.8, 0);
    CHECK(r.remote.level() == 5 && !r.remote.last_failed() && r.remote.failures() == failures);
    // and down again, never below +1
    for (int i = 0; i < 4; i++) r.key("B5");
    WALKS(r, "B5", "walk", Forward, 23.2, 0);
    CHECK(r.remote.level() == 1 && r.dir() == engine::Direction::Forward && r.walker.active());
  }
  {  // backward
    Rig r;
    // not walking: B5 starts walking backward at the slowest level
    WALKS(r, "B5", "walk", Back, 23.2, 0);
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Back && r.remote.level() == -1);
    // B7 at the slowest backward: stays there, never forward
    for (int i = 0; i < 3; i++) {
      WALKS(r, "B7", "walk", Back, 23.2, 0);
      CHECK(!r.remote.last_failed() && r.remote.level() == -1 && r.dir() == engine::Direction::Back);
    }
    // B5 faster backward, to the walk's top
    WALKS(r, "B5", "walk", Back, 34.8, 0);
    WALKS(r, "B5", "walk", Back, 46.4, 0);
    WALKS(r, "B5", "walk", Back, 58.0, 0);
    WALKS(r, "B5", "walk", Back, 63.8, 0);
    WALKS(r, "B5", "walk", Back, 63.8, 0);
    CHECK(r.remote.level() == -5 && !r.remote.last_failed());
    // B7 slower backward
    WALKS(r, "B7", "walk", Back, 58.0, 0);
    CHECK(r.remote.level() == -4 && r.dir() == engine::Direction::Back);
  }
  {  // the gait last used; the trot backward capped at -3; direction only through a stop
    Rig r;
    r.key("A4", 800);
    CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
    WALKS(r, "B5", "trot", Back, 57.6, 0);
    WALKS(r, "B5", "trot", Back, 100.8, 0);
    WALKS(r, "B5", "trot", Back, 144.0, 0);
    WALKS(r, "B5", "trot", Back, 144.0, 0);
    CHECK(r.remote.level() == -3 && std::fabs(r.speed() - 144.0) < 0.05);
    CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && !r.walker.active());
    WALKS(r, "B7", "trot", Forward, 57.6, 0);
    CHECK(r.remote.level() == 1 && r.dir() == engine::Direction::Forward);
    for (int i = 0; i < 3; i++) r.key("B7");
    WALKS(r, "B7", "trot", Forward, 201.6, 0);
    WALKS(r, "B7", "trot", Forward, 201.6, 0);
    r.run_ms(2500);  // the long swing built up a tick a step
    CHECK(r.walker.solver().swing_ticks() == 11);
    WALKS(r, "B5", "trot", Forward, 180.0, 0);
    WALKS(r, "B5", "trot", Forward, 144.0, 0);
    CHECK(r.recs.last("B5", KILO_KEY_OUTCOME_DONE));
  }
  {  // from another still posture (lying in REST) and from a trick playing: a walk starts as a gait key's
    Rig r;
    r.key("A7");
    CHECK(r.posture_goal() == KILO_POSTURE_REST);
    WALKS(r, "B7", "walk", Forward, 23.2, 0);
    r.run_ms(800);
    CHECK(r.walker.active() && r.dir() == engine::Direction::Forward);
    Rig t;
    t.playing("sniff");
    t.key("B5", 2000);
    CHECK(t.stopped() && t.walker.active() && t.dir() == engine::Direction::Back && t.remote.level() == -1);
  }
}

void test_turn_keys() {
  Rig r;
  // from standing: the turn in place in the gait last used (the walk if none yet) at 1x
  WALKS(r, "A6", "walk", Left, 58.0, 0);
  r.run_ms(800);
  CHECK(r.walker.active() && r.dir() == engine::Direction::Left);
  WALKS(r, "A6", "walk", Left, 58.0, 0);
  WALKS(r, "C6", "walk", Right, 58.0, 0);  // turning in place: the other key turns the other way
  CHECK(r.dir() == engine::Direction::Right);
  // B7 while turning: straight forward at the slowest level at once, the walk going on (no planned stop)
  WALKS(r, "B7", "walk", Forward, 23.2, 0);
  CHECK(r.walker.active() && !r.walker.solver().stopping() && r.dir() == engine::Direction::Forward);
  CHECK(r.remote.level() == 1 && r.remote.heading() == Heading::Straight);
  CHECK(r.recs.last("B7", KILO_KEY_OUTCOME_DONE));
  WALKS(r, "B7", "walk", Forward, 34.8, 0);  // then the ladder as ever
  // B5 while turning: straight backward at the slowest level
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("A4", 800);
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C6", 800);
  WALKS(r, "B5", "trot", Back, 57.6, 0);
  CHECK(r.remote.level() == -1 && r.dir() == engine::Direction::Back && r.walker.active());
  // the gait in use during a turn: straight forward; another gait: the turn goes on in it
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C6", 800);
  WALKS(r, "C4", "walk", Right, 58.0, 0);
  WALKS(r, "C4", "walk", Forward, 58.0, 0);
  CHECK(r.remote.heading() == Heading::Straight && r.dir() == engine::Direction::Forward);
}

// A6 / C6 while walking: one step each press, through neutral and out the other side, clamped at the
// limits; B7 and B5 set it back to neutral (also at a speed clamp).
void test_steering() {
  Rig r;
  r.key("A4", 800);
  CHECK(r.walker.active());
  // A6 while walking forward: steer a level more to the left, without stopping (kSteerLevels)
  WALKS(r, "A6", "trot", Forward, 144.0, 1);
  CHECK(r.dir() == engine::Direction::Forward && std::fabs(r.walker.solver().steer() - 0.25) < 1e-6);
  CHECK(r.walker.goal().steer == (planner::real)0.25 && !r.walker.solver().stopping());
  WALKS(r, "A6", "trot", Forward, 144.0, 2);
  WALKS(r, "A6", "trot", Forward, 144.0, 3);
  WALKS(r, "A6", "trot", Forward, 144.0, 3);
  CHECK(r.remote.steer() == 3 && std::fabs(r.walker.solver().steer() - 1.0) < 1e-6 && !r.remote.last_failed());
  r.run_ms(2000);  // the inner (left) side steps in place, the outer at the 8-tick swing's longest: 37.5 mm
  const planner::real* s = r.walker.solver().strides();
  CHECKF(std::fabs(s[0]) < 1e-4 && std::fabs(s[1] - 37.5) < 1e-3, "%g %g", (double)s[0], (double)s[1]);
  CHECK(r.recs.last("A6", KILO_KEY_OUTCOME_DONE));
  // C6 back through neutral and out to the right, clamped there
  WALKS(r, "C6", "trot", Forward, 144.0, 2);
  WALKS(r, "C6", "trot", Forward, 144.0, 1);
  WALKS(r, "C6", "trot", Forward, 144.0, 0);
  CHECK(r.walker.solver().steer() == 0);
  WALKS(r, "C6", "trot", Forward, 144.0, -1);
  WALKS(r, "C6", "trot", Forward, 144.0, -2);
  WALKS(r, "C6", "trot", Forward, 144.0, -3);
  WALKS(r, "C6", "trot", Forward, 144.0, -3);
  CHECK(r.remote.steer() == -3);
  // B7: one level faster and the steer back to neutral
  WALKS(r, "B7", "trot", Forward, 180.0, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // B5: the same
  r.key("A6");
  CHECK(r.remote.steer() == 1);
  WALKS(r, "B5", "trot", Forward, 144.0, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // at a speed clamp the steer still goes back to neutral (the walk restarted with it, the level kept)
  r.key("B5");
  r.key("B5");
  r.key("C6");
  r.key("C6");
  CHECK(r.remote.level() == 1 && r.remote.steer() == -2 && r.walker.goal().steer < 0);
  WALKS(r, "B5", "trot", Forward, 57.6, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0 && r.remote.level() == 1 && !r.remote.last_failed());
  // backward: A6 / C6 steer the same way; B7 (slower backward, at its clamp here) straightens it
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0 && r.remote.steer() == 0);  // a stop forgets it
  r.key("B5", 800);
  WALKS(r, "C6", "trot", Back, 57.6, -1);
  WALKS(r, "C6", "trot", Back, 57.6, -2);
  CHECK(std::fabs(r.walker.solver().steer() + 0.5) < 1e-6);
  WALKS(r, "B7", "trot", Back, 57.6, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0 && r.dir() == engine::Direction::Back);
  r.key("A6");
  WALKS(r, "B5", "trot", Back, 100.8, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  // a walk B7 starts from standing starts straight
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  WALKS(r, "B7", "trot", Forward, 57.6, 0);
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
  WALKS(r, "B7", "trot", Forward, 180.0, 0);
  CHECK(r.remote.steer() == 0 && r.walker.goal().steer == 0);
  WALKS(r, "A6", "trot", Forward, 180.0, 1);
  WALKS(r, "A6", "trot", Forward, 180.0, 1);
  CHECK(!r.remote.last_failed());
  WALKS(r, "B7", "trot", Forward, 201.6, 0);
  r.run_ms(3000);
  CHECK(r.walker.solver().swing_ticks() == 11);
  for (int i = 0; i < 2; i++) r.key("B5");
  CHECK(r.remote.level() == 3);
  WALKS(r, "A6", "trot", Forward, 144.0, 1);
  WALKS(r, "A6", "trot", Forward, 144.0, 2);
  // from the walk at its top (+5) steering hard, into the trot: the steer back to neutral with the change
  CHECK(std::strcmp(r.key_done("B6"), "posture stand") == 0);
  r.key("C4", 800);
  r.key("B7");
  for (int i = 0; i < 3; i++) r.key("C6");
  CHECK(r.remote.level() == 5 && r.remote.steer() == -3);
  WALKS(r, "A4", "trot", Forward, 144.0, 0);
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
    CHECK(r.recs.last("C5", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_FROZEN));
    CHECK(std::strcmp(r.key_done("B6"), "unfrozen, posture stand") == 0 && !r.remote.frozen());
    CHECK(r.posture_goal() == KILO_POSTURE_STAND);
    WALKS(r, "A4", "trot", Forward, 144.0, 0);  // and the keys act again, from 1x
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
  {  // ahead of a stop under way: the newest key (A7 replaced B6) is cancelled, the wish cleared
    Rig r;
    r.key("A4", 800);
    r.key("B6", 40);
    r.key("A7", 8);
    CHECK(r.remote.busy() && r.walker.active());
    LAST_IS(r, "C7", "frozen (walk: the quick stop): only B6 or A7 act now");
    CHECK(!r.remote.busy() && r.walker.solver().halting());
    r.run_ms(2000);
    CHECK(!r.walker.active() && r.posture_goal() == -1);
    CHECK(r.recs.last("B6", KILO_KEY_OUTCOME_REPLACED) && r.recs.last("A7", KILO_KEY_OUTCOME_CANCELLED));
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
  // while the trick is under way: Owner::asked_trick())
  const char* got = r.key_done("B3");
  CHECKF(std::strncmp(got, "table started", 13) == 0 && r.runner.on && r.runner.stops == 0, "%s", got);
  CHECK(r.owner.asked_trick());
  until_free(r, 12000);
  CHECK(!r.owner.asked_trick() && r.runner.on);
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
  CHECK(r.recs.last("A5", KILO_KEY_OUTCOME_DONE));
}



// The rear-up plays as the model predicts: every pass the fake body's pitch is set to where the path the watch
// compares him with (the move's, then the landing's) is then, plus `nose_down_a16`, its roll to `roll_a16`.
void follow_path(Rig& r, int ms, int16_t roll_a16 = 0, int16_t nose_down_a16 = 0) {
  for (int i = 0; i < ms; i += 4) {  // a pass is 4 ms
    if (r.player.playing() && r.watch.path().n > 0 && r.player.played_at_us() != 0) {
      uint64_t now = r.body.clock.now_us() - watch::servo_dead_us(kBody), from = r.player.played_at_us();
      planner::real v = 0;
      uint8_t seg = 0;
      const int16_t level[2] = {0, 0};
      const int16_t* start = r.watch.expected().any ? r.watch.expected().start : level;
      if (watch::path_at(r.watch.path(), start, (uint32_t)(now > from ? now - from : 0), watch::kPitch, &v, &seg))
        r.body.pitch = (int16_t)(planner::round_i(v) + nose_down_a16);
      r.body.roll = roll_a16;
    }
    r.pass();
  }
}

void test_rear_up_key() {
  const uint8_t stop = (uint8_t)engine::kRearStopTicks;
  {
    Rig r;
    const char* d = r.key_done("A1");
    CHECKF(std::strncmp(d, "rear_up started: up to ", 23) == 0, "%s", d);
    // the player's first keys, once the model's prediction of the move is made (a slice a pass)
    for (int i = 0; i < 200 && r.body.count(KILO_MSG_POSE) == 0; i++) r.run_ms(4);
    CHECK(r.body.count(KILO_MSG_POSE) >= 1 && r.player.busy() && r.player.trick()->track_a16 != nullptr);
    CHECK(r.recs.last("A1", KILO_KEY_OUTCOME_DONE));
    r.run_ms(40);
    // pressed again while it plays: one press is one action, the rear-up goes on (a
    // second press queued while the trick was made stopped it the moment it started)
    LAST_IS(r, "A1", "rear_up is playing already (B6 or C7 stop it)");
    CHECK(r.player.busy() && !r.remote.last_failed());
    // C7 (in the look still): down, the straight line to STAND over its stop_ticks
    r.key("C7", 40);
    CHECK(stopped_to_stand(r, stop));
    until_free(r);
    CHECK(r.stopped() && r.posture_ticks(KILO_POSTURE_STAND) != 0xFF);
  }
  {  // B6 while it plays: the end posture (STAND) over the stop's ticks, the transition waited for, then STAND
    Rig r;
    r.key("A1");
    for (int i = 0; i < 200 && !r.player.playing(); i++) r.pass();
    r.run_ms(40);
    r.key("B6", 40);
    CHECK(stopped_to_stand(r, stop) && r.remote.busy());
    r.run_ms(stop * 20 - 200);
    CHECK(r.remote.busy());
    r.run_ms(800);
    CHECK(!r.remote.busy() && r.posture_goal() == KILO_POSTURE_STAND && std::strcmp(r.remote.last(), "posture stand") == 0);
  }
  {  // C7 while it plays: stopped the same way (it comes down), frozen; A1 does not unfreeze
    Rig r;
    r.key("A1");
    for (int i = 0; i < 200 && !r.player.playing(); i++) r.pass();
    r.run_ms(40);
    LAST_IS(r, "C7", "frozen (trick stopped): only B6 or A7 act now");
    CHECK(stopped_to_stand(r, stop));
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
  {  // USB power: refused, nothing moves, and not a battery refusal (the battery of every named move is the
     // maker's judge's, Requests::battery_allows: test_mind.cpp test_battery_judges_every_asker)
    Rig r;
    r.body.batt_mv = 0;
    r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
    r.run_ms(40);
    r.body.sent.clear();
    LAST_IS(r, "A1", "rear_up refused: on USB power (no battery)");
    CHECK(r.remote.battery_refusals() == 0 && r.remote.failures() == 1);
    CHECK(r.body.count(KILO_MSG_POSE) == 0);
  }
  {  // a body that stays level: it goes on into the rise, and there, its front feet still down where the frames after it
     // have them up (watch/stages.h NOT_UP), it goes down the planned way
    Rig r;
    r.key_done("A1");
    uint32_t ticks = 0;
    tricks::total_ticks(*r.player.trick(), tricks::kSpeedUnity, &ticks);
    uint8_t from = 0, to = 0;
    for (int i = 0; i < (int)(ticks * 5) + 375 && !r.player.landing(&from, &to); i++) r.run_ms(4);
    const char* const* names = r.player.trick()->frame_names;
    CHECKF(r.watch.judged().rule == KILO_WATCH_RULE_NOT_UP && std::strcmp(names[from], "rear") == 0 &&
               std::strcmp(names[to], engine::kRearDown) == 0,
           "rule %u from %s to %s", (unsigned)r.watch.judged().rule, names[from], names[to]);
    r.run_ms((int)(ticks * 20) + 1500);
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kStopped, "reason %u", (unsigned)r.player.result().reason);
    // the way down turns him faster than the board's balance follows
    char fast[200];
    const engine::Prediction& p = r.player.prediction();
    CHECK(tricks::too_fast(kBody, *r.player.trick(), tricks::kSpeedUnity, p.pitch, p.roll, fast, sizeof fast) > 0);
  }
  {  // a body that follows the model: the whole move, up, the hold on the stand, down, ends DONE in STAND
    Rig r;
    r.key_done("A1");
    uint32_t ticks = 0;
    tricks::total_ticks(*r.player.trick(), tricks::kSpeedUnity, &ticks);
    follow_path(r, (int)(ticks * 20) + 1500);
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kDone && r.player.result().guard == nullptr,
           "reason %u guard %s", (unsigned)r.player.result().reason,
           r.player.result().guard != nullptr ? r.player.result().guard : "-");
    CHECK(r.posture_ticks(KILO_POSTURE_STAND) != 0xFF);
    CHECK(r.player.result().predicted && r.player.result().load_kgcm > 0);  // the servo loads the model predicts
  }
  {  // up on the stand, C7: the landing, down the way he went up (not the straight line), STOPPED
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_top = 20;  // into the stand's hold
    for (int f = 0; f < 5; f++) to_top += t->frames[f].dur + (f < 4 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_top * 20));
    r.key("C7", 4);  // the stop key
    uint8_t from = 0, to = 0;  // no straight line: the planned way down
    CHECK(r.player.landing(&from, &to) && std::strcmp(t->frame_names[to], "lower") == 0);
    follow_path(r, 9000);
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kStopped, "reason %u",
           (unsigned)r.player.result().reason);
  }
  {  // a roll that grows on the stand (60 deg/s): the watch stops it before it is past the model's room that
     // way, and he lands the planned way
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_rise = 20;
    for (int f = 0; f < 5; f++) to_rise += t->frames[f].dur + (f < 4 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_rise * 20));
    uint8_t rule = KILO_WATCH_RULE_NONE, axis = watch::kPitch;
    for (int ms = 0; ms < 600 && !r.player.result().off_balance; ms += 20) {
      follow_path(r, 20, (int16_t)(ms * 60 * 16 / 1000));
      if (r.watch.judged().rule != KILO_WATCH_RULE_NONE) rule = r.watch.judged().rule, axis = r.watch.judged().axis;
    }
    CHECK(r.player.result().off_balance && landed(r));
    CHECKF(rule != KILO_WATCH_RULE_NONE && axis == watch::kRoll, "rule %d axis %d", (int)rule, (int)axis);
    CHECK(r.watch.path().move == KILO_WATCH_MOVE_LANDING);  // compared with the way down from there on
  }
  {  // a tilted start (his left side 30 deg down, past the room standing): stopped once the move is watched
     // (the crouch on), the straight line to STAND
    Rig r;
    r.body.roll = 30 * 16;
    r.run_ms(40);
    r.key_done("A1");
    for (int i = 0; i < 375 && !r.player.result().off_balance; i++) r.pass();
    CHECKF(r.player.result().off_balance && stopped_to_stand(r, stop), "the tilted start");
    until_free(r);
    CHECK(r.stopped());
  }
  {  // pushed: his nose 6 deg further down all along than the model has it (a hand on his back, a soft
     // floor): the whole move plays
    Rig r;
    r.key_done("A1");
    uint32_t ticks = 0;
    tricks::total_ticks(*r.player.trick(), tricks::kSpeedUnity, &ticks);
    follow_path(r, (int)(ticks * 20) + 1500, 0, (int16_t)(6 * 16));
    CHECKF(!r.player.busy() && r.player.result().reason == tricks::kDone, "reason %u", (unsigned)r.player.result().reason);
  }
  {  // going over backward on the stand (the nose rising 30 deg/s past the model's): stopped before he is past
     // the room behind him (the tail tip), and he lands the planned way
    Rig r;
    r.key_done("A1");
    const tricks::Trick* t = r.player.trick();
    uint32_t to_rise = 20;
    for (int f = 0; f < 5; f++) to_rise += t->frames[f].dur + (f < 4 ? t->frames[f].hold : 0);
    follow_path(r, (int)(to_rise * 20));
    for (int ms = 0; ms < 1500 && !r.player.result().off_balance; ms += 20)
      follow_path(r, 20, 0, (int16_t)(-ms * 30 * 16 / 1000));
    CHECK(r.player.result().off_balance && landed(r));
    CHECK(r.watch.worst().any && r.watch.worst().axis == watch::kPitch);
  }
}

// A speed or turn key while a walk is on its way (here a trick comes down first) changes that walk by the driving
// rules, as if he walked already: each change recorded as a walk request, the wish kept. A gait key is a new wish.
void test_a_walk_on_its_way_is_changed() {
  struct {
    std::vector<const char*> keys;
    engine::Direction way;
    double mm_s;
    int steer;
    size_t changes;
  } cases[] = {
      {{"C4", "B7"}, engine::Direction::Forward, 63.8, 0, 1},
      {{"C4", "B5"}, engine::Direction::Forward, 46.4, 0, 1},
      {{"C4", "A6", "A6"}, engine::Direction::Forward, 58.0, 2, 2},
      {{"C4", "C6", "B7"}, engine::Direction::Forward, 63.8, 0, 2},  // a speed key straightens the steer
      {{"B5", "B7"}, engine::Direction::Back, 23.2, 0, 0},           // backward at the slowest: never through zero
      {{"B7", "B7"}, engine::Direction::Forward, 34.8, 0, 1},        // the same key twice: a level faster
      {{"A6", "C6"}, engine::Direction::Right, 58.0, 0, 1},          // a turn in place turns the other way
      {{"A6", "B7"}, engine::Direction::Forward, 23.2, 0, 1},        // out of the turn, straight on
      {{"B5", "C4"}, engine::Direction::Forward, 58.0, 0, 0},        // a gait key: a new walk
  };
  for (const auto& c : cases) {
    Rig r;
    r.playing("sniff");
    const std::string name = std::string(c.keys[0]) + " " + c.keys.back();
    const size_t asks = r.recs.asks.size();
    for (const char* k : c.keys) r.key(k, 8);
    CHECKF(r.remote.busy() && !r.walker.active(), "%s: walks already", name.c_str());
    CHECKF(r.recs.asked(KILO_REQUEST_WHAT_WALK, true, -1, asks) == c.changes, "%s: %zu changes", name.c_str(),
           r.recs.asked(KILO_REQUEST_WHAT_WALK, true, -1, asks));
    for (int i = 0; i < 3000 && r.remote.busy(); i++) r.pass();
    r.run_ms(200);
    const engine::WalkGoal& g = r.walker.goal();
    CHECKF(r.walker.active() && g.direction == c.way && std::fabs((double)g.speed_mm_s - c.mm_s) < 0.1 &&
               r.remote.steer() == c.steer && g.steer == (planner::real)r.remote.steer_value(),
           "%s: %s %.1f mm/s, steer %d", name.c_str(), engine::direction_name(g.direction), (double)g.speed_mm_s,
           r.remote.steer());
    const bool gait = c.keys.back()[0] == 'C' && c.keys.back()[1] == '4';
    CHECKF(r.recs.last(c.keys[0], gait ? KILO_KEY_OUTCOME_REPLACED : KILO_KEY_OUTCOME_DONE) &&
               r.recs.last(c.keys.back(), KILO_KEY_OUTCOME_DONE),
           "%s: outcomes", name.c_str());
  }
  {  // C7 clears the walk, changed or not
    Rig r;
    r.playing("sniff");
    r.key("C4", 8);
    r.key("B7", 8);
    r.key("C7", 2000);
    CHECK(!r.walker.active() && r.remote.frozen() && r.recs.last("C4", KILO_KEY_OUTCOME_CANCELLED));
  }
}

// The newest key wins: no queue. B6's quick stop takes a moment; C4 comes meanwhile and replaces it (the walk
// after the stop), B7 then speeds that walk up.
void test_newest_key_wins() {
  Rig r;
  r.key("A4", 800);
  r.key("B6", 8);
  CHECK(r.remote.busy());
  r.key("C4", 8);
  r.key("B7", 8);
  for (int i = 0; i < 3000 && r.remote.busy(); i++) r.pass();
  CHECK(r.recs.last("B6", KILO_KEY_OUTCOME_REPLACED) && r.recs.last("C4", KILO_KEY_OUTCOME_DONE) &&
        r.recs.last("B7", KILO_KEY_OUTCOME_DONE));
  r.run_ms(3000);  // (the trot's quick stop ends, then the walk asked starts)
  CHECKF(r.remote.level() == 5 && std::fabs((double)r.walker.goal().speed_mm_s - 63.8) < 0.1, "level %d, %.1f mm/s: %s",
         r.remote.level(), (double)r.walker.goal().speed_mm_s, r.remote.last());  // C4's walk, one level faster
  CHECK(r.recs.key(nullptr, KILO_KEY_OUTCOME_DROPPED) == 0);
}

}  // namespace

int main() {
  return run_cases("remote", {
      CASE(test_key_table),
      CASE(test_posture_keys),
      CASE(test_gait_keys),
      CASE(test_speed_ladder),
      CASE(test_turn_keys),
      CASE(test_steering),
      CASE(test_trot_long_swing),
      CASE(test_freeze),
      CASE(test_behaviour_key),
      CASE(test_rear_up_key),
      CASE(test_a_walk_on_its_way_is_changed),
      CASE(test_newest_key_wins),
  });
}
