// The behaviour layer: the tree's nodes, the drives, the selector, and the runner over scripted days on a
// body that records what it is asked: what he chooses, when, and what he asks of the body.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#include "behaviour/runner.h"
#include "proto/kilo_protocol.h"
#include "tests/check.h"
#include "tests/fakes.h"

using namespace kilo;
using namespace kilo::behaviour;

namespace {

const Status RUNNING = Status::Running, SUCCESS = Status::Success, FAILURE = Status::Failure;

struct Clock {
  double t = 100.0;
  static double read(void* arg) { return static_cast<Clock*>(arg)->t; }
};

class Probe : public Node {
 public:
  explicit Probe(const char* name, Status st = Status::Running) : Node(name), result(st) {}
  Status result;
  int ticks = 0, halts = 0;
  void halt() override {
    halts++;
    Node::halt();
  }

 protected:
  Status do_tick(Context& ctx) override {
    ticks++;
    ctx.leaf(result);
    return result;
  }
};

class Flag : public Condition {
 public:
  Flag(const char* name, bool* on) : Condition(name), on_(on) {}

 protected:
  bool test(Context&) override { return *on_; }

 private:
  bool* on_;
};

class Counter : public Action {
 public:
  explicit Counter(const char* name) : Action(name) {}
  int calls = 0;

 protected:
  Status run(Context&) override {
    calls++;
    return Status::Success;
  }
};

struct Ctx {
  Clock clock;
  SeededRandom rng{1};
  Context ctx;
  Ctx() {
    ctx.clock = Clock::read;
    ctx.clock_arg = &clock;
    ctx.rng = &rng;
  }
};

bool path_is(const Context& c, std::vector<std::string> want) {
  if ((int)want.size() != c.path_n) return false;
  for (int i = 0; i < c.path_n; i++)
    if (want[i] != c.path[i]) return false;
  return true;
}

// ---- the tree ---------------------------------------------------------------------------

void test_selector_rechecks_and_preempts() {
  Ctx c;
  bool flag = false;
  Probe high("high"), low("low");
  Flag guard("flag", &flag);
  Node* gc[2] = {&guard, &high};
  Sequence guarded("guarded", gc, 2, false);
  Node* sc[2] = {&guarded, &low};
  Selector root("sel", sc, 2);
  CHECK(tick_root(root, c.ctx) == RUNNING && path_is(c.ctx, {"sel", "low"}));
  CHECK(tick_root(root, c.ctx) == RUNNING && low.ticks == 2 && high.ticks == 0);
  flag = true;
  CHECK(tick_root(root, c.ctx) == RUNNING);
  CHECK(path_is(c.ctx, {"sel", "guarded", "high"}) && low.halts == 1 && high.ticks == 1);
  flag = false;
  CHECK(tick_root(root, c.ctx) == RUNNING && path_is(c.ctx, {"sel", "low"}));
  CHECK(high.halts == 1 && guarded.index() == 0);
  flag = true;
  Probe act("act");
  Flag g2("flag", &flag);
  Node* mc[2] = {&g2, &act};
  Sequence mem("mem", mc, 2);
  CHECK(tick_root(mem, c.ctx) == RUNNING);
  flag = false;
  CHECK(tick_root(mem, c.ctx) == RUNNING && path_is(c.ctx, {"mem", "act"}));
  // all fail; the first success wins
  Probe a("a", FAILURE), b("b", FAILURE), b2("b", SUCCESS), cc("c");
  Node* f[2] = {&a, &b};
  Selector s1("s", f, 2);
  CHECK(tick_root(s1, c.ctx) == FAILURE);
  Node* f2[3] = {&a, &b2, &cc};
  Selector s2("s", f2, 3);
  CHECK(tick_root(s2, c.ctx) == SUCCESS && cc.ticks == 0 && path_is(c.ctx, {"s", "b"}));
}

void test_sequence_memory_parallel_decorators() {
  Ctx c;
  Counter once("once");
  Wait w(1.0, "Wait(1s)");
  Probe end("end", SUCCESS);
  Node* ch[3] = {&once, &w, &end};
  Sequence seq("seq", ch, 3);
  CHECK(tick_root(seq, c.ctx) == RUNNING);
  c.clock.t += 0.5;
  CHECK(tick_root(seq, c.ctx) == RUNNING && once.calls == 1 && path_is(c.ctx, {"seq", "Wait(1s)"}));
  c.clock.t += 0.5;
  CHECK(tick_root(seq, c.ctx) == SUCCESS && once.calls == 1);
  CHECK(tick_root(seq, c.ctx) == RUNNING && once.calls == 2);
  // parallel
  Probe pa("a", SUCCESS), pb("b");
  Node* pc[2] = {&pa, &pb};
  Parallel all("all", pc, 2);
  CHECK(tick_root(all, c.ctx) == RUNNING);
  CHECK(tick_root(all, c.ctx) == RUNNING && pa.ticks == 1 && pb.ticks == 2);
  pb.result = SUCCESS;
  CHECK(tick_root(all, c.ctx) == SUCCESS);
  Probe e("e"), f("f", SUCCESS);
  Node* ac[2] = {&e, &f};
  Parallel any("any", ac, 2, Parallel::Policy::Any);
  CHECK(tick_root(any, c.ctx) == SUCCESS && e.halts == 1);
  // active path: running wins over a later finished leaf
  Probe sa("a", SUCCESS), sb("b"), pc2("c", SUCCESS);
  Node* s1c[2] = {&sa, &sb};
  Sequence s1("s1", s1c, 2);
  Node* rc[2] = {&s1, &pc2};
  Parallel root("par", rc, 2);
  tick_root(root, c.ctx);
  CHECK(path_is(c.ctx, {"par", "s1", "b"}));
  // cooldown
  Probe p("p", SUCCESS);
  Cooldown cd(5.0, &p, "Cooldown(5s)");
  CHECK(tick_root(cd, c.ctx) == SUCCESS);
  c.clock.t += 4.9;
  CHECK(tick_root(cd, c.ctx) == FAILURE && p.ticks == 1);
  c.clock.t += 0.1;
  CHECK(tick_root(cd, c.ctx) == SUCCESS && p.ticks == 2);
  p.result = RUNNING;
  c.clock.t += 10;
  CHECK(tick_root(cd, c.ctx) == RUNNING && tick_root(cd, c.ctx) == RUNNING);
  p.result = FAILURE;
  CHECK(tick_root(cd, c.ctx) == FAILURE);
  p.result = SUCCESS;
  c.clock.t += 1;
  CHECK(tick_root(cd, c.ctx) == FAILURE && p.ticks == 5);
  c.clock.t += 10;
  p.result = RUNNING;
  CHECK(tick_root(cd, c.ctx) == RUNNING);
  cd.halt();
  CHECK(p.halts >= 1 && tick_root(cd, c.ctx) == FAILURE);
  // timeout
  Probe tp("p");
  Timeout to(2.0, &tp, "Timeout(2s)");
  CHECK(tick_root(to, c.ctx) == RUNNING);
  c.clock.t += 1.9;
  CHECK(tick_root(to, c.ctx) == RUNNING);
  c.clock.t += 0.1;
  CHECK(tick_root(to, c.ctx) == FAILURE && tp.halts == 1);
  CHECK(tick_root(to, c.ctx) == RUNNING);
  tp.result = SUCCESS;
  c.clock.t += 1.0;
  CHECK(tick_root(to, c.ctx) == SUCCESS);
  // inverter, force success, repeat
  Probe ok("a", SUCCESS), bad("a", FAILURE), run("a");
  Inverter i1(&ok), i2(&bad), i3(&run);
  CHECK(tick_root(i1, c.ctx) == FAILURE && tick_root(i2, c.ctx) == SUCCESS && tick_root(i3, c.ctx) == RUNNING);
  ForceSuccess fs(&bad);
  CHECK(tick_root(fs, c.ctx) == SUCCESS);
  Probe rp("p", SUCCESS);
  Repeat r(&rp, 3, "Repeat(3)");
  Status got[4];
  for (int k = 0; k < 4; k++) got[k] = tick_root(r, c.ctx);
  CHECK(got[0] == RUNNING && got[1] == RUNNING && got[2] == SUCCESS && got[3] == RUNNING);
  Repeat rf(&bad, 0, "Forever");
  CHECK(tick_root(rf, c.ctx) == FAILURE);
  // chance: seeded, about p, sticky while its child runs
  auto chance_run = [](uint64_t seed) {
    Ctx k;
    k.rng = SeededRandom(seed);
    Probe cp("p", SUCCESS);
    Chance ch(0.3, &cp, "Chance(0.3)");
    std::vector<bool> out;
    for (int n = 0; n < 2000; n++) out.push_back(tick_root(ch, k.ctx) == SUCCESS);
    return out;
  };
  std::vector<bool> a = chance_run(7);
  int hits = 0;
  for (bool x : a) hits += x;
  CHECK(a == chance_run(7) && a != chance_run(8) && hits > 500 && hits < 700);
  char g[16];
  format_g(g, sizeof g, 6.0);
  CHECK(std::strcmp(g, "6") == 0);
  format_g(g, sizeof g, 1.5);
  CHECK(std::strcmp(g, "1.5") == 0);
  format_g(g, sizeof g, 30.0);
  CHECK(std::strcmp(g, "30") == 0);
  format_g(g, sizeof g, 0.05);
  CHECK(std::strcmp(g, "0.05") == 0);
  format_g(g, sizeof g, 12.0);
  CHECK(std::strcmp(g, "12") == 0);
}

// ---- drives -----------------------------------------------------------------------------

void run_drives(Drives& d, double seconds, const DriveInputs& in, const Personality& cfg = kPersonality) {
  for (int i = 0; i < (int)(seconds / 0.1 + 0.5); i++) d.update(0.1, in, cfg);
}

void test_drives() {
  Drives d;
  d.energy = d.curiosity = d.sociability = d.arousal = 0.5;
  DriveInputs in;
  in.activity = Activity::Explore;
  run_drives(d, 10, in);
  CHECK(d.energy < 0.5 && d.curiosity < 0.5 && d.sociability > 0.5 && d.arousal < 0.5);
  Drives d2;
  d2.energy = d2.curiosity = d2.sociability = 0.5;
  d2.arousal = 0;
  in = DriveInputs();
  in.activity = Activity::Rest;
  in.social = true;
  run_drives(d2, 10, in);
  CHECK(d2.energy > 0.5 && d2.curiosity > 0.5 && d2.sociability < 0.5);
  Drives d4;
  d4.energy = 0.5;
  in = DriveInputs();
  in.activity = Activity::Rest;
  in.moving = true;
  run_drives(d4, 10, in);
  CHECK(d4.energy < 0.5);
  // energy tied to the battery
  Drives b;
  b.energy = 1.0;
  in = DriveInputs();
  in.activity = Activity::Rest;
  in.battery_mv = (uint16_t)((kPersonality.battery_weary_mv + kPersonality.battery_lively_mv) / 2);  // halfway
  b.update(0.1, in, kPersonality);
  CHECK(std::fabs(b.energy - 0.5) < 1e-9);
  in.battery_mv = (uint16_t)kPersonality.battery_weary_mv;
  b.update(0.1, in, kPersonality);
  CHECK(b.energy == 0.0);
  // arousal: spike, half-life
  Drives a;
  a.arousal = 0;
  in = DriveInputs();
  in.startle = 1.0;
  a.update(0.1, in, kPersonality);
  CHECK(std::fabs(a.arousal - 0.9) < 1e-12);
  run_drives(a, 3.0, DriveInputs());
  CHECK(std::fabs(a.arousal - 0.45) < 0.0045);
  // bounds
  Drives n;
  bool inside = true;
  const Activity acts[4] = {Activity::Rest, Activity::Explore, Activity::Social, Activity::Idle};
  for (int i = 0; i < 20000; i++) {
    in = DriveInputs();
    in.activity = acts[i / 3000 % 4];
    in.social = i % 7 == 0;
    in.startle = i % 500 == 0 ? 1.0 : 0.0;
    n.update(0.1, in, kPersonality);
    for (double v : {n.energy, n.curiosity, n.sociability, n.arousal}) inside = inside && v >= 0.0 && v <= 1.0;
  }
  CHECK(inside);
}

// ---- the selector ----------------------------------------------------------------------------

struct SelRig {
  Personality cfg = kPersonality;
  Wait waits[kBehaviours] = {{1.0, "idle_hold"}, {1.0, "explore_hold"}, {1.0, "nap_hold"}, {1.0, "greet_hold"},
                             {1.0, "startle_hold"}};
  Repeat trees[kBehaviours] = {{&waits[0], 0, "idle_tree"}, {&waits[1], 0, "explore_tree"},
                               {&waits[2], 0, "nap_tree"}, {&waits[3], 0, "greet_tree"},
                               {&waits[4], 0, "startle_tree"}};
  BehaviourEntry entries[kBehaviours];
  Ctx c;
  // sel_cfg(): idle base 0.4, explore curiosity, nap fatigue, greet face, startle arousal
  void only(BehaviourId b, Term t, double w) {
    for (Weight& x : cfg.weights[b]) x = {};
    cfg.weights[b][0] = {1, {t}, w};
  }
  SelRig(double noise, double period, double margin, double dwell) {
    only(kIdle, kBase, 0.4);
    only(kExplore, kCuriosity, 1.0);
    only(kNap, kFatigue, 1.0);
    only(kGreet, kFace, 1.0);
    only(kStartle, kArousal, 1.0);
    cfg.sel_noise = noise;
    cfg.sel_noise_period_s = period;
    cfg.sel_margin = margin;
    cfg.sel_min_dwell_s = dwell;
    const Activity act[kBehaviours] = {Activity::Idle, Activity::Explore, Activity::Rest, Activity::Social,
                                       Activity::Active};
    for (int i = 0; i < kBehaviours; i++) entries[i] = {behaviour_name((uint8_t)i), &trees[i], act[i], 0.0};
  }
};

void test_selector() {
  {  // test_selector_no_flicker_under_noise
    SelRig r(0.04, 0.5, 0.1, 1.0);
    UtilitySelector sel(r.entries, nullptr, 0, r.cfg);
    r.c.ctx.drives = Drives();
    r.c.ctx.drives.energy = 1.0;
    r.c.ctx.drives.curiosity = 0.4;
    r.c.ctx.drives.sociability = 0.0;
    r.c.ctx.drives.arousal = 0.0;
    bool only = true;
    for (int i = 0; i < 6000; i++) {
      tick_root(sel, r.c.ctx);
      only = only && (sel.last().chosen == kIdle || sel.last().chosen == kExplore);
      r.c.clock.t += 0.1;
    }
    CHECK(sel.switches() == 1 && only);
    SelRig r0(0.04, 0.5, 0.0, 0.0);
    UtilitySelector sel0(r0.entries, nullptr, 0, r0.cfg);
    r0.c.ctx.drives = Drives();
    r0.c.ctx.drives.energy = 1.0;
    r0.c.ctx.drives.curiosity = 0.4;
    for (int i = 0; i < 6000; i++) {
      tick_root(sel0, r0.c.ctx);
      r0.c.clock.t += 0.1;
    }
    CHECKF(sel0.switches() > 50, "%u switches", sel0.switches());
  }
  {  // test_selector_switches_past_margin_after_dwell
    SelRig r(0.0, 8.0, 0.1, 5.0);
    r.cfg.urgent = 1u << kStartle;
    UtilitySelector sel(r.entries, nullptr, 0, r.cfg);
    Drives& d = r.c.ctx.drives;
    d = Drives();
    d.energy = 1.0;
    d.curiosity = 0.0;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle && r.c.ctx.path_n >= 3 && std::strcmp(r.c.ctx.path[2], "idle_tree") == 0);
    r.c.clock.t += 10;
    d.curiosity = 0.49;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle && std::strcmp(sel.last().reason, "margin") == 0);
    d.curiosity = 0.51;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kExplore && std::strcmp(sel.last().reason, "switch") == 0);
    CHECK(std::fabs(sel.last().scores[kExplore] - 0.51) < 1e-12);
    r.c.clock.t += 1;
    d.energy = 0.3;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kExplore && std::strcmp(sel.last().reason, "dwell") == 0);
    r.c.clock.t += 4;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kNap);
    r.c.clock.t += 0.1;
    d.arousal = 0.9;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kStartle && std::strcmp(sel.last().reason, "urgent") == 0);
  }
  {  // test_selector_product_terms
    SelRig r(0.0, 8.0, 0.1, 6.0);
    r.cfg.weights[kGreet][0] = {2, {kSociability, kFace, 0}, 1.0};
    UtilitySelector sel(r.entries, nullptr, 0, r.cfg);
    r.c.ctx.drives = Drives();
    r.c.ctx.drives.sociability = 0.8;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().scores[kGreet] == 0.0);
    r.c.ctx.percepts.face = true;
    tick_root(sel, r.c.ctx);
    CHECK(std::fabs(sel.last().scores[kGreet] - 0.8) < 1e-12);
  }
  {  // test_selector_falls_back_when_choice_fails
    SelRig r(0.0, 8.0, 0.1, 0.0);
    Probe fails("greet_fails", FAILURE);
    r.entries[kGreet].tree = &fails;
    UtilitySelector sel(r.entries, nullptr, 0, r.cfg);
    r.c.ctx.drives = Drives();
    r.c.ctx.drives.energy = 1.0;
    r.c.ctx.drives.curiosity = 0.0;
    r.c.ctx.percepts.face = true;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle && std::strncmp(sel.last().reason, "fallback", 8) == 0);
  }
  {  // startle(): whatever the scores and the dwell, once; a safety branch comes before it
    SelRig r(0.0, 8.0, 0.1, 60.0);
    static bool tired = false;
    Probe rest("rest");
    SafetyEntry safety[1] = {{"low_battery", [](Context&, void*) { return tired; }, nullptr, &rest, Activity::Rest}};
    UtilitySelector sel(r.entries, safety, 1, r.cfg);
    r.c.ctx.drives = Drives();
    r.c.ctx.drives.energy = 1.0;
    r.c.ctx.drives.arousal = r.c.ctx.drives.curiosity = 0.0;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle);
    sel.startle();
    CHECK(!r.waits[kIdle].waiting());
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kStartle && sel.safety() == nullptr);
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kStartle);  // (the dwell)
    tired = true;
    sel.startle();
    tick_root(sel, r.c.ctx);
    CHECK(std::strcmp(sel.safety(), "low_battery") == 0);
    tired = false;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle);
  }
  {  // test_safety_preempts_and_releases
    SelRig r(0.0, 8.0, 0.1, 60.0);
    static bool fallen = false;
    Probe probe("wait_recover");
    SafetyEntry safety[1] = {{"fallen", [](Context&, void*) { return fallen; }, nullptr, &probe, Activity::Rest}};
    UtilitySelector sel(r.entries, safety, 1, r.cfg);
    r.c.ctx.drives = Drives();
    r.c.ctx.drives.energy = 1.0;
    r.c.ctx.drives.curiosity = 0.0;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle);
    fallen = true;
    tick_root(sel, r.c.ctx);
    CHECK(std::strcmp(sel.last().name, "fallen") == 0 && std::strcmp(sel.last().reason, "safety") == 0);
    CHECK(path_is(r.c.ctx, {"root", "fallen", "wait_recover"}) && !r.waits[kIdle].waiting());
    fallen = false;
    r.c.clock.t += 0.1;
    tick_root(sel, r.c.ctx);
    CHECK(sel.last().chosen == kIdle && std::strcmp(sel.last().reason, "free") == 0);
  }
}

// ---- the runner over scripted days -------------------------------------------------------------

struct FakeBody : BodyIface {
  struct Call {
    double t;
    std::string what;  // posture, look, play, beep
    std::string name;  // posture's or trick's
    int balance;       // posture's (-1: the name decides)
    double pan, tilt;
  };
  const Clock& clock;
  Snapshot snap;
  std::vector<Call> calls;
  uint32_t ticks = 0, handle = 0, play_start = 0, cancels = 0;
  explicit FakeBody(const Clock& c) : clock(c) {
    snap.has_epoch = true;
    snap.epoch = 1;
    snap.mode = KILO_MODE_IDLE;
    snap.battery_mv = 8200;
    snap.battery_level = KILO_PACK_LEVEL_OK;
  }
  void snapshot(Snapshot& out) override { out = snap; }
  void on_tick() override { ticks++; }
  bool posture(const char* name, int8_t balance) override {
    calls.push_back({clock.t, "posture", name, balance, 0, 0});
    return true;
  }
  bool look(double pan, double tilt) override {
    calls.push_back({clock.t, "look", "", 0, pan, tilt});
    return true;
  }
  uint32_t play(const char* trick) override {
    calls.push_back({clock.t, "play", trick, 0, 0, 0});
    play_start = ticks;
    return ++handle;
  }
  Status play_status(uint32_t) override { return ticks >= play_start + 3 ? Status::Success : Status::Running; }
  void play_cancel(uint32_t) override { cancels++; }
  void beep(const uint16_t (*)[2], int) override { calls.push_back({clock.t, "beep", "", 0, 0, 0}); }
  std::vector<Call> of(const char* what, double from = 0) const {
    std::vector<Call> out;
    for (const Call& c : calls)
      if (c.what == what && c.t >= from) out.push_back(c);
    return out;
  }
};

struct FakeSource : PerceptSource {
  bool on = false;     // a face, a little to his left
  double startle = 0;  // a bump the IMU saw
  void provide(BehaviourPercepts& p, double* s) override {
    p.face = on;
    p.has_face_pan = on;
    p.face_pan = 12;
    *s = startle;
  }
};

struct FakeEvents : record::EventLog {
  std::vector<std::string> chosen, reasons;
  void key_outcome(uint16_t, const char*, const char*, uint8_t, uint8_t, const char*) override {}
  void request(uint8_t, uint8_t, bool, uint8_t, uint8_t, uint8_t, uint32_t, const char*, const char*) override {}
  void activity(const kilo_now_activity_t&, const char*) override {}
  void want(const kilo_now_want_t&, const char*, const char*, const char*) override {}
  void move_refused(const char*, const char*) override {}
  void trick_choice(uint8_t, bool, const char*, const char*) override {}
  void choice(const char* name, const char* reason, uint8_t, uint8_t, uint8_t, uint8_t) override {
    chosen.push_back(name);
    reasons.push_back(reason);
  }
};

// Drives a few times faster than Kilo's own, so that a day passes in minutes.
Personality day() {
  Personality p = kPersonality;
  p.initial_energy = 0.75;
  p.drain_active = 0.01;
  p.drain_idle = 0.002;
  p.recover_rest = 0.01;
  p.explore_looks = 8;
  return p;
}

struct Day {
  struct Tick {
    double t;
    std::string chosen, reason, path;
    Drives drives;
    BehaviourPercepts percepts;
  };
  Clock clock;
  Personality cfg = day();
  FakeBody body{clock};
  FakeSource source;
  FakeEvents events;
  CaptureLog log;
  bool paused = false;
  Runner runner;
  std::vector<Tick> hist;
  explicit Day(uint64_t seed) : runner(body, cfg, log, seed) {
    clock.t = 0;
    runner.set_clock(Clock::read, &clock);
    runner.set_percept_source(&source);
    runner.set_events(&events);
    runner.set_paused([](void* a) { return *static_cast<bool*>(a); }, &paused);
  }
  // Tick until the clock reads t (or he asked for poweroff).
  void until(double t) {
    while (clock.t < t - 1e-9 && !runner.stopped()) {
      const TickRecord& r = runner.step();
      if (!r.paused) {
        std::string path;
        for (int i = 0; i < r.path_n; i++) path += std::string(i ? "/" : "") + r.path[i];
        hist.push_back({r.t, r.choice->name, r.choice->reason, path, r.drives, r.percepts});
      }
      clock.t += 0.1;
    }
  }
  std::vector<std::string> segments() const {
    std::vector<std::string> out;
    for (const Tick& h : hist)
      if (out.empty() || out.back() != h.chosen) out.push_back(h.chosen);
    return out;
  }
  int first(const char* name, int from = 0) const {
    for (size_t i = (size_t)from; i < hist.size(); i++)
      if (hist[i].chosen == name) return (int)i;
    return -1;
  }
};

int index_of(const std::vector<std::string>& v, const char* s, int from = 0) {
  for (size_t i = from < 0 ? v.size() : (size_t)from; i < v.size(); i++)
    if (v[i] == s) return (int)i;
  return -1;
}

// Seven minutes alone: he sits, looks around when he grows curious, naps when he is tired, and greets the
// face that shows up after six.
void test_a_plausible_day() {
  for (uint64_t seed : {42u, 1u, 7u}) {
    Day d(seed);
    d.until(360);
    d.source.on = true;
    d.until(380);
    d.source.on = false;
    d.until(420);
    std::vector<std::string> segs = d.segments();
    int explore = index_of(segs, "explore"), nap = index_of(segs, "nap", explore), greet = index_of(segs, "greet", nap);
    CHECKF(segs[0] == "idle" && 0 < explore && explore < nap && nap < greet, "seed %u: %d %d %d", (unsigned)seed,
           explore, nap, greet);
    if (explore < 0 || nap < 0 || greet < 0) continue;
    CHECKF(d.hist[d.first("explore")].drives.curiosity > 0.35 && d.hist[d.first("nap")].drives.energy < 0.55, "curiosity %.2f energy %.2f",
           d.hist[d.first("explore")].drives.curiosity, d.hist[d.first("nap")].drives.energy);
    double at = d.hist[d.first("greet")].t;
    CHECKF(at >= 360 - 1e-6 && at < 361, "greeted at %.1f", at);
    CHECKF(segs.size() < 40, "%zu switches in seven minutes", segs.size());
    // each choice is a record, and the path leads from the root through it
    CHECK(d.events.chosen == segs);
    for (const Day::Tick& h : d.hist) CHECK(h.path.rfind("root/" + h.chosen, 0) == 0);
    // what the body was asked
    double nap_at = d.hist[d.first("nap")].t;
    std::vector<FakeBody::Call> p = d.body.of("posture");
    bool stood = false, sat = false, rested = false, met = false;
    for (size_t i = 0; i < p.size(); i++) {
      stood = stood || p[i].name == "stand";
      sat = sat || p[i].name == "sit";
      rested = rested || (p[i].name == "rest" && p[i].t >= nap_at);
      if (i > 0) CHECKF(p[i].name != p[i - 1].name || p[i].balance != p[i - 1].balance, "%s sent twice", p[i].name.c_str());
    }
    for (const FakeBody::Call& c : d.body.of("look")) met = met || (c.pan == 12 && c.tilt == 0);
    CHECK(stood && sat && rested && met);
    std::vector<FakeBody::Call> plays = d.body.of("play");
    CHECK(plays.size() == 1 && plays[0].name == "hi");  // once: the cooldown holds it
    CHECK(d.body.of("look").size() > 20 && d.body.ticks == d.runner.ticks());
    for (const FakeBody::Call& c : d.body.of("look"))
      CHECKF(std::fabs(c.pan) <= 70 && c.tilt >= -15 && c.tilt <= 30, "look %g %g", c.pan, c.tilt);
  }
}

void test_the_seed_decides() {
  auto looks = [](uint64_t seed) {
    Day d(seed);
    d.until(120);
    std::vector<double> out;
    for (const FakeBody::Call& c : d.body.calls) out.insert(out.end(), {c.t, c.pan, c.tilt});
    return out;
  };
  CHECK(looks(5) == looks(5) && looks(5) != looks(6));
}

// A fall, something rushing at him, a tired and then an empty battery.
void test_fall_startle_battery() {
  Day d(1);
  d.until(10);
  d.body.snap.fallen = true;
  d.body.snap.mode = KILO_MODE_FALLEN;
  d.body.snap.epoch = 2;
  d.until(12);
  int fell = d.first("fallen");
  CHECK(fell >= 0 && std::fabs(d.hist[fell].t - 10) < 0.05);
  // the fall startles him, though the percept source says nothing
  CHECK(std::fabs(d.hist[fell].drives.arousal - 0.9) < 0.01 && d.hist[fell].percepts.startle > 0);
  d.body.snap.fallen = false;
  d.body.snap.mode = KILO_MODE_IDLE;
  d.until(20);
  int up = fell;
  while (up < (int)d.hist.size() && d.hist[up].chosen == "fallen") up++;
  CHECKF(d.hist[up - 1].t >= 13.75 && d.hist[up - 1].t < 14.2, "settled until %.1f", d.hist[up - 1].t);
  CHECK(d.body.of("posture", 10).size() > 0 && d.body.of("posture", 10)[0].t > 13.75);  // none while he is down
  // something rushes at him, the request path having asked the posture: startle at the next tick, for its hold, the
  // posture not asked again
  size_t asked = d.body.of("posture").size();
  d.runner.startle();
  d.until(20.1);
  CHECK(d.hist.back().chosen == "startle" && d.hist.back().drives.arousal == d.cfg.arousal_startle);
  d.until(20 + d.cfg.startle_hold_s);
  CHECK(d.hist.back().chosen == "startle" && d.body.of("posture").size() == asked);
  d.until(30);
  CHECK(d.hist.back().chosen != "startle");
  d.source.startle = 1;  // a bump: braced at once
  d.until(30.1);
  d.source.startle = 0;
  CHECKF(d.hist.back().chosen == "startle", "%s (%s) at %.2f, arousal %.2f",
         d.hist.back().chosen.c_str(), d.hist.back().reason.c_str(), d.hist.back().t, d.hist.back().drives.arousal);
  d.until(40);
  bool braced = false;
  for (const FakeBody::Call& c : d.body.of("posture", 30)) braced = braced || (c.name == "stand" && c.balance == 1);
  CHECK(braced && d.hist.back().chosen != "startle");
  d.body.snap.battery_mv = 6950;
  d.body.snap.battery_level = KILO_PACK_LEVEL_TIRED;
  d.until(60);
  int low = d.first("low_battery");
  CHECK(low >= 0 && d.hist[low].t < 40.15 && d.hist.back().chosen == "low_battery");
  for (size_t k = (size_t)low; k < d.hist.size(); k++) CHECK(d.hist[k].drives.energy == 0);  // the pack caps it
  CHECK(d.body.of("posture").back().name == "rest" && !d.runner.poweroff_requested());
  d.body.snap.battery_mv = 6600;
  d.body.snap.battery_level = KILO_PACK_LEVEL_EMPTY;
  d.until(600);
  CHECK(d.runner.poweroff_requested() && d.runner.stopped());
  CHECKF(d.clock.t >= 65 && d.clock.t < 66, "poweroff at %.1f", d.clock.t);
  std::vector<std::string> segs = d.segments();
  CHECK(segs.back() == "wind_down" && segs[segs.size() - 2] == "low_battery");
  CHECK(d.body.of("beep").size() > 0 && d.body.of("posture").back().name == "rest");
}

void test_shutdown_and_stop() {
  Day d(1);
  d.until(3);
  d.runner.request_shutdown();
  d.until(60);
  CHECK(d.runner.poweroff_requested() && d.clock.t < 9.2 && d.body.of("posture").back().name == "rest");
  Day s(1);
  s.until(1);
  s.runner.stop();
  CHECK(s.runner.stopped() && !s.runner.poweroff_requested() && !s.runner.poll(100));
  // started again: his goals are asked again, and the drives go on from where they were
  double energy = s.runner.context().drives.energy;
  size_t before = s.body.of("posture").size();
  s.runner.restart();
  double at;
  CHECK(!s.runner.stopped() && !s.runner.last_tick(&at));
  s.until(2);
  CHECK(s.body.of("posture").size() == before + 1 && std::fabs(s.runner.context().drives.energy - energy) < 0.01);
}

// Whatever may have dropped his goals (a new epoch, a reboot, a lost link, someone else holding the body):
// the posture is asked again, once.
void test_goals_are_asked_again() {
  struct {
    const char* what;
    std::function<void(Day&)> change;
  } cases[] = {
      {"epoch", [](Day& d) { d.body.snap.epoch = 2; }},
      {"reboot", [](Day& d) { d.body.snap.reboots = 1; }},
      {"link", [](Day& d) { d.body.snap.connected = false; }},
      {"pause",
       [](Day& d) {
         d.paused = true;
         uint32_t n = d.runner.ticks();
         size_t calls = d.body.calls.size();
         d.until(5);
         CHECK(d.runner.record().paused && d.body.calls.size() == calls && d.runner.ticks() > n);  // hands off
         d.paused = false;
       }},
  };
  for (auto& c : cases) {
    Day d(1);
    d.until(4);
    size_t before = d.body.of("posture").size();
    CHECKF(before == 1, "%s: %zu postures", c.what, before);
    c.change(d);
    d.until(6);
    CHECKF(d.body.of("posture").size() == before + 1 && d.body.of("posture").back().name == "sit", "%s", c.what);
  }
  // paused in the middle of a trick: it is stopped
  Day g(1);
  g.source.on = true;
  for (double t = 0.1; g.body.of("play").empty() && t < 30; t += 0.1) g.until(t);
  CHECK(g.body.of("play").size() == 1);
  g.paused = true;
  g.until(g.clock.t + 0.1);
  CHECK(g.body.cancels == 1);
}

void test_poll_keeps_the_grid() {
  Day d(1);
  int n = 0;
  for (int ms = 0; ms < 2000; ms += 5) n += d.runner.poll(ms / 1000.0);
  CHECKF(n == 20 && d.runner.overruns() == 0, "%d ticks", n);
  n = 0;
  for (int ms = 7000; ms < 8000; ms += 5) n += d.runner.poll(ms / 1000.0);  // five seconds late: no burst
  CHECKF(n <= 11 && d.runner.overruns() == 1, "%d ticks, %u overruns", n, d.runner.overruns());
}

void test_seeded_random() {
  SeededRandom a(9), b(9);
  double lo = 1, hi = 0, sum = 0;
  for (int i = 0; i < 10000; i++) {
    double v = a.random();
    CHECK(v == b.random());
    lo = std::fmin(lo, v);
    hi = std::fmax(hi, v);
    sum += v;
  }
  CHECK(lo >= 0 && lo < 0.001 && hi < 1 && hi > 0.999 && std::fabs(sum / 10000 - 0.5) < 0.01);
}

}  // namespace

int main() {
  test_seeded_random();
  test_selector_rechecks_and_preempts();
  test_sequence_memory_parallel_decorators();
  test_drives();
  test_selector();
  test_a_plausible_day();
  test_the_seed_decides();
  test_fall_startle_battery();
  test_shutdown_and_stop();
  test_goals_are_asked_again();
  test_poll_keeps_the_grid();
  std::printf("sizeof Personality %zu, Library %zu, Runner %zu B\n", sizeof(Personality), sizeof(Library),
              sizeof(Runner));
  return report("behaviour");
}
