// The self-measurement routine (measure/): the script on its own (what it plays, its sweeps on the model
// this test is built on, a tip cutting one short; its poses' safety on Kilo's own body is a requirement:
// test_requirements.cpp), and C5 twice in the whole Mind on a scripted
// body: a run to its end (the stream, the balance off and back, the run in
// the flight recorder, STAND), every key stopping it, a fall, the
// refusals (battery, USB, not standing, not level, not still), a tip
// cutting a sweep short, a tripod's lean that is not a tip, and the stop on
// a tilt.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include "measure/measure.h"
#include "measure/script.h"
#include "mind.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;
using namespace kilo::measure;

namespace {

// ---- the script on its own ------------------------------------------------------------------------
struct Tick {
  Pose pose;
  int step;
  bool first;
};
// The whole script; tips: each {experiment, the sweep or lifted tick it is told as seen, from its phase's start}.
struct TipAt {
  int exp;
  const char* phase;
  uint32_t into;
};
std::vector<Tick> play(std::vector<TipAt> tips = {}) {
  std::vector<Tick> out;
  Script s;
  uint32_t from = 0;
  for (;;) {
    Tick t;
    uint32_t tick = s.tick();
    if (!s.next(&t.pose, &t.first)) break;
    t.step = s.step_index();
    out.push_back(t);
    if (t.first) from = tick;
    for (size_t i = 0; i < tips.size(); i++)
      if (!s.done() && s.step().exp == tips[i].exp && std::strcmp(s.step().phase, tips[i].phase) == 0 &&
          tick == from + tips[i].into + 7) {  // (told a tip 7 ticks after it: the TELEMETRY's way back)
        CHECK(s.tip(from + tips[i].into));
        CHECK(!s.tip(from + tips[i].into));  // once
        tips.erase(tips.begin() + (long)i);
        break;
      }
  }
  CHECK(s.done() && tips.empty());
  return out;
}
bool home(const Pose& p) {
  for (int k = 0; k < 4; k++)
    if (p.x[k] != 0 || p.z[k] != kHomeZ) return false;
  return true;
}
// The ticks of an experiment's phase.
std::vector<Tick> part(const std::vector<Tick>& all, int exp, const char* phase) {
  const Step* st;
  measure::steps(&st);
  std::vector<Tick> out;
  for (const Tick& t : all)
    if (st[t.step].exp == exp && std::strcmp(st[t.step].phase, phase) == 0) out.push_back(t);
  return out;
}

void test_script() {
  const Step* st;
  const int n = measure::steps(&st);
  std::vector<Tick> all = play();
  CHECK(n <= kMaxSteps && all.size() == max_ticks() && all.size() <= 130 * 50);
  CHECK(home(all.front().pose) && home(all.back().pose));
  int exp = 0;
  for (int i = 0; i < n; i++) {
    CHECK(st[i].exp == exp || st[i].exp == exp + 1);  // every experiment, in the table's order
    exp = st[i].exp;
    // each ends standing at home a while; every lifted hold is long enough to be read
    if (i + 1 == n || st[i + 1].exp != exp) {
      bool zero = true;
      for (int k = 0; k < 4; k++) zero = zero && st[i].dx[k] == 0 && st[i].dz[k] == 0;
      CHECKF(st[i].kind == StepKind::Hold && zero && st[i].ticks >= 10, "%s", kExperimentTable[exp].name);
    }
    if (std::strcmp(st[i].phase, "lifted") == 0 || std::strcmp(st[i].phase, "up_hold") == 0) CHECK(st[i].ticks >= 25);
  }
  CHECK(exp == kExperiments - 1);
  // one mark per step, and no foot or height jumping but in the stairs' and the quick lifts' moves
  int firsts = 0;
  for (const Tick& t : all) firsts += t.first;
  CHECK(firsts == n);
  // the stairs: every level but the outermost reached once from below and once from above
  for (const char* name : {"stairs_pitch", "stairs_roll"}) {
    std::vector<int> levels;
    for (int i = 0; i < n; i++)
      if (std::strcmp(kExperimentTable[st[i].exp].name, name) == 0 && st[i].kind == StepKind::Hold)
        levels.push_back(st[i].dz[planner::RF] - st[i].dz[planner::LF] + st[i].dz[planner::RB] - st[i].dz[planner::RF]);
    int top = 0, prev = 0;
    for (int l : levels) top = std::max(top, std::abs(l));
    CHECK(top > 0 && levels.back() == 0);
    std::map<int, int> how;
    for (int l : levels) {
      how[l] |= l > prev ? 1 : 2;
      prev = l;
    }
    for (auto& h : how) CHECKF(std::abs(h.first) == top || h.second == 3, "%s level %d: %d", name, h.first, h.second);
  }
}

// Each sweep starts on the tripod, the lifted foot in the air, and tips onto that foot on the model by the
// table's angle, with room before the crossing and after it.
void test_sweeps_cross() {
  planner::BodyModel m;
  std::vector<Tick> all = play();
  const Step* st;
  measure::steps(&st);
  uint8_t prev = 0xF;
  int exp = -1, sweeps = 0;
  planner::Attitude start = {}, end = {};
  int from_x = 0, crossed = 0, last_x = 0;
  bool tipped = false;
  auto judge = [&] {
    if (exp < 0) return;
    const Experiment& e = kExperimentTable[exp];
    double dp = (double)(end.pitch - start.pitch) * 16, dr = (double)(end.roll - start.roll) * 16;
    // (the table's tips are of the model the script was made on: a millimetre or two of the feet's rectangle)
    CHECKF(tipped && std::fabs(dp - e.tip_pitch_a16) <= 8 && std::fabs(dr - e.tip_roll_a16) <= 8,
           "%s tips %.0f %.0f a16, the table %d %d", e.name, dp, dr, e.tip_pitch_a16, e.tip_roll_a16);
    CHECKF(std::abs(crossed - from_x) >= 10 && std::abs(last_x - crossed) >= 4, "%s: from %d, crosses at %d, to %d",
           e.name, from_x, crossed, last_x);
    sweeps++;
  };
  for (const Tick& t : all) {
    real xs[4], zs[4];
    for (int k = 0; k < 4; k++) {
      xs[k] = t.pose.x[k];
      zs[k] = t.pose.z[k];
    }
    planner::Attitude a = rigid_rest(m, xs, zs, prev, &prev);
    if (home(t.pose)) CHECK(prev == 0xF && std::fabs(a.pitch) < 0.01 && std::fabs(a.roll) < 0.01);
    if (st[t.step].kind != StepKind::Sweep) {
      judge();
      exp = -1;
      continue;
    }
    const int up = 1 << kExperimentTable[st[t.step].exp].lifted;
    if (t.first) {
      exp = st[t.step].exp;
      start = a;
      from_x = t.pose.x[0];
      tipped = false;
      CHECK(prev == (0xF & ~up));
    }
    if (!tipped && (prev & up)) {
      tipped = true;
      crossed = t.pose.x[0];
    }
    end = a;
    last_x = t.pose.x[0];
  }
  CHECK(sweeps == 8);
}

// A tip told ends its sweep kTipExtraMm past where it was, and nothing else changes; told in the lifted hold,
// the sweep is kTipExtraMm long. A tip told anywhere else is not one.
void test_tip_cuts_the_sweep() {
  auto named = [](const char* name) {
    for (int i = 0; i < kExperiments; i++)
      if (std::strcmp(kExperimentTable[i].name, name) == 0) return i;
    return -1;
  };
  const int lf = named("edge_lf"), rf = named("edge_rf");
  std::vector<Tick> whole = play(), cut = play({{lf, "sweep", 30}, {rf, "lifted", 3}});
  std::vector<Tick> sweep = part(cut, lf, "sweep"), was = part(whole, lf, "sweep");
  CHECK(sweep.size() < was.size() && part(cut, rf, "sweep").size() == (size_t)(kTipExtraMm * kTicksPerMm));
  int way = was.back().pose.x[0] > was.front().pose.x[0] ? 1 : -1;
  CHECK(sweep.back().pose.x[0] == sweep[30].pose.x[0] + way * kTipExtraMm);
  CHECK(cut.size() < whole.size() && home(cut.back().pose));
  Script s;
  CHECK(!s.tip(0));  // standing still at the start
}

// ---- C5 twice in the whole Mind ---------------------------------------------------------------------------
struct Rig : MindRig {
  std::function<void(Rig&)> each;
  // The scripted body's IMU reads what each FEET predicted for its tick (a body that does what the
  // model says), level outside GAIT; off: it reads body.pitch / body.roll as the test sets them.
  bool follow = true;
  std::vector<int16_t> fp = std::vector<int16_t>(65536), fr = std::vector<int16_t>(65536);
  explicit Rig(const MindConfig& cfg) : MindRig(cfg) {
    body.posture_model = false;  // the attitudes are the test's (level outside a stream)
    attach_history();
    attach_recorder();
  }
  void pass() override {
    if (follow) {
      body.pitch = body.mode == KILO_MODE_STREAM ? fp[body.tick] : (int16_t)0;
      body.roll = body.mode == KILO_MODE_STREAM ? fr[body.tick] : (int16_t)0;
    }
    body.step();
    engine::WorkCount work = engine::work();
    mind.poll();
    pass_work(work);
    size_t before = body.sent.size();
    body.react();
    for (size_t i = before; i < body.sent.size(); i++) {
      const Sent& s = body.sent[i];
      if (s.type != KILO_MSG_POSE) continue;
      kilo_pose_t f;
      std::memcpy(&f, s.payload.data(), sizeof f);
      fp[f.tick] = f.pitch;
      fr[f.tick] = f.roll;
    }
    // the real body: any posture ends GAIT (the rig's ends it only on STANCE)
    for (size_t i = before; i < body.sent.size(); i++) {
      const Sent& s = body.sent[i];
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && body.mode == KILO_MODE_STREAM) {
        body.mode = KILO_MODE_IDLE;
        body.event(KILO_EVENT_STREAM_STOPPED, 0);
      }
    }
    if (each) each(*this);
  }
  // every MARK the flight recorder holds, in order
  std::vector<std::string> marks() {
    std::vector<std::string> out;
    for (const Rec& x : records())
      if (x.kind == KILO_WALK_RECORD_MARK) out.push_back(x.payload);
    return out;
  }
  bool marked(const char* prefix) {
    for (const std::string& m : marks())
      if (m.compare(0, std::strlen(prefix), prefix) == 0) return true;
    return false;
  }
  void stand() {  // B6, then a second of standing still
    key(0x02, 1500);
  }
  // C5 twice (remote.h): the calibration posture, then STAND and the routine once he is still
  void measure_keys() {
    key(0x90, 1500);
    key(0x90, 100);
    for (int i = 0; i < 80 && !measuring(); i++) run_ms(100);
  }
  bool measuring() { return mind.measure().active(); }
  const Goal* goal(uint8_t t) { return mind.link().goal(t); }
};

MindConfig cfg() {
  MindConfig c = MindRig::remote_cfg();
  c.balance = true;  // a balance goal held from the start: the routine turns it off and back
  return c;
}

void test_full_run() {
  Rig r(cfg());
  r.start();
  r.measure_keys();
  CHECKF(r.measuring(), "not measuring");
  CHECK(r.recs().key("C5", KILO_KEY_OUTCOME_DONE) == 2);  // the calibration posture, then the routine
  r.run_ms(1000);
  const Goal* b = r.goal(KILO_MSG_SET_BALANCE);
  CHECK(b != nullptr && b->payload[0] == 0);  // the balance off while it measures
  CHECK(r.goal(KILO_MSG_SET_POSTURE) == nullptr && r.body.mode == KILO_MODE_STREAM);
  for (int i = 0; i < 1500 && r.measuring(); i++) r.run_ms(100);
  CHECKF(!r.measuring(), "still measuring after 150 s");
  // the body did what the model said: every sweep tipped where the model has its crossing, and ended early
  uint32_t ticks = r.mind.measure().script().tick();
  CHECKF(r.mind.measure().ended_ok() && r.mind.measure().tips() == 8, "%s, %u tips", r.mind.measure().ended(),
         r.mind.measure().tips());
  CHECKF(ticks < max_ticks() - 500 && ticks * 20 <= 120000, "%u ticks of %u", ticks, max_ticks());
  std::printf("measure: a run on a body that does what the model says: %u ticks (%.1f s), 8 tips\n", ticks,
              ticks * 0.02);
  // the stream: every script tick sent once, in order, 50 Hz TELEMETRY asked for and put back
  std::vector<Sent> feet = r.body.of(KILO_MSG_POSE);
  CHECKF(feet.size() == ticks && r.mind.measure().ticks_sent() == ticks, "%zu FEET", feet.size());
  bool seq = true, ranges = true;
  for (size_t i = 1; i < feet.size(); i++) {
    kilo_pose_t a, c;
    std::memcpy(&a, feet[i - 1].payload.data(), sizeof a);
    std::memcpy(&c, feet[i].payload.data(), sizeof c);
    seq = seq && (uint16_t)(a.tick + 1) == c.tick && c.flags == 0;
    for (int k = 0; k < 4; k++)
      ranges = ranges && c.leg[2 * k] >= -240 && c.leg[2 * k] <= 240 && c.leg[2 * k + 1] >= 120 &&
               c.leg[2 * k + 1] <= 380 && c.leg[2 * k] % 4 == 0 && c.leg[2 * k + 1] % 4 == 0;
  }
  CHECK(seq && ranges);
  std::vector<Sent> ss = r.body.of(KILO_MSG_SET_STREAM);
  // (the first is the boot reading's, link/body_reading.h); JOINTS and IMU_RAW kept once a second throughout
  CHECK(ss.size() >= 3 && ss[ss.size() - 2].payload[0] == 1 && ss.back().payload[0] == KILO_TELEMETRY_DEFAULT_DIV);
  for (const Sent& s : ss) CHECK(s.payload[1] == kRecordStreamDiv && s.payload[2] == kRecordStreamDiv);
  // the end: STAND, the balance goal as it was
  const Goal* p = r.goal(KILO_MSG_SET_POSTURE);
  CHECK(p != nullptr && p->payload[1] == KILO_POSTURE_STAND);
  // its STANCE and its STAND asked of the one request path as the self-measurement's, unchecked
  CHECK(r.mind.requests().asked(request::Asker::Measure) == 2 && r.mind.requests().unchecked() >= 2);
  b = r.goal(KILO_MSG_SET_BALANCE);
  CHECK(b != nullptr && b->payload[0] == 1);
  // the run in the flight recorder
  r.run_ms((uint32_t)(record::Recorder::kPostRollUs / 1000) + 200);
  const record::Run* run = r.mind.recorder().find(1);
  CHECK(run != nullptr && run->kind == KILO_RUN_KIND_TRICK && (run->flags & KILO_WALK_FLAGS_ENDED_OK) &&
        !(run->flags & KILO_WALK_FLAGS_RECORDING));
  if (run != nullptr) CHECKF(std::string(run->text, run->text_len) == "measure=self end=DONE", "%.*s", run->text_len, run->text);
  CHECK(r.marked("measure id=1 format=1") && r.marked("model com_x=") && r.marked("step i=0 exp=level phase=level t=0") &&
        r.marked("step i=") && r.marked("end reason=DONE"));
  // the header says which script and its tip rule; each sweep left its two baselines and its tip
  bool script3 = false;
  int bases = 0, tip_lines = 0;
  for (const std::string& m : r.marks()) {
    if (m.compare(0, 8, "measure ") == 0)
      script3 = m.find(" script=3 ") != std::string::npos && m.find(" tip_rise_c=150 ") != std::string::npos &&
                m.find(" tip_jump_c=100 tip_jump_t=8 tip_base_t=10 tip_up_pct=60 ") != std::string::npos &&
                m.find(" battery_mv=") != std::string::npos;
    bases += m.compare(0, 9, "base exp=") == 0;
    tip_lines += m.compare(0, 8, "tip exp=") == 0 && m.find(" how=tip ") != std::string::npos;
  }
  CHECKF(script3 && bases == 8 && tip_lines == 8, "script3 %d, %d base lines, %d tip lines", (int)script3, bases,
         tip_lines);
  int steps = 0;
  for (const std::string& m : r.marks()) steps += m.compare(0, 5, "step ") == 0;
  const Step* st;
  CHECK(steps == measure::steps(&st));
}

void test_stops() {
  enum After { Posture, Walks, Plays };
  struct Case {
    uint16_t key;
    int outcome;
    After after;
    int posture;  // the posture goal after
  } cases[] = {
      {0x02, KILO_KEY_OUTCOME_DONE, Posture, KILO_POSTURE_STAND},   // B6
      {0x90, KILO_KEY_OUTCOME_DONE, Posture, KILO_POSTURE_STAND},   // C5
      {0xA2, KILO_KEY_OUTCOME_DONE, Posture, KILO_POSTURE_REST},    // A7
      {0xE2, KILO_KEY_OUTCOME_DONE, Posture, KILO_POSTURE_STAND},   // C7
      // every other key stops it too, then does its own action once it has ended (a key always does what
      // it says): A4 walks, C1 has none, B2 kicks
      {0x68, KILO_KEY_OUTCOME_DONE, Walks, 0},
      {0x52, KILO_KEY_OUTCOME_DONE, Posture, KILO_POSTURE_STAND},
      {0x38, KILO_KEY_OUTCOME_DONE, Plays, 0},
  };
  for (const Case& c : cases) {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(4000);
    CHECK(r.measuring());
    size_t feet = r.body.count(KILO_MSG_POSE);
    const char* grid = remote::key_for((uint8_t)c.key)->grid;
    const size_t before = r.recs().key(grid, c.outcome);
    r.key(c.key, 60);
    for (int i = 0; i < 100 && r.recs().key(grid, c.outcome) == before; i++) r.run_ms(80);  // (a trick is made first)
    CHECKF(r.recs().key(grid, c.outcome) == before + 1, "key 0x%02x: no outcome %d", c.key, c.outcome);
    CHECKF(!r.measuring(), "key 0x%02x: still measuring", c.key);
    CHECK(std::strncmp(r.mind.measure().ended(), "stopped by ", 11) == 0 && !r.mind.measure().ended_ok());
    CHECK(r.marked("end reason=STOPPED"));
    if (c.after == Walks) {
      CHECK(r.mind.walker().active());
      continue;
    }
    if (c.after == Plays) {
      CHECK(r.mind.player().busy());
      continue;
    }
    r.run_ms(1600);
    CHECK(r.body.count(KILO_MSG_POSE) <= feet + 8);  // at once: what was in flight at most
    CHECK(!r.mind.walker().active());
    r.until_posture(c.posture);
    const Goal* p = r.goal(KILO_MSG_SET_POSTURE);
    CHECKF(p != nullptr && p->payload[1] == c.posture, "key 0x%02x: posture %d", c.key, p ? p->payload[1] : -1);
    CHECK(std::strncmp(r.mind.measure().ended(), "stopped by ", 11) == 0 && !r.mind.measure().ended_ok());
    CHECK(r.marked("end reason=STOPPED"));
  }
}

void test_fall_and_tilt() {
  {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(3000);
    r.body.event(KILO_EVENT_FELL, 2);
    r.run_ms(100);
    CHECK(!r.measuring() || r.mind.measure().phase() == Phase::Ending);
    r.run_ms(1600);
    CHECK(!r.measuring() && r.marked("end reason=FELL"));
  }
  {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(3000);
    r.follow = false;
    r.body.roll = 30 * 16;  // picked up, or over
    r.run_ms(200);
    r.run_ms(1600);
    CHECK(!r.measuring() && r.marked("end reason=ABORTED"));
    const Goal* p = r.goal(KILO_MSG_SET_POSTURE);
    CHECK(p != nullptr && p->payload[1] == KILO_POSTURE_STAND);
  }
  {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(3000);
    r.follow = false;
    r.body.pitch = 12 * 16;  // 12 deg off the model's level
    r.run_ms(1800);
    CHECK(!r.measuring() && r.marked("end reason=ABORTED"));
  }
}

void test_refusals() {
  struct Case {
    const char* name;
    std::function<void(Rig&)> before;  // before the start (the battery at rest is the last 20 s' highest)
    std::function<void(Rig&)> set;     // after standing
    int reason;  // the key's (enum key_reason)
  } cases[] = {
      {"battery", [](Rig& r) { r.body.batt_mv = 7300; }, [](Rig&) {}, KILO_KEY_REASON_BATTERY},
      {"usb", [](Rig& r) { r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY; }, [](Rig&) {},
       KILO_KEY_REASON_OTHER},
      {"tilted", [](Rig&) {}, [](Rig& r) { r.body.pitch = 12 * 16; r.run_ms(1100); },
       KILO_KEY_REASON_OTHER},
      {"moving", [](Rig&) {},
       [](Rig& r) {
         r.each = [](Rig& q) { q.body.roll = (int16_t)((q.body.tick / 5) % 2 ? 4 * 16 : 0); };
         r.run_ms(1100);
       },
       KILO_KEY_REASON_OTHER},
  };
  for (const Case& c : cases) {
    Rig r(cfg());
    r.follow = false;
    c.before(r);
    r.start();
    r.stand();
    c.set(r);
    r.key(0x90, 1500);  // C5 twice: the calibration posture, then STAND and the routine asked until it gives up
    r.key(0x90, 100);
    r.run_ms(7000);
    CHECKF(!r.measuring() && r.recs().key("C5", KILO_KEY_OUTCOME_REFUSED, c.reason) == 1, "%s: not refused for %d", c.name,
           c.reason);
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && r.mind.recorder().runs_total() == 0);
    CHECK(r.mind.measure().refused_battery() == (c.reason == KILO_KEY_REASON_BATTERY));
  }
  {  // the same with nothing wrong: he measures
    Rig r(cfg());
    r.follow = false;
    r.start();
    r.stand();
    r.measure_keys();
    CHECK(r.measuring() && r.recs().key("C5", KILO_KEY_OUTCOME_REFUSED) == 0);
  }
  {  // C5 once: the calibration posture, nothing measured
    Rig r(cfg());
    r.start();
    r.run_ms(1000);
    r.key(0x90, 3000);
    CHECK(!r.measuring() && r.body.count(KILO_MSG_POSE) == 0);
    const Goal* p = r.goal(KILO_MSG_SET_POSTURE);
    CHECK(p != nullptr && p->payload[1] == KILO_POSTURE_CALIB);
  }
}

// The first sweep's experiment (edge_lf) in kExperimentTable.
int edge_lf() {
  for (int i = 0; i < kExperiments; i++)
    if (std::strcmp(kExperimentTable[i].name, "edge_lf") == 0) return i;
  return -1;
}

// A tip in the first sweep: the scripted body tips toward the lifted foot 30 ticks into it.
void test_tip() {
  Rig r(cfg());
  r.follow = false;  // level, but for the tip it is told
  r.start();
  r.stand();
  uint32_t sweep_from = 0;
  const int e = edge_lf();
  r.each = [&](Rig& q) {
    const Measure& m = q.mind.measure();
    if (!m.active() || m.script().done()) return;
    const Step& s = m.script().step();
    if (s.exp == e && std::strcmp(s.phase, "sweep") == 0 && sweep_from == 0) sweep_from = m.script().tick();
    if (sweep_from != 0 && m.script().tick() > sweep_from + 30 && s.exp == e) {
      q.body.pitch = 37;  // the model's tip, a16
      q.body.roll = 70;
    }
    if (s.exp > e) q.body.pitch = q.body.roll = 0;
  };
  r.measure_keys();
  for (int i = 0; i < 1500 && r.measuring(); i++) r.run_ms(100);
  CHECK(!r.measuring() && r.mind.measure().ended_ok() && r.mind.measure().tips() == 1);
  CHECK(r.marked("tip exp=edge_lf") && r.marked("base exp=edge_lf settle_p=0.00 settle_r=0.00 lifted_p=0.00"));
  CHECKF(r.mind.measure().script().tick() < max_ticks() - 100, "%u of %u ticks", r.mind.measure().script().tick(),
         max_ticks());
}

// A tripod's lean is not a tip: as the foot comes up the scripted body leans 1.8 deg toward it (legs
// that give, a twist: Kilo's first run) and creeps 0.5 deg more along the sweep. No tip is
// seen and the sweep runs to its end. The same lean and then a jump of 2 deg is a tip.
void test_lean_is_not_a_tip() {
  for (int jump = 0; jump < 2; jump++) {
    Rig r(cfg());
    r.follow = false;
    r.start();
    r.stand();
    const int e = edge_lf();
    uint32_t sweep_from = 0, sweep_ticks = 0;
    r.each = [&](Rig& q) {
      const Measure& m = q.mind.measure();
      if (!m.active() || m.script().done()) return;
      const Step& s = m.script().step();
      bool in = s.exp == e && (std::strcmp(s.phase, "lifted") == 0 || std::strcmp(s.phase, "sweep") == 0);
      if (!in) {
        q.body.pitch = q.body.roll = 0;
        return;
      }
      double deg = 1.8;
      if (std::strcmp(s.phase, "sweep") == 0) {
        if (sweep_from == 0) sweep_from = m.script().tick();
        sweep_ticks = m.script().tick() - sweep_from;
        deg += 0.5 * sweep_ticks / 240.0;
        if (jump && sweep_ticks > 60) deg += 2.0;
      }
      q.body.pitch = (int16_t)std::lround(deg * 37 / 79.18 * 16);  // along the model's tip (37, 70) a16
      q.body.roll = (int16_t)std::lround(deg * 70 / 79.18 * 16);
    };
    r.measure_keys();
    for (int i = 0; i < 1500 && r.measuring(); i++) r.run_ms(100);
    CHECK(!r.measuring() && r.mind.measure().ended_ok());
    CHECK(r.marked("base exp=edge_lf settle_p=0.00 settle_r=0.00 lifted_p=0.8"));
    if (jump) {
      CHECKF(r.mind.measure().tips() == 1 && r.marked("tip exp=edge_lf") && sweep_ticks < 100, "%u tips, %u ticks",
             r.mind.measure().tips(), sweep_ticks);
    } else {
      CHECKF(r.mind.measure().tips() == 0 && !r.marked("tip exp=") && sweep_ticks >= 235, "%u tips, %u ticks",
             r.mind.measure().tips(), sweep_ticks);
      CHECK(r.mind.measure().script().tick() == max_ticks());
    }
  }
}

}  // namespace

int main() {
  return run_cases("measure", {
      CASE(test_script),
      CASE(test_sweeps_cross),
      CASE(test_tip_cuts_the_sweep),
      CASE(test_full_run),
      CASE(test_stops),
      CASE(test_fall_and_tilt),
      CASE(test_refusals),
      CASE(test_tip),
      CASE(test_lean_is_not_a_tip),
  });
}
