// The self-measurement routine (measure/): the script against the model it was laid out on (the frozen one, as
// this test is built; its poses' safety on Kilo's own body is a requirement: test_requirements.cpp), and C5 twice in
// the whole Mind on a scripted body: a run to its end (the stream, the balance off and back, the run in the flight
// recorder, STAND), every key stopping it, a fall, the refusals (battery, USB, not standing, not level, not still),
// a tip cutting a sweep short, a tripod's lean that is not a tip, and the stop on a tilt.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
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

// ---- the script against the model ---------------------------------------------------------------
struct Tick {
  Pose pose;
  int step;
  uint32_t into;
  planner::Attitude rest;
  uint8_t support;
};

// The script on the frozen model, tip (an experiment, a tick into its step `phase`) told as Measure tells it.
std::vector<Tick> played(const char* tip_exp = nullptr, const char* phase = "", uint32_t at = 0) {
  static const planner::BodyModel m;
  const Step* st;
  steps(&st);
  Script s;
  std::vector<Tick> out;
  Tick t;
  bool first;
  uint8_t prev = 0xF;
  while (s.next(&t.pose, &first)) {
    t.step = s.step_index();
    t.into = s.into();
    real x[4], z[4];
    for (int k = 0; k < 4; k++) {
      x[k] = t.pose.x[k];
      z[k] = t.pose.z[k];
    }
    t.rest = rigid_rest(m, x, z, prev, &t.support);
    prev = t.support;
    const Step& now = st[t.step];
    if (tip_exp != nullptr && !std::strcmp(kExperimentTable[now.exp].name, tip_exp) && !std::strcmp(now.phase, phase) &&
        t.into == at)
      CHECK(s.tip((uint32_t)out.size()));
    out.push_back(t);
  }
  return out;
}

void test_script() {
  const planner::BodyModel m;
  CHECK(std::fabs(m.stance_height(KILO_GAIT_STANCE_H_256) - kHomeZ) < (real)0.5);
  const Step* st;
  int n = steps(&st);
  std::vector<Tick> all = played();
  CHECK(all.size() == max_ticks() && all.back().step == n - 1);
  int sweeps = 0;
  for (size_t i = 1; i < all.size(); i++) {
    CHECK(all[i].step == all[i - 1].step || (all[i].step == all[i - 1].step + 1 && all[i].into == 0));
    for (int k = 0; k < 4; k++) {
      // a sweep creeps, everything else ramps: no foot jumps (a stair is its 6 mm in two ticks, a lift 5 in three)
      int dx = std::abs(all[i].pose.x[k] - all[i - 1].pose.x[k]), dz = std::abs(all[i].pose.z[k] - all[i - 1].pose.z[k]);
      CHECKF(dx <= (st[all[i].step].kind == StepKind::Sweep ? 1 : 6) && dz <= 6, "tick %zu: %d %d mm", i, dx, dz);
    }
  }
  for (int e = 0; e < kExperiments; e++) {
    const Experiment& ex = kExperimentTable[e];
    if (ex.lifted < 0) continue;
    // each sweep starts on the three feet the lifted one leaves, and ends tipped onto it by what the table says
    const Tick *a = nullptr, *b = nullptr;
    for (const Tick& t : all) {
      if (st[t.step].exp != e || st[t.step].kind != StepKind::Sweep) continue;
      if (a == nullptr) a = &t;
      b = &t;
    }
    if (a == nullptr) {
      CHECKF(false, "%s: no sweep", ex.name);
      continue;
    }
    sweeps++;
    CHECKF(a->support == (0xF & ~(1u << ex.lifted)) && (b->support >> ex.lifted & 1), "%s: on %x, then %x", ex.name,
           a->support, b->support);
    real dp = b->rest.pitch - a->rest.pitch, dr = b->rest.roll - a->rest.roll;
    CHECKF(std::fabs(dp - ex.tip_pitch_a16 / (real)16) < (real)0.5 && std::fabs(dr - ex.tip_roll_a16 / (real)16) < (real)0.5,
           "%s: tips %.2f %.2f deg, the table %.2f %.2f", ex.name, (double)dp, (double)dr, ex.tip_pitch_a16 / 16.0,
           ex.tip_roll_a16 / 16.0);
  }
  CHECK(sweeps == 8);
}

void test_a_tip_ends_its_sweep() {
  const Step* st;
  steps(&st);
  auto sweep = [&](const std::vector<Tick>& all, const char* exp) {
    std::vector<int> x;
    for (const Tick& t : all)
      if (st[t.step].kind == StepKind::Sweep && !std::strcmp(kExperimentTable[st[t.step].exp].name, exp))
        x.push_back(t.pose.x[0]);
    return x;
  };
  std::vector<int> whole = sweep(played(), "edge_lf"), cut = sweep(played("edge_lf", "sweep", 30), "edge_lf");
  CHECK(cut.size() < whole.size() && std::abs(cut.back() - cut[30]) == kTipExtraMm);
  // he tipped as the foot came up: only the last few millimetres are swept
  std::vector<int> up = sweep(played("edge_rf", "lifted", 3), "edge_rf");
  CHECK(up.size() == (size_t)(kTipExtraMm * kTicksPerMm));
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
  bool ring_has(const char* t) {
    LogRing& r = mind.log();
    for (uint32_t s = r.first_seq(); s < r.next_seq(); s++) {
      const LogEntry* e = r.get(s);
      if (e != nullptr && std::strstr(e->text, t) != nullptr) return true;
    }
    return false;
  }
  // every MARK the flight recorder holds, in order
  std::vector<std::string> marks() {
    std::vector<std::string> out;
    const record::FlightStore& f = mind.recorder().flight();
    if (f.empty()) return out;
    for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) {
      const uint8_t* b = f.block(s);
      uint32_t used = f.used(s), p = KILO_RECORD_BLOCK_HEADER_SIZE;
      while (p + KILO_WALK_RECORD_HEADER_SIZE <= used) {
        kilo_walk_record_header_t rh;
        std::memcpy(&rh, b + p, sizeof rh);
        p += sizeof rh;
        if (rh.kind == KILO_WALK_RECORD_MARK) out.push_back(std::string((const char*)b + p, rh.len));
        p += rh.len;
      }
    }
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
  CHECK(r.ring_has("remote C5 (0x90, calibration posture): posture calib (C5 again: measure himself)"));
  CHECK(r.ring_has("remote C5 (0x90, calibration posture): standing, measuring (about 2 minutes; any key stops it)"));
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
  // the body, its STANCE and its STAND asked of the one request path as the self-measurement's, the postures unchecked
  CHECK(r.mind.requests().asked(request::Asker::Measure) == 3 && r.mind.requests().unchecked() >= 2);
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
  CHECK(r.ring_has("measure: done"));
}

void test_stops() {
  struct Case {
    uint16_t key;
    const char* line;
    int posture;  // the posture goal after
  } cases[] = {
      {0x02, "remote B6 (0x02, stand): measurement stopped, posture stand", KILO_POSTURE_STAND},
      {0x90, "remote C5 (0x90, calibration posture): measurement stopped: standing", KILO_POSTURE_STAND},
      {0xA2, "remote A7 (0xA2, sleep): measurement stopped, posture rest", KILO_POSTURE_REST},
      {0xE2, "remote C7 (0xE2, freeze): frozen (measurement stopped: standing)", KILO_POSTURE_STAND},
      // every other key stops it too, then does its own action once it has ended (a key always
      // does what it says): A4 walks (no posture goal: -1), C1 has none, B2 kicks
      {0x68, "remote A4 (0x68, trot): measurement stopped, walk forward (trot) 144.0 mm/s", -1},
      {0x52, "remote C1 (0x52, none): measurement stopped, no action on this key", KILO_POSTURE_STAND},
      {0x38, "remote B2 (0x38, kick): measurement stopped, kick started: from stand", -2},
  };
  for (const Case& c : cases) {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(4000);
    CHECK(r.measuring());
    size_t feet = r.body.count(KILO_MSG_POSE);
    r.key(c.key, 60);
    for (int i = 0; i < 2000 && !r.ring_has(c.line); i++) r.pass();  // (after its end; a trick is made first)
    CHECKF(r.ring_has(c.line), "key 0x%02x: no '%s'", c.key, c.line);
    CHECKF(!r.measuring(), "key 0x%02x: still measuring", c.key);
    CHECK(std::strncmp(r.mind.measure().ended(), "stopped by ", 11) == 0 && !r.mind.measure().ended_ok());
    CHECK(r.marked("end reason=STOPPED"));
    if (c.posture == -1) {  // the walk key: walking
      CHECK(r.mind.walker().active());
      continue;
    }
    if (c.posture == -2) {  // the trick key: playing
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
    CHECK(!r.measuring() && r.marked("end reason=ABORTED") && r.ring_has("tilted past 25 deg"));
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
    CHECK(!r.measuring() && r.ring_has("deg off the model's prediction"));
  }
}

void test_refusals() {
  struct Case {
    const char* name;
    std::function<void(Rig&)> before;  // before the start (the battery at rest is the last 20 s' highest)
    std::function<void(Rig&)> set;     // after standing
    const char* why;
  } cases[] = {
      {"battery", [](Rig& r) { r.body.batt_mv = 7300; }, [](Rig&) {}, "measure refused: battery 7300 mV at rest (needs 7400)"},
      {"usb", [](Rig& r) { r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY; }, [](Rig&) {},
       "measure refused: on USB power (no battery)"},
      {"tilted", [](Rig&) {}, [](Rig& r) { r.body.pitch = 12 * 16; r.run_ms(1100); },
       "measure refused: not level and still (pitch 12.00 roll 0.00"},
      {"moving", [](Rig&) {},
       [](Rig& r) {
         r.each = [](Rig& q) { q.body.roll = (int16_t)((q.body.tick / 5) % 2 ? 4 * 16 : 0); };
         r.run_ms(1100);
       },
       "measure refused: not level and still"},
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
    CHECKF(!r.measuring() && r.ring_has(c.why), "%s: no '%s'", c.name, c.why);
    if (!r.ring_has(c.why))
      for (const std::string& l : r.log.lines)
        if (l.find("remote B") != std::string::npos) std::printf("    %s\n", l.c_str());
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && r.mind.recorder().runs_total() == 0);
    // the battery's refusal has its own eye signal (three orange flashes); the others the plain purple
    bool battery = std::string(c.name) == "battery";
    CHECKF(r.ring_has(battery ? "signal refused_battery why=key refused: battery" : "signal refused why=key refused"),
           "%s: its signal", c.name);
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
      CASE(test_a_tip_ends_its_sweep),
      CASE(test_full_run),
      CASE(test_stops),
      CASE(test_fall_and_tilt),
      CASE(test_refusals),
      CASE(test_tip),
      CASE(test_lean_is_not_a_tip),
  });
}
