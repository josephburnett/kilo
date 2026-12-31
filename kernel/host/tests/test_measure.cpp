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
#include "proto/kilo_names.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;
using namespace kilo::measure;

namespace {

static const planner::BodyModel kBody;  // Kilo's body: the (frozen) model as built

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
  static const planner::BodyModel& m = kBody;
  Script s(m);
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
    const Step& now = s.at(t.step);
    if (tip_exp != nullptr && !std::strcmp(kExperimentTable[now.exp].name, tip_exp) && !std::strcmp(now.phase, phase) &&
        t.into == at)
      CHECK(s.tip((uint32_t)out.size()));
    out.push_back(t);
  }
  return out;
}

void test_script() {
  const planner::BodyModel m;
  CHECK(std::fabs(m.stance_height(KILO_GAIT_STANCE_H_256) - home_z(m)) < (real)0.5);
  const Script s(m);
  const int n = s.steps();
  std::vector<Tick> all = played();
  CHECK(all.size() == s.max_ticks() && all.back().step == n - 1);
  int sweeps = 0;
  for (size_t i = 1; i < all.size(); i++) {
    CHECK(all[i].step == all[i - 1].step || (all[i].step == all[i - 1].step + 1 && all[i].into == 0));
    for (int k = 0; k < 4; k++) {
      // a sweep creeps, everything else ramps: no foot jumps (a stair is its 6 mm in two ticks, a lift 5 in three)
      int dx = std::abs(all[i].pose.x[k] - all[i - 1].pose.x[k]), dz = std::abs(all[i].pose.z[k] - all[i - 1].pose.z[k]);
      CHECKF(dx <= (s.at(all[i].step).kind == StepKind::Sweep ? 1 : 6) && dz <= 6, "tick %zu: %d %d mm", i, dx, dz);
    }
  }
  for (int e = 0; e < kExperiments; e++) {
    const Experiment& ex = kExperimentTable[e];
    if (ex.lifted < 0) continue;
    // each sweep starts on the three feet the lifted one leaves, and ends tipped onto it by what the table says
    const Tick *a = nullptr, *b = nullptr;
    for (const Tick& t : all) {
      if (s.at(t.step).exp != e || s.at(t.step).kind != StepKind::Sweep) continue;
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
  const Script s(kBody);
  auto sweep = [&](const std::vector<Tick>& all, const char* exp) {
    std::vector<int> x;
    for (const Tick& t : all)
      if (s.at(t.step).kind == StepKind::Sweep && !std::strcmp(kExperimentTable[s.at(t.step).exp].name, exp))
        x.push_back(t.pose.x[0]);
    return x;
  };
  std::vector<int> whole = sweep(played(), "edge_lf"), cut = sweep(played("edge_lf", "sweep", 30), "edge_lf");
  CHECK(cut.size() < whole.size() && std::abs(cut.back() - cut[30]) == kBody.measure.tip_extra_mm);
  // he tipped as the foot came up: only the last few millimetres are swept
  std::vector<int> up = sweep(played("edge_rf", "lifted", 3), "edge_rf");
  CHECK(up.size() == (size_t)(kBody.measure.tip_extra_mm * kBody.measure.ticks_per_mm));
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
  // What the flight recorder holds of a kind.
  template <class T>
  std::vector<Found<T>> found(uint8_t kind) {
    return all<T>(records(), kind);
  }
  bool ended(uint8_t reason) {
    const auto e = found<kilo_rec_measure_end_t>(KILO_WALK_RECORD_MEASURE_END);
    return !e.empty() && e.back().v.reason == reason;
  }
  // The first baseline is of the front left foot, settled level; how far he leaned with it lifted, 0.01 deg of pitch.
  int lifted_pitch() {
    const auto b = found<kilo_rec_measure_base_t>(KILO_WALK_RECORD_MEASURE_BASE);
    if (b.empty() || b[0].text.at(0) != "edge_lf" || b[0].v.settle_pitch != 0 || b[0].v.settle_roll != 0) return -1;
    return b[0].v.lifted_pitch;
  }
  bool tipped_lf() {
    for (const auto& t : found<kilo_rec_measure_tip_t>(KILO_WALK_RECORD_MEASURE_TIP))
      if (t.text.at(0) == "edge_lf") return true;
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
  CHECK(r.recs().key("C5", KILO_KEY_OUTCOME_DONE) == 2 && r.recs().asked(KILO_REQUEST_WHAT_MEASURE, true) == 1);
  r.run_ms(1000);
  const Goal* b = r.goal(KILO_MSG_SET_BALANCE);
  CHECK(b != nullptr && b->payload[0] == 0);  // the balance off while it measures
  CHECK(r.goal(KILO_MSG_SET_POSTURE) == nullptr && r.body.mode == KILO_MODE_STREAM);
  for (int i = 0; i < 1500 && r.measuring(); i++) r.run_ms(100);
  CHECKF(!r.measuring(), "still measuring after 150 s");
  // the body did what the model said: every sweep tipped where the model has its crossing, and ended early
  uint32_t ticks = r.mind.measure().script().tick(), most = r.mind.measure().script().max_ticks();
  CHECKF(r.mind.measure().ended_ok() && r.mind.measure().tips() == 8, "%s, %u tips", r.mind.measure().ended(),
         r.mind.measure().tips());
  CHECKF(ticks < most - 500 && ticks * 20 <= 120000, "%u ticks of %u", ticks, most);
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
    seq = seq && (uint16_t)(a.tick + 1) == c.tick && (c.flags & ~KILO_POSE_FLAGS_LAST) == 0;
    for (int k = 0; k < 4; k++)
      ranges = ranges && c.leg[2 * k] >= -240 && c.leg[2 * k] <= 240 && c.leg[2 * k + 1] >= 120 &&
               c.leg[2 * k + 1] <= 380 && c.leg[2 * k] % 4 == 0 && c.leg[2 * k + 1] % 4 == 0;
  }
  CHECK(seq && ranges);
  std::vector<Sent> ss = r.body.of(KILO_MSG_SET_STREAM);
  // (the first is the boot reading's, link/body_reading.h); JOINTS and IMU_RAW kept once a second throughout
  CHECK(ss.size() >= 3 && ss[ss.size() - 2].payload[0] == 1 && ss.back().payload[0] == KILO_TELEMETRY_DEFAULT_DIV);
  for (const Sent& s : ss) CHECK(s.payload[1] == kSpec.loops.feed.joints_div && s.payload[2] == kSpec.loops.feed.imu_raw_div);
  // the end: STAND, the balance goal as it was
  const Goal* p = r.goal(KILO_MSG_SET_POSTURE);
  CHECK(p != nullptr && p->payload[1] == KILO_POSTURE_STAND);
  // the body, its STANCE and its STAND asked of the one request path as the self-measurement's, the postures unchecked
  CHECK(r.mind.requests().asked(request::Asker::Measure) == 3 && r.mind.requests().unchecked() >= 2);
  // the stream's last key says it is the last, and no other does
  const std::vector<Sent> keys = r.body.of(KILO_MSG_POSE);
  for (size_t i = 0; i < keys.size(); i++)
    CHECKF(((keys[i].payload[3] & KILO_POSE_FLAGS_LAST) != 0) == (i + 1 == keys.size()), "key %zu of %zu", i, keys.size());
  // its STANCE, the board's own change from STAND, followed on the model as it went: he stays on his feet, and it is said
  const std::vector<Rec> rs = r.records();
  bool stance = false;
  for (size_t i = 0; i + 2 < rs.size(); i++) {
    if (rs[i].kind != KILO_WALK_RECORD_FORESEE || std::strcmp(kilo_posture_name(KILO_POSTURE_STANCE), texts(rs[i], sizeof(kilo_rec_foresee_t))[0].c_str()) != 0) continue;
    const auto says = fields<kilo_rec_foreseen_t>(rs[i + 1]);
    const auto check = fields<kilo_rec_check_t>(rs[i + 2]);
    CHECK(rs[i + 1].kind == KILO_WALK_RECORD_FORESEEN && rs[i + 2].kind == KILO_WALK_RECORD_CHECK);
    CHECKF(says.frames == 1 && says.margin > 0 && check.refused == KILO_MOVE_CHECK_NONE && !(check.found & KILO_MOVE_FOUND_TIPS),
           "frames %u margin %d found %u", says.frames, says.margin, check.found);
    stance = true;
  }
  CHECK(stance);
  b = r.goal(KILO_MSG_SET_BALANCE);
  CHECK(b != nullptr && b->payload[0] == 1);
  // the run in the flight recorder
  r.run_ms((uint32_t)(record::Recorder::kPostRollUs / 1000) + 200);
  const record::Run* run = r.mind.recorder().find(1);
  CHECK(run != nullptr && run->kind == KILO_RUN_KIND_TRICK && (run->flags & KILO_WALK_FLAGS_ENDED_OK) &&
        !(run->flags & KILO_WALK_FLAGS_RECORDING));
  if (run != nullptr) CHECKF(std::string(run->text, run->text_len) == "measure=self end=DONE", "%.*s", run->text_len, run->text);
  // which script and its tip rule; every step with the tick it began on; each sweep's two baselines and its tip
  const auto begun = r.found<kilo_rec_measure_begin_t>(KILO_WALK_RECORD_MEASURE_BEGIN);
  CHECK(begun.size() == 1);
  if (begun.size() == 1) {
    const kilo_rec_measure_begin_t& m = begun[0].v;
    CHECK(m.run == 1 && m.script == 3 && m.tip_rise == 150 && m.tip_jump == 100 && m.tip_jump_ticks == 8 &&
          m.tip_base_ticks == 10 && m.tip_up_pct == 60 && m.battery_mv > 0 && m.mass > 0);
  }
  const auto steps = r.found<kilo_rec_measure_step_t>(KILO_WALK_RECORD_MEASURE_STEP);
  CHECK((int)steps.size() == r.mind.measure().script().steps() && steps[0].v.step == 0 && steps[0].v.at == 0 &&
        steps[0].text.at(0) == "level" && steps[0].text.at(1) == "level");
  const auto tips = r.found<kilo_rec_measure_tip_t>(KILO_WALK_RECORD_MEASURE_TIP);
  CHECK(tips.size() == 8 && r.found<kilo_rec_measure_base_t>(KILO_WALK_RECORD_MEASURE_BASE).size() == 8);
  for (const auto& t : tips) CHECK(t.text.at(2) == "tip");
  CHECK(r.ended(KILO_MEASURE_END_DONE));
}

void test_stops() {
  struct Case {
    uint16_t key;
    const char* grid;
    int posture;  // the posture goal after
  } cases[] = {
      {0x02, "B6", KILO_POSTURE_STAND},
      {0x90, "C5", KILO_POSTURE_STAND},
      {0xA2, "A7", KILO_POSTURE_REST},
      {0xE2, "C7", KILO_POSTURE_STAND},
      // every other key stops it too, then does its own action once it has ended (a key always
      // does what it says): A4 walks (no posture goal: -1), C1 has none, B2 kicks
      {0x68, "A4", -1},
      {0x52, "C1", KILO_POSTURE_STAND},
      {0x38, "B2", -2},
  };
  for (const Case& c : cases) {
    Rig r(cfg());
    r.start();
    r.measure_keys();
    r.run_ms(4000);
    CHECK(r.measuring());
    size_t feet = r.body.count(KILO_MSG_POSE);
    r.key(c.key, 60);
    const int done = std::strcmp(c.grid, "C1") == 0 ? KILO_KEY_OUTCOME_NO_ACTION : KILO_KEY_OUTCOME_DONE;
    auto over = [&] { return r.recs().keys.back().grid == c.grid && r.recs().last(c.grid, done); };
    for (int i = 0; i < 200 && (r.mind.remote().busy() || !over()); i++) r.run_ms(40);  // (after its end; a trick is made first)
    CHECKF(over(), "key %s: its outcome", c.grid);
    CHECKF(!r.measuring(), "key 0x%02x: still measuring", c.key);
    CHECK(!r.mind.measure().ended_ok());
    CHECK(r.ended(KILO_MEASURE_END_STOPPED));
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
    CHECK(!r.mind.measure().ended_ok());
    CHECK(r.ended(KILO_MEASURE_END_STOPPED));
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
    CHECK(!r.measuring() && r.ended(KILO_MEASURE_END_FELL));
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
    CHECK(!r.measuring() && r.ended(KILO_MEASURE_END_TILTED));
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
    CHECK(!r.measuring() && r.ended(KILO_MEASURE_END_OFF_MODEL));
  }
}

void test_refusals() {
  struct Case {
    const char* name;
    std::function<void(Rig&)> before;  // before the start (the battery at rest is the last 20 s' highest)
    std::function<void(Rig&)> set;     // after standing
    int reason;
  } cases[] = {
      {"battery", [](Rig& r) { r.body.batt_mv = 7300; }, [](Rig&) {}, KILO_KEY_REASON_BATTERY},
      {"usb", [](Rig& r) { r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY; }, [](Rig&) {},
       KILO_KEY_REASON_USB_POWER},
      {"tilted", [](Rig&) {}, [](Rig& r) { r.body.pitch = 12 * 16; r.run_ms(1100); },
       KILO_KEY_REASON_NOT_LEVEL},
      {"moving", [](Rig&) {},
       [](Rig& r) {
         r.each = [](Rig& q) { q.body.roll = (int16_t)((q.body.tick / 5) % 2 ? 4 * 16 : 0); };
         r.run_ms(1100);
       },
       KILO_KEY_REASON_NOT_LEVEL},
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
    const auto last = r.found<kilo_rec_key_t>(KILO_WALK_RECORD_KEY).back();
    CHECKF(!r.measuring() && last.text.at(0) == "C5" && last.v.outcome == KILO_KEY_OUTCOME_REFUSED &&
               last.v.reason == c.reason,
           "%s: %s", c.name, last.text.at(2).c_str());
    CHECK(r.body.count(KILO_MSG_POSE) == 0 && r.mind.recorder().runs_total() == 0);
    // the battery's refusal has its own eye signal (three orange flashes); the others the plain purple
    bool battery = std::string(c.name) == "battery";
    CHECKF(r.signals(signals::Signal::RefusedBattery) == battery && r.signals(signals::Signal::Refused) == !battery,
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
  CHECK(r.tipped_lf() && r.lifted_pitch() == 0);
  CHECKF(r.mind.measure().script().tick() < r.mind.measure().script().max_ticks() - 100, "%u of %u ticks", r.mind.measure().script().tick(),
         r.mind.measure().script().max_ticks());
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
    CHECK(r.lifted_pitch() >= 80 && r.lifted_pitch() < 90);
    if (jump) {
      CHECKF(r.mind.measure().tips() == 1 && r.tipped_lf() && sweep_ticks < 100, "%u tips, %u ticks",
             r.mind.measure().tips(), sweep_ticks);
    } else {
      CHECKF(r.mind.measure().tips() == 0 && r.found<kilo_rec_measure_tip_t>(KILO_WALK_RECORD_MEASURE_TIP).empty() && sweep_ticks >= 235, "%u tips, %u ticks",
             r.mind.measure().tips(), sweep_ticks);
      CHECK(r.mind.measure().script().tick() == r.mind.measure().script().max_ticks());
    }
  }
}

}  // namespace

// ---- the head's slow sweep (measure/head_sweep.h) ------------------------------------------------
// Each look asked at its time, the last one straight ahead; stopped early it is taken straight ahead and sight let go.
void test_head_sweep() {
  struct Host final : SweepHost {
    std::vector<SweepLook> looks;
    std::vector<bool> sight;
    bool refuse_sight = false;
    int refuse_from = 1000;
    bool sweep_look(const SweepLook& l) override {
      if ((int)looks.size() >= refuse_from) return false;
      looks.push_back(l);
      return true;
    }
    bool sweep_sight(bool on) override {
      sight.push_back(on);
      return !refuse_sight;
    }
  };
  const ModelNumbers n;
  SweepLook script[kSweepLooks];
  head_sweep(n, script);
  {
    Host h;
    HeadSweep s(n, h);
    CHECK(!s.on() && s.begin(1000000) == nullptr && s.on() && h.looks.size() == 1 && h.sight == std::vector<bool>{true});
    CHECK(s.begin(1000001) != nullptr && h.looks.size() == 1);  // (one at a time)
    uint64_t now = 1000000;
    for (int i = 0; i < kSweepLooks; i++) {
      CHECKF(h.looks.size() == (size_t)i + 1 && h.looks[(size_t)i].pan == script[i].pan && h.looks[(size_t)i].tilt == script[i].tilt &&
                 h.looks[(size_t)i].dps == n.loops.measure.sweep_dps, "look %d", i);
      s.poll(now + (uint64_t)(script[i].for_s * 1e6) - 1000);
      CHECKF(h.looks.size() == (size_t)i + 1 && s.on(), "look %d is given its time", i);
      now += (uint64_t)(script[i].for_s * 1e6);
      s.poll(now);
    }
    CHECK(!s.on() && h.looks.size() == (size_t)kSweepLooks && h.looks.back().pan == 0 && h.looks.back().tilt == 0);
    CHECK((h.sight == std::vector<bool>{true, false}));
    s.poll(now + 100000000), s.stop();
    CHECK(h.looks.size() == (size_t)kSweepLooks && h.sight.size() == 2);  // (over is over)
  }
  {  // stopped in the middle: straight ahead, slowly, and sight no longer in use for it
    Host h;
    HeadSweep s(n, h);
    CHECK(s.begin(5) == nullptr);
    s.stop();
    CHECK(!s.on() && h.looks.size() == 2 && h.looks[1].pan == 0 && h.looks[1].tilt == 0 && h.looks[1].dps == n.loops.measure.sweep_dps);
    CHECK((h.sight == std::vector<bool>{true, false}));
  }
  {  // a look refused ends it; sight refused: it does not begin, and nothing moves
    Host h;
    h.refuse_from = 3;
    HeadSweep s(n, h);
    CHECK(s.begin(5) == nullptr);
    for (uint64_t now = 5; s.on() && now < 600000000; now += 1000000) s.poll(now);
    CHECK(!s.on() && h.looks.size() == 3 && h.sight.back() == false);
    Host none;
    none.refuse_sight = true;
    HeadSweep t(n, none);
    CHECK(t.begin(5) != nullptr && !t.on() && none.looks.empty());
  }
}

// In the Mind: asked as the laptop asks a trick. A look goes out as SET_HEAD at the speed asked; with nothing to look at
// pictures (this rig has no camera) the sweep is refused and the head stays.
void test_head_sweep_in_the_mind() {
  Rig r(cfg());
  r.start();
  r.stand();
  // (the head is held where his posture has it, said again while it stands: what must not change is where it is asked)
  const auto asked = [&] {
    const Goal* g = r.mind.link().goal(KILO_MSG_SET_HEAD);
    return g != nullptr ? std::string((const char*)g->payload, g->len) : std::string();
  };
  const std::string before = asked();
  const size_t heads = r.body.count(KILO_MSG_SET_HEAD);
  const char* why = r.mind.laptop_trick("head_sweep");
  r.run_ms(300);
  CHECKF(why != nullptr && !r.mind.sweeping() && asked() == before, "no camera: %s", why ? why : "begun");
  CHECK(r.mind.sweep_look({20, -10, 15, 1}));
  r.run_ms(200);
  const auto sent = r.body.of(KILO_MSG_SET_HEAD);
  CHECK(sent.size() > heads);  // (a goal: said again while it stands)
  kilo_set_head_t h;
  memcpy(&h, sent.back().payload.data(), sizeof h);
  CHECKF(h.pan == 20 * 16 && h.tilt == -10 * 16 && h.max_speed_dps == 15 && h.mode == KILO_HEAD_MODE_HOLD, "%d %d at %u", h.pan, h.tilt, h.max_speed_dps);
  CHECK(r.body.count(KILO_MSG_POSE) == 0);  // (his legs are nobody's for it)
}

int main() {
  test_head_sweep();
  test_head_sweep_in_the_mind();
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
