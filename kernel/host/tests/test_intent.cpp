// The state estimate and the intents (kernel/mind/intent/):
// 1. the estimate and the generated tables against the Python reference's vectors
//    (tests/intent_vectors.txt, made by tests/gen_intent_vectors.py from mind/kilo/intent);
// 2. the estimate in the Mind: it always runs, logs every change and counts it;
// 3. intents off (the default): the remote's posture keys latch SET_POSTURE as before;
// 4. the engine's moves (engine/posture.h) as the intents play them: staged where that keeps the
//    weight further inside, through STANDING between sitting and resting, at the tempo asked; worked out
//    a slice at a time (the same moves, the slices within budget, kept and made ahead), and in the Mind
//    a B6 whose way is not worked out yet waits for it with the link alive; a way the predictor says tips
//    him is set aside for the next best, and with none left there is no move, and why;
// 5. intents on, in the Mind against the scripted body: REST -> B6 plays the engine's move and ends STANDING;
//    a body that does not end where the model says (failed steps, then REST);
//    Kilo on his side (the commanded posture is not believed; the fall reflex is waited for);
//    LIMP (REST first); a walk key drops the intent.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <initializer_list>
#include "engine/stretch.h"
#include "engine_access.h"
#include "intent/estimate.h"
#include "intent/intent.h"
#include "power/battery.h"
#include "remote/client.h"
#include "state/activity.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "tests/moves.h"

using namespace kilo;
using namespace kilo::intent;

namespace {

// ---- 1. the vectors -------------------------------------------------------------------------
void test_vectors(const char* path) {
  FILE* f = std::fopen(path, "r");
  CHECKF(f != nullptr, "cannot open %s", path);
  if (f == nullptr) return;
  char line[512];
  Estimator est;
  const planner::BodyModel body;
  perception::Stillness still(body);
  int rows = 0, cs = 0, ss = 0, edges = 0, nexts = 0;
  while (std::fgets(line, sizeof line, f) != nullptr) {
    if (line[0] == '#') continue;
    int a[16];
    long long t, since;
    if (std::sscanf(line, "row %d %d %d %d %d %d", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]) == 6) {
      rows++;
      CHECK(a[0] < kRowCount);
      const Row& r = kRows[a[0]];
      CHECKF((int)r.state == a[1] && r.pitch == a[2] && r.roll == a[3] && r.tol_pitch == a[4] && r.tol_roll == a[5],
             "row %d", a[0]);
    } else if (std::sscanf(line, "c %d %d %d %d -> %d %d %d %d", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6],
                           &a[7]) == 8) {
      cs++;
      Answer ans = classify((int16_t)a[0], (int16_t)a[1], (Cmd)a[2], (State)a[3]);
      CHECKF((int)ans.state == a[4] && ans.confidence == a[5] && ans.err_pitch == a[6] && ans.err_roll == a[7],
             "classify(%d, %d, cmd %d, prev %d) = %d %d %d %d, Python %d %d %d %d", a[0], a[1], a[2], a[3],
             (int)ans.state, ans.confidence, ans.err_pitch, ans.err_roll, a[4], a[5], a[6], a[7]);
    } else if (std::strncmp(line, "seq ", 4) == 0) {
      est = Estimator();
      still = perception::Stillness(body);
    } else if (std::sscanf(line, "s %lld %d %d %d %d %d %d %d -> %d %d %d %lld %d %d", &t, &a[0], &a[1], &a[2], &a[3],
                           &a[4], &a[5], &a[6], &a[7], &a[8], &a[9], &since, &a[10], &a[11]) == 14) {
      ss++;
      kilo_telemetry_t tm{};
      tm.pitch = (int16_t)a[0];
      tm.roll = (int16_t)a[1];
      tm.rate_pitch = (int16_t)a[2];
      tm.rate_roll = (int16_t)a[3];
      tm.rate_yaw = (int16_t)a[4];
      still.on_telemetry((uint64_t)t, tm);
      Sample s = {(uint64_t)t, tm.pitch, tm.roll, still.for_us(perception::Still::Rest, (uint64_t)t), (uint8_t)a[5],
                  (Cmd)a[6]};
      bool ch = est.feed(s);
      const Estimate& e = est.estimate();
      CHECKF((int)ch == a[7] && (int)e.state == a[8] && e.confidence == a[9] && (long long)e.since_us == since &&
                 e.err_pitch == a[10] && e.err_roll == a[11],
             "sample at %lld: %d %s %d since %lld err %d %d; Python %d state %d %d since %lld err %d %d", t, (int)ch,
             state_name(e.state), e.confidence, (long long)e.since_us, e.err_pitch, e.err_roll, a[7], a[8], a[9],
             since, a[10], a[11]);
    } else if (std::sscanf(line, "edge %d %d %d %d %d", &a[0], &a[1], &a[2], &a[3], &a[4]) == 5) {
      edges++;
      CHECK(a[0] < kEdgeCount);
      const Edge& e = kEdges[a[0]];
      CHECKF((int)e.from == a[1] && (int)e.to == a[2] && (int)e.kind == a[3] && e.posture == a[4], "edge %d", a[0]);
    } else if (std::sscanf(line, "next %d %d %d %d", &a[0], &a[1], &a[2], &a[3]) == 4) {
      nexts++;
      CHECK(a[0] < kStates);
      for (int g = 0; g < kGoals; g++) CHECKF(kNext[a[0]][g] == a[1 + g], "next %d %d", a[0], g);
    }
  }
  std::fclose(f);
  CHECKF(rows == kRowCount && cs > 5000 && ss > 800 && edges == kEdgeCount && nexts == kStates,
         "vectors read: %d rows, %d classify, %d samples, %d edges, %d next", rows, cs, ss, edges, nexts);
}

// Every table entry leads somewhere sensible: following kNext from any state reaches the goal within
// kMaxSteps, never through MOVING; a side or his back by a Right edge (the engine's get-up, meaning to end
// STANDING), nose or tail down nothing; up and on within four steps.
void test_table() {
  for (int s = 0; s < kStates; s++) {
    for (int g = 0; g < kGoals; g++) {
      State st = (State)s, goal = kGoalStates[g];
      if (st == State::Moving || st == State::OnEnd) {
        CHECK(kNext[s][g] == -1);
        continue;
      }
      int steps = 0;
      while (st != goal && steps <= Intent::kMaxSteps) {
        int idx = kNext[(int)st][g];
        CHECKF(idx >= 0 && idx < kEdgeCount, "no step from %s to %s", state_name(st), state_name(goal));
        if (idx < 0) break;
        const Edge& e = kEdges[idx];
        CHECK(e.from == st && e.to != State::Moving);
        if (fallen(st)) CHECK(e.kind == EdgeKind::Right && e.to == State::Standing);
        if (e.kind == EdgeKind::Engine) CHECK(!fallen(e.from) && e.from != State::Unknown);
        st = e.to;
        steps++;
      }
      CHECKF(st == goal && steps <= 4, "%s to %s: %d steps", state_name((State)s), state_name(goal), steps);
    }
  }
}

// ---- the Mind against a scripted body that plays the tricks' POSE streams ------------------------
constexpr int16_t kDeg = 16;

struct Rig : MindRig {
  size_t seen = 0;          // body.sent read so far
  bool playing = false;     // a POSE stream is on (the first key started it; a SET_POSTURE ends it)
  int stops = 0;            // streams ended by a SET_POSTURE before their last key's tick
  uint16_t last_key = 0;    // the tick of the last POSE key seen
  bool obey = true;         // the body ends a move, and takes a posture, at the attitude the model predicts
  int16_t stuck_pitch = 0, stuck_roll = 0;   // ...else here
  int plays = 0;
  int last_posture = -1;    // the SET_POSTURE code last seen (the goal is refreshed at 5 Hz: only a change moves him)

  Rig() : MindRig(remote_cfg()) { body.posture_model = false; }  // (attitude_of() below scripts it)
  explicit Rig(const MindConfig& c, bool listener = false) : MindRig(c, listener) { body.posture_model = false; }
  void attitude_of(uint8_t posture) {
    if (!obey) {
      body.pitch = stuck_pitch;
      body.roll = stuck_roll;
      return;
    }
    for (int i = 0; i < kRowCount; i++)
      if (posture_of(kRows[i].state) == posture) {
        body.pitch = kRows[i].pitch;
        body.roll = kRows[i].roll;
      }
    if (posture == KILO_POSTURE_STANCE) body.pitch = body.roll = 0;
  }
  void pass() override {
    MindRig::pass();
    for (; seen < body.sent.size(); seen++) {
      const Sent& s = body.sent[seen];
      if (s.type == KILO_MSG_POSE && s.payload.size() == sizeof(kilo_pose_t)) {
        kilo_pose_t k;
        std::memcpy(&k, s.payload.data(), sizeof k);
        last_key = k.tick;
        if (!playing) {
          playing = true;
          plays++;
          if (obey && body.mode != KILO_MODE_FALLEN) body.pitch = body.roll = 0;  // the keys carry the attitude now
          body.mode = KILO_MODE_STREAM;  // (from FALLEN too: a FALL_OK stream takes the joints)
          last_posture = -1;
        }
        continue;
      }
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && playing) {
        // the trick's end posture ends the stream: the body takes it
        playing = false;
        if ((int16_t)(last_key - body.tick) > 0) stops++;
        body.mode = KILO_MODE_IDLE;
        last_posture = s.payload[1];
        attitude_of(s.payload[1]);
        continue;
      }
      if (s.type == KILO_MSG_SET_POSTURE && s.payload.size() == 4 && !playing && body.mode != KILO_MODE_FALLEN &&
          s.payload[1] != last_posture) {
        last_posture = s.payload[1];
        if (s.payload[1] == KILO_POSTURE_LIMP) {
          body.mode = KILO_MODE_LIMP;
        } else {
          body.mode = KILO_MODE_IDLE;
          attitude_of(s.payload[1]);
        }
      }
    }
  }
  State state() { return mind.estimator().state(); }
  // The body put into a posture without the mind's doing (the start of a test).
  void put(uint8_t posture, const char* name) {
    test::latch_posture(mind.link(), name);
    run_ms(1500);
    (void)posture;
  }
};

void test_estimate_in_the_mind() {
  Rig r;
  r.attach_recorder();
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  CHECKF(r.state() == State::Standing, "state %s", state_name(r.state()));
  CHECK(r.log.has("state estimate on; stand, sit and rest are the engine's moves"));
  CHECK(r.log.has("-> STANDING (pitch +2.3 roll +0.5, asked stand, confidence 100)"));
  // on his left side while told to stand: the commanded posture is not the answer
  r.body.roll = 88 * kDeg;
  r.run_ms(1500);
  CHECKF(r.state() == State::OnLeftSide, "state %s", state_name(r.state()));
  CHECK(r.log.has("state: STANDING -> ON_LEFT_SIDE (pitch +2.3 roll +88.0, asked stand, confidence 90)"));
  r.body.roll = -92 * kDeg;
  r.run_ms(1500);
  CHECK(r.state() == State::OnRightSide);
  r.body.roll = 0;
  r.body.pitch = -27 * kDeg;  // he sits, told to stand
  r.run_ms(1500);
  CHECK(r.state() == State::Sitting && r.mind.estimator().estimate().confidence < 60);
  // the metrics lines (the two before the card calls' and the stages')
  char line[256];
  uint32_t n = r.mind.metric_lines();
  r.mind.metric_line(n - 4, line, 201);
  CHECKF(std::strncmp(line, "state: now=SITTING ", 19) == 0 && std::strstr(line, " ON_LEFT_SIDE=1") != nullptr &&
             std::strstr(line, " STANDING=1") != nullptr,
         "%s", line);
  r.mind.metric_line(n - 3, line, 201);
  CHECKF(std::strncmp(line, "intents: asked=0 reached=0 ", 27) == 0, "%s", line);
  CHECK(!r.mind.intent().active() && r.plays == 0);
}

// The engine's moves between the postures (engine/posture.h), from each posture to each other.
void test_engine_moves() {
  planner::BodyModel m;
  engine::PostureMove mv;
  engine::PostureGoal g;
  const uint8_t ps[3] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};
  for (uint8_t a : ps)
    for (uint8_t b : ps) {
      if (a == b) continue;
      g.posture = b;
      g.tempo = 1;
      CHECKF(mv.build_from(m, a, g), "%s to %s: %s", engine::posture_word(a), engine::posture_word(b),
             mv.why() != nullptr ? mv.why() : "-");
      const tricks::Trick& t = mv.trick();
      engine::Joints to;
      engine::posture_joints(b, &to);
      // it ends exactly in the posture (the body then holds it: no move), stops past 25 deg of roll
      for (int k = 0; k < engine::kJoints; k++) CHECK(t.frames[t.n_frames - 1].ang[k] == (int8_t)to.a[k]);
      CHECK(t.end_posture == b && t.flags == 0 && tricks::trick_problem(t) == nullptr);
      CHECKF(mv.margin() >= engine::kPostureMarginMm && mv.margin() >= mv.direct_margin(), "%s to %s: %d mm",
             engine::posture_word(a), engine::posture_word(b), (int)mv.margin());
      // what the moves ask past what a joint reaches (the intent's travel_check, known before it is sent):
      // only REST's left front knee, -45 where its servo (zero 141) stops at -32.3; nothing else
      engine::TravelCut cut = engine::travel_cut(m, engine::Servos::Reseated, t, false);
      bool rest = a == KILO_POSTURE_REST || b == KILO_POSTURE_REST;
      CHECKF(rest ? cut.frame >= 0 && tricks::kCanonical[cut.k] == 12 && cut.asked == -45 &&
                        cut.reached > (planner::real)-32.4 && cut.reached < (planner::real)-32.2
                  : cut.frame < 0,
             "%s to %s: frame %d joint %d asked %.1f reaches %.1f", engine::posture_word(a), engine::posture_word(b),
             cut.frame, cut.k, (double)cut.asked, (double)cut.reached);
      // the tempo: half the pace takes twice as long, the same way
      uint32_t t1 = 0, t2 = 0;
      tricks::total_ticks(t, tricks::kSpeedUnity, &t1);
      g.tempo = (planner::real)0.5;
      CHECK(mv.build_from(m, a, g));
      tricks::total_ticks(mv.trick(), tricks::kSpeedUnity, &t2);
      CHECKF(t2 >= 2 * t1 - 2 && t2 <= 2 * t1 + 2, "%u then %u ticks", (unsigned)t1, (unsigned)t2);
    }
  // stand <-> sit: all at once, as the body's own change, over its 25 ticks
  g.posture = KILO_POSTURE_SIT;
  g.tempo = 1;
  CHECK(mv.build_from(m, KILO_POSTURE_STAND, g) && mv.stages() == 1 && mv.trick().frames[0].dur == 25);
  // up from REST: the hind legs first (the body's own all-at-once comes within 4 mm of the edge)
  g.posture = KILO_POSTURE_STAND;
  CHECK(mv.build_from(m, KILO_POSTURE_REST, g) && mv.stages() == 2 && mv.direct_margin() < 4);
  CHECKF(std::strncmp(mv.plan_text(), "hind shoulders+hind knees, then front", 37) == 0, "%s", mv.plan_text());
  // down to REST: the front first; between sitting and resting: through standing, in one move
  g.posture = KILO_POSTURE_REST;
  CHECK(mv.build_from(m, KILO_POSTURE_STAND, g) && mv.stages() == 2);
  CHECK(mv.build_from(m, KILO_POSTURE_SIT, g) && mv.via() == KILO_POSTURE_STAND && mv.stages() == 3);
  g.posture = KILO_POSTURE_SIT;
  CHECK(mv.build_from(m, KILO_POSTURE_REST, g) && mv.via() == KILO_POSTURE_STAND && mv.stages() == 3);
}

// The planner takes a way only if the predictor (engine/predict.h, five models) says it holds. With Kilo's
// uncertainty (the centre of mass 3 mm off) no way the nominal model keeps kPostureMarginMm (7.5 mm) inside
// was found to tip in a corner: not the six moves between the postures on the centre of mass moved -6..+3 mm
// forward and -3..+3 mm to the side, nor some 4500 moves between random poses on it moved up to 12 mm. So
// these cases are made with the corners further off (PostureMove::judge_uncertainty) and the centre of mass
// placed where they arise; the predictor and what counts as tipping are Kilo's own.
void test_the_way_holds_in_every_model() {
  using engine::Joints;
  static engine::PostureMove nominal, judged, sliced;
  engine::PostureGoal g;
  // 1. from STAND to a crouch (the joints below), the centre of mass 12 mm back (Kilo's: 3), the corners 11 mm
  // off: the nominal model's best way tips him onto his left front shoulder with the centre of mass to the
  // left; the planner sets it aside and takes the next best, which holds in all five models
  {
    planner::BodyModel m;
    m.com_dx_mm = -12;
    m.com_dy_mm = 0;
    Joints from, to;
    engine::posture_joints(KILO_POSTURE_STAND, &from);
    const planner::real a[engine::kJoints] = {0, 0, 0, 1, 1, 12, -69, 58, 28, -10, -57};
    for (int k = 0; k < engine::kJoints; k++) to.a[k] = a[k];
    g.posture = KILO_POSTURE_STAND;
    nominal = engine::PostureMove();
    judged = engine::PostureMove();
    CHECK(nominal.build_to(m, from, to, g) && nominal.way().refused == 0);  // Kilo's 3 mm: it holds
    // the nominal best, judged 11 mm off: it tips (the same predictor, the same trick)
    static engine::Predictor pr;
    CHECK(pr.ask(m, nominal.trick(), false, &from, true, 11) == engine::PlanState::Planning &&
          pr.plan(engine::kAllSteps) == engine::PlanState::Ready && pr.result().tips && pr.result().tip_model == 1);
    judged.judge_uncertainty(11);
    CHECKF(judged.build_to(m, from, to, g), "%s", judged.why() != nullptr ? judged.why() : "-");
    CHECKF(judged.way().refused == 1 && std::strcmp(judged.plan_text(), nominal.plan_text()) != 0 &&
               judged.margin() >= engine::kPostureMarginMm && judged.margin() <= nominal.margin(),
           "refused %d: %s (%.2f mm) against %s (%.2f mm)", judged.way().refused, judged.plan_text(),
           (double)judged.margin(), nominal.plan_text(), (double)nominal.margin());
    CHECKF(std::strstr(judged.way().why, "(the centre of mass 11 mm left)") != nullptr, "%s", judged.way().why);
    std::printf("posture: the best way (%s) tips him 11 mm off (%s); taken: %s, %.1f mm inside\n",
                nominal.plan_text(), judged.way().why, judged.plan_text(), (double)judged.margin());
    // what it takes holds there
    CHECK(pr.ask(m, judged.trick(), false, &from, true, 11) == engine::PlanState::Planning &&
          pr.plan(engine::kAllSteps) == engine::PlanState::Ready && !pr.result().tips);
    // a slice at a time: the same way, every slice within the pass's budget
    sliced = engine::PostureMove();
    sliced.judge_uncertainty(11);
    engine::PlanState s = sliced.ask_to(m, from, to, g);
    uint32_t worst = 0;
    while (s == engine::PlanState::Planning) {
      uint32_t w0 = engine::work().rest_steps;
      s = sliced.plan(m, engine::kPassRestSteps);
      uint32_t d = engine::work().rest_steps - w0;
      if (d > worst) worst = d;
    }
    CHECK(s == engine::PlanState::Ready && std::strcmp(sliced.plan_text(), judged.plan_text()) == 0 &&
          sliced.way().refused == 1);
    CHECKF(worst <= engine::kPassRestSteps + engine::kRestCallSteps, "a slice of %u rest steps", (unsigned)worst);
    std::printf("posture: with a way set aside, worked out in %u rest steps (%u judging the nominal best only)\n",
                (unsigned)sliced.plan_steps(), (unsigned)nominal.plan_steps());
  }
  // 2. up from REST, the centre of mass 3 mm forward and 3 mm left of Kilo's, the corners 9 mm off: the one
  // way that keeps the weight inside (the hind legs first) puts his nose down with the centre of mass forward.
  // No move, once, and why; asked again, the same answer at once (the way is kept with its verdict)
  {
    planner::BodyModel m;
    m.com_dx_mm += 3;
    m.com_dy_mm += 3;
    g.posture = KILO_POSTURE_STAND;
    judged = engine::PostureMove();
    judged.judge_uncertainty(9);
    CHECK(!judged.build_from(m, KILO_POSTURE_REST, g) && judged.state() == engine::PlanState::Failed);
    std::string why_s = judged.why() != nullptr ? judged.why() : "";
    const char* why = why_s.c_str();
    CHECKF(judged.way().refused == 1 &&
               std::strncmp(why, "every way there that keeps the weight inside tips him (1); the best: ", 69) == 0 &&
               std::strstr(why, "(the centre of mass 9 mm forward), his nose_l on the floor in frame 1") != nullptr,
           "%d: %s", judged.way().refused, why);
    std::printf("posture: no way: %s\n", why);
    CHECK(judged.ask_from(m, KILO_POSTURE_REST, g) == engine::PlanState::Failed && judged.plan_steps() == 0 &&
          judged.why() != nullptr && why_s == judged.why());
  }
}

// Worked out a slice at a time (engine/work.h): the same move as all at once, no slice over its budget;
// the six moves made ahead by warm() are then ready at once. The same for the stretch.
void test_sliced_planning() {
  planner::BodyModel m;
  const uint8_t ps[3] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};
  const uint32_t most = engine::kPassRestSteps + engine::kRestCallSteps;
  static engine::PostureMove whole, sliced, warm;
  engine::PostureGoal g;
  uint32_t total = 0, worst = 0;
  for (uint8_t a : ps)
    for (uint8_t b : ps) {
      if (a == b) continue;
      g.posture = b;
      whole = engine::PostureMove();
      sliced = engine::PostureMove();
      CHECK(whole.build_from(m, a, g));
      CHECK(sliced.ask_from(m, a, g) == engine::PlanState::Planning);
      engine::PlanState s = engine::PlanState::Planning;
      int passes = 0;
      while (s == engine::PlanState::Planning && passes < 100000) {
        uint32_t w0 = engine::work().rest_steps;
        s = sliced.plan(m, engine::kPassRestSteps);
        uint32_t d = engine::work().rest_steps - w0;
        if (d > worst) worst = d;
        passes++;
      }
      CHECK(s == engine::PlanState::Ready && std::strcmp(whole.plan_text(), sliced.plan_text()) == 0 &&
            whole.margin() == sliced.margin() && whole.direct_margin() == sliced.direct_margin() &&
            whole.trick().n_frames == sliced.trick().n_frames);
      for (int i = 0; i < whole.trick().n_frames; i++)
        CHECK(std::memcmp(&whole.trick().frames[i], &sliced.trick().frames[i], sizeof(tricks::Keyframe)) == 0);
      std::printf("intent: %s to %s worked out in %u rest steps, %d slices (the Pi: %u to %u ms of work)\n",
                  engine::posture_word(a), engine::posture_word(b), (unsigned)sliced.plan_steps(), passes,
                  (unsigned)(sliced.plan_steps() * 18 / 1000), (unsigned)(sliced.plan_steps() * 25 / 1000));
      total += sliced.plan_steps();
    }
  CHECKF(worst <= most, "a slice of %u rest steps", (unsigned)worst);
  // ahead of time: then every one is ready at once, from any tempo
  int passes = 0;
  while (!warm.warm(m, engine::kPassRestSteps) && passes < 100000) passes++;
  std::printf("intent: the six moves worked out ahead in %d slices, %u rest steps\n", passes, (unsigned)total);
  for (uint8_t a : ps)
    for (uint8_t b : ps) {
      if (a == b) continue;
      g.posture = b;
      g.tempo = (planner::real)1.3;
      CHECK(warm.ask_from(m, a, g) == engine::PlanState::Ready && warm.plan_steps() == 0);
    }
  // the stretch, from STAND and SIT
  static engine::Stretch sw, ss;
  for (uint8_t from : {KILO_POSTURE_STAND, KILO_POSTURE_SIT}) {
    engine::StretchGoal sg;
    sg.from = from;
    sw = engine::Stretch();
    ss = engine::Stretch();
    CHECK(sw.build(m, sg));
    CHECK(ss.ask(m, sg) == engine::PlanState::Planning);
    uint32_t w0 = engine::work().rest_steps;
    int n = 0;
    engine::PlanState s = engine::PlanState::Planning;
    while (s == engine::PlanState::Planning && n < 100000) {
      uint32_t p0 = engine::work().rest_steps;
      s = ss.plan(m, engine::kPassRestSteps);
      CHECK(engine::work().rest_steps - p0 <= most);
      CHECK(ss.ask(m, sg) == s);  // asked again while it is made: it goes on (Ready: the trick)
      n++;
    }
    CHECK(s == engine::PlanState::Ready && ss.trick().n_frames == sw.trick().n_frames && ss.margin() == sw.margin());
    for (int i = 0; i < sw.trick().n_frames; i++)
      CHECK(std::memcmp(&sw.trick().frames[i], &ss.trick().frames[i], sizeof(tricks::Keyframe)) == 0);
    std::printf("intent: the stretch from %s made in %u rest steps, %d slices\n", engine::posture_word(from),
                (unsigned)(engine::work().rest_steps - w0), n);
  }
}

// The way not yet worked out when B6 comes: he holds still, the link stays alive, the move then plays.
void test_plan_phase_in_the_mind() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_REST, "rest");
  r.mind.intent().forget_moves();
  size_t sent0 = r.body.sent.size();
  r.key(0x02, 4);  // B6
  int planning = 0;
  for (int i = 0; i < 2000 && r.plays == 0; i++) {
    if (r.mind.intent().phase() == Phase::Plan) planning++;
    r.pass();
  }
  size_t heartbeats = 0, poses = 0;
  for (size_t i = sent0; i < r.body.sent.size(); i++) {
    heartbeats += r.body.sent[i].type == KILO_MSG_HEARTBEAT;
    poses += r.body.sent[i].type == KILO_MSG_POSE;
  }
  std::printf("intent: B6 with the way to work out: %d passes of planning, then the move\n", planning);
  CHECKF(planning > 1 && r.plays == 1 && r.log.has("intent: the way from RESTING to STANDING worked out in"),
         "planning %d plays %d", planning, r.plays);
  CHECK(heartbeats > 0);
  r.run_ms(3000);
  CHECK(r.mind.intent().reached() && r.state() == State::Standing);
}

void test_rest_to_stand() {
  Rig r;
  r.attach_recorder();
  r.start();
  CHECK(r.log.has("stand, sit and rest are the engine's moves from the model"));
  r.put(KILO_POSTURE_REST, "rest");
  CHECKF(r.state() == State::Resting, "state %s", state_name(r.state()));
  r.key(0x02, 200);  // B6: be STANDING
  CHECK(r.mind.intent().active() && r.mind.intent().goal() == State::Standing);
  CHECK(r.log.has("intent: be STANDING (remote B6; he is RESTING)"));
  r.run_ms(400);
  CHECKF(r.plays == 1 && r.log.has("step 1: RESTING -> STANDING by the engine's move (hind shoulders+hind knees, "
                                    "then front shoulders+front knees; tempo 100%"),
         "plays %d", r.plays);
  CHECK(r.posture_goal() == -1);  // the trick has the body: no posture goal under it
  // B6 again while the move plays (the second press stopped it and the body's own STAND took him
  // up): nothing changes, the engine's move goes on
  r.key(0x02, 100);
  CHECK(r.log.has("already on its way there") && r.mind.player().busy() && r.stops == 0 && r.plays == 1);
  r.run_ms(3000);
  CHECKF(!r.mind.intent().active() && r.mind.intent().reached(), "phase %d, ended %s", (int)r.mind.intent().phase(),
         r.mind.intent().ended() != nullptr ? r.mind.intent().ended() : "-");
  CHECK(r.state() == State::Standing && r.posture_goal() == KILO_POSTURE_STAND);
  CHECK(r.log.has("intent: STANDING reached (1 step,"));
  // sit from there (the behaviour's posture goes the same way, here quicker), then rest: one move,
  // through standing
  r.mind.requests().posture(request::Asker::Key, "sit", -1, "test", 1.5).accepted;
  r.run_ms(4000);
  CHECK(r.state() == State::Sitting && r.plays == 2 && r.posture_goal() == KILO_POSTURE_SIT);
  CHECK(r.log.has("step 1: STANDING -> SITTING by the engine's move (all at once; tempo 150%"));
  r.key(0xA2, 200);  // A7: be RESTING
  r.run_ms(8000);
  CHECKF(r.state() == State::Resting && r.plays == 3 && r.mind.intent().reached(), "state %s plays %d",
         state_name(r.state()), r.plays);
  CHECK(r.log.has("step 1: SITTING -> RESTING by the engine's move (all at once; stand; front shoulders"));
  CHECK(r.log.has("intent: RESTING reached (1 step,"));
  const Intent::Counters& c = r.mind.intent().counters();
  CHECKF(c.asked == 3 && c.reached == 3 && c.moves == 3 && c.gave_up == 0 && c.failed_steps == 0,
         "asked %u reached %u moves %u", (unsigned)c.asked, (unsigned)c.reached, (unsigned)c.moves);
  // asked for where he is: nothing plays, the posture is latched
  r.key(0xA2, 600);
  CHECK(r.plays == 3 && r.posture_goal() == KILO_POSTURE_REST && r.mind.intent().reached());
}

// The body does not end where the model says (whatever is played, he ends sitting): fails_max failed
// steps ([loops.intent]), then it gives up and leaves him in REST. (A move that ends lying where it meant standing
// cannot be seen: STANDING and RESTING are both level, told apart only by what was asked; the
// estimate's known limit.)
void test_failed_steps() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_REST, "rest");
  r.obey = false;
  r.stuck_pitch = kRows[1].pitch;
  r.stuck_roll = kRows[1].roll;  // SITTING's attitude
  r.key(0x02, 200);
  r.run_ms(20000);
  CHECKF(!r.mind.intent().active() && !r.mind.intent().reached() && r.plays == KILO_LOOP_INTENT_FAILS_MAX, "plays %d active %d", r.plays,
         (int)r.mind.intent().active());
  CHECK(r.log.has("intent: step 1 meant to end STANDING; he is SITTING"));
  CHECK(r.log.has("intent: STANDING given up: too many steps did not end where the model said"));
  CHECK(r.mind.intent().counters().failed_steps == KILO_LOOP_INTENT_FAILS_MAX && r.mind.intent().counters().gave_up == 1);
}

// On his side: the estimate says so although STAND was asked, and B6 (the wish: stand) gets him up with the
// engine's get-up first, as B1 does; nose down (ON_END) there is no get-up: refused with the reason.
void test_on_his_side() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  r.body.roll = -89 * kDeg;
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, -1);
  r.run_ms(1500);
  CHECK(r.state() == State::OnRightSide);
  r.key(0x02, 300);
  for (int i = 0; i < 400 && (r.mind.remote().busy() || r.mind.intent().active()); i++) r.run_ms(50);
  CHECK(r.log.has("ON_RIGHT_SIDE -> STANDING by the get-up: a throw over his right side") && r.plays >= 1);
  CHECKF(r.state() == State::Standing && r.mind.intent().reached(), "state %s", state_name(r.state()));
  // nose down: no step leads from there
  r.body.pitch = 89 * kDeg;
  r.body.roll = 0;
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, 0);
  r.run_ms(1500);
  CHECKF(r.state() == State::OnEnd, "state %s", state_name(r.state()));
  int plays = r.plays;
  r.key(0x02, 300);
  CHECK(!r.mind.intent().active() && r.plays == plays);
  CHECK(r.log.has("remote B6 (0x02, stand): stand refused: he is on his end: there is no get-up from there") &&
        r.log.has("signal refused"));
}

// ---- automatic righting: lying still on a side or his back he gets up by himself ----

// He falls onto his side (the board's fall reflex: FELL, FALLEN) at `at_s` after the start and lies there;
// rate_roll_a16 jitters his roll rate (a hand holding him) when not 0.
void fall_right(Rig& r, double at_s, int16_t rate_roll_a16 = 0) {
  while ((double)r.body.clock.t / 1e6 < at_s) r.run_ms(100);
  r.body.roll = -89 * kDeg;
  r.body.rate_roll = rate_roll_a16;
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, -1);
}

std::string intents_line(Rig& r) {
  char line[204];
  for (uint32_t i = 0; i < r.mind.metric_lines(); i++) {
    r.mind.metric_line(i, line, sizeof line);
    if (std::strncmp(line, "intents:", 8) == 0) return line;
  }
  return "";
}

// The log's words for the get-up's first try over his right side.
std::string first_try() {
  return "the get-up: a throw over his right side, wind-up " + std::to_string((int)(engine::kPopWindup[0] * 100)) +
         "% (try 1 of " + std::to_string(engine::kPopTries);
}

// When the mind may act by itself: its own waits (spec [loops.righting]).
constexpr double kBootS = KILO_LOOP_RIGHTING_BOOT_MS / 1e3;
constexpr uint32_t kLieMs = KILO_LOOP_RIGHTING_LIE_MS;

void test_automatic_righting() {
  {  // lying still on his side: after kLieMs still he gets up by himself, the same move as B1, and stands
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    r.run_ms(kLieMs * 3 / 4);
    CHECK(r.state() == State::OnRightSide && r.plays == 0 && !r.mind.intent().active());
    for (int i = 0; i < 100 && !r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(r.log.has("righting: he has lain ON_RIGHT_SIDE and still for "));
    CHECK(r.log.has("he gets up by himself (as B1)"));
    for (int i = 0; i < 400 && r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(r.log.has("intent: be STANDING (automatic; he is ON_RIGHT_SIDE)"));
    CHECK(r.log.has(("ON_RIGHT_SIDE -> STANDING by " + first_try() + ")").c_str()));
    CHECKF(r.state() == State::Standing && r.mind.intent().reached() && r.plays >= 1, "state %s",
           state_name(r.state()));
    CHECK(r.log.has("signal done why=righting done"));
    CHECKF(intents_line(r).find(" get_ups=1 automatic=1 ") != std::string::npos, "%s", intents_line(r).c_str());
    // the mind's own ask of the one request path, then the intent's: its get-up played, its STAND latched
    CHECK(r.mind.requests().asked(request::Asker::Mind) == 1 && r.mind.requests().asked(request::Asker::Intent) >= 2);
    // he falls again: up again by himself (the spell's get-up is his again once he stood)
    int plays = r.plays;
    fall_right(r, (double)r.body.clock.t / 1e6 + 2);
    for (int i = 0; i < 200 && r.plays == plays; i++) r.run_ms(50);
    CHECK(r.plays > plays);
  }
  {  // right after the start: not before the estimate has had kBootS; then he does
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, 2);
    r.run_ms((uint32_t)(kBootS * 500));
    CHECK(r.state() == State::OnRightSide && r.plays == 0 && !r.mind.intent().active());
    CHECK(r.log.has("righting: he is ON_RIGHT_SIDE, not by himself yet: just after the start"));
    for (int i = 0; i < 200 && r.plays == 0; i++) r.run_ms(50);
    CHECKF(r.plays >= 1 && (double)r.body.clock.t / 1e6 > kBootS, "plays %d at %.1f s", r.plays,
           (double)r.body.clock.t / 1e6);
  }
  {  // held in a hand: his roll rate 6 deg/s (the estimate's 20 deg/s calls that still; a floor does not
     // move him so): never by himself
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1, 6 * kDeg);
    r.run_ms(15000);
    CHECKF(r.state() == State::OnRightSide && r.plays == 0 && !r.mind.intent().active(), "state %s plays %d",
           state_name(r.state()), r.plays);
    CHECK(r.log.has("not by himself yet: not lying still (carried or held?)"));
    // put down: lying still, he gets up
    r.body.rate_roll = 0;
    for (int i = 0; i < 100 && r.plays == 0; i++) r.run_ms(50);
    CHECK(r.plays >= 1);
  }
  {  // the battery too low for the get-up: refused with the numbers, the eyes' orange flashes, he stays down,
     // and not again by himself (B1 asks again)
    MindConfig c = Rig::remote_cfg();
    c.battery_moves = MindRig::kFreshPack;
    Rig r(c);
    r.attach_recorder();
    r.body.batt_mv = 6500;  // under the get-up's battery (no play on this pack: 7400)
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    r.run_ms(6000);
    uint16_t plays = 0;
    uint16_t need = r.mind.requests().move_min_mv("pop", &plays);
    char why[96];
    power::battery_refusal(why, sizeof why, 6500, true, need, plays);  // the wording every asker's refusal has
    CHECKF(r.plays == 0 && r.log.has((std::string("intent: the get-up refused: ") + why + "; he stays as he lies").c_str()),
           "plays %d", r.plays);
    const record::Run* run = r.mind.recorder().find(r.mind.recorder().runs_total());
    CHECK(run != nullptr && std::string(run->text, run->text_len) == "trick=pop end=REFUSED");
    CHECK(r.log.has("signal refused_battery why=get-up refused: battery") && !r.log.has("signal failed"));
    CHECK(r.log.has("righting: he is ON_RIGHT_SIDE, not by himself yet: this spell's get-up is over"));
    r.run_ms(20000);
    CHECKF(r.plays == 0 && intents_line(r).find(" battery_refused=1") != std::string::npos, "%s",
           intents_line(r).c_str());
    r.body.batt_mv = 8000;  // charged (and the reading at rest follows within 20 s): B1 asks again
    r.run_ms(21000);
    r.key(0x4A, 300);
    for (int i = 0; i < 400 && r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(r.plays >= 1 && r.state() == State::Standing);
  }
  for (int usb = 0; usb < 2; usb++) {  // at the get-up's battery, and on USB power (no pack to judge): he gets up
    MindConfig c = Rig::remote_cfg();
    c.battery_moves = MindRig::kFreshPack;
    Rig r(c);
    r.body.batt_mv = usb ? 0 : r.mind.requests().move_min_mv("pop");
    if (usb) r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    for (int i = 0; i < 300 && r.plays == 0; i++) r.run_ms(50);
    CHECKF(r.plays >= 1 && !r.log.has("intent: the get-up refused"), "usb %d: plays %d", usb, r.plays);
  }
  {  // a key while it plays never stops it: the get-up goes on, then the key's wish (A7: rest); B6 is the
     // get-up's own goal already
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    for (int i = 0; i < 500 && r.plays == 0; i++) r.run_ms(20);
    CHECK(r.plays == 1);
    r.key(0x02, 40);  // B6 while it plays: on its way there already
    CHECK(r.log.has("remote B6 (0x02, stand): posture: already on its way there") && r.mind.intent().righting());
    r.key(0xA2, 40);  // A7 while it plays: after it
    CHECK(r.mind.intent().righting() && r.mind.remote().busy());
    for (int i = 0; i < 400 && (r.mind.remote().busy() || r.mind.intent().active()); i++) r.run_ms(50);
    CHECKF(r.state() == State::Resting && r.log.has("remote A7 (0xA2, sleep): posture rest"), "state %s",
           state_name(r.state()));
  }
  {  // the self-measurement (C5 twice): while it runs, no get-up by himself, whatever he reads
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    while ((double)r.body.clock.t / 1e6 < 11) r.run_ms(100);
    r.key(0x90, 300);  // C5: the calibration posture
    r.key(0x90, 300);  // C5 again: standing, then the self-measurement
    for (int i = 0; i < 300 && !r.mind.measure().active(); i++) r.run_ms(20);
    CHECK(r.mind.measure().active());
    r.body.roll = -89 * kDeg;  // he reads as on his side, still
    bool fired_measuring = false;
    for (int i = 0; i < 300; i++) {
      r.run_ms(20);
      fired_measuring =
          fired_measuring || (r.mind.measure().active() && r.log.has("he gets up by himself (as B1)"));
    }
    CHECK(!fired_measuring);
  }
  {  // a laptop holds control: not by himself (the laptop decides)
    MindConfig c = Rig::remote_cfg();
    uint32_t nkeys;
    c.authorized_keys = test_keys(&nkeys);
    c.authorized_key_count = nkeys;
    FakeRandom rnd;
    c.random = &rnd;
    Rig r(c, true);
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    FakeConn& a = r.listener.connect(0);
    for (int k = 0; k < 40 && !a.established; k++) {
      r.pass();
      a.pump();
    }
    CHECK(a.established);
    uint8_t take[2] = {1, 1};
    a.send(KILO_HOST_MSG_CONTROL, 1, take, 2);
    r.run_ms(100);
    CHECK(r.mind.host_controls());
    while ((double)r.body.clock.t / 1e6 < 11) {  // the CLI's KEEPALIVE every 500 ms
      r.run_ms(500);
      a.send(KILO_HOST_MSG_KEEPALIVE, 0);
      a.pump();
    }
    fall_right(r, kBootS + 1);
    for (int k = 0; k < 20; k++) {  // 10 s more
      r.run_ms(500);
      a.send(KILO_HOST_MSG_KEEPALIVE, 0);
      a.pump();
    }
    CHECKF(r.plays == 0 && r.state() == State::OnRightSide && r.log.has("not by himself yet: a laptop holds control"),
           "plays %d state %s", r.plays, state_name(r.state()));
  }
}

// B1 from his back, leaning 3 degrees to his left (boot 20's start): the first try goes over his right side,
// the side whose throw pushes further (the servos' reach), not the one he leans to; he is up after it, and
// the log says so.
void test_getup_side() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  r.body.roll = 177 * kDeg;
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, 1);
  r.run_ms(1500);
  CHECKF(r.state() == State::OnBack, "state %s", state_name(r.state()));
  r.key(0x4A, 300);  // B1: once he lies still, the get-up
  for (int i = 0; i < 400 && (r.mind.remote().busy() || r.mind.intent().active()); i++) r.run_ms(50);
  CHECK(r.plays >= 1);
  CHECK(r.log.has(("by " + first_try()).c_str()));
  CHECKF(r.state() == State::Standing && r.mind.intent().reached(), "state %s", state_name(r.state()));
  CHECK(r.log.has("intent: get-up try 1 over his right side: up (he is "));
  // the throw asks no joint past what it reaches: the intent's travel check is quiet
  CHECK(!r.log.has("intent: the move pop asks joint"));
}

// LIMP (after A7's light sleep): REST first, then the move.
void test_from_limp() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_REST, "rest");
  test::latch_posture(r.mind.link(), "limp");
  r.run_ms(1500);
  CHECK(r.body.mode == KILO_MODE_LIMP && r.state() == State::Resting);
  r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted;
  r.run_ms(600);
  CHECK(r.log.has("intent: the servos are off: REST first") && r.plays == 0);
  r.run_ms(6000);
  CHECKF(r.mind.intent().reached() && r.state() == State::Standing && r.plays == 1, "state %s plays %d",
         state_name(r.state()), r.plays);
}

// A walk key while a move plays: the move is stopped and the intent dropped.
void test_cancelled_by_a_walk() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  r.mind.requests().posture(request::Asker::Key, "sit", -1, "test").accepted;
  r.run_ms(300);
  CHECK(r.plays == 1 && r.mind.intent().active());
  r.mind.intent().cancel("test");
  r.run_ms(1500);  // (the stop: streamed to its end posture, then latched)
  CHECK(!r.mind.intent().active() && !r.playing && r.log.has("trick be_sitting: stopping: back to sit over"));
  CHECK(r.mind.intent().counters().cancelled == 1);
  // another posture (CALIB, C5) is the body's own change and drops a pending intent
  r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted;
  r.run_ms(100);
  r.mind.requests().posture(request::Asker::Key, "calib", -1, "test").accepted;
  CHECK(!r.mind.intent().active() && r.posture_goal() == KILO_POSTURE_CALIB);
}

// Someone else starts a trick while an intent waits: the intent is dropped. A trick that was already
// there when the intent was asked (still being stopped) is not a reason.
void test_dropped_by_another_trick() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  r.body.rate_roll = 30 * kDeg;  // a hand moves him: the estimate says MOVING, the intent waits for him to settle
  r.run_ms(1500);
  r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted;
  r.run_ms(300);
  CHECK(r.mind.intent().phase() == Phase::Settle);
  const char* why = nullptr;
  // a slow move with no roll limit of its own (a skill's stops at once on his side): 3 s to SIT's joints
  static const tricks::Keyframe kSlow[] = {{150, 0, tricks::kCosine, {10, -20, -60, 30, 30, -80, -80, 60, 60, 45, 45}}};
  static const tricks::Trick kSlowMove = {"slow", "", 1, 0, 0, 0, 0xFF07, 0, KILO_POSTURE_SIT, 0, 0, kSlow, 0};
  const tricks::Trick* hi = &kSlowMove;
  CHECK(hi != nullptr && test::play(r.mind.player(), *hi, false, tricks::kSpeedUnity, &why) != 0);
  r.run_ms(200);
  CHECK(!r.mind.intent().active() && r.log.has("intent: STANDING dropped (a trick started)"));
  // asked while that trick still plays: the posture waits for its end (as a SET_POSTURE goal always has),
  // then the intent goes
  r.body.rate_roll = 0;
  r.run_ms(100);
  CHECK(r.mind.player().busy());
  CHECK(r.mind.requests().posture(request::Asker::Key, "stand", -1, "test").accepted);
  r.run_ms(200);
  CHECK(!r.mind.intent().active() && r.mind.player().busy());
  for (int i = 0; i < 1500 && !r.mind.intent().active(); i++) r.pass();
  CHECK(r.mind.intent().active() && !r.mind.player().busy());
  r.run_ms(9000);
  CHECKF(!r.mind.intent().active() && r.mind.intent().reached(), "ended %s",
         r.mind.intent().ended() != nullptr ? r.mind.intent().ended() : "-");
}

// The random mode's A5 (behaviour/alive.h: one trick per press, every press),
// intents on as on Kilo, with a personality that always naps: A5 starts the runner and he lies down;
// a press while that move plays is kept, not dropped; napping, the asked trick gets him up (the tree
// paused, SITTING by the engine's move) and plays; a press while he gets up is the next one, a third
// is refused; each unlike the one before; once they are done the tree naps again (RESTING).
void test_random_mode_trick_per_press() {
  static behaviour::Personality napper = behaviour::kPersonality;
  napper.n_weights[behaviour::kNap] = 1;
  napper.weights[behaviour::kNap][0] = {1, {behaviour::kBase, 0, 0}, 10.0};
  napper.alive_trick_every_s = 0;  // no occasional tricks: only the asked ones
  MindConfig c = Rig::remote_cfg();
  c.personality = &napper;
  c.seed = 3;
  Rig r(c);
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  const uint16_t A5 = 0xE0;
  r.key(A5, 300);  // the runner: the tree naps, he lies down by the engine's move
  CHECKF(r.mind.behaviour_active() && r.mind.intent().active() && r.mind.intent().goal() == State::Resting,
         "behaviour %d intent %d", r.mind.behaviour_active(), r.mind.intent().active());
  r.key(A5, 100);  // while that move plays: kept
  CHECK(r.mind.alive().trick_waiting() && !r.mind.remote().last_failed());
  // he lies down, then the asked trick gets him up: sitting, the trick
  uint32_t before = r.mind.alive().tricks_played();
  double t0 = (double)r.body.clock.t / 1e6;
  bool lay = false;
  for (int i = 0; i < 12000 / 4 && r.mind.alive().tricks_played() == before; i++) {
    r.pass();
    if (r.state() == State::Resting) lay = true;
  }
  std::printf("intent: A5 while he lies down for a nap: %s %.1f s later\n", r.mind.alive().last_trick(),
              (double)r.body.clock.t / 1e6 - t0);
  CHECKF(lay && r.mind.alive().tricks_played() == before + 1 && r.log.has("random mode: up for the trick asked for") &&
             r.log.has("RESTING -> SITTING by the engine's move") &&
             std::strstr(r.mind.alive().last_trick(), "_sit") != nullptr,
         "lay %d, %u tricks", lay, r.mind.alive().tricks_played() - before);
  r.run_ms(15000);  // done: the tree naps again
  CHECKF(r.state() == State::Resting && !r.mind.alive().trick_asked() &&
             r.log.has("random mode: the tricks asked for are over"),
         "state %s", state_name(r.state()));
  // napping: A5 three times at once: the first gets him up, the second is the next, the third is refused
  before = r.mind.alive().tricks_played();
  r.key(A5, 100);
  CHECK(r.log.has("once he sits or stands for it") && r.mind.alive().trick_waiting());
  r.key(A5, 100);
  CHECK(r.log.has(" asked for") && !r.mind.remote().last_failed());
  r.key(A5, 100);
  CHECK(r.log.has("is next already") && r.mind.remote().last_failed());
  std::string first;
  for (int i = 0; i < 30000 / 4 && r.mind.alive().tricks_played() < before + 2; i++) {
    r.pass();
    if (r.mind.alive().tricks_played() == before + 1 && first.empty()) first = r.mind.alive().last_trick();
  }
  std::string second = r.mind.alive().last_trick();
  CHECKF(r.mind.alive().tricks_played() == before + 2 && first != second, "%u tricks: %s then %s",
         r.mind.alive().tricks_played() - before, first.c_str(), second.c_str());
  r.run_ms(15000);
  CHECKF(r.state() == State::Resting && !r.mind.alive().trick_asked(), "state %s", state_name(r.state()));
  CHECK(r.mind.alive().trick_failures() == 0 && !r.log.has("dropped"));
}

// The belief keeps its error against the model, whatever it answers.
void test_residual() {
  Estimator e;
  const Row& sit = kRows[0];
  const Cmd asked = sit.state == State::Sitting ? Cmd::Sit : sit.state == State::Resting ? Cmd::Rest : Cmd::Stand;
  auto feed = [&](int pitch, int roll, Cmd cmd, uint64_t still = kStillUs) {
    e.feed({1000, (int16_t)pitch, (int16_t)roll, still, KILO_MODE_IDLE, cmd});
    return e.residual();
  };
  Residual r = feed(sit.pitch + 5, sit.roll - 7, asked);
  CHECK(r.against == sit.state && r.has_pitch && r.err_pitch == 5 && r.err_roll == -7 && r.at_us == 1000);
  r = feed(sit.pitch + 5, sit.roll, asked, kStillUs - 1);  // moving: nothing is predicted
  CHECK(r.against == State::Unknown && r.err_pitch == 0);
  r = feed(sit.pitch, sit.roll + kSideA16 - 160, asked);  // fits nothing: against what was asked
  CHECKF(r.against == sit.state && r.err_roll == kSideA16 - 160, "against %s, %d", state_name(r.against), r.err_roll);
  r = feed(sit.pitch, sit.roll + kSideA16 - 160, Cmd::None);
  CHECK(r.against == State::Unknown);
  r = feed(0, kSideA16 + 160, Cmd::None);  // on a side the roll alone
  CHECK((r.against == State::OnLeftSide || r.against == State::OnRightSide) && !r.has_pitch);
}

}  // namespace

// ---- Kilo's posture now and who has the body now (state/posture.h, state/activity.h) ----

// One record of who has the body: the first holder, the asker kept only while a move has him, and every gate
// from it. A calibration or param change, a flash or an update is refused during the self-measurement, a
// posture move (and its checks between moves), the get-up and a key's action; the card saver and light sleep
// wait for a move but not for a posture move's checks (nothing moves him then).
void test_activity_gates() {
  using state::Activity;
  auto with = [](void (*set)(Activity::Parts&)) {
    Activity a;
    Activity::Parts p;
    p.has_telemetry = true;
    p.connected = true;
    p.mode = KILO_MODE_IDLE;
    p.tflags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
    p.asker = KILO_REQUEST_ASKER_KEY;
    p.name = "x";
    set(p);
    a.update(p);
    return a;
  };
  Activity idle = with([](Activity::Parts&) {});
  CHECK(idle.holder() == KILO_ACTIVITY_IDLE && idle.flags() == 0 && idle.change_refusal() == nullptr);
  CHECK(idle.card_busy() == nullptr && !idle.sleep_busy() && !idle.alive_waits() && !idle.idle_busy());
  CHECK(idle.now().asker == 255 && idle.name()[0] == 0);  // no move: no asker
  struct Case {
    void (*set)(Activity::Parts&);
    const char* refusal;
    bool card, sleep, alive;
  } cases[] = {
      {[](Activity::Parts& p) { p.measure = true; }, "the self-measurement is running (any key stops it)", true, true, false},
      {[](Activity::Parts& p) { p.get_up = true; p.posture_move = true; }, "the get-up is under way", true, true, true},
      {[](Activity::Parts& p) { p.get_up = true; p.posture_check = true; }, "the get-up is under way", true, true, true},
      {[](Activity::Parts& p) { p.posture_move = true; }, "a posture move is under way", true, true, true},
      {[](Activity::Parts& p) { p.posture_check = true; }, "a posture move is under way", false, false, true},
      {[](Activity::Parts& p) { p.key = true; }, "a remote key's action is under way", true, true, true},
      {[](Activity::Parts& p) { p.walk = true; }, "a walk is running: stop it first", true, true, true},
      {[](Activity::Parts& p) { p.trick = true; }, "a trick is playing", true, true, false},
      {[](Activity::Parts& p) { p.behaviour = true; }, "the behaviour runner is on (B6 stops it)", false, true, false},
  };
  for (const Case& c : cases) {
    Activity a = with(c.set);
    CHECKF(a.change_refusal() != nullptr && std::strcmp(a.change_refusal(), c.refusal) == 0, "%s / %s",
           a.change_refusal() ? a.change_refusal() : "null", c.refusal);
    CHECKF((a.card_busy() != nullptr) == c.card && a.sleep_busy() == c.sleep && a.alive_waits() == c.alive,
           "%s: card %d sleep %d alive %d", c.refusal, a.card_busy() != nullptr, (int)a.sleep_busy(),
           (int)a.alive_waits());
    CHECK(a.idle_busy());
  }
  // the get-up is one holder (not also a posture move); the holder is the first flag
  Activity g = with([](Activity::Parts& p) { p.get_up = true; p.posture_move = true; p.key = true; });
  CHECK(g.holder() == KILO_ACTIVITY_GET_UP && !g.has(KILO_ACTIVITY_FLAGS_POSTURE_MOVE) &&
        g.has(KILO_ACTIVITY_FLAGS_KEY) && g.now().asker == KILO_REQUEST_ASKER_KEY);
  // the board by itself: its fall reflex is the card saver's and light sleep's, not a change refusal
  Activity f = with([](Activity::Parts& p) { p.mode = KILO_MODE_FALLEN; });
  CHECK(f.board_moving() && f.card_busy() != nullptr && f.change_refusal() == nullptr);
  // no TELEMETRY, or the servos off: limp
  Activity l = with([](Activity::Parts& p) { p.has_telemetry = false; });
  CHECK(l.limp() && l.idle_busy());
  Activity o = with([](Activity::Parts& p) { p.tflags = 0; });
  CHECK(o.limp());
  // the guard's: a laptop, a flash, light sleep, the measurement, a trick
  CHECK(std::strcmp(with([](Activity::Parts& p) { p.laptop = true; }).guard_not_now(), "laptop") == 0);
  CHECK(std::strcmp(with([](Activity::Parts& p) { p.flash = true; }).guard_not_now(), "paused") == 0);
  CHECK(with([](Activity::Parts& p) { p.idle_move = true; }).guard_not_now() == nullptr);
  // a change: recorded once, then not again until something changes
  Activity r = with([](Activity::Parts& p) { p.walk = true; });
  CHECK(r.changed());
  r.recorded();
  CHECK(!r.changed());
}

// Kilo's posture now in the whole mind: standing, the predicates agree; on his side after the reflex lets go
// (the board's mode IDLE again), still down, for the behaviour's snapshot as for the righting; the down rule:
// every posture asked of the request path refused with the reason (FALLEN), whoever asks; the laptop's stand
// (a wish, as B6's: remote/remote.h) the get-up first; during the get-up and a posture move a calibration
// change or a flash is refused.
void test_posture_now() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  r.run_ms(1500);
  const state::Posture& pos = r.mind.kilo().now.posture;
  CHECK(pos.is() == State::Standing && pos.upright() && pos.standing(state::View::Is) &&
        pos.standing(state::View::Asked) && !pos.down() && !pos.lying(state::View::Is));
  CHECK(pos.where() == KILO_POSTURE_STAND && pos.asked().source == KILO_POSTURE_SOURCE_GOAL);
  CHECK(r.mind.change_refusal() == nullptr);
  // B6 from standing to sitting: a posture move has him; the laptop's calibration change is refused
  CHECK(r.mind.requests().posture(request::Asker::Key, "sit", -1, "remote A6").accepted);
  bool refused = false;
  for (int i = 0; i < 200 && r.mind.intent().active(); i++) {
    r.run_ms(20);
    const char* why = r.mind.change_refusal();
    if (r.mind.intent().active()) refused = refused || (why != nullptr && std::strstr(why, "a posture move") != nullptr);
  }
  CHECK(refused && pos.is() == State::Sitting && pos.sitting(state::View::Is) && pos.sitting(state::View::Asked));
  // on his side; the reflex lets go (IDLE): down all the same
  fall_right(r, (double)r.body.clock.t / 1e6 + 1);
  r.run_ms(300);
  CHECK(pos.reflex() && pos.down());
  r.body.mode = KILO_MODE_IDLE;
  r.run_ms(1200);
  CHECKF(!pos.reflex() && pos.down() && pos.is() == State::OnRightSide && pos.lying(state::View::Is) &&
             !pos.upright() && pos.where() == 0,
         "reflex %d down %d state %s", (int)pos.reflex(), (int)pos.down(), state_name(pos.is()));
  CHECK(pos.down_words() != nullptr);
  // down: every posture of the request path is refused with the reason, whoever asks; nothing is sent
  request::Answer a = r.mind.requests().posture(request::Asker::Key, "rest", -1, "remote A7");
  CHECK(!a.accepted && a.reason == KILO_KEY_REASON_FALLEN &&
        std::strstr(a.detail, "only the get-up moves him from there") != nullptr);
  a = r.mind.requests().posture(request::Asker::Behaviour, "stand", -1, "behaviour");
  CHECK(!a.accepted && a.reason == KILO_KEY_REASON_FALLEN);
  a = r.mind.requests().posture(request::Asker::Laptop, "stand", -1, "laptop");
  CHECK(!a.accepted && a.reason == KILO_KEY_REASON_FALLEN && !r.mind.intent().active());
  // the laptop's stand as a wish: the get-up first (once he lies still), then the stand; the get-up has the
  // body, a calibration change is refused
  CHECK(r.mind.remote().laptop_posture("stand", -1));
  for (int i = 0; i < 400 && !r.mind.intent().righting(); i++) r.run_ms(20);
  CHECK(r.mind.intent().righting());
  r.run_ms(20);
  CHECKF(r.mind.change_refusal() != nullptr && std::strcmp(r.mind.change_refusal(), "the get-up is under way") == 0, "%s holder %d", r.mind.change_refusal() ? r.mind.change_refusal() : "null", (int)r.mind.kilo().now.activity.holder());
  CHECK(r.mind.kilo().now.activity.holder() == KILO_ACTIVITY_GET_UP &&
        r.mind.kilo().now.activity.now().asker == KILO_REQUEST_ASKER_LAPTOP);
  for (int i = 0; i < 400 && r.mind.intent().active(); i++) r.run_ms(50);
  CHECKF(pos.is() == State::Standing && !pos.down() && r.mind.change_refusal() == nullptr, "state %s",
         state_name(pos.is()));
}

int main(int argc, char** argv) {
  const char* path = "tests/intent_vectors.txt";
  for (int i = 1; i < argc; i++)
    if (std::strstr(argv[i], "intent_vectors")) path = argv[i];
  return run_cases("intent", {
      {"test_vectors", [path] { test_vectors(path); }},
      CASE(test_table),
      CASE(test_residual),
      CASE(test_getup_side),
      CASE(test_estimate_in_the_mind),
      CASE(test_engine_moves),
      CASE(test_sliced_planning),
      CASE(test_the_way_holds_in_every_model),
      CASE(test_plan_phase_in_the_mind),
      CASE(test_rest_to_stand),
      CASE(test_failed_steps),
      CASE(test_on_his_side),
      CASE(test_automatic_righting),
      CASE(test_activity_gates),
      CASE(test_posture_now),
      CASE(test_from_limp),
      CASE(test_cancelled_by_a_walk),
      CASE(test_dropped_by_another_trick),
      CASE(test_random_mode_trick_per_press),
  });
}
