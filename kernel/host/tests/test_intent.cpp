// The state estimate and the intents (kernel/mind/intent/):
// 1. the estimate on its own (what an attitude says, the prior, when a state is taken) and the steps between
//    the states;
// 2. the estimate in the Mind: it always runs, records every change and counts it;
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
#include <cmath>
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

// ---- 1. the estimate and the steps ---------------------------------------------------------------
const planner::BodyModel& model() {
  static const planner::BodyModel m;
  return m;
}
const ModelNumbers kNumbers;
const Estimator& judge() {
  static const Estimator e(model(), kNumbers);
  return e;
}
const Table& table() { return judge().table(); }
const uint64_t kStillUs = (uint64_t)kNumbers.loops.posture.still_ms * 1000u, kConfirmUs = (uint64_t)kNumbers.loops.posture.confirm_ms * 1000u;
const int kSideA16 = (int)(kNumbers.loops.posture.side_deg * 16);
int16_t a16(double deg) { return (int16_t)std::lround(deg * 16); }
State says(double pitch, double roll, Cmd cmd = Cmd::None, State prev = State::Unknown) {
  return judge().classify(a16(pitch), a16(roll), cmd, prev).state;
}

void test_table_is_the_models() {
  const Row &stand = table().rows[0], &sit = table().rows[1], &rest = table().rows[2];
  CHECK(stand.state == State::Standing && sit.state == State::Sitting && rest.state == State::Resting);
  // standing level the sensor reads the model's IMU offset
  CHECKF(std::abs(stand.pitch - a16(model().imu_pitch_deg)) <= 1 && std::abs(stand.roll - a16(model().imu_roll_deg)) <= 1,
         "%d %d", stand.pitch, stand.roll);
  // sitting, and standing or lying, can never both fit
  CHECK(std::abs(sit.pitch - stand.pitch) > 2 * stand.tol && std::abs(sit.pitch - rest.pitch) > 2 * stand.tol);
  for (const Row& r : table().rows) {
    Cmd cmd = cmd_of_posture(posture_of(r.state));
    Answer a = judge().classify(r.pitch, r.roll, cmd, State::Unknown);
    CHECK(a.state == r.state && a.confidence == 100 && a.err_pitch == 0 && a.err_roll == 0);
    // to the edge of its tolerance and no further
    a = judge().classify((int16_t)(r.pitch + r.tol), r.roll, cmd, State::Unknown);
    CHECK(a.state == r.state && a.confidence == 50 && a.err_pitch == r.tol);
    CHECK(judge().classify(r.pitch, (int16_t)(r.roll - r.tol - 1), cmd, State::Unknown).state != r.state);
  }
}

void test_fallen_from_the_attitude_alone() {
  // roll + is the right side up: he lies on his left (body/src/core/attitude.h)
  CHECK(says(0, 90) == State::OnLeftSide && says(0, -90) == State::OnRightSide && says(10, 61) == State::OnLeftSide);
  State s;
  CHECK(!judge().attitude_class(a16(10), a16(59), &s) && !judge().attitude_class(a16(-59), 0, &s));
  // upside down: |roll| near 180, the pitch reflected past 90
  CHECK(says(175, 170) == State::OnBack && says(-178, -175) == State::OnBack);
  // the nose or the tail down, whatever the roll reads there
  CHECK(says(80, 40) == State::OnEnd && says(-85, -150) == State::OnEnd && says(100, 170) == State::OnEnd);
  // every attitude the board's fall reflex trips at is a fallen one, whatever was asked
  for (int d = KILO_FALL_DEG + 1; d < 180; d++)
    for (int sign : {-1, 1})
      for (Cmd c : {Cmd::None, Cmd::Stand, Cmd::Rest}) CHECK(fallen(says(0, sign * d, c, State::Standing)));
  CHECK(says(KILO_FALL_DEG + 1, 0) == State::OnEnd && says(-89, 0) == State::OnEnd);
  // how far from flat on his side
  Answer a = judge().classify(0, a16(88), Cmd::Stand, State::Standing);
  CHECK(a.state == State::OnLeftSide && a.confidence == 90 && a.err_roll == a16(-2));
}

void test_the_posture_asked_is_a_prior() {
  // told to stand, sitting: SITTING, at half the confidence
  Answer a = judge().classify(a16(-26), 0, Cmd::Stand, State::Standing);
  CHECK(a.state == State::Sitting && a.confidence <= 50 && a.confidence > 0);
  // level, standing and lying read alike: what was asked decides, and with nothing asked the state before
  CHECK(says(2, 0, Cmd::Stand) == State::Standing && says(2, 0, Cmd::Rest) == State::Resting);
  CHECK(says(2, 0, Cmd::Limp, State::Standing) == State::Resting);
  CHECK(says(2, 0, Cmd::None, State::Resting) == State::Resting && says(2, 0, Cmd::None, State::Standing) == State::Standing);
  CHECK(says(2, 0, Cmd::None, State::Sitting) == State::Unknown);
  // nothing asked and one state fits: that one, less sure than when asked
  a = judge().classify(table().rows[1].pitch, table().rows[1].roll, Cmd::None, State::Unknown);
  CHECK(a.state == State::Sitting && a.confidence == 60);
  // leaning 20 deg nose down, or 30 to a side: nothing the model knows
  CHECK(says(20, 0, Cmd::Stand, State::Standing) == State::Unknown && says(0, 30, Cmd::None, State::Standing) == State::Unknown);
}

struct Feed {
  Estimator est{model(), kNumbers};
  perception::Stillness still{kNumbers};
  uint64_t t = 0;
  // n TELEMETRY 40 ms apart; how many changed the state
  int operator()(int n, double pitch, double roll, Cmd cmd = Cmd::None, double rate = 0, uint8_t mode = KILO_MODE_IDLE) {
    int changed = 0;
    for (int i = 0; i < n; i++) {
      t += 40000;
      kilo_telemetry_t m = {};
      m.pitch = a16(pitch);
      m.roll = a16(roll);
      m.rate_pitch = a16(rate);
      still.on_telemetry(t, m);
      changed += est.feed({t, m.pitch, m.roll, still.for_us(perception::Still::Rest, t), mode, cmd});
    }
    return changed;
  }
};

void test_the_estimate_settles_and_confirms() {
  const Row& sit = table().rows[1];
  Feed f;
  CHECK(f(30, 2.4, 0.2, Cmd::Stand) == 2 && f.est.state() == State::Standing);  // MOVING until still, then STANDING
  CHECK(f.est.settled() && f.est.resting() == State::Standing && f.est.changes() == 2);
  // a move: his rates say so, the last upright state is kept
  f(10, -12, 0, Cmd::Sit, 60);
  CHECK(f.est.state() == State::Moving && f.est.resting() == State::Standing && !f.est.settled());
  uint64_t still = f.t;
  int n = 0;
  while (f.est.state() == State::Moving && n < 50) f(1, -25.7, 2.1, Cmd::Sit), n++;
  CHECK(f.est.state() == State::Sitting && f.est.estimate().confidence > 70 && f.est.estimate().since_us == f.t);
  CHECKF(f.t - still >= kStillUs + kConfirmUs && f.t - still <= kStillUs + kConfirmUs + 120000, "%u us",
         (unsigned)(f.t - still));
  CHECK(f.est.estimate().err_pitch == a16(-25.7) - sit.pitch && f.est.estimate().err_roll == a16(2.1) - sit.roll);
  // a blip shorter than the confirmation changes nothing
  CHECK(f(5, 2, 0, Cmd::Sit) == 0 && f(10, -25.7, 2.1, Cmd::Sit) == 0 && f.est.state() == State::Sitting);
  // a walk or a trick: MOVING whatever the attitude
  f(20, 0, 0, Cmd::None, 0, KILO_MODE_STREAM);
  CHECK(f.est.state() == State::Moving);
  // lying still on his side while the fall reflex has him: the side, not MOVING
  f(30, 2, -89, Cmd::None, 0, KILO_MODE_FALLEN);
  CHECK(f.est.state() == State::OnRightSide && f.est.resting() == State::OnRightSide);
  // limp and level with nothing asked (power-on): he cannot be standing
  Feed limp;
  limp(30, 1, -1, Cmd::None, 0, KILO_MODE_LIMP);
  CHECK(limp.est.state() == State::Resting);
}

// The steps: between the three postures the engine's move, from a side or his back the get-up to STANDING
// whatever the goal, from an unknown pose the body's own posture change, moving or on his end nothing; and
// followed one after the other they reach every goal.
void test_steps() {
  for (State goal : kGoalStates) {
    for (int s = 0; s < kStates; s++) {
      State from = (State)s;
      Step st = next_step(from, goal);
      StepKind want = from == goal || from == State::Moving || from == State::OnEnd ? StepKind::None
                      : fallen(from)                                                ? StepKind::Right
                      : from == State::Unknown                                      ? StepKind::Posture
                                                                                    : StepKind::Engine;
      CHECKF(st.kind == want, "%s to %s: %d", state_name(from), state_name(goal), (int)st.kind);
      CHECK(get_up_from(from) == (from == State::OnLeftSide || from == State::OnRightSide || from == State::OnBack));
      if (want == StepKind::None) continue;
      CHECK(st.to == (want == StepKind::Right ? State::Standing : goal));
      if (st.to != goal) CHECK(next_step(st.to, goal).to == goal);
    }
  }
  CHECK(next_step(State::Standing, State::OnBack).kind == StepKind::None);  // not a goal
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

  Rig() : Rig(remote_cfg()) {}
  explicit Rig(const MindConfig& c, bool listener = false) : MindRig(c, listener) {
    body.posture_model = false;  // (attitude_of() below scripts it)
    attach_recorder();
  }
  // The intents' moves played: from one state to another, or meaning to.
  int played(const char* move) { return (int)recs().accepted(KILO_REQUEST_ASKER_INTENT, KILO_REQUEST_WHAT_PLAY, move); }
  // An intent recorded as ended so (INTENT; steps, failed -1: any).
  bool ended(uint8_t event, State goal, int steps = -1, int failed = -1) {
    for (const auto& i : all<kilo_rec_intent_t>(records(), KILO_WALK_RECORD_INTENT))
      if (i.v.event == event && i.v.goal == (uint8_t)goal && (steps < 0 || i.v.steps == steps) && (failed < 0 || i.v.failed == failed))
        return true;
    return false;
  }
  // The get-up's tries this run.
  int get_ups() { return (int)mind.intent().counters().rightings; }
  // ... and as recorded: the side each threw him over.
  std::vector<std::string> tries() {
    std::vector<std::string> out;
    for (const auto& g : all<kilo_rec_get_up_t>(records(), KILO_WALK_RECORD_GET_UP))
      if (g.v.judged) out.push_back(g.v.left ? "left" : "right");
    return out;
  }
  void attitude_of(uint8_t posture) {
    if (!obey) {
      body.pitch = stuck_pitch;
      body.roll = stuck_roll;
      return;
    }
    for (const Row& r : table().rows)
      if (posture_of(r.state) == posture) {
        body.pitch = r.pitch;
        body.roll = r.roll;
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
  r.start();
  r.put(KILO_POSTURE_STAND, "stand");
  CHECKF(r.state() == State::Standing, "state %s", state_name(r.state()));
  auto recorded = [&r](State st, State before, int confidence, int16_t pitch, int16_t roll) {
    for (const kilo_now_posture_t& p : r.recs().postures)
      if (p.state == (uint8_t)st && p.before == (uint8_t)before && p.confidence == confidence && p.pitch == pitch &&
          p.roll == roll && p.posture == KILO_POSTURE_STAND)
        return true;
    return false;
  };
  CHECK(recorded(State::Standing, State::Moving, 100, r.body.pitch, r.body.roll));
  // on his left side while told to stand: the commanded posture is not the answer
  r.body.roll = 88 * kDeg;
  r.run_ms(1500);
  CHECKF(r.state() == State::OnLeftSide, "state %s", state_name(r.state()));
  CHECK(recorded(State::OnLeftSide, State::Standing, (uint8_t)ModelNumbers().loops.posture.fallen_pct, r.body.pitch, r.body.roll));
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
  r.mind.metric_line(n - 5, line, 201);
  CHECKF(std::strncmp(line, "state: now=SITTING ", 19) == 0 && std::strstr(line, " ON_LEFT_SIDE=1") != nullptr &&
             std::strstr(line, " STANDING=1") != nullptr,
         "%s", line);
  r.mind.metric_line(n - 4, line, 201);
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
  CHECKF(planning > 1 && r.plays == 1 && r.played("be_standing") == 1,
         "planning %d plays %d", planning, r.plays);
  CHECK(heartbeats > 0);
  r.run_ms(3000);
  CHECK(r.mind.intent().reached() && r.state() == State::Standing);
}

void test_rest_to_stand() {
  Rig r;
  r.start();
  r.put(KILO_POSTURE_REST, "rest");
  CHECKF(r.state() == State::Resting, "state %s", state_name(r.state()));
  r.key(0x02, 200);  // B6: be STANDING
  CHECK(r.mind.intent().active() && r.mind.intent().goal() == State::Standing);
  r.run_ms(400);
  CHECKF(r.plays == 1 && r.played("be_standing") == 1, "plays %d", r.plays);
  CHECK(std::string(r.mind.intent().posture_move().plan_text()) ==
        "hind shoulders+hind knees, then front shoulders+front knees");
  CHECK(r.posture_goal() == -1);  // the trick has the body: no posture goal under it
  // B6 again while the move plays (the second press stopped it and the body's own STAND took him
  // up): nothing changes, the engine's move goes on
  r.key(0x02, 100);
  CHECK(r.recs().key("B6", KILO_KEY_OUTCOME_DONE) == 2 && r.mind.player().busy() && r.stops == 0 && r.plays == 1);
  r.run_ms(3000);
  CHECKF(!r.mind.intent().active() && r.mind.intent().reached(), "phase %d, ended %s", (int)r.mind.intent().phase(),
         r.mind.intent().ended() != nullptr ? r.mind.intent().ended() : "-");
  CHECK(r.state() == State::Standing && r.posture_goal() == KILO_POSTURE_STAND);
  CHECK(r.ended(KILO_INTENT_EVENT_REACHED, State::Standing, 1, 0));
  // sit from there (the behaviour's posture goes the same way, here quicker), then rest: one move,
  // through standing
  r.mind.requests().posture(request::Asker::Key, "sit", -1, "test", 1.5).accepted;
  r.run_ms(4000);
  CHECK(r.state() == State::Sitting && r.plays == 2 && r.posture_goal() == KILO_POSTURE_SIT);
  CHECK(r.played("be_sitting") == 1 && std::string(r.mind.intent().posture_move().plan_text()) == "all at once");
  r.key(0xA2, 200);  // A7: be RESTING
  r.run_ms(8000);
  CHECKF(r.state() == State::Resting && r.plays == 3 && r.mind.intent().reached(), "state %s plays %d",
         state_name(r.state()), r.plays);
  CHECK(r.played("be_resting") == 1 && r.ended(KILO_INTENT_EVENT_REACHED, State::Resting, 1, 0));
  CHECK(std::string(r.mind.intent().posture_move().plan_text()).rfind("all at once; stand; front shoulders", 0) == 0);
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
  r.stuck_pitch = table().rows[1].pitch;
  r.stuck_roll = table().rows[1].roll;  // SITTING's attitude
  r.key(0x02, 200);
  r.run_ms(20000);
  CHECKF(!r.mind.intent().active() && !r.mind.intent().reached() && r.plays == KILO_LOOP_INTENT_FAILS_MAX, "plays %d active %d", r.plays,
         (int)r.mind.intent().active());
  bool sat = false;  // the first step ended sitting, meant standing
  for (const auto& s : all<kilo_rec_intent_step_t>(r.records(), KILO_WALK_RECORD_INTENT_STEP))
    sat = sat || (s.v.ended && s.v.step == 1 && s.v.state == (uint8_t)State::Sitting && s.v.to == (uint8_t)State::Standing);
  CHECK(sat && r.ended(KILO_INTENT_EVENT_GAVE_UP, State::Standing));
  CHECK(r.state() == State::Sitting);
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
  CHECK(r.plays >= 1 && r.played("pop") >= 1 && r.tries().at(0) == "right");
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
  CHECK(r.recs().key("B6", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_FALLEN) == 1 && r.signals(signals::Signal::Refused) == 1);
}

// ---- automatic righting: lying still on a side or his back he gets up by himself ----

// He falls onto his side (the board's fall reflex: FELL, FALLEN) at `at_s` after the start and lies there;
// rate_roll_a16 jitters his roll rate (a hand holding him) when not 0.
void fall_right(Rig& r, double at_s, int16_t rate_roll_a16 = 0) {
  while ((double)r.body.clock.t / 1e6 < at_s) r.run_ms(100);
  r.until_player_free();  // (an idle move of the alive layer's)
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

// How many get-ups the mind asked for by itself.
int by_himself(const Rig& r) { return (int)r.mind.requests().asked(request::Asker::Mind); }

// When the mind may act by itself: its own waits (spec [loops.righting]).
constexpr double kBootS = KILO_LOOP_RIGHTING_BOOT_MS / 1e3;
constexpr uint32_t kLieMs = KILO_LOOP_RIGHTING_LIE_MS;

void test_automatic_righting() {
  {  // lying still on his side: after kLieMs still he gets up by himself, the same move as B1, and stands
    Rig r;
    r.body.eyes = true;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    r.run_ms(kLieMs * 3 / 4);
    CHECK(r.state() == State::OnRightSide && r.get_ups() == 0 && !r.mind.intent().active());
    for (int i = 0; i < 100 && !r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(by_himself(r) == 1 && r.mind.intent().righting() && r.mind.intent().goal() == State::Standing);
    for (int i = 0; i < 400 && r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(r.tries() == std::vector<std::string>{"right"});
    CHECKF(r.state() == State::Standing && r.mind.intent().reached() && r.get_ups() >= 1, "state %s",
           state_name(r.state()));
    CHECK(r.signals(signals::Signal::Done) == 1);
    CHECKF(intents_line(r).find(" get_ups=1 automatic=1 ") != std::string::npos, "%s", intents_line(r).c_str());
    // the mind's own ask of the one request path, then the intent's: its get-up played, its STAND latched
    CHECK(by_himself(r) == 1 && r.mind.requests().asked(request::Asker::Intent) >= 2);
    // he falls again: up again by himself (the spell's get-up is his again once he stood)
    int before = r.get_ups();
    fall_right(r, (double)r.body.clock.t / 1e6 + 2);
    for (int i = 0; i < 200 && r.get_ups() == before; i++) r.run_ms(50);
    CHECK(r.get_ups() > before);
  }
  {  // right after the start: not before the estimate has had kBootS; then he does
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, 2);
    r.run_ms((uint32_t)(kBootS * 500));
    CHECK(r.state() == State::OnRightSide && r.get_ups() == 0 && !r.mind.intent().active());
    for (int i = 0; i < 200 && r.get_ups() == 0; i++) r.run_ms(50);
    CHECKF(r.get_ups() >= 1 && (double)r.body.clock.t / 1e6 > kBootS, "get-ups %d at %.1f s", r.get_ups(),
           (double)r.body.clock.t / 1e6);
  }
  {  // held in a hand: his roll rate 6 deg/s (the estimate's 20 deg/s calls that still; a floor does not
     // move him so): never by himself
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1, 6 * kDeg);
    r.run_ms(15000);
    CHECKF(r.state() == State::OnRightSide && r.get_ups() == 0 && !r.mind.intent().active(), "state %s get-ups %d",
           state_name(r.state()), r.get_ups());
    // put down: lying still, he gets up
    r.body.rate_roll = 0;
    for (int i = 0; i < 100 && r.get_ups() == 0; i++) r.run_ms(50);
    CHECK(r.get_ups() >= 1);
  }
  {  // the battery too low for the get-up: refused with the numbers, the eyes' orange flashes, he stays down,
     // and not again by himself (B1 asks again)
    MindConfig c = Rig::remote_cfg();
    c.battery_moves = MindRig::kFreshPack;
    Rig r(c);
      r.body.batt_mv = 6500;  // under the get-up's battery (no play on this pack: 7400)
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    r.run_ms(6000);
    const size_t refused = r.recs().ended("pop", KILO_PLAY_END_REFUSED);
    CHECKF(r.get_ups() == 0 && refused == 1 && by_himself(r) == 1, "get-ups %d refused %zu", r.get_ups(), refused);
    const record::Run* run = r.mind.recorder().find(r.mind.recorder().runs_total());
    CHECK(run != nullptr && std::string(run->text, run->text_len) == "trick=pop end=REFUSED");
    CHECK(r.signals(signals::Signal::RefusedBattery) == 1 && r.signals(signals::Signal::Failed) == 0);
    r.run_ms(20000);
    CHECKF(r.get_ups() == 0 && by_himself(r) == 1 && intents_line(r).find(" battery_refused=1") != std::string::npos, "%s",
           intents_line(r).c_str());
    r.body.batt_mv = 8000;  // charged (and the reading at rest follows within 20 s): B1 asks again
    r.run_ms(21000);
    r.key(0x4A, 300);
    for (int i = 0; i < 400 && r.mind.intent().active(); i++) r.run_ms(50);
    CHECK(r.get_ups() >= 1 && r.state() == State::Standing);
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
    for (int i = 0; i < 300 && r.get_ups() == 0; i++) r.run_ms(50);
    CHECKF(r.get_ups() >= 1 && r.mind.intent().counters().battery_refused == 0, "usb %d: get-ups %d", usb, r.get_ups());
  }
  {  // a key while it plays never stops it: the get-up goes on, then the key's wish (A7: rest); B6 is the
     // get-up's own goal already
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    fall_right(r, kBootS + 1);
    for (int i = 0; i < 500 && r.mind.intent().play() == 0; i++) r.run_ms(20);
    CHECK(r.get_ups() == 1);
    r.key(0x02, 40);  // B6 while it plays: on its way there already
    CHECK(r.recs().key("B6", KILO_KEY_OUTCOME_DONE) == 1 && r.mind.intent().righting() && r.get_ups() == 1);
    r.key(0xA2, 40);  // A7 while it plays: after it
    CHECK(r.mind.intent().righting() && r.mind.remote().busy());
    for (int i = 0; i < 400 && (r.mind.remote().busy() || r.mind.intent().active()); i++) r.run_ms(50);
    CHECKF(r.state() == State::Resting && r.recs().key("A7", KILO_KEY_OUTCOME_DONE) == 1, "state %s",
           state_name(r.state()));
  }
  {  // the self-measurement (C5 twice): while it runs, no get-up by himself, whatever he reads
    Rig r;
    r.start();
    r.put(KILO_POSTURE_STAND, "stand");
    while ((double)r.body.clock.t / 1e6 < 11) r.run_ms(100);
    r.until_player_free();
    r.key(0x90, 300);  // C5: the calibration posture
    r.key(0x90, 300);  // C5 again: standing, then the self-measurement
    for (int i = 0; i < 300 && !r.mind.measure().active(); i++) r.run_ms(20);
    CHECK(r.mind.measure().active());
    r.body.roll = -89 * kDeg;  // he reads as on his side, still
    bool fired_measuring = false;
    for (int i = 0; i < 300; i++) {
      r.run_ms(20);
      fired_measuring = fired_measuring || (r.mind.measure().active() && by_himself(r) > 0);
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
    CHECKF(r.get_ups() == 0 && r.state() == State::OnRightSide && by_himself(r) == 0 && r.mind.host_controls(),
           "get-ups %d state %s", r.get_ups(), state_name(r.state()));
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
  CHECKF(r.state() == State::Standing && r.mind.intent().reached(), "state %s", state_name(r.state()));
  CHECK(r.tries() == std::vector<std::string>{"right"});
  const auto up = all<kilo_rec_get_up_t>(r.records(), KILO_WALK_RECORD_GET_UP);
  CHECK(up.size() == 2 && !up[0].v.judged && up[0].v.best <= up[0].v.start && up[1].v.up == 1 && up[1].v.try_n == 1);
  // the throw asks no joint past what it reaches
  static engine::Pop pop;
  const planner::BodyModel m;
  CHECK(pop.build(m, engine::PopGoal{}) &&
        engine::travel_cut(m, engine::Servos::Reseated, pop.trick(), pop.mirror()).frame < 0);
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
  CHECK(r.recs().accepted(KILO_REQUEST_ASKER_INTENT, KILO_REQUEST_WHAT_POSTURE) == 1 && r.body.mode == KILO_MODE_IDLE &&
        r.posture_goal() == KILO_POSTURE_REST && r.plays == 0);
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
  CHECK(!r.mind.intent().active() && !r.playing && r.mind.player().result().state == tricks::PlayState::Done &&
        r.mind.player().result().reason != tricks::kDone);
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
  CHECK(!r.mind.intent().active() && r.mind.intent().counters().cancelled == 1 &&
        r.ended(KILO_INTENT_EVENT_CANCELLED, State::Standing));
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
  for (behaviour::Weight& w : napper.weights[behaviour::kNap]) w = {};
  napper.weights[behaviour::kNap][0] = {1, {behaviour::kBase}, 10.0};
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
  CHECKF(lay && r.mind.alive().tricks_played() == before + 1 && r.played("be_sitting") == 1 &&
             std::strstr(r.mind.alive().last_trick(), "_sit") != nullptr,
         "lay %d, %u tricks", lay, r.mind.alive().tricks_played() - before);
  r.run_ms(15000);  // done: the tree naps again
  CHECKF(r.state() == State::Resting && !r.mind.alive().trick_asked(),
         "state %s", state_name(r.state()));
  // napping: A5 three times at once: the first gets him up, the second is the next, the third is refused
  before = r.mind.alive().tricks_played();
  r.key(A5, 100);
  CHECK(r.mind.alive().trick_waiting() && r.recs().key("A5", KILO_KEY_OUTCOME_REFUSED) == 0);
  r.key(A5, 100);
  CHECK(!r.mind.remote().last_failed() && r.recs().key("A5", KILO_KEY_OUTCOME_REFUSED) == 0);
  r.key(A5, 100);
  CHECK(r.mind.remote().last_failed() && r.recs().key("A5", KILO_KEY_OUTCOME_REFUSED) == 1);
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
  CHECK(r.mind.alive().trick_failures() == 0 && r.recs().key(nullptr, KILO_KEY_OUTCOME_DROPPED) == 0);
}

// The belief keeps its error against the model, whatever it answers.
void test_residual() {
  Estimator e(model(), kNumbers);
  const Row& sit = table().rows[0];
  const Cmd asked = sit.state == State::Sitting ? Cmd::Sit : sit.state == State::Resting ? Cmd::Rest : Cmd::Stand;
  auto feed = [&](int pitch, int roll, Cmd cmd, uint64_t still) {
    e.feed({1000, (int16_t)pitch, (int16_t)roll, still, KILO_MODE_IDLE, cmd});
    return e.residual();
  };
  Residual r = feed(sit.pitch + 5, sit.roll - 7, asked, kStillUs);
  CHECK(r.against == sit.state && r.has_pitch && r.err_pitch == 5 && r.err_roll == -7 && r.at_us == 1000);
  r = feed(sit.pitch + 5, sit.roll, asked, kStillUs - 1);  // moving: nothing is predicted
  CHECK(r.against == State::Unknown && r.err_pitch == 0);
  r = feed(sit.pitch, sit.roll + kSideA16 - 160, asked, kStillUs);  // fits nothing: against what was asked
  CHECKF(r.against == sit.state && r.err_roll == kSideA16 - 160, "against %s, %d", state_name(r.against), r.err_roll);
  r = feed(sit.pitch, sit.roll + kSideA16 - 160, Cmd::None, kStillUs);
  CHECK(r.against == State::Unknown);
  r = feed(0, kSideA16 + 160, Cmd::None, kStillUs);  // on a side the roll alone
  CHECK((r.against == State::OnLeftSide || r.against == State::OnRightSide) && !r.has_pitch);
}

}  // namespace

// ---- Kilo's posture now and who has the body now (state/sensed.h, state/asked.h, state/activity.h) ----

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
  const state::Sensed& pos = r.mind.kilo().now.sensed;
  const state::Asked& asked = r.mind.kilo().now.asked.now();
  CHECK(pos.is() == State::Standing && pos.upright() && asked.posture == KILO_POSTURE_STAND && !pos.down());
  CHECK(pos.where() == KILO_POSTURE_STAND && asked.source == KILO_POSTURE_SOURCE_GOAL);
  CHECK(r.mind.change_refusal() == nullptr);
  // B6 from standing to sitting: a posture move has him; the laptop's calibration change is refused
  CHECK(r.mind.requests().posture(request::Asker::Key, "sit", -1, "remote A6").accepted);
  bool refused = false;
  for (int i = 0; i < 200 && r.mind.intent().active(); i++) {
    r.run_ms(20);
    const char* why = r.mind.change_refusal();
    if (r.mind.intent().active()) refused = refused || (why != nullptr && std::strstr(why, "a posture move") != nullptr);
  }
  CHECK(refused && pos.is() == State::Sitting && asked.posture == KILO_POSTURE_SIT);
  // on his side; the reflex lets go (IDLE): down all the same
  fall_right(r, (double)r.body.clock.t / 1e6 + 1);
  r.run_ms(300);
  CHECK(pos.reflex && pos.down());
  r.body.mode = KILO_MODE_IDLE;
  r.run_ms(1200);
  CHECKF(!pos.reflex && pos.down() && pos.is() == State::OnRightSide &&
             !pos.upright() && pos.where() == 0,
         "reflex %d down %d state %s", (int)pos.reflex, (int)pos.down(), state_name(pos.is()));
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

int main() {
  return run_cases("intent", {
      CASE(test_table_is_the_models),
      CASE(test_fallen_from_the_attitude_alone),
      CASE(test_the_posture_asked_is_a_prior),
      CASE(test_the_estimate_settles_and_confirms),
      CASE(test_steps),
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
