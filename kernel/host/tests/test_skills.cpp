// The original firmware's tricks as engine moves (engine/skill.h), on the laptop: the conversion of the
// original's keyframes (joint order, sign and zero) against poses whose meaning is plain (sitting,
// standing, hi's raised paw), its timing against the original's formula; the model's screen and which
// tricks it calls risky (derived, not listed here: the keys and the random mode follow from it); every
// trick made whole and a slice at a time; every trick played to its end through the Mind on the scripted
// body (no physics: the timing, the stream and the way back, not how he balances), from standing and from
// sitting, and back to where it started; each key of rows 2 and 3; a second press stops it; the one maker
// every asker shares (engine/maker.h).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "engine/maker.h"
#include "engine_access.h"
#include "engine/pop.h"
#include "engine/skill.h"
#include "engine/work.h"
#include "remote/keys.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;
using namespace kilo::engine;

static const kilo::planner::BodyModel kBody;  // Kilo's body: the (frozen) model as built

namespace {

bool legs_equal(const Joints& a, const Joints& b) {
  for (int k = 3; k < kJoints; k++)
    if (a.a[k] != b.a[k]) return false;
  return true;
}

// The original's keyframes as this body's joints.
void test_conversion() {
  Converted c;
  Joints stand, sit;
  posture_joints(KILO_POSTURE_STAND, &stand);
  posture_joints(KILO_POSTURE_SIT, &sit);
  // hi starts sitting: its first row's legs are the body's sit (the original's -90 hind shoulders are
  // clamped to the joint's -80, as the original clamped them and as the body's own sit is)
  int hi = find_skill("hi");
  CHECK(hi >= 0 && find_skill("hi") == find_skill(kSkills[hi].token) && find_skill("pu") == find_skill("push_up"));
  CHECK(find_skill("nope") < 0 && find_skill(nullptr) < 0);
  CHECK(convert(kBody, kSkills[hi], &c) && c.from == KILO_POSTURE_SIT && legs_equal(c.pose[0], sit));
  Joints raw;
  original_row(kSkills[hi], 0, &raw);
  CHECK(raw.a[5] == -90 && raw.a[6] == -90 && c.pose[0].a[5] == -80 && c.pose[0].a[6] == -80);
  // hi's wave (its third row in legacy/InstinctNybble.h: 35, -15, -86, 0, -3, -3, 3, 3, -75, 43, -85, -72,
  // 40, 53, 60, 6): pan, tilt, tail, then the shoulders LF RF RB LB and the knees LF RF RB LB, the left
  // front paw up and forward (shoulder -75, knee 40), the right hind shoulder clamped
  const real wave[kJoints] = {35, -15, -86, -75, 43, -80, -72, 40, 53, 60, 6};
  bool same = true;
  for (int k = 0; k < kJoints; k++) same = same && c.pose[2].a[k] == wave[k];
  CHECK(same);
  // ... and it ends standing: its last row's legs within a few degrees of the body's stand
  real most = 0;
  for (int k = 3; k < kJoints; k++) most = std::fmax(most, std::fabs(c.pose[c.rows - 1].a[k] - stand.a[k]));
  CHECKF(most <= 11, "%.1f", (double)most);
  // timing, the original's transform(): row 1 from row 0 moves the left hind knee 40 deg at speed 8:
  // round(40 / 2) + 1 = 21 passes of 7.4 ms = 155 ms; its delay 2 x 50 ms; at the pace (test_the_pace)
  CHECK(c.dur[1] == (155 * 100 / KILO_HOST_TRICK_PACE_PCT + 10) / 20 &&
        c.hold[1] == (100 * 100 / KILO_HOST_TRICK_PACE_PCT + 10) / 20 && c.ease[1] == tricks::kCosine);
  // the loop written out: rows 2 and 3 three times (2 + 2 x 3 + 2 rows); a repeat of row 2 from row 3 is
  // quicker than the first from row 1
  CHECK(c.rows == 10 && c.repeats == 0 && c.dur[4] < c.dur[2]);
  // nod and table start standing; the table's legs are the stand's
  CHECK(convert(kBody, kSkills[find_skill("nod")], &c) && c.from == KILO_POSTURE_STAND);
  CHECK(convert(kBody, kSkills[find_skill("table")], &c) && c.from == KILO_POSTURE_STAND);
  // come here's 106 rows keep the original's loop (0..20, five times): too many to write out
  CHECK(convert(kBody, kSkills[find_skill("come_here")], &c) && c.rows == 22 && c.loop_start == 0 && c.loop_end == 20 &&
        c.repeats == 5);
  // the posture (buttUp): one row, held 2 s
  CHECK(convert(kBody, kSkills[find_skill("butt_up")], &c) && c.posture && c.rows == 1 && c.hold[0] == kSkillPostureHold);
  // dig: 29 rows written out
  CHECK(convert(kBody, kSkills[find_skill("dig")], &c) && c.rows == 29 && c.repeats == 0);
}

// The signs and zeros against the model: sitting (the original's own sit, and the good boy, which the
// original says sits 30 deg nose up) the rest finder has him nose up by about as much; standing, level.
void test_sign_and_zero_by_the_model() {
  planner::BodyModel m;
  Joints sit, stand;
  posture_joints(KILO_POSTURE_SIT, &sit);
  posture_joints(KILO_POSTURE_STAND, &stand);
  Rest rs = rest(m, Servos::Reseated, sit), rt = rest(m, Servos::Reseated, stand);
  CHECKF(rs.pitch > 22 && rs.pitch < 35 && std::fabs(rt.pitch) < 2, "sit %.1f stand %.1f", (double)rs.pitch,
         (double)rt.pitch);
  static Skills sk;
  CHECK(sk.build(m, "good_boy"));
  const tricks::Trick& t = sk.trick();
  CHECK(t.track_a16 != nullptr && t.track_roll_a16 != nullptr);
  int last_row = sk.rows_end() - 1;
  real nose_up = (real)t.track_a16[last_row] / 16 + m.imu_pitch_deg;  // back to the body's pitch
  CHECKF(std::fabs(nose_up - 30) < 6, "good boy %.1f (the original: 30)", (double)nose_up);
}

// The screen: which tricks the model calls risky, and that the keys and the random mode follow from it.
// Butt_up asked the left front leg 17.5 and 27.75 degrees past its servo's travel. Made, every row's
// leg angle is what its joint reaches (clamped there), and the log says so once.
void test_rows_clamped_to_reach() {
  planner::BodyModel m;
  static Skills sk;
  CaptureLog log;
  sk.set_log(&log);
  CHECK(sk.build(m, "butt_up"));
  CHECK(sk.reach_cuts() > 0 && log.has("skill butt_up: ") && log.has("past what the joint reaches"));
  const tricks::Trick& t = sk.trick();
  for (int f = sk.first_row(); f < sk.rows_end(); f++)
    for (int k = 3; k < kJoints; k++) {
      real a = t.frames[f].ang[k];
      CHECKF(planner::m_fabs(applied(m, Servos::Reseated, k, a) - a) <= (real)1.0, "frame %d joint %d: %d", f, k, (int)a);
    }
  size_t lines = log.lines.size();
  CHECK(sk.build(m, "butt_up", Use::Laptop, KILO_POSTURE_SIT) && log.lines.size() == lines);  // once
}

void test_the_screen_decides() {
  planner::BodyModel m;
  static Skills sk;
  CHECK(sk.screen_all(m, kAllSteps));
  std::string risky;
  for (int i = 0; i < kSkillCount; i++) {
    const Screen& s = sk.screen(i);
    CHECK(s.done);
    // the verdict is the prediction's: recomputed from its numbers here
    bool r = (s.contacts & ~kMayCarry) != 0 || s.roll_most > kRiskRollDeg || s.nose_up_lo < -kRiskNoseDownDeg ||
             s.nose_up_hi > kRiskNoseUpDeg || s.drop > kRiskDropMm || s.over_s > m.hold_over_s;
    CHECKF(r == s.risky && (s.why[0] != 0) == r, "%s", kSkills[i].name);
    if (s.risky) risky += std::string(kSkills[i].name) + " ";
    std::printf("skills: %-13s %-5s worst lean %5.1f deg, topple %4.1f mm, servo load %.2f kg cm for %.1f s past "
                "what it holds%s%s\n", kSkills[i].name, s.from == KILO_POSTURE_SIT ? "sit" : "stand", (double)s.worst(),
                (double)s.drop, (double)s.load, (double)s.over_s, s.risky ? ", risky: " : "", s.why);
  }
  // what the model says today: play dead and the handstand among them
  CHECK(sk.screen(find_skill("play_dead")).risky && sk.screen(find_skill("handstand")).risky);
  // high five: risky (it tips on the way, and sits back on more than his feet, knees and haunches); sitting
  // back with one paw up, the hind foot on the side the weight goes to carries the more (engine/rest.h
  // leg_load), and its shoulder is past hold_kgcm for over hold_over_s: too heavy for a servo
  const Screen& five = sk.screen(find_skill("high_five"));
  CHECKF(five.risky && five.load > m.hold_kgcm && five.over_s > m.hold_over_s && five.drop > kRiskDropMm, "%s %.2f",
         five.why, (double)five.over_s);
  // every key of rows 2 and 3 plays a trick the model passes
  int keyed = 0;
  for (const remote::Key& k : remote::kKeyTable) {
    if (k.kind != remote::Kind::Trick || std::strcmp(k.grid, "A1") == 0) continue;
    keyed++;
    int i = find_skill(k.name);
    CHECKF(i >= 0 && sk.allowed(i), "%s %s", k.grid, k.name);
  }
  CHECK(keyed == 6);
  // the six asked for (A3 hi, B3 push-ups, C3 handshake, A2 scratch, B2 kick, C2 boxing), each on its key unless
  // the model tips it; then the safest others in its place (the least worst lean), in the order of the keys
  const char* asked[6] = {"hi", "push_up", "handshake", "scratch", "kick", "boxing"};
  const char* grid[6] = {"A3", "B3", "C3", "A2", "B2", "C2"};
  bool taken[kSkillCount] = {};
  for (const char* a : asked) taken[find_skill(a)] = true;
  for (int g = 0; g < 6; g++) {
    int want = find_skill(asked[g]);
    if (sk.screen(want).risky) {
      int best = -1;
      for (int i = 0; i < kSkillCount; i++)
        if (!taken[i] && sk.allowed(i) && (best < 0 || sk.screen(i).worst() < sk.screen(best).worst())) best = i;
      want = best;
      taken[best] = true;
    }
    const remote::Key* k = nullptr;
    for (const remote::Key& x : remote::kKeyTable)
      if (std::strcmp(x.grid, grid[g]) == 0) k = &x;
    CHECKF(k != nullptr && want >= 0 && std::strcmp(k->name, kSkills[want].name) == 0, "%s: %s, the model says %s",
           grid[g], k ? k->name : "?", want >= 0 ? kSkills[want].name : "?");
  }
  std::printf("skills: risky by the model: %s\n", risky.c_str());
}

// Each trick made from its own posture, whole and a slice at a time; from standing and from sitting.
void test_each_is_made() {
  planner::BodyModel m;
  static Skills whole, sliced;
  for (int i = 0; i < kSkillCount; i++) {
    const char* name = kSkills[i].name;
    CHECKF(whole.build(m, name), "%s: %s", name, whole.why() ? whole.why() : "");
    const tricks::Trick& t = whole.trick();
    CHECKF(tricks::trick_problem(t) == nullptr && t.n_frames <= tricks::kMaxFrames && t.frame_names != nullptr &&
               std::strcmp(t.name, name) == 0 && whole.first_row() >= 0 && whole.rows_end() > whole.first_row(),
           "%s", name);
    // its design number (spec [designs]), carried by the move as made
    CHECKF(tricks::move_design(name) != 0 && t.design == tricks::move_design(name), "%s", name);
    // risky: a key or the random mode is refused, saying why; the laptop is not
    bool risky = whole.made_screen().risky;
    static Skills key;
    PlanState ks = key.ask(m, name, Use::Key);
    if (ks == PlanState::Planning) ks = key.plan(m, kAllSteps);
    CHECKF((ks == PlanState::Failed) == risky && (!risky || std::strstr(key.why(), "risky") != nullptr), "%s", name);
    // a slice at a time: no pass over its budget (and the rest() under way), the same trick
    CHECK(sliced.ask(m, name, Use::Laptop) == PlanState::Planning);
    int passes = 0;
    for (; passes < 5000 && sliced.state() == PlanState::Planning; passes++) {
      begin_pass();
      uint32_t before = work().rest_steps;
      sliced.plan(m, slice_left());
      CHECKF(work().rest_steps - before <= kPassRestSteps + kRestCallSteps, "%s pass %d", name, passes);
    }
    CHECKF(sliced.state() == PlanState::Ready && tricks::trick_crc16(sliced.trick()) == tricks::trick_crc16(t), "%s",
           name);
    // asked again: kept, at once
    CHECK(sliced.ask(m, name, Use::Laptop) == PlanState::Ready);
    // from the other posture: it starts and ends there
    uint8_t other = t.end_posture == KILO_POSTURE_SIT ? KILO_POSTURE_STAND : KILO_POSTURE_SIT;
    CHECKF(whole.build(m, name, Use::Laptop, other) && whole.trick().end_posture == other, "%s from %u", name,
           (unsigned)other);
  }
}

struct Rig : MindRig {
  explicit Rig(const MindConfig& cfg) : MindRig(cfg) { start(); }
};

MindConfig remote_on() {
  MindConfig c;
  c.remote = true;
  return c;
}

// Played until the player is done (the scripted body's clock runs the keys), at most `ms`.
bool play_out(Rig& r, uint32_t ms) {
  for (uint32_t t = 0; t < ms; t += 4) {
    r.pass();
    if (t > 200 && !r.mind.player().busy() && !r.mind.remote().busy()) return true;
  }
  return false;
}

// Every trick through the laptop's way in (TRICK: the remote, as a key), from standing (from sitting: made in
// test_each_is_made), played to its end and back to the posture it started from.
void test_every_trick_plays_to_its_end() {
  {  // the OVERLOAD warning, on a model whose servos give way almost at once (no trick is overloaded on the
     // body model): the trick plays, warned and counted, never refused
    Rig r(remote_on());
    r.attach_recorder();
    r.mind.body_for_test().hold_over_s = (real)0.01;
    r.key(0x02, 40);
    r.run_ms(200);
    CHECK(r.mind.laptop_trick("hands_up") == nullptr);
    CHECK(play_out(r, 60000));
    const tricks::PlayResult& p = r.mind.player().result();
    CHECKF(p.overload && !p.refused && r.log.has("trick hands_up: OVERLOAD: the model says a servo gives way"),
           "overload %d refused %d over %.2f", (int)p.overload, (int)p.refused, (double)p.over_s);
    char line[204];
    r.mind.metric_line(3, line, sizeof line);
    CHECKF(std::string(line).find(" | overload=1 ") != std::string::npos && std::string(line).find("hands_up=1") !=
               std::string::npos, "%s", line);
  }
  {

    for (int i = 0; i < kSkillCount; i++) {
      Rig r(remote_on());
      r.attach_recorder();
      r.key(0x02, 40);  // B6: standing
      r.run_ms(200);
      const char* name = kSkills[i].name;
      CHECKF(r.mind.laptop_trick(name) == nullptr, "%s", name);
      CHECKF(play_out(r, 60000), "%s did not end", name);
      const tricks::PlayResult& p = r.mind.player().result();
      // A move whose predicted attitude leaves the POSE's +-30 degrees (the risky ones: boxing, hands up, hug,
      // play dead) cannot be followed by this rig's body, which reports the POSE's (clamped) attitude: the
      // mind's watch finds it off the model there and stops it, as it should a body that did not go where the
      // model said. On Kilo the body goes there (or the watch stops it).
      const tricks::Trick* tr = r.mind.player().trick();
      // A move the model says a servo cannot hold (past [model.servo] hold_kgcm for longer than hold_over_s:
      // engine/predict.h, the player's load check) plays, with the OVERLOAD warning and counted (kTrickLoadWarn:
      // the recording of such a play is wanted). Overloaded: the three whose weight goes onto one hind foot
      // (engine/rest.h leg_load: each foot its own share): high five (sitting back, one paw up), the
      // handstand and the push-up (rolled onto one side); every other one within hold_over_s.
      bool heavy = !std::strcmp(name, "high_five") || !std::strcmp(name, "handstand") || !std::strcmp(name, "push_up");
      std::printf("skills: %s past hold_kgcm for %.2f s by the model\n", name, (double)p.over_s);
      char over[64];
      std::snprintf(over, sizeof over, "trick %s: OVERLOAD: the model says a servo gives way", name);
      if (heavy)
        CHECKF(p.overload && r.log.has(over) && p.over_s > 3 && !p.refused, "%s: overload %d refused %d over %.2f",
               name, (int)p.overload, (int)p.refused, (double)p.over_s);
      else
        CHECKF(!p.overload && !r.log.has(over) && p.over_s < 0.8f && !p.refused,
               "%s: overload %d refused %d over %.2f", name, (int)p.overload, (int)p.refused, (double)p.over_s);
      bool beyond = false;
      for (int f = 0; tr != nullptr && tr->track_a16 != nullptr && f < tr->n_frames; f++)
        beyond = beyond || tr->track_a16[f] > 30 * 16 || tr->track_a16[f] < -30 * 16 ||
                 (tr->track_roll_a16 != nullptr && (tr->track_roll_a16[f] > 30 * 16 || tr->track_roll_a16[f] < -30 * 16));
      if (beyond) {
        CHECKF(p.state == tricks::PlayState::Done &&
                   (p.reason == tricks::kDone ||
                    (p.off_balance && p.guard != nullptr && std::strstr(p.guard, "OFF BALANCE") != nullptr)),
               "%s: state %d reason %d %s", name, (int)p.state, (int)p.reason, p.guard ? p.guard : "");
        continue;
      }
      CHECKF(p.state == tricks::PlayState::Done && p.reason == tricks::kDone, "%s: state %d reason %d %s", name,
             (int)p.state, (int)p.reason, p.error ? p.error : (p.guard ? p.guard : ""));
      char want[64];
      std::snprintf(want, sizeof want, "%s started: from", name);
      CHECKF(r.log.has(want), "%s", name);
      // back where it started: the end posture latched is the one he was in (the remote's: standing)
      CHECKF(r.mind.player().trick() != nullptr && r.mind.player().trick()->end_posture == KILO_POSTURE_STAND, "%s",
             name);
      // the recorder has the run with the prediction: the path's pitch and roll
      std::snprintf(want, sizeof want, "trick=%s end=DONE", name);
      bool found = false;
      for (uint32_t id = 1; id < 8; id++) {
        const record::Run* run = r.mind.recorder().find(id);
        if (run != nullptr && std::string(run->text, run->text_len) == want) found = true;
      }
      CHECKF(found, "%s", want);
      CHECKF(r.log.has("model"), "%s: no predicted-against-measured line", name);
    }
  }
}

// The keys of rows 2 and 3: each plays its trick; the same key again changes nothing (one press, one action);
// B6 stops it, back to his posture.
void test_the_keys() {
  struct {
    uint8_t cmd;
    const char* name;
  } keys[] = {{0x30, "hi"}, {0x18, "table"}, {0x7A, "handshake"}, {0x10, "scratch"}, {0x38, "kick"}, {0x5A, "come_here"}};
  for (const auto& k : keys) {
    Rig r(remote_on());
    r.key(0x02, 200);  // B6
    r.key(k.cmd, 40);
    for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
    CHECKF(r.mind.player().playing() && std::strcmp(r.mind.player().trick()->name, k.name) == 0, "%s", k.name);
    r.run_ms(300);
    r.key(k.cmd, 40);  // again: it goes on
    r.run_ms(100);
    CHECKF(r.mind.player().playing() && r.log.has("is playing already"), "%s", k.name);
    r.key(0x02, 40);  // B6: stop
    CHECKF(play_out(r, 10000), "%s", k.name);
    const tricks::PlayResult& p = r.mind.player().result();
    CHECKF(p.state == tricks::PlayState::Done && p.reason == tricks::kStopped &&
               r.mind.player().trick()->end_posture == KILO_POSTURE_STAND,  // (back to it: the stop's posture)
           "%s: %d %d", k.name, (int)p.state, (int)p.reason);
  }
  // a risky trick from the laptop plays; its prediction says so in the log
  Rig r(remote_on());
  r.key(0x02, 200);
  CHECK(r.mind.laptop_trick("play_dead") == nullptr);
  for (int i = 0; i < 1000 && !r.mind.player().playing(); i++) r.pass();
  CHECK(r.mind.player().playing() && r.log.has("RISKY"));
  CHECK(r.mind.laptop_trick("nope") != nullptr);
}

// The behaviour tree's play("hi") (the greet): the engine's, made over the passes, then played to its end.
void test_the_tree_plays_one() {
  Rig r(remote_on());
  r.key(0x02, 200);
  behaviour::BodyIface& b = r.mind.behaviour_body();
  uint32_t h = b.play("hi");
  CHECK(h != 0 && b.play_status(h) == behaviour::Status::Running);
  behaviour::Status s = behaviour::Status::Running;
  for (int i = 0; i < 20000 && s == behaviour::Status::Running; i++) {
    r.pass();
    s = b.play_status(h);
  }
  CHECK(s == behaviour::Status::Success && std::strcmp(r.mind.player().trick()->name, "hi") == 0);
  CHECK(b.play("nope") == 0);
  // cancelled while it is being made: never played
  uint32_t c = b.play("dig");
  b.play_cancel(c);
  r.run_ms(2000);
  CHECK(std::strcmp(r.mind.player().trick()->name, "hi") == 0);
}

// A trick's ticks, frames [from, to), its kept loop played as often as it repeats.
uint32_t ticks_of(const tricks::Trick& t, int from, int to) {
  uint32_t n = 0;
  for (int f = from; f < to; f++) {
    uint32_t one = (uint32_t)t.frames[f].dur + t.frames[f].hold;
    int reps = t.repeats > 1 && f >= t.loop_start && f <= t.loop_end ? t.repeats : 1;
    n += one * (uint32_t)reps;
  }
  return n;
}

// The pace: every row of every trick takes the original's time over
// [host] trick_pace_pct (50: twice as long), its moves and its pauses; a jump stays a jump; and no eased
// step asks a joint to move faster than the board's slew limit (SLEW_MAX_A16 a tick). Prints each trick's
// length (its rows, and with the way in and out).
void test_the_pace() {
  CHECK(KILO_HOST_TRICK_PACE_PCT > 0 && KILO_HOST_TRICK_PACE_PCT <= 100);
  // hi's row 1 (40 deg at speed 8: 21 passes of 7.4 ms, 155 ms; its delay 100 ms), at the pace
  Converted c;
  CHECK(convert(kBody, kSkills[find_skill("hi")], &c));
  int want_dur = (155 * 100 / KILO_HOST_TRICK_PACE_PCT + KILO_TICK_MS / 2) / KILO_TICK_MS;
  int want_hold = (100 * 100 / KILO_HOST_TRICK_PACE_PCT + KILO_TICK_MS / 2) / KILO_TICK_MS;
  CHECKF(c.dur[1] == want_dur && c.hold[1] == want_hold, "hi row 1: %d + %d ticks (want %d + %d)", c.dur[1],
         c.hold[1], want_dur, want_hold);
  planner::BodyModel m;
  static Skills sk;
  const real slew = (real)160 / 16;  // SLEW_MAX_A16: 10 deg a tick
  std::printf("skills: the pace %u%% of the original's speed; seconds: the original's rows, then with the way in "
              "and out\n", (unsigned)KILO_HOST_TRICK_PACE_PCT);
  for (int i = 0; i < kSkillCount; i++) {
    const char* name = kSkills[i].name;
    CHECKF(sk.build(m, name), "%s", name);
    const tricks::Trick& t = sk.trick();
    for (int f = sk.first_row(); f < sk.rows_end(); f++) {
      if ((t.frames[f].flags & tricks::kEasingMask) == tricks::kStep || f == 0) continue;
      real most = 0;
      for (int k = 0; k < kJoints; k++)
        most = planner::m_max(most, planner::m_fabs((real)t.frames[f].ang[k] - (real)t.frames[f - 1].ang[k]));
      // a cosine ease's steepest tick is pi/2 times its mean
      real rate = most / t.frames[f].dur * (real)1.5708;
      CHECKF(rate <= slew + (real)0.01 || t.frames[f].dur == 255, "%s frame %d: %.1f deg a tick", name, f,
             (double)rate);
    }
    std::printf("skills: %-13s rows %5.2f s, whole %5.2f s\n", name,
                (double)ticks_of(t, sk.first_row(), sk.rows_end()) * KILO_TICK_MS / 1000,
                (double)ticks_of(t, 0, t.n_frames) * KILO_TICK_MS / 1000);
  }
}

}  // namespace

// Hi tipped him over onto his left side twice, once on its own last row (the original's
// way up from its three-legged sit, 0.1 mm inside the tripod in the model) and once on a stop's straight line
// from the raised paw to standing. Now: the last row is left out for the engine's way back from the paw put
// down (it keeps the posture margin); a stop while the paw waves lands through the paw put down; and from
// sitting the same. Every trick: the moves into its last rows keep the posture margin where the engine's way
// back can, and a stop lands only where that keeps more margin than the straight line.
void test_hi_keeps_its_margin() {
  planner::BodyModel m;
  static Skills sk;
  const uint8_t from[2] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT};
  for (uint8_t at : from) {
    CHECK(sk.build(m, "hi", Use::Key, at));
    const tricks::Trick& t = sk.trick();
    const Screen& s = sk.made_screen();
    CHECKF(sk.trimmed() == 1 && !s.risky && s.margin >= kPostureMarginMm && s.back_margin >= kPostureMarginMm,
           "from %u: trimmed %d margin %.1f back %.1f", (unsigned)at, sk.trimmed(), (double)s.margin,
           (double)s.back_margin);
    int last = sk.rows_end() - 1;
    CHECKF(std::strcmp(t.frame_names[last], "r8") == 0, "%s", t.frame_names[last]);  // the paw put down
    int waves = 0;
    for (int f = sk.first_row(); f < last; f++) {
      if (t.frame_names[f][1] < '2') continue;  // r0, r1: before the paw goes up
      CHECKF(t.land_to != nullptr && t.land_to[f] == last, "frame %s lands %u", t.frame_names[f], (unsigned)t.land_to[f]);
      waves++;
    }
    CHECK(waves == 6 && s.stop_margin >= kPostureMarginMm);
    for (int f = last; f < t.n_frames; f++) CHECK(t.land_to[f] == f);  // the way back goes on
  }
  // every trick a key may play: the way back keeps the posture margin, or the log says it does not
  CaptureLog log;
  sk.set_log(&log);
  for (int i = 0; i < kSkillCount; i++) {
    if (!sk.build(m, kSkills[i].name, Use::Laptop, KILO_POSTURE_STAND)) continue;
    const Screen& s = sk.made_screen();
    char want[64];
    std::snprintf(want, sizeof want, "skill %s: its way back to stand keeps", kSkills[i].name);
    CHECKF(s.back_margin >= kPostureMarginMm || log.has(want), "%s", kSkills[i].name);
    if (s.back_margin < kPostureMarginMm) std::printf("skills: %s: its way back keeps %.1f mm\n", kSkills[i].name, (double)s.back_margin);
  }
  // on the scripted body: the second A3 while the paw waves lands through the paw put down, then stands
  Rig r(remote_on());
  r.key(0x02, 200);  // B6
  r.key(0x30, 40);   // A3
  for (int i = 0; i < 4000 && !r.log.has("trick hi: playing"); i++) r.pass();
  char design[32];  // the play's log line carries the move's design number
  std::snprintf(design, sizeof design, ", design %u), from body tick", (unsigned)tricks::move_design("hi"));
  CHECK(r.log.has(design));
  for (int i = 0; i < 2000 && !r.log.has(" s r3:") && !r.log.has(" s r4:"); i++) r.pass();
  r.key(0x02, 40);  // B6: stop
  CHECK(play_out(r, 20000));
  const tricks::PlayResult& p = r.mind.player().result();
  CHECKF(p.state == tricks::PlayState::Done && p.reason == tricks::kStopped && r.log.has("trick hi: landing: from r") &&
             r.log.has("the planned way down, from r8"), "%d %d", (int)p.state, (int)p.reason);
  // sat down by something else than a posture key (the rear-up, which ends sitting; here the mind's
  // own posture move): A3 makes hi from sitting, where the state estimate has him, and back to sitting
  Rig s(remote_on());
  s.key(0x02, 200);  // B6
  CHECK(s.mind.requests().posture(request::Asker::Key, "sit", -1, "test").accepted);
  for (int i = 0; i < 4000 && (s.mind.intent().active() || s.mind.estimator().state() != intent::State::Sitting); i++)
    s.pass();
  CHECK(s.mind.estimator().state() == intent::State::Sitting);
  s.key(0x30, 40);  // A3
  for (int i = 0; i < 4000 && !s.log.has("hi started: from"); i++) s.pass();
  CHECK(s.log.has("hi started: from sit") && s.mind.player().trick()->end_posture == KILO_POSTURE_SIT);
}

// The one maker (engine/maker.h) for every asker: a key's ask replaces the idle layer's being made, and the
// idle layer is told so and never gets it; an ask after a key's being made or held is refused; a key's move
// made while the trick before it lands is held for the key until it lets go, and the trick that lands is
// never written meanwhile.
struct MakerRig : LinkListener {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  perception::Stillness still{kBody};
  tricks::TrickPlayer player{link, body.clock, log, kBody, still};
  Maker maker{player, &log};
  MakerRig() {
    body.follow_model = false;
    link.set_listener(this);
    link.connect();
    for (int i = 0; i < 20; i++) pass();
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    still.on_telemetry(link.state().telemetry_at_us, t);
    player.on_telemetry(t);
  }
  void on_event(const kilo_event_t& e) override { player.on_event(e); }
  void pass() {
    begin_pass();
    body.step();
    link.mark_alive();
    link.poll();
    player.poll();
    maker.poll();
    body.react();
  }
  PlanState made(uint32_t t) {
    for (int i = 0; i < 20000 && maker.state(t) == PlanState::Planning; i++) pass();
    return maker.state(t);
  }
};

void test_one_maker_for_every_asker() {
  MakerRig r;
  MoveAsk idle;
  idle.name = "sniff";
  idle.who = Asker::Idle;
  idle.at = KILO_POSTURE_STAND;
  uint32_t i1 = test::ask(r.maker, idle);
  CHECK(i1 != 0 && r.maker.state(i1) == PlanState::Planning && test::ask(r.maker, idle) == i1);  // again: it goes on
  MoveAsk key;
  key.name = "hi";
  key.who = Asker::Key;
  key.at = KILO_POSTURE_STAND;
  uint32_t k1 = test::ask(r.maker, key);
  CHECKF(r.maker.state(i1) == PlanState::Failed && std::strstr(r.maker.why(i1), "gave way to a key's hi") &&
             r.maker.ready(i1) == nullptr, "%s", r.maker.why(i1));
  uint32_t i2 = test::ask(r.maker, idle);
  CHECKF(r.maker.state(i2) == PlanState::Failed && std::strstr(r.maker.why(i2), "making hi for a key"), "%s",
         r.maker.why(i2));
  CHECK(r.made(k1) == PlanState::Ready && r.maker.ready(k1)->skill && r.maker.state(i1) == PlanState::Failed);
  i2 = test::ask(r.maker, idle);  // made and not yet played: held for the key
  CHECKF(r.maker.state(i2) == PlanState::Failed && std::strstr(r.maker.why(i2), "holding hi for a key"), "%s",
         r.maker.why(i2));
  // the key plays it, then stops it: it lands; the next key's move is made meanwhile and held
  const tricks::Trick* hi = r.maker.ready(k1)->trick;
  CHECK(test::play(r.player, *hi) != 0);
  r.maker.release(k1);
  CHECK(r.maker.state(k1) == PlanState::Failed && r.maker.ready(k1) == nullptr);  // let go
  for (int i = 0; i < 4000 && !r.player.playing(); i++) r.pass();
  for (int i = 0; i < 250; i++) r.pass();  // 1 s in: the paw up
  CHECK(r.player.playing());
  r.player.stop();
  CHECK(r.player.busy());
  const uint16_t crc = tricks::trick_crc16(*hi);
  key.name = "kick";
  uint32_t k2 = test::ask(r.maker, key);
  bool overlapped = false;
  for (int i = 0; i < 20000 && r.maker.state(k2) == PlanState::Planning; i++) {
    r.pass();
    overlapped = overlapped || (r.player.busy() && r.maker.state(k2) == PlanState::Ready);
  }
  CHECK(r.maker.state(k2) == PlanState::Ready && r.maker.ready(k2)->trick != hi);
  CHECK(tricks::trick_crc16(*hi) == crc && std::strcmp(hi->name, "hi") == 0);  // the trick landing: never written
  const tricks::Trick* kick = r.maker.ready(k2)->trick;
  for (int i = 0; i < 4000 && r.player.busy(); i++) r.pass();
  CHECK(!r.player.busy() && r.maker.state(k2) == PlanState::Ready && r.maker.ready(k2)->trick == kick);  // held
  std::printf("skills: the maker: kick made %s hi landed\n", overlapped ? "while" : "after");
  CHECK(r.maker.state(test::ask(r.maker, idle)) == PlanState::Failed);
  r.maker.release(k2);
  uint32_t i3 = test::ask(r.maker, idle);
  CHECK(r.made(i3) == PlanState::Ready && std::strcmp(r.maker.ready(i3)->trick->name, "sniff") == 0);
  // the laptop's ask goes before the behaviour's and the idle moves', after a key's
  MoveAsk laptop = idle;
  laptop.who = Asker::Laptop;
  laptop.name = "play_dead";  // risky by the model: the laptop's alone
  uint32_t l1 = test::ask(r.maker, laptop);
  CHECK(r.maker.state(i3) == PlanState::Failed && r.made(l1) == PlanState::Ready);
  MoveAsk tree = idle;
  tree.who = Asker::Behaviour;
  tree.name = "play_dead";
  r.maker.release(l1);
  uint32_t b1 = test::ask(r.maker, tree);
  CHECKF(r.maker.state(b1) == PlanState::Failed && std::strstr(r.maker.why(b1), "risky by the model"), "%s",
         r.maker.why(b1));
  // the engine's own moves, made at once; one unknown
  MoveAsk paw = idle;
  paw.name = "wash_face";
  paw.count = 3;
  uint32_t p1 = test::ask(r.maker, paw);
  CHECK(r.maker.state(p1) == PlanState::Ready && std::strcmp(r.maker.ready(p1)->trick->name, "paw_wash") == 0);
  paw.name = "nope";
  CHECK(r.maker.state(test::ask(r.maker, paw)) == PlanState::Failed);
}

// Every move the maker makes, and the get-up, carries its design number (spec [designs]: the battery table
// and kilo log battery count a play toward its own design only); the spec names exactly those moves.
void test_every_move_carries_its_design() {
  CHECK(KILO_MOVE_DESIGN_COUNT == kSkillCount + 5);
  for (const char* name : {"rear_up", "wash_face", "pee", "stretch", "pop"})
    CHECKF(tricks::move_design(name) != 0, "%s", name);
  CHECK(tricks::move_design("be_standing") == 0 && tricks::move_design(nullptr) == 0);
  MakerRig r;
  for (const char* name : {"rear_up", "wash_face", "pee", "stretch", "hi"}) {
    MoveAsk a;
    a.name = name;
    a.who = Asker::Laptop;
    a.at = KILO_POSTURE_STAND;
    a.count = 2;
    uint32_t t = test::ask(r.maker, a);
    CHECKF(r.made(t) == PlanState::Ready, "%s: %s", name, r.maker.why(t));
    const Made* m = r.maker.ready(t);
    CHECKF(m != nullptr && m->trick->design == tricks::move_design(name), "%s", name);
    r.maker.release(t);
  }
  planner::BodyModel m;
  static Pop pop;
  CHECK(pop.build(m, PopGoal{}) && pop.trick().design == tricks::move_design("pop"));
}

int main() {
  return run_cases("test_skills", {
      CASE(test_the_pace),
      CASE(test_conversion),
      CASE(test_sign_and_zero_by_the_model),
      CASE(test_rows_clamped_to_reach),
      CASE(test_the_screen_decides),
      CASE(test_each_is_made),
      CASE(test_every_trick_plays_to_its_end),
      CASE(test_the_keys),
      CASE(test_hi_keeps_its_margin),
      CASE(test_the_tree_plays_one),
      CASE(test_one_maker_for_every_asker),
      CASE(test_every_move_carries_its_design),
  });
}
