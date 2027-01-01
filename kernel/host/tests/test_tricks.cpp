// The trick model, the keys a trick becomes and the player streaming them to a scripted body
// (tricks/player.h), with the engine's moves (every move is one); the guard cases follow tools/tests
// (kilo.tricks.model).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>
#include <string>
#include "behaviour/alive.h"
#include "engine_access.h"
#include "link/serial_link.h"
#include "state/kilo.h"
#include "tests/body_rig.h"
#include "tests/check.h"
#include "engine/maker.h"
#include "engine/move_records.h"
#include "engine/paw.h"
#include "engine/pee.h"
#include "engine/posture.h"
#include "engine/pop.h"
#include "engine/rear.h"
#include "engine/skill.h"
#include "engine/stretch.h"
#include "util/logring.h"
#include "tests/moves.h"
#include "tricks/path.h"
#include "tricks/player.h"

using namespace kilo;
using namespace kilo::tricks;

static const kilo::state::Body kBody{kilo::power::MoveTable{nullptr, 0, 7400}};  // Kilo's body: the (frozen) model as built

namespace {

// The keys of a trick in play order: the last one's `at` is the trick's length.
uint32_t key_ticks(const Trick& t, uint8_t speed, std::vector<TrickKey>* out = nullptr) {
  KeySeq s(t, speed);
  TrickKey k;
  uint32_t n = 0, last = 0;
  while (s.next(&k) && n++ < 100000) {
    if (out != nullptr) out->push_back(k);
    last = k.at;
  }
  return last;
}

void test_engine_tricks_keep_their_time() {
  // every move is the engine's (no recorded library): the keys of a few, made from SIT and
  // STAND, end where the model's duration says, at any speed
  for (const char* name : {"sniff", "check_around", "hi", "scratch"})
    for (uint8_t at : {KILO_POSTURE_SIT, KILO_POSTURE_STAND}) {
      const Trick& t = test::skill(name, at);
      const char* p = trick_problem(t);
      CHECKF(p == nullptr && t.end_posture == at, "%s: %s", name, p ? p : "");
      for (uint8_t speed : {32, 64, 96}) {
        uint32_t want = 0;
        total_ticks(t, speed, &want);
        CHECKF(key_ticks(t, speed) == want, "%s at %u: %u vs %u", name, speed, key_ticks(t, speed), want);
      }
    }
}

// Every leg set in frame 0 (the stream drives every leg), pan moving.
#define LEGS 30, 30, -30, -30, 30, 30, -30, -30
const tricks::Keyframe kFrames4[] = {
    {2, 0, 1, {0, -128, -128, LEGS}},
    {3, 1, 1, {5, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128}},
    {4, 0, 1, {10, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128}},
    {5, 2, 1, {0, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128}},
};

void test_timing() {
  const uint8_t speeds[6] = {16, 32, 64, 96, 128, 255};
  const uint32_t want[6] = {40, 20, 10, 7, 5, 3};
  for (int i = 0; i < 6; i++) CHECK(phase_ticks(10, speeds[i]) == want[i]);
  CHECK(phase_ticks(0, 64) == 0);
  // play_order(4, 1, 2, 3) == [0, 1, 2, 1, 2, 1, 2, 3]: 2 + 3x(4 + 4) + 7 ticks
  Trick t = {"t", "t", 4, 1, 2, 3, 0xFF01, 0, KILO_POSTURE_STAND, 0, 0, kFrames4, 0};
  uint32_t n = 0;
  CHECK(trick_problem(t) == nullptr);
  std::vector<TrickKey> keys;
  CHECK(total_ticks(t, 64, &n) && n == 2 + 3 * 8 + 7 && key_ticks(t, 64, &keys) == n);
  // the keys: frame 0's move; frame 1's move and hold, frame 2's move, three times; frame 3's move and hold
  const uint32_t at[] = {2, 5, 6, 10, 13, 14, 18, 21, 22, 26, 31, 33};
  const uint8_t fr[] = {0, 1, 1, 2, 1, 1, 2, 1, 1, 2, 3, 3};
  bool same = keys.size() == sizeof at / sizeof at[0];
  for (size_t i = 0; same && i < keys.size(); i++)
    same = keys[i].at == at[i] && keys[i].frame == fr[i] && keys[i].hold == (i == 2 || i == 5 || i == 8 || i == 11) &&
           keys[i].ease == (keys[i].hold ? kLinear : kCosine);
  CHECK(same);
  t.repeats = 1;  // 0 and 1: once
  CHECK(total_ticks(t, 64, &n) && n == 2 + 8 + 7 && key_ticks(t, 64) == n);
  t.repeats = 0;
  CHECK(total_ticks(t, 64, &n) && n == 2 + 8 + 7 && key_ticks(t, 64) == n);
  // a step: the jump one tick in, then the rest of the move as a hold; linear: no EASE
  tricks::Keyframe st[2] = {{2, 0, 1, {0, -128, -128, LEGS}}, {6, 0, kStep, {9, -128, -128, LEGS}}};
  Trick s = {"s", "s", 2, 0, 0, 0, 0xFF01, 0, KILO_POSTURE_STAND, 0, 0, st, 0};
  keys.clear();
  CHECK(key_ticks(s, 64, &keys) == 8 && keys.size() == 3 && keys[1].at == 3 && keys[1].ease == kLinear &&
        !keys[1].hold && keys[2].at == 8 && keys[2].hold);
  st[1].flags = kLinear;
  keys.clear();
  CHECK(key_ticks(s, 64, &keys) == 8 && keys.size() == 2 && keys[1].ease == kLinear);
  // the angles: "unchanged" is the frame before's by index; mirrored: legs L/R, pan and tail negated
  CHECK(trick_angle(t, 2, 0, false) == 10 * 16 && trick_angle(t, 2, 3, false) == 30 * 16 &&
        trick_angle(t, 2, 0, true) == -10 * 16 && trick_angle(t, 0, 5, true) == -30 * 16 &&
        trick_angle(t, 3, 1, false) == KILO_HEAD_NOT_HELD);
  // test_player_forever: a loop until stopped has no end
  Trick f = {"f", "f", 2, 0, 1, kRepeatForever, 0xFF01, 0, KILO_POSTURE_STAND, 0, 0, kFrames4, 0};
  CHECK(!total_ticks(f, 64, &n));
  KeySeq q(f);
  TrickKey k;
  int got = 0;
  for (int i = 0; i < 5000; i++) got += q.next(&k) ? 1 : 0;
  CHECK(got == 5000);
  // validation
  Trick bad = t;
  bad.loop_end = 4;
  CHECK(trick_problem(bad) != nullptr);
  bad = t;
  bad.joint_mask = 0;
  CHECK(trick_problem(bad) != nullptr);
  bad = t;
  bad.n_frames = kMaxFrames + 1;
  CHECK(trick_problem(bad) != nullptr);
  bad = t;
  bad.joint_mask = 0x0001;  // the legs not driven
  CHECK(trick_problem(bad) != nullptr);
  tricks::Keyframe over[1] = {{2, 0, 1, {-128, 50, -128, LEGS}}};
  Trick o = {"o", "o", 1, 0, 0, 0, 0xFF02, 0, KILO_POSTURE_STAND, 0, 0, over, 0};
  CHECK(trick_problem(o) != nullptr);  // head tilt 50 > 45
  over[0].ang[1] = 45;
  CHECK(trick_problem(o) == nullptr);
  over[0].flags = 3;
  CHECK(trick_problem(o) != nullptr);  // easing 3 reserved
  over[0].flags = 1;
  over[0].ang[4] = -128;  // frame 0 leaves a leg joint unchanged
  CHECK(trick_problem(o) != nullptr);
  CHECK(speed_q6(1.0) == 64 && speed_q6(0.25) == 16 && speed_q6(0.2) == 0 && speed_q6(3.98) == 255 &&
        speed_q6(4.0) == 0);
}

// ---- the player on a link --------------------------------------------------------------

struct Rig : LinkListener {
  FakeBody body;
  CaptureLog log;
  SerialLink link{body.serial, body.clock, log};
  state::Sensed sensed{kBody, kBody.numbers};
  WatchRig watch{body.clock, kBody};
  TrickPlayer player{link, body.clock, log, kBody, sensed.still, watch};
  watch::Judged stop;     // the watch's stop, how many it called, and the path it was given then
  int stop_paths = 0;
  uint8_t after = KILO_WATCH_MOVE_NONE;
  int max_queued = 0;  // the most keys ahead of the body's tick at once

  Rig() {
    link.set_listener(this);
    link.connect();
    run_ms(60);
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    sensed.still.on_telemetry(link.state().telemetry_at_us, t);
    player.on_telemetry(watch.heard(link), watch.board.clock);
  }
  void on_event(const kilo_event_t& e) override { player.on_event(e); }
  void pass() {
    engine::begin_pass((uint32_t)kSpec.loops.mind.slice_steps);  // the planners' slice (engine/work.h: the player's prediction), as the Mind's loop
    body.step();
    link.mark_alive();
    link.poll();
    uint32_t n = watch.readings();
    player.poll();
    if (watch.readings() != n && watch.judged().action == KILO_WATCH_ACTION_STOP) {
      stop = watch.judged();
      stop_paths++;
      after = watch.path().move;
    }
    body.react();
    int ahead = 0;
    for (const kilo_pose_t& k : keys())
      if ((int16_t)(k.tick - body.tick) >= 0) ahead++;
    if (ahead > max_queued) max_queued = ahead;
  }
  void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 4) pass();
  }
  bool run_until(std::function<bool()> pred, uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 4) {
      if (pred()) return true;
      pass();
    }
    return pred();
  }
  std::vector<kilo_pose_t> keys() const {
    std::vector<kilo_pose_t> out;
    for (const Sent& s : body.of(KILO_MSG_POSE)) {
      kilo_pose_t k;
      std::memcpy(&k, s.payload.data(), sizeof k);
      out.push_back(k);
    }
    return out;
  }
  // The SET_POSTURE goals sent: posture and transition.
  std::vector<std::pair<uint8_t, uint8_t>> postures() const {
    std::vector<std::pair<uint8_t, uint8_t>> out;
    for (const Sent& s : body.of(KILO_MSG_SET_POSTURE)) out.push_back({s.payload[1], s.payload[2]});
    return out;
  }
};

void test_plays_through_the_stream_to_done() {
  Rig r;
  const Trick* hi = &test::skill("sniff");
  uint8_t sit[4] = {0, KILO_POSTURE_SIT, 0, 0};
  r.link.set_goal(KILO_MSG_SET_POSTURE, sit, sizeof sit);
  r.run_ms(40);
  uint32_t play = test::play(r.player, *hi);
  CHECK(play == 1 && r.player.busy());
  r.body.sent.clear();
  CHECK(r.run_until([&] { return r.player.playing(); }, 2000));  // (the model's prediction first)
  CHECK(r.link.goal(KILO_MSG_SET_POSTURE) == nullptr);  // a refresh would end the stream
  r.run_ms(8);
  std::vector<kilo_pose_t> k = r.keys();
  CHECK(!k.empty());
  // frame 0 as joint angles: every leg, the head (hi drives it), eased, the epoch; the attitude the model
  // predicts there (the board's reference), and what the model has him standing on there (the support the
  // board balances through)
  const uint8_t all = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB |
                      KILO_POSE_FLAGS_JOINT_LB;
  const engine::Prediction& pr = r.player.prediction();
  CHECK(r.player.result().predicted && pr.n == hi->n_frames && !pr.tips);
  CHECKF(k[0].epoch == 4 && k[0].flags == (all | KILO_POSE_FLAGS_EASE) && k[0].support == pr.at[0].support &&
             (pr.at[0].support & 0xF) != 0,
         "flags %u support %u", k[0].flags, k[0].support);
  CHECKF(k[0].pitch == pr.at[0].at[state::kPitch] && k[0].roll == pr.at[0].at[state::kRoll] && pr.at[0].at[state::kPitch] != 0, "pitch %d roll %d", k[0].pitch,
         k[0].roll);
  CHECK(k[0].head[0] == hi->frames[0].ang[0] * 16 && k[0].head[2] == hi->frames[0].ang[2] * 16 &&
        k[0].leg[0] == hi->frames[0].ang[3] * 16 && k[0].leg[1] == hi->frames[0].ang[7] * 16 &&
        k[0].leg[6] == hi->frames[0].ang[6] * 16 && k[0].leg[7] == hi->frames[0].ang[10] * 16);
  // the first key at its dur from the body's next tick
  CHECKF((int16_t)(k[0].tick - r.body.tick) >= (int)hi->frames[0].dur - 3, "key %u body %u", k[0].tick, r.body.tick);
  // the rest go out as the body comes near the one before: never more than the body's queue
  bool done = r.run_until([&] { return !r.player.busy(); }, 6000);
  CHECK(done && r.player.result().state == PlayState::Done && r.player.result().reason == tricks::kDone &&
        r.player.result().play == play);
  std::vector<TrickKey> want;
  uint32_t total = key_ticks(*hi, 64, &want);
  k = r.keys();
  CHECKF(k.size() == want.size() && r.max_queued <= (int)KILO_POSE_DEPTH, "%zu keys of %zu, %d ahead at most",
         k.size(), want.size(), r.max_queued);
  bool spaced = true;
  for (size_t i = 1; i < k.size(); i++) spaced = spaced && (uint16_t)(k[i].tick - k[0].tick) == want[i].at - want[0].at;
  CHECK(spaced);
  // the end: the end posture over XFADE_TICKS ended the stream, the goal cleared again
  auto p = r.postures();
  CHECK(!p.empty() && p.back().first == hi->end_posture && p.back().second == KILO_PARAM_XFADE_TICKS_DEFAULT);
  CHECK(r.link.goal(KILO_MSG_SET_POSTURE) == nullptr && r.body.mode == KILO_MODE_IDLE);
  uint32_t ms = r.player.result().elapsed_ms;
  CHECKF(ms + 40 >= total * 20 && ms <= total * 20 + 120, "elapsed %u ms for %u ticks", ms, total);
  CHECK(r.player.result().state == PlayState::Done && r.player.result().reason == tricks::kDone);
  // again, mirrored and faster: legs L/R, pan negated, phases at 1.5x
  r.body.sent.clear();
  CHECK(test::play(r.player, *hi, true, 96) == 2);
  CHECK(test::play(r.player, *hi) == 0);  // still playing
  r.run_ms(500);  // (mirrored: a new prediction first)
  k = r.keys();
  std::vector<TrickKey> fast;
  key_ticks(*hi, 96, &fast);
  CHECKF(k.size() >= 2 && k[0].head[0] == -hi->frames[0].ang[0] * 16 && k[0].leg[0] == hi->frames[0].ang[4] * 16 &&
        (uint16_t)(k[1].tick - k[0].tick) == fast[1].at - fast[0].at, "%zu keys, head %d leg %d dt %u", k.size(), k.size() ? k[0].head[0] : 0, k.size() ? k[0].leg[0] : 0, k.size() > 1 ? (unsigned)(uint16_t)(k[1].tick - k[0].tick) : 0u);
  CHECK(r.run_until([&] { return !r.player.busy(); }, 6000) && r.player.result().reason == tricks::kDone);
}

void test_stop_and_endings() {
  // stop(): one last key, the end posture's joints with the model's attitude there, stop_ticks on; once the
  // body is there the end posture latched (no move: it is there), then STOPPED once it has left the stream
  Rig r;
  static engine::Rear rear;  // a trick with a slow stop to STAND (the engine's rear-up; in its look: no landing)
  CHECK(rear.build(planner::BodyModel(), engine::RearGoal()));
  const Trick* ru = &rear.trick();
  uint8_t stand[4] = {0, KILO_POSTURE_STAND, 0, 0};  // where he starts (the hold's first segment from it)
  r.link.set_goal(KILO_MSG_SET_POSTURE, stand, sizeof stand);
  r.run_ms(40);
  test::play(r.player, *ru);
  r.run_ms(300);
  CHECK(r.player.playing());
  size_t before = r.keys().size();
  uint16_t at = r.body.tick;
  r.player.stop();
  r.run_ms(40);
  CHECK(r.keys().size() >= before + 2 && r.player.stopping());
  CHECK(r.run_until([&] { return !r.player.busy(); }, 3000));
  const kilo_pose_t last = r.keys().back();
  engine::Joints end;
  planner::real sp = 0, sr = 0;
  CHECK(engine::posture_joints(KILO_POSTURE_STAND, &end) && engine::posture_attitude(KILO_POSTURE_STAND, &sp, &sr));
  CHECKF(last.leg[0] == (int16_t)(end.a[3] * 16) && last.leg[1] == (int16_t)(end.a[7] * 16) &&
             last.pitch == (int16_t)planner::round_i(sp * 16) && last.roll == (int16_t)planner::round_i(sr * 16) &&
             (last.flags & KILO_POSE_FLAGS_LAST) && (int16_t)(last.tick - at) >= (int)ru->stop_ticks - 2,
         "the stop key: tick +%d, pitch %d", (int)(int16_t)(last.tick - at), last.pitch);
  auto p = r.postures();
  CHECK(!p.empty() && p.back().first == KILO_POSTURE_STAND);
  CHECK(r.player.result().state == PlayState::Done && r.player.result().reason == tricks::kStopped);
  size_t n = r.keys().size();
  r.run_ms(200);
  CHECK(r.keys().size() == n);  // no key after the stop
  // a fall: FELL, no posture (the reflex holds the joints)
  test::play(r.player, test::skill("sniff"));
  r.run_ms(200);
  size_t np = r.postures().size();
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, 1);
  r.run_ms(40);
  CHECK(r.player.result().state == PlayState::Done && r.player.result().reason == tricks::kFell &&
        r.postures().size() == np);
  r.body.mode = KILO_MODE_IDLE;
  // someone else's posture ended the stream: PREEMPTED
  test::play(r.player, test::skill("sniff"));
  r.run_ms(200);
  r.body.event(KILO_EVENT_STREAM_STOPPED, 0);
  r.run_ms(40);
  CHECK(r.player.result().state == PlayState::Done && r.player.result().reason == tricks::kPreempted);
  // POSE refused: Failed with the reason
  test::play(r.player, test::skill("sniff"));
  r.run_ms(200);
  r.body.event(KILO_EVENT_GOAL_REFUSED, (int16_t)((KILO_MSG_POSE << 8) | KILO_GOAL_REFUSED_REASON_LOW_BATT));
  r.run_ms(40);
  CHECK(r.player.result().state == PlayState::Failed && r.player.result().board_refused == KILO_GOAL_REFUSED_REASON_LOW_BATT);
}

// A stop anywhere in a move (boot 52's rear-ups: stopped in the push up and on the stand, he stayed as he was for up to a
// second, his front paws folded, and the board balanced him on four feet when he was on two). Wherever it comes: the body
// goes on as it was asked to the first tick that can still be changed, then at once on the way out, in the time that has; no
// key of the move left plays any more; and on the way to a frame he stands on nothing that is not down at both its ends.
// The check of the stops (engine/stops.h) has followed that very way, from the same place.
void a_stop_anywhere(const Trick& t, uint8_t from_posture, bool mirror, int every, int* landed, int* straight) {
  uint32_t total = 0;
  CHECK(total_ticks(t, kSpeedUnity, &total));
  for (uint32_t when = 4; when + 6 < total; when += (uint32_t)every) {
    Rig r;
    uint8_t goal[4] = {0, from_posture, 0, 0};
    r.link.set_goal(KILO_MSG_SET_POSTURE, goal, sizeof goal);
    r.run_ms(40);
    test::play(r.player, t, mirror);
    CHECK(r.run_until([&] { return r.player.playing(); }, 4000));
    CHECK(r.run_until([&] { return (uint16_t)(r.body.tick - r.player.base_tick()) >= when; }, 20000));
    const FakeBody was = r.body;  // the keys it holds, had nobody stopped him
    const int32_t at = (int32_t)r.body.tick - 1 + kSpec.loops.feed.replan_ahead_ticks;
    r.player.stop();
    r.run_ms(8);
    uint8_t from = 0, to = 0;
    const bool lands = r.player.landing(&from, &to);
    (lands ? *landed : *straight)++;
    const engine::Prediction& p = r.player.prediction();
    const state::Moment a = was.commanded(at);
    state::Moment end;
    CHECK(engine::posture_moment(t.end_posture, &end));
    if (!lands) from = to = 0;
    // the frames of the way, each at its tick
    int32_t tick = at;
    uint8_t before = a.support;
    for (int f = lands ? to : 0; f < (lands ? t.n_frames : 1); f++) {
      const state::Moment& want = lands ? p.at[f] : end;
      const int32_t dur = lands ? t.frames[f].dur : (t.stop_ticks != 0 ? t.stop_ticks : KILO_PARAM_XFADE_TICKS_DEFAULT), hold = lands ? t.frames[f].hold : 0;
      CHECK(r.run_until([&] { return (int32_t)r.body.tick >= tick + dur - 1; }, 8000));
      for (int32_t x = tick + 1; x < tick + dur; x++) {
        const uint8_t on = r.body.commanded(x).support;
        CHECKF((on & ~(before & want.support)) == 0, "%s stopped at %u: on %02x at +%d, on its way from %02x to %02x", t.name, when, on,
               (int)(x - at), before, want.support);
      }
      const state::Moment is = r.body.commanded(tick + dur);
      for (int k = 3; k < engine::kJoints; k++)
        CHECKF(std::abs(is.joint[k] - want.joint[k]) <= 1, "%s stopped at %u, frame %d: joint %d at %d, not %d, %d ticks after the stop", t.name,
               when, f, k, is.joint[k], want.joint[k], (int)(tick + dur - at));
      tick += dur + hold;
      before = want.support;
    }
    // as it began he was where the move had him, to a tick (when the board began the first key is its own to say)
    const state::Moment began = r.body.commanded(at), near[2] = {was.commanded(at - 1), was.commanded(at + 1)};
    for (int k = 3; k < engine::kJoints; k++)
      CHECKF(std::min(near[0].joint[k], near[1].joint[k]) - 1 <= began.joint[k] && began.joint[k] <= std::max(near[0].joint[k], near[1].joint[k]) + 1,
             "%s stopped at %u: joint %d at %d, not %d", t.name, when, k, began.joint[k], a.joint[k]);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 12000) && r.player.result().reason == tricks::kStopped);
  }
}
void test_a_stop_anywhere() {
  static engine::Rear rear;
  CHECK(rear.build(planner::BodyModel(), engine::RearGoal()));
  int landed = 0, straight = 0;
  a_stop_anywhere(rear.trick(), KILO_POSTURE_STAND, false, 9, &landed, &straight);
  CHECKF(landed > 10 && straight > 1, "%d %d", landed, straight);
  for (bool mirror : {false, true}) a_stop_anywhere(test::skill("hi", KILO_POSTURE_STAND), KILO_POSTURE_STAND, mirror, 13, &landed, &straight);
  static engine::PostureMove sit;
  engine::PostureGoal g;
  g.posture = KILO_POSTURE_SIT;
  CHECK(sit.build_from(planner::BodyModel(), KILO_POSTURE_STAND, g));
  a_stop_anywhere(sit.trick(), KILO_POSTURE_STAND, false, 7, &landed, &straight);
  std::printf("a stop anywhere: %d into a planned way down, %d straight back\n", landed, straight);
}

void test_the_body_never_gets_there() {
  // the body's clock stops (no TELEMETRY): Failed play_late_ms after the last key's tick
  Rig r;
  // one frame to SIT's joints over 25 ticks
  static const Keyframe kToSit[] = {{25, 0, kCosine, {10, -20, -60, 30, 30, -80, -80, 60, 60, 45, 45}}};
  static const Trick kSitMove = {"to_sit", "", 1, 0, 0, 0, 0xFF07, 0, KILO_POSTURE_SIT, 0, 0, kToSit, 0};
  const Trick* sit = &kSitMove;
  test::play(r.player, *sit);
  r.run_ms(60);
  CHECK(r.player.playing());
  r.body.telemetry_on = false;
  const uint32_t late_ms = (uint32_t)kSpec.loops.feed.play_late_ms;
  r.run_ms(late_ms + 400);  // (the move itself: 25 ticks, 60 ms of them played)
  CHECK(r.player.result().state == PlayState::Running);
  r.run_ms(300);
  CHECK(r.player.result().state == PlayState::Failed && r.player.result().error != nullptr);
  // a body never heard: no key, Failed after play_start_ms
  Rig q;
  q.body.telemetry_on = false;
  q.link.disconnect();
  q.link.connect();
  test::play(q.player, *sit);
  q.run_ms(2100);
  CHECK(q.player.result().state == PlayState::Failed && q.keys().empty());
  // stop() while starting: Done STOPPED (not a failure), nothing sent; the cause kept for the record
  Rig s;
  s.body.telemetry_on = false;
  s.link.disconnect();
  s.link.connect();
  test::play(s.player, *sit);
  s.run_ms(8);
  s.player.stop(tricks::TrickPlayer::kTrickStopTicks, KILO_STOP_CAUSE_REPLACED);
  CHECK(s.player.result().state == PlayState::Done && s.player.result().reason == tricks::kStopped &&
        s.player.result().stop_cause == KILO_STOP_CAUSE_REPLACED && !s.player.busy() && s.keys().empty());
}

using test::old_pee;

void test_every_move_is_watched() {
  uint8_t sit[4] = {0, KILO_POSTURE_SIT, 0, 0};
  {  // the model says the old pee tips him over: that is what is expected of it, and it plays
    engine::Predictor pr;
    Trick t = old_pee();
    state::Moment from;
    CHECK(engine::posture_moment(KILO_POSTURE_SIT, &from));
    CHECK(pr.build(planner::BodyModel(), t, false, &from));
    CHECKF(pr.result().tips && pr.result().tip.frame == 1, "tips %d at %d: %s", (int)pr.result().tips,
           pr.result().tip.frame, pr.result().why ? pr.result().why : "-");
    Rig r;
    r.link.set_goal(KILO_MSG_SET_POSTURE, sit, sizeof sit);
    r.run_ms(40);
    r.body.sent.clear();
    CHECK(test::play(r.player, t) != 0);
    CHECK(r.run_until([&] { return r.player.playing() && !r.keys().empty(); }, 2000));
    CHECKF(r.player.result().check.expects == KILO_MOVE_EXPECTS_FAILS && r.player.result().check.refused == KILO_MOVE_CHECK_NONE &&
               r.player.prediction().tips,
           "expects %d refused %d", (int)r.player.result().check.expects, (int)r.player.result().check.refused);
  }
  {  // the engine's pee: not refused; on a body that does what the model says it plays to its end, every key
     // carrying the model's attitude, the board's balance on while he is on four feet and off with the leg up
    static engine::Pee pee;
    engine::PeeGoal g;
    g.from = KILO_POSTURE_SIT;
    CHECK(pee.build(planner::BodyModel(), g));
    Rig r;
    r.link.set_goal(KILO_MSG_SET_POSTURE, sit, sizeof sit);
    r.run_ms(40);
    r.body.sent.clear();
    CHECK(test::play(r.player, pee.trick()) != 0);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 12000));
    const PlayResult& res = r.player.result();
    CHECKF(res.state == PlayState::Done && res.reason == kDone && res.predicted && !res.check.refused && !res.off_balance,
           "state %d reason %d guard %s", (int)res.state, (int)res.reason, res.guard ? res.guard : "-");
    CHECKF(res.worst.any && std::abs(res.worst.off) < 3 * 16, "worst %d axis %d frame %d at %u us", res.worst.off,
           res.worst.axis, res.worst.frame, (unsigned)res.worst.us);
    const engine::Prediction& p = r.player.prediction();
    bool all_match = true, balance_on_four = true;
    for (const kilo_pose_t& k : r.keys()) {
      all_match = all_match && (k.pitch != 0 || k.roll != 0);
    }
    CHECK(all_match);
    // the lifted frames (2..5: up, the twitches, with the stand first from sitting) are not four feet
    for (int f = 0; f < p.n; f++) {
      bool lifted = pee.trick().frames[f].ang[5] == kBody.pee.shoulder_deg;
      if (lifted && p.four_feet[f]) balance_on_four = false;
    }
    CHECK(balance_on_four);
  }
  {  // the same pee on a body that goes over to its right as the leg lifts (as the old pee did):
     // OFF BALANCE, stopped, back to SIT
    static engine::Pee pee;
    engine::PeeGoal g;
    g.from = KILO_POSTURE_SIT;
    CHECK(pee.build(planner::BodyModel(), g));
    Rig r;
    r.link.set_goal(KILO_MSG_SET_POSTURE, sit, sizeof sit);
    r.run_ms(40);
    CHECK(test::play(r.player, pee.trick()) != 0);
    CHECK(r.run_until([&] { return r.player.playing(); }, 2000));
    r.run_ms(1600);  // standing, leaning
    r.body.roll = (int16_t)(-23 * 16);
    r.body.pitch = (int16_t)(-20 * 16);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 3000));
    const PlayResult& res = r.player.result();
    CHECKF(res.reason == kStopped && res.off_balance && r.stop.rule == KILO_WATCH_RULE_ROOM,
           "reason %d rule %d", (int)res.reason, (int)r.stop.rule);
    // from the stop on he is compared with the way back, and nothing stops that
    CHECK(r.stop_paths == 1 && r.after == KILO_WATCH_MOVE_WAY_BACK);
    auto ps = r.postures();
    CHECK(!ps.empty() && ps.back().first == KILO_POSTURE_SIT);
  }
}

}  // namespace

// The watch holds a move (watch/stages.h HOLD): a body pushed off the model's roll by more than adapt_start_pct of
// the band and less than the band while a move plays: no new key goes out (the body keeps the last pose), the push
// goes, the residual settles and it goes on, every key after that much later, DONE in the end; the result says so.
// Pushed for longer than adapt_max_ms: it goes on anyway.
// Beyond the band the watch still stops it (test_every_move_is_watched).
void test_the_error_stream_adapts_the_move() {
  const Trick& t = test::skill("sniff");
  uint8_t sit[4] = {0, KILO_POSTURE_SIT, 0, 0};
  for (int longer = 0; longer < 2; longer++) {
    Rig r;
    r.link.set_goal(KILO_MSG_SET_POSTURE, sit, sizeof sit);
    r.run_ms(40);
    uint32_t total = 0;
    CHECK(total_ticks(t, kSpeedUnity, &total));
    CHECK(test::play(r.player, t) != 0);
    CHECK(r.run_until([&] { return r.player.playing(); }, 2000));
    r.run_ms(600);
    uint64_t pushed_at = r.body.clock.t;
    r.body.roll = (int16_t)(kBody.numbers.loops.watch.adapt_band_deg * 16 * (kBody.numbers.loops.watch.adapt_start_pct + 100) / 200);  // a hand on his side
    CHECK(r.run_until([&] { return r.player.adapting(); }, 400));
    r.run_ms(100);
    size_t n = r.keys().size();
    r.run_ms((uint32_t)kBody.numbers.loops.watch.adapt_max_ms * (longer ? 13 : 5) / 10);
    if (!longer) CHECK(r.keys().size() == n);  // held: nothing new goes out
    r.body.roll = 0;
    CHECK(r.run_until([&] { return !r.player.adapting(); }, 800));
    CHECK(r.run_until([&] { return !r.player.busy(); }, 8000));
    const PlayResult& res = r.player.result();
    CHECKF(res.state == PlayState::Done && res.reason == tricks::kDone && res.adapted >= 1 && (longer || res.adapted == 1) && !res.off_balance,
           "reason %d adapted %u", (int)res.reason, (unsigned)res.adapted);
    // settled before the longest hold, or gone on at its end
    CHECKF((res.adapt_ms >= (uint32_t)kBody.numbers.loops.watch.adapt_max_ms) == (longer != 0), "held %u ms", (unsigned)res.adapt_ms);
    // the whole move: its own length and the hold, later than it would have ended (by less than the hold when
    // the hold falls in a long move whose next key was not due yet: the tricks' pace)
    CHECKF(res.elapsed_ms > total * 20 + 100, "elapsed %u ms, the move %u ms", (unsigned)res.elapsed_ms,
           (unsigned)(total * 20));
    (void)pushed_at;
  }
}

// The gates (model.h TrickGate) on the get-up's own trick (engine/pop.h): the keys after a gated frame
// wait for the IMU, and how each gate opened is reported. The body here reaches every key on time.
void test_gates() {
  CHECK(roll_to_go_a16(0, false) == 0 && roll_to_go_a16(-90 * 16, false) == 90 * 16 &&
        roll_to_go_a16(-180 * 16, false) == 180 * 16 && roll_to_go_a16(177 * 16, false) == 183 * 16 &&
        roll_to_go_a16(90 * 16, false) == 270 * 16 && roll_to_go_a16(90 * 16, true) == 90 * 16);
  static engine::Pop pop;
  CHECK(pop.build(planner::BodyModel(), engine::PopGoal()));
  // the gates alone: the move without its watch (test_pop_watch has it), the scripted body lying anywhere
  static Trick t;
  t = pop.trick();
  static engine::Prediction loose;
  loose = *t.own;
  loose.band = 0;
  for (auto& f : loose.at) f.at[state::kRoll] = f.at[state::kPitch] = 0;  // (this body goes where the keys say)
  t.own = &loose;
  t.watch_from = t.watch_until = 3;
  CHECK(t.n_gates == 2 && trick_problem(t) == nullptr);
  // the tick of the catch's key (frame 3) less the throw's (frame 2), and how the gates opened, for a body
  // lying at `roll` turning at `rate` (a16)
  struct Out {
    int gap;
    uint8_t how[2];
    int32_t best;
  };
  auto play = [&](int16_t roll, int16_t rate, bool mirror) {
    Rig r;
    r.body.roll = roll;
    r.body.rate_roll = rate;
    CHECK(test::play(r.player, t, mirror) != 0);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 8000));
    std::vector<kilo_pose_t> k = r.keys();
    Out o = {-1, {r.player.result().gate_how[0], r.player.result().gate_how[1]}, r.player.result().to_go_best_a16};
    // (the wind-up: its move and its hold; its settling: its move and its hold; the throw; the catch)
    if (k.size() >= 6) o.gap = (int16_t)(k[5].tick - k[4].tick);
    CHECKF(k.size() == 6 && r.player.result().reason == kDone, "%zu keys", k.size());
    return o;
  };
  const int dur = t.frames[3].dur, wait = t.gates[1].max_ticks;
  // past his side already (rolling over his right side): the catch at once
  Out a = play(-40 * 16, 0, false);
  CHECKF(a.gap == dur && a.how[0] == kGateMet && a.how[1] == kGateMet && a.best == 40 * 16, "gap %d how %u %u", a.gap,
         a.how[0], a.how[1]);
  // on his back and still: the throw did nothing, so no wait for the catch (stalled)
  Out b = play(-175 * 16, 0, false);
  CHECKF(b.gap >= dur && b.gap <= dur + 2 && b.how[1] == kGateStalled, "gap %d how %u", b.gap, b.how[1]);
  // turning (but going nowhere, the scripted body): the throw held until the wait runs out
  Out c = play(-175 * 16, 100 * 16, false);
  CHECKF(c.gap >= dur + wait - 1 && c.gap <= dur + wait + 2 && c.how[0] == kGateTimedOut && c.how[1] == kGateTimedOut,
         "gap %d how %u %u", c.gap, c.how[0], c.how[1]);
  // on his side and turning fast toward his belly: where he will be once the legs move is past catch_deg
  Out d = play(-100 * 16, 300 * 16, false);
  CHECKF(d.how[1] == kGateMet && d.gap == dur, "gap %d how %u", d.gap, d.how[1]);
  // mirrored, the same roll is the wrong side: over his left side he still has 320 deg to go
  Out e = play(-40 * 16, 0, true);
  CHECKF(e.how[1] == kGateStalled && e.best == 320 * 16, "how %u best %d", e.how[1], (int)e.best);
}

// The get-up's watch (engine/pop.h): the wind-up held to the model's lying rest from where he lies. A body
// lying where the model says plays the move through (each key that the wire can carry with the model's
// attitude: the catch's, standing; lying, 0); one still on his side where the model has the wind-up roll him
// onto his back is stopped, off the path in the wind-up, before the throw.
void test_pop_watch() {
  static engine::Pop pop;
  CHECK(pop.build(planner::BodyModel(), engine::PopGoal(), (planner::real)-179.4, (planner::real)176.8));
  const Trick& t = pop.trick();
  auto a16 = [](double d) { return (int16_t)std::lround(d * 16); };
  {
    Rig r;
    r.body.pitch = a16(pop.pitch(0));
    r.body.roll = a16(pop.roll(0));
    CHECK(test::play(r.player, t, false) != 0);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 8000));
    std::vector<kilo_pose_t> k = r.keys();
    CHECKF(k.size() == 6 && r.player.result().reason == kDone && r.player.result().guard == nullptr, "%zu keys %s",
           k.size(), r.player.result().guard ? r.player.result().guard : "-");
    CHECK(k.size() == 6 && k[0].pitch == 0 && k[0].roll == 0 && k[5].pitch == a16(pop.pitch(3)) &&
          k[5].roll == a16(pop.roll(3)));
    // what each key declares: nothing that can push on his back (the wind-up's move and hold, the settling's)
    // and in the throw; his four feet at the catch
    for (size_t i = 0; i < k.size(); i++)
      CHECKF(k[i].support == (i == 5 ? 0xF : engine::kNothingPushes), "key %zu: support %u", i, (unsigned)k[i].support);
    CHECK(r.player.result().load_kgcm > 0);
  }
  {  // over his left side (mirrored): the support mirrored with it
    static engine::Pop left;
    engine::PopGoal g;
    g.left = true;
    CHECK(left.build(planner::BodyModel(), g));
    Rig r;
    r.body.pitch = a16(left.pitch(0));
    r.body.roll = a16(-left.roll(0));
    CHECK(test::play(r.player, left.trick(), true) != 0);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 8000));
    std::vector<kilo_pose_t> k = r.keys();
    CHECKF(k.size() == 6 && k[5].support == 0xF && k[2].support == engine::kNothingPushes, "%zu keys", k.size());
  }
  // a support played mirrored: the sides swap, the tail's tip stays
  CHECK(engine::mirror_support(KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_TAIL) ==
            (KILO_SUPPORT_FLAGS_RF | KILO_SUPPORT_FLAGS_LB | KILO_SUPPORT_FLAGS_TAIL) &&
        engine::mirror_support(0xF) == 0xF && engine::mirror_support(0) == 0);
  {
    Rig r;
    r.body.pitch = a16(178.6);
    r.body.roll = a16(-115.8);  // on his right side, and stays there
    CHECK(test::play(r.player, t, false) != 0);
    CHECK(r.run_until([&] { return !r.player.busy(); }, 8000));
    CHECKF(r.player.result().off_balance && r.player.result().reason == kStopped &&
               r.stop.rule == KILO_WATCH_RULE_GET_UP_BAND && r.player.result().reached < 2,
           "rule %d reached %d", (int)r.stop.rule, (int)r.player.result().reached);
  }
}

// The watch's stages (watch/stages.h) on their own: a still pose on four feet, the model's room 20 deg every way.
const Keyframe kStill[3] = {{10, 10, kCosine, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
                            {25, 25, kCosine, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
                            {25, 25, kLinear, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}}};

Trick still_trick() {
  Trick t = {};
  t.name = "still";
  t.legacy = "";
  t.n_frames = 3;
  t.joint_mask = 0x1FFF;
  t.end_posture = KILO_POSTURE_STAND;
  t.frames = kStill;
  return t;
}

// The model's word on the still trick: these attitudes at the frames' ends (deg), the room 20 deg.
engine::Prediction said(double pitch, double roll, uint8_t support = 15) {
  engine::Prediction p;
  p.n = 3;
  for (int f = 0; f < 3; f++) {
    p.at[f].at[state::kPitch] = (int16_t)(f == 0 ? 0 : pitch * 16);
    p.at[f].at[state::kRoll] = (int16_t)(f == 0 ? 0 : roll * 16);
    p.at[f].support = support;
    for (auto& way : p.at[f].room) way[0] = way[1] = 320;
  }
  return p;
}

// The three stages over readings, each given its own last output, as watch::Watch runs them.
struct Stages {
  watch::Path path;
  watch::Expected e;
  watch::Residual r;
  watch::Judged j;
  double was = 0;
  // (the nose level: his roll turns about his own length alone, at what it changed since the last reading)
  const watch::Judged& read(uint32_t us, double roll) {
    watch::At at;
    at.tick = (uint16_t)(us / 20000);
    at.ms = us / 1000;
    state::Reading reading;
    reading.t.roll = (int16_t)std::lround(roll * 16);
    reading.t.rate_roll = (int16_t)std::lround(us > 0 ? (roll - was) * 16 / 0.04 : 0);
    was = roll;
    const watch::Expected e0 = e;
    const watch::Residual r0 = r;
    const watch::Judged j0 = j;
    watch::expect(kBody, path, at, reading, e0, &e);
    watch::residual(kBody, at, reading, e, r0, &r);
    watch::judge(kBody, path, at, reading, e, r, j0, &j);
    return j;
  }
};

// Readings every 40 ms from 0 to 3 s, the roll given by `roll(t)` (deg), nose level: the first stop (us, or 0).
uint32_t first_stop(Stages& w, double (*roll)(double)) {
  for (uint32_t i = 0; i < 75; i++)
    if (w.read(i * 40000, roll(i * 0.04)).action == KILO_WATCH_ACTION_STOP) return i * 40000;
  return 0;
}

void test_room_watch() {
  using watch::balance_axes;
  // what the board's balance corrects: all four feet both axes, the hind feet without the front ones the
  // roll alone (with or without the tail), three feet or the front feet nothing; where nothing pushes
  // (engine::kNothingPushes) nothing: the board takes nothing back there, the watch takes the stop's lead
  CHECK(balance_axes(15) == 3 && balance_axes(15 | 16) == 3 && balance_axes(4 | 8) == 1 && balance_axes(4 | 8 | 16) == 1 &&
        balance_axes(1 | 2 | 4) == 0 && balance_axes(1 | 2) == 0 && balance_axes(engine::kNothingPushes) == 0);
  // how soon anything acts, from the spec: the board's low-pass (1/4 a tick: 69.5 ms) and the servos (50 +
  // 70); a stop: the next reading (40), a tick, the servos
  CHECKF(watch::board_acts_us(kBody) > 189000 && watch::board_acts_us(kBody) < 190000, "%u",
         (unsigned)watch::board_acts_us(kBody));
  CHECK(watch::stop_acts_us(kBody) == 180000);
  const Trick t = still_trick();
  const engine::Prediction still = said(0, 0);
  auto on = [&](Stages& w, const engine::Prediction& p) {
    w = Stages();
    play_path(t, kSpeedUnity, p, &w.path);
  };
  static Stages w;
  on(w, still);  // following the model: never
  CHECK(first_stop(w, [](double) { return 3.0; }) == 0);
  on(w, still);  // leaning slowly to 15 deg (5 deg/s): inside the room with what it does before anything acts: never
  CHECK(first_stop(w, [](double x) { return x < 3 ? 5.0 * x : 15.0; }) == 0);
  // going over at a steady rate from 1 s: stopped on the second reading whose roll, carried on at its rate
  // for 180 ms (past the board's reach: the stop's), is past the room: 40 deg/s at 12.8, 60 deg/s at 9.2
  for (int fast = 0; fast < 2; fast++) {
    on(w, still);
    uint32_t at = first_stop(w, fast ? [](double x) { return x < 1 ? 0.0 : 60.0 * (x - 1); }
                                     : [](double x) { return x < 1 ? 0.0 : 40.0 * (x - 1); });
    double want = 1.0 + (fast ? 9.2 / 60 : 12.8 / 40) + 0.04;
    CHECKF(at != 0 && std::fabs(at / 1e6 - want) <= 0.045 && w.j.rule == KILO_WATCH_RULE_ROOM &&
               w.j.axis == watch::kRoll && w.j.room[watch::kRoll] == 320,
           "rule %d at %.2f, want %.2f", (int)w.j.rule, at / 1e6, want);
  }
  {  // a hold's clock stands still, his fall does not: the gyro's rate, and what grows in the reading's own time
    watch::At at;
    watch::Residual before, r;
    before.any = true;
    before.off[0] = before.past[0][0] = before.past[1][0] = 0;
    before.n = 3;
    for (int k = 0; k < 3; k++) before.past_us[k] = 1240000 - 80000 * k;  // three before it, on the model
    before.us = 1200000;
    at.ms = 1200;
    at.held_ms = 80;
    watch::Expected e;
    e.any = true;
    state::Reading reading;
    reading.t.roll = 32;
    reading.t.rate_roll = 400;
    watch::residual(kBody, at, reading, e, before, &r);
    CHECKF(r.rate[0] == 400 && r.grown[0] > 0 && r.n == 4 && r.past_us[0] == 1280000, "%.1f a16/s, grown %d", (double)r.rate[0],
           (int)r.grown[0]);
    e.rate[0] = 150;  // the model rolling him the same way
    watch::residual(kBody, at, reading, e, before, &r);
    CHECKF(r.rate[0] == 250, "%.1f a16/s", (double)r.rate[0]);
  }
  {  // nose up a turn about his own upright rolls him: TELEMETRY's roll and pitch change as the dynamics' do
    planner::real d[2];
    const planner::real steepest = kBody.numbers.loops.watch.steepest_deg;
    kilo_telemetry_t m = {};
    m.pitch = -60 * 16;
    m.rate_yaw = 160;
    watch::attitude_rates(m, steepest, d);
    CHECKF(std::fabs((double)d[0] - 160 * std::tan(60 * M_PI / 180)) < 0.5 && std::fabs((double)d[1]) < 0.5, "%.1f %.1f",
           (double)d[0], (double)d[1]);
    m = {};
    m.roll = 90 * 16;
    m.rate_pitch = 80;
    m.rate_yaw = 48;
    watch::attitude_rates(m, steepest, d);
    CHECKF(std::fabs((double)d[0]) < 0.5 && std::fabs((double)d[1] - 48) < 0.5, "%.1f %.1f", (double)d[0], (double)d[1]);
  }
  {  // a landing, and the way back, are compared and never stopped, whatever he does
    on(w, still);
    w.path.move = KILO_WATCH_MOVE_LANDING;
    CHECK(first_stop(w, [](double x) { return 60.0 * x; }) == 0 && w.r.off[0] > 100 * 16);
    w = Stages();
    engine::WayOut level;
    level.frame = level.n = 1;
    level.at[0].support = 15;
    level.frames[0].dur = 25;
    way_out_path(t, level, still, 0, &w.path);
    CHECK(first_stop(w, [](double x) { return 60.0 * x; }) == 0 && w.r.off[0] > 100 * 16);
  }
  {  // no prediction: nothing is compared
    w = Stages();
    play_path(t, kSpeedUnity, engine::Prediction(), &w.path);
    CHECK(first_stop(w, [](double x) { return 60.0 * x; }) == 0 && !w.e.any);
  }
  {  // behind the move is not past it: the model rolls him to 20 in frame 1, he stays level (where the move
     // started): never; past where it started by more than the room: stopped
    const engine::Prediction to20 = said(0, 20);
    on(w, to20);
    CHECK(first_stop(w, [](double) { return 0.0; }) == 0);
    on(w, to20);
    uint32_t at = first_stop(w, [](double x) { return x < 0.8 ? 0.0 : -25.0; });
    CHECKF(at == 840000, "%u", (unsigned)at);
  }
  {  // the body answers the path as the servos do: a key that jumps 13 deg for one tick and back (the dig's
     // paw) is answered with under 5 deg, and a body that stays level is not stopped
    static const Keyframe blip[3] = {{10, 0, kLinear, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
                                     {1, 0, kLinear, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}},
                                     {1, 60, kLinear, {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30}}};
    engine::Prediction jump = said(0, 0);
    jump.at[1].at[state::kRoll] = -13 * 16;
    Trick b = still_trick();
    b.frames = blip;
    w = Stages();
    play_path(b, kSpeedUnity, jump, &w.path);
    int worst = 0;
    for (uint32_t i = 0; i < 75; i++) {
      CHECK(w.read(i * 40000, 0).action == KILO_WATCH_ACTION_NONE);
      worst = std::max(worst, std::abs(w.r.off[watch::kRoll]));
    }
    CHECKF(worst < 5 * 16, "worst %.1f", worst / 16.0);
  }
  {  // the commanded path: frame 1's move eases 0 -> 30 nose up over 0.5 s from 0.4 s
    on(w, said(-30, 0));
    const int16_t start[2] = {0, 0};
    planner::real v = 9;
    uint8_t seg = 9;
    CHECK(watch::path_at(w.path, start, 400000, watch::kPitch, &v, &seg) && seg == 1 && std::fabs((double)v) < 0.5);
    CHECK(watch::path_at(w.path, start, 650000, watch::kPitch, &v, &seg) && seg == 1 && std::fabs((double)v + 15 * 16) < 0.5);
    CHECK(watch::path_at(w.path, start, 900000, watch::kPitch, &v, &seg) && std::fabs((double)v + 30 * 16) < 0.5);
  }
}

// On fewer than four feet, on his way out (LOSING). On the hind feet a roll the board is correcting and does not
// hold, 20 deg/s, slow enough for the board to follow and far inside the room of 90, is stopped as it passes the band.
// So is a fall in jerks: one reading that is no farther off than the one before moves the line through them little. A
// lean that stays, a sway that comes back, one reading far off, the same on four feet, and a frame that is the move's
// own way down are not.
void test_losing_on_fewer_than_four_feet() {
  const uint8_t hind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB | KILO_SUPPORT_FLAGS_TAIL;
  static Stages w;
  auto run = [&](uint8_t support, bool down, double (*roll)(double)) {
    static uint8_t land[3] = {0, 1, 2};
    Trick t = still_trick();
    if (down) t.land_to = land;
    engine::Prediction p = said(0, 0, support);
    for (auto& f : p.at)
      for (auto& way : f.room) way[0] = way[1] = 90 * 16;
    w = Stages();
    play_path(t, kSpeedUnity, p, &w.path);
    return first_stop(w, roll);
  };
  auto steady = [](double x) { return x < 1 ? 0.0 : -20 * (x - 1); };
  auto jerks = [](double x) {  // every fourth reading as the one before
    const int i = (int)std::lround(x / 0.04) - 25;
    return i < 0 ? 0.0 : -0.8 * (i - i / 4);
  };
  const double band = (double)kBody.numbers.loops.watch.losing_band_deg;
  const uint32_t at = run(hind, false, steady);
  CHECKF(at != 0 && w.j.rule == KILO_WATCH_RULE_LOSING && w.j.axis == watch::kRoll &&
             std::abs(w.r.off[watch::kRoll]) < band * 16 &&  // (before he is past it: what he does until the board acts counts)
             std::abs(w.r.grown[watch::kRoll]) >= kBody.numbers.loops.watch.losing_grown_deg * 16,
         "rule %d at %u, off %d", (int)w.j.rule, (unsigned)at, (int)w.r.off[watch::kRoll]);
  const uint32_t jerky = run(hind, false, jerks);
  CHECKF(jerky >= at && jerky <= at + 240000 && w.j.rule == KILO_WATCH_RULE_LOSING, "at %u, steady %u", (unsigned)jerky, (unsigned)at);
  CHECK(run(hind, false, [](double x) { return x < 1 ? 0.0 : std::min((double)kBody.numbers.loops.watch.losing_band_deg / 2, 20 * (x - 1)); }) == 0);
  CHECK(run(hind, false, [](double x) { return 5 * std::sin(2 * x); }) == 0);
  CHECK(run(hind, false, [](double x) { return std::lround(x / 0.04) == 30 ? 12.0 : 0.0; }) == 0);
  CHECK(run(15, false, steady) == 0);
  CHECK(run(hind, true, steady) == 0);
  // on three feet, where nothing corrects him, he is past the band before he is stopped, and slower counts too; a
  // rate that would carry him past it and is gone again does not
  const uint8_t three = KILO_SUPPORT_FLAGS_RF | KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB;
  auto creep = [](double x) { return x < 1 ? 0.0 : 12 * (x - 1); };
  const uint32_t slow = run(three, false, creep);
  CHECKF(slow != 0 && w.j.rule == KILO_WATCH_RULE_LOSING && std::abs(w.r.off[watch::kRoll]) > band * 16 &&
             std::abs(w.r.off[watch::kRoll]) < (band + 2) * 16,
         "rule %d at %u, off %d", (int)w.j.rule, (unsigned)slow, (int)w.r.off[watch::kRoll]);
  CHECK(run(three, false, [](double x) { return x < 1 ? 0.0 : std::min((double)kBody.numbers.loops.watch.losing_band_deg - 1, 60 * (x - 1)); }) == 0);
  CHECK(run(three, true, creep) == 0);
}

// He stays level where the move lifts his front feet: a stop once the way there is over and the servos have had their
// time. Not where he is off by less than the band, nor where the frame does not lift them.
void test_not_up() {
  static Stages w;
  auto run = [&](double up, uint8_t support) {
    engine::Prediction p = said(-up, 0, support);
    p.at[0].support = 15;
    for (auto& f : p.at)
      for (auto& way : f.room) way[0] = way[1] = 90 * 16;
    w = Stages();
    play_path(still_trick(), kSpeedUnity, p, &w.path);
    return first_stop(w, [](double) { return 0.0; });
  };
  const uint8_t hind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB | KILO_SUPPORT_FLAGS_TAIL;
  const uint32_t at = run(40, hind), there = w.path.seg[1].to_us + watch::servo_us(kBody);
  CHECKF(at >= there && at <= there + 80000 && w.j.rule == KILO_WATCH_RULE_NOT_UP && w.j.axis == watch::kPitch, "rule %d at %u, there %u",
         (int)w.j.rule, (unsigned)at, (unsigned)there);
  CHECK(run((double)kBody.numbers.loops.watch.not_up_deg - 1, hind) == 0);
  CHECK(run(15, 15) == 0);
}

// The moves that turn him faster than the board's balance follows are told (model.h too_fast): the
// rear-up's "lower", off the stand onto the front feet, nose down at about 115 deg/s at its peak.
void test_too_fast() {
  static engine::Rear rear;
  CHECK(rear.build(planner::BodyModel(), engine::RearGoal()));
  static engine::Predictor pr;
  CHECK(pr.build(planner::BodyModel(), rear.trick(), false, nullptr, false));
  const TooFast f = too_fast(kBody, rear.trick(), kSpeedUnity, pr.result());
  bool lower = false;
  for (int i = 0; i < f.n; i++)
    lower = lower || (std::strcmp(rear.trick().frame_names[f.at[i].frame], "lower") == 0 && !f.at[i].roll && f.at[i].rate > 100 &&
                      f.at[i].rate < 130);
  CHECKF(lower, "%u moves faster than %d deg/s", f.n, f.follows);
  Trick t = still_trick();
  CHECK(too_fast(kBody, t, kSpeedUnity, said(0, 0)).n == 0);
}

// The move's knot (engine/predict.h). Boot 23: lying down from standing to a rest that asks both front knees for -45, the left front knee (j12) reaches
// the end of its servo's travel about five sixths of the way through the posture move's first move, and only
// then does he roll about 7 degrees onto his right side; standing up he is level again a fifth of the way
// into the last move. The model's path has both; the straight line between the frame ends had the roll
// from the start, 5 to 6 degrees off what he did on every lie-down and stand-up. The predictor puts a knot
// where the path bends, the watch's line goes through it, and the band's widening is what is left.
void test_the_watch_follows_the_bend() {
  planner::BodyModel m;
  for (int down = 0; down < 2; down++) {
    static engine::PostureMove mv;
    mv = engine::PostureMove();
    engine::PostureGoal g;
    g.posture = down ? KILO_POSTURE_REST : KILO_POSTURE_STAND;
    engine::Joints stand, crooked;
    engine::posture_joints(KILO_POSTURE_STAND, &stand);
    engine::posture_joints(KILO_POSTURE_REST, &crooked);
    crooked.a[7] = crooked.a[8] = -45;  // past the end of the left one's servo
    CHECK(mv.build_to(m, down ? stand : crooked, down ? crooked : stand, g));
    const Trick& t = mv.trick();
    state::Moment from;
    engine::set_joints(down ? stand : crooked, &from);
    static engine::Predictor pr;
    CHECK(pr.build(m, t, false, &from));
    const engine::Prediction& p = pr.result();
    CHECKF(p.n == 2, "%d frames", p.n);
    int f = down ? 0 : 1;  // the move with the roll in it
    planner::real ku = (planner::real)p.knot_u[f] / 255;
    CHECKF(down ? ku > 0.75f && ku < 0.95f : ku > 0.05f && ku < 0.3f, "%s: the knot at %.2f", down ? "down" : "up",
           (double)ku);
    // at the knot he is still level side to side (the model's stand roll, the IMU's offset in it)
    CHECKF(planner::m_fabs((planner::real)p.knot_roll[f] / 16 - m.imu_roll_deg) < 1.5f, "knot roll %.2f", p.knot_roll[f] / 16.0);
    CHECKF(p.wide[f] < 2 * 16, "the band widened %.2f deg past the knot", p.wide[f] / 16.0);
    // the watch: half way through the move (before the knot lying down, after it standing up) the line
    // through the knot is level lying down and already level standing up; the line without it was half way
    static watch::Path path;
    play_path(t, kSpeedUnity, p, &path);
    int16_t level = (int16_t)planner::round_i(m.imu_roll_deg * 16);
    const int16_t start[2] = {down ? level : (int16_t)(-8 * 16), 0};  // lying: the right side 8 deg down
    uint32_t from_us = 0;
    for (int i = 0; i < f; i++) from_us += (uint32_t)(t.frames[i].dur + t.frames[i].hold) * KILO_TICK_MS * 1000u;
    planner::real v = 0;
    uint8_t seg = 0;
    CHECK(watch::path_at(path, start, from_us + (uint32_t)t.frames[f].dur * KILO_TICK_MS * 1000u / 2, watch::kRoll, &v,
                         &seg) && seg == f);
    int r = planner::round_i(v);
    CHECKF(std::abs(r - level) < 2 * 16, "%s: the roll half way %.2f, level %.2f", down ? "down" : "up", r / 16.0,
           level / 16.0);
  }
}

// The rear-up played (engine/rear.h): on the tripod of the hind feet and the tail's tip (the predictor's
// tripod: the stand, the stretch, the bats, the fold) every key says the tripod (support RB LB TAIL), so the
// board corrects the roll through the hind legs there; its attitude is the move's own path, past the +-30
// POSE once carried. Every other key says what the model has him on (the four feet, with the tail's tip from
// the settle to the resettle): no key declares nothing, so the board balances through the whole move.
void test_the_rear_up_balances_on_the_tripod() {
  Rig r;
  static engine::Rear rear;
  CHECK(rear.build(planner::BodyModel(), engine::RearGoal()));
  const Trick& ru = rear.trick();
  uint8_t stand[4] = {0, KILO_POSTURE_STAND, 0, 0};
  r.link.set_goal(KILO_MSG_SET_POSTURE, stand, sizeof stand);
  r.run_ms(40);
  r.body.sent.clear();
  CHECK(test::play(r.player, ru) == 1);
  CHECK(r.run_until([&] { return !r.player.busy(); }, 15000));
  CHECKF(r.player.result().reason == tricks::kDone, "%s", r.player.result().guard ? r.player.result().guard : "-");
  const engine::Prediction& pr = r.player.prediction();
  std::vector<TrickKey> want;
  key_ticks(ru, 64, &want);
  std::vector<kilo_pose_t> k = r.keys();
  CHECKF(k.size() == want.size(), "%zu keys of %zu", k.size(), want.size());
  const uint8_t tripod = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB | KILO_SUPPORT_FLAGS_TAIL;
  int on_tripod = 0;
  bool top = false;
  for (size_t i = 0; i < k.size() && i < want.size(); i++) {
    uint8_t f = want[i].frame;
    // every key declares what the model has him standing on there, and he always stands on something
    CHECKF(k[i].support == pr.at[f].support && (pr.at[f].support & 0xF) != 0, "%s: support %u", ru.frame_names[f],
           k[i].support);
    if (pr.tripod[f]) {
      on_tripod++;
      CHECKF(k[i].support == tripod, "%s: support %u", ru.frame_names[f], k[i].support);
      CHECKF(k[i].pitch == pr.at[f].at[state::kPitch] && k[i].pitch < -50 * 16, "%s: pitch %d", ru.frame_names[f], k[i].pitch);
    }
    top = top || std::strcmp(ru.frame_names[f], "rear") == 0;
  }
  const char* const on[] = {"rear", "stretch", "bat_l", "unbat", "bat_r", "fold"};
  for (const char* name : on) {
    bool found = false;
    for (int f = 0; f < ru.n_frames; f++) found = found || (std::strcmp(ru.frame_names[f], name) == 0 && pr.tripod[f]);
    CHECKF(found, "%s on the tripod", name);
  }
  for (int f = 0; f < ru.n_frames; f++) {
    const char* n = ru.frame_names[f];
    bool between = !std::strcmp(n, "settle") || !std::strcmp(n, "gather") || !std::strcmp(n, "lower") ||
                   !std::strcmp(n, "resettle");
    // the front feet down with the tail's tip: all four feet (the joint-space balance); the way down's first
    // move plays on what both its ends have, the hind feet and the tail (the hind legs' roll)
    if (between) CHECKF(!pr.tripod[f] && (pr.at[f].support & 0xF) == 0xF, "%s: support %u", n, pr.at[f].support);
  }
  CHECK(top && on_tripod >= 10);
}

// Every move the mind makes says what he stands on in every frame, from the model (every pose in every move;
// the one exception, nothing on the floor that can push, stated by the model). The moves: the original's 22
// tricks made from STAND, SIT and REST , the rear-up, the face wash, the pee
// (mirrored too) and the stretch from STAND and SIT, the posture moves between STAND, SIT and REST, the idle
// layer's small moves (standing and sitting, the flinch among them), and the get-up over either side. Each
// is predicted as the player predicts it (from the posture he is in),
// and each frame's support is what its key declares (TrickPlayer::send_key). One the model says tips him
// is told apart. The only frames that declare nothing are where the
// model has nothing that can push (engine/rest.h kNothingPushes): the get-up's on his back and in the throw
// (engine/pop.h), and the frames of a trick where the model has him lying on his back or a side (support_at:
// past the attitude POSE carries). Everywhere else a foot is on the floor.
void test_every_move_says_what_he_stands_on() {
  const planner::BodyModel m;
  int moves = 0, frames = 0;
  std::string tips, lying;
  auto check = [&](const std::string& name, const Trick& t, uint8_t from_posture, bool mirror) {
    const char* problem = trick_problem(t);
    CHECKF(problem == nullptr && !(t.flags & kTrickFallOk), "%s: %s", name.c_str(), problem ? problem : "FALL_OK");
    state::Moment from;
    bool have_from = engine::posture_moment(from_posture, &from);
    static engine::Predictor p;
    CHECKF(p.ask(m, t, mirror, have_from ? &from : nullptr) == engine::PlanState::Planning &&
               p.plan(engine::kAllSteps) == engine::PlanState::Ready,
           "%s: no prediction", name.c_str());
    const engine::Prediction& r = p.result();
    CHECKF(r.n == t.n_frames, "%s: %d frames predicted of %d", name.c_str(), r.n, t.n_frames);
    if (r.tips && r.tip.model == 0) tips += " " + name;
    moves++;
    std::string none;
    for (int f = 0; f < r.n; f++) {
      frames++;
      if ((r.at[f].support & 0xF) != 0) continue;
      // the exception: the model has him lying (on his back or a side: his attitude past what POSE carries),
      // and the key says nothing can push
      bool lying = r.at[f].at[state::kPitch] < KILO_POSE_PITCH_MIN || r.at[f].at[state::kPitch] > KILO_POSE_PITCH_MAX ||
                   r.at[f].at[state::kRoll] < KILO_POSE_ROLL_MIN || r.at[f].at[state::kRoll] > KILO_POSE_ROLL_MAX;
      CHECKF(lying && r.at[f].support == engine::kNothingPushes, "%s frame %d declares %u: no foot on the floor",
             name.c_str(), f, (unsigned)r.at[f].support);
      none += " " + std::to_string(f);
    }
    if (!none.empty()) lying += " " + name + " (" + none.substr(1) + ")";
  };
  for (int i = 0; i < engine::kSkillCount; i++)
    for (uint8_t at : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST}) {
      static engine::Skills sk;
      if (!sk.build(m, engine::kSkills[i].name, at)) continue;  // (not made from there)
      check(std::string(engine::kSkills[i].name) + "@" + engine::posture_word(at), sk.trick(), at, false);
    }
  {
    static engine::Rear rear;
    CHECK(rear.build(m, engine::RearGoal()));
    check("rear_up", rear.trick(), KILO_POSTURE_STAND, false);
  }
  for (uint8_t at : {KILO_POSTURE_STAND, KILO_POSTURE_SIT}) {
    std::string w = engine::posture_word(at);
    static engine::PawWash paw;
    engine::PawGoal pg;
    pg.from = at;
    CHECK(paw.build(m, pg));
    check("wash_face@" + w, paw.trick(), at, false);
    static engine::Pee pee;
    engine::PeeGoal eg;
    eg.from = at;
    CHECK(pee.build(m, eg));
    check("pee@" + w, pee.trick(), at, false);
    check("pee@" + w + " mirrored", pee.trick(), at, true);
    static engine::Stretch st;
    engine::StretchGoal sg;
    sg.from = at;
    CHECK(st.build(m, sg));
    check("stretch@" + w, st.trick(), at, false);
  }
  for (uint8_t a : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST})
    for (uint8_t b : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST}) {
      if (a == b) continue;
      static engine::PostureMove mv;
      engine::PostureGoal g;
      g.posture = b;
      CHECK(mv.build_from(m, a, g));
      check(std::string("posture ") + engine::posture_word(a) + "->" + engine::posture_word(b), mv.trick(), a, false);
    }
  {
    FakeBody body;
    CaptureLog log;
    SerialLink link(body.serial, body.clock, log);
    LogRing ring(body.clock, &log);
    const state::Sensed sensed{kBody, kBody.numbers};
    WatchRig watch(body.clock, kBody);
    TrickPlayer player(link, body.clock, ring, kBody, sensed.still, watch);
    engine::Walker walker(link, body.clock, ring, kBody, sensed, watch.runner, watch);
    RequestRig asks(link, walker, player, watch, ring);
    request::Requests& req = asks.req;
    behaviour::Alive a(link, req, ring, 7);
    for (int k = 0; k < (int)behaviour::AliveMove::kCount; k++) {
      behaviour::AliveMove mv = (behaviour::AliveMove)k;
      check(std::string("alive standing ") + behaviour::alive_move_name(mv), a.plan_stand_move(mv), KILO_POSTURE_STAND,
            false);
      check(std::string("alive sitting ") + behaviour::alive_move_name(mv), a.plan_sit_move(mv), KILO_POSTURE_SIT, false);
    }
  }
  // the get-up over either side: nothing that can push on his back (the wind-up, its settling) and in the
  // throw, his four feet at the catch (the keys as played: test_pop_watch)
  for (bool left : {false, true}) {
    static engine::Pop pop;
    engine::PopGoal g;
    g.left = left;
    CHECK(pop.build(m, g));
    const Trick& t = pop.trick();
    CHECK(t.own != nullptr && t.own->n == t.n_frames && trick_problem(t) == nullptr);
    for (int f = 0; f < t.n_frames; f++) {
      frames++;
      uint8_t want = f == 3 ? (uint8_t)0xF : engine::kNothingPushes;
      CHECKF(pop.support(f) == want, "pop over his %s, frame %d: %u", left ? "left" : "right", f,
             (unsigned)pop.support(f));
    }
    moves++;
  }
  CHECK(moves > 80);
  // lying by the model, nothing that can push: the original's play dead (on his side) and hug (the model rolls
  // him onto his back)
  CHECKF(lying.find("play_dead") != std::string::npos && lying.find("hug") != std::string::npos &&
             lying.find("sniff") == std::string::npos,
         "%s", lying.c_str());
  std::printf("every move says what he stands on: %d moves, %d frames. Nothing that can push: the get-up's wind-up, "
              "settling and throw (on his back, in flight); lying by the model:%s. Going over by the model:%s\n",
              moves, frames, lying.c_str(), tips.empty() ? " none" : tips.c_str());
}

// The one check (engine/check.h): what it finds of a move, what it expects of it by the model and by the recorded plays, and
// that neither refuses it.
void test_the_one_check() {
  static engine::Predictor p;
  auto check = [&](const Trick& t, uint8_t at, const limits::Evidence& e) {
    engine::Foresee a;
    static uint32_t id = 0;
    a.id = ++id;
    a.trick = &t;
    a.known = engine::posture_moment(at, &a.from);
    engine::move_predict(kBody, a, &p);
    CHECK(p.state() == engine::PlanState::Ready && p.steps() > 0 && p.slices() == 1);
    engine::CheckAsk ask;
    ask.trick = &t;
    ask.evidence = e;
    ask.from = engine::posture_of(a.from);
    CHECK(ask.from == at);
    engine::Checked c;
    engine::move_check(kBody, ask, p, &c);
    CHECK(c.done);
    return c;
  };
  const limits::Evidence none = {};
  const engine::Checked pee = check(old_pee(), KILO_POSTURE_SIT, none);
  CHECKF(pee.refused == KILO_MOVE_CHECK_NONE && pee.expects == KILO_MOVE_EXPECTS_FAILS && (pee.found & KILO_MOVE_FOUND_TIPS), "%u %u", pee.expects, pee.found);
  // the model has scratch go over with his weight to the left alone: nobody knows
  const engine::Checked scratch = check(test::skill("scratch", KILO_POSTURE_STAND), KILO_POSTURE_STAND, none);
  CHECKF(scratch.expects == KILO_MOVE_EXPECTS_PROBE && (scratch.found & KILO_MOVE_FOUND_CORNER), "%u %u", scratch.expects, scratch.found);
  // a move the recordings show him fall in is expected to fail, whoever made it and under whatever name it plays; from there
  static engine::Pee sitting;
  engine::PeeGoal goal;
  goal.from = KILO_POSTURE_SIT;
  CHECK(sitting.build(kBody, goal) && move_of(sitting.trick().name).known);
  const limits::BalanceRow pees[] = {{"pee", KILO_POSTURE_SIT, move_design("pee"), 0, 0, 1}};
  const engine::Checked again = check(sitting.trick(), KILO_POSTURE_SIT, {nullptr, 0, pees, 1});
  CHECK(again.expects == KILO_MOVE_EXPECTS_FAILS && again.refused == KILO_MOVE_CHECK_NONE && again.limit.gave == 1);
  CHECK(check(sitting.trick(), KILO_POSTURE_SIT, none).balance.says == KILO_LIMIT_SAYS_PROBE);
  // a name nobody knows is a finding
  Trick stranger = sitting.trick();
  stranger.name = "a new move";
  CHECK((check(stranger, KILO_POSTURE_SIT, {nullptr, 0, pees, 1}).found & KILO_MOVE_FOUND_NO_DESIGN) && !(pee.found & KILO_MOVE_FOUND_NO_DESIGN));
  const limits::BalanceRow fell[] = {{"scratch", KILO_POSTURE_STAND, move_design("scratch"), 1, 0, 2}};
  // his plays outweigh the model: held where it has him go over
  const limits::BalanceRow held[] = {{"scratch", KILO_POSTURE_STAND, move_design("scratch"), 3, 0, 1}};
  CHECK(check(test::skill("scratch", KILO_POSTURE_STAND), KILO_POSTURE_STAND, {nullptr, 0, held, 1}).balance.says == KILO_LIMIT_SAYS_HELD);
  CHECK(check(test::skill("scratch", KILO_POSTURE_STAND), KILO_POSTURE_STAND, {nullptr, 0, fell, 1}).expects == KILO_MOVE_EXPECTS_FAILS);
  // a prediction kept is the same prediction
  const engine::Prediction kept = p.result();
  p.hold(kept);
  CHECK(p.state() == engine::PlanState::Ready && p.steps() == 0 && p.result().tips == kept.tips && std::memcmp(p.result().at, kept.at, sizeof kept.at) == 0);
}

// The makers make their move whatever the model expects of it (engine/not_made.h): on a body whose weight is far to the right,
// and on one whose servos hold next to nothing, the rear-up, the pee, the face wash and the stretch are made, and the one
// check has what is wrong with them.
void test_a_move_is_made_whatever_is_expected_of_it() {
  ModelNumbers right = kSpec, weak = kSpec;
  right.model.correction.com_dy_mm -= 25;
  weak.model.servo.hold_kgcm = 0.4;
  const state::Body heavy(power::spec_moves(), right), soft(power::spec_moves(), weak);
  for (const state::Body* body : {&heavy, &soft}) {
    static engine::Rear rear;
    static engine::Pee pee;
    static engine::PawWash paw;
    static engine::Stretch stretch;
    rear = engine::Rear(), stretch = engine::Stretch();
    engine::PeeGoal leg;
    engine::PawGoal wash;
    engine::StretchGoal down;
    leg.from = wash.from = down.from = KILO_POSTURE_STAND;
    CHECKF(rear.build(*body, engine::RearGoal()), "the rear-up: %s", rear.why());
    CHECKF(rear.stand().misses > 0, "the rear-up misses nothing");
    {  // ... and its MADE says how much
      static engine::TrickMaker maker;
      static uint32_t made = 0;
      engine::MakeAsk ask;
      ask.id = ++made, ask.name = "rear_up";
      do maker.take(*body, ask);
      while (maker.state() == engine::PlanState::Planning);
      const kilo_rec_made_t r = engine::made_record(ask.id, maker);
      CHECKF(r.ready == 1 && r.misses == rear.stand().misses, "MADE has %d, the stand %d", r.misses, rear.stand().misses);
    }
    CHECKF(pee.build(*body, leg), "the pee: %s", pee.why());
    CHECKF(paw.build(*body, wash), "the face wash: %s", paw.why());
    CHECKF(stretch.build(*body, down), "the stretch: %s", stretch.why());
    int found = 0;
    for (const Trick* t : {&rear.trick(), &pee.trick(), &paw.trick(), &stretch.trick()}) {
      static engine::Predictor p;
      engine::Foresee a;
      static uint32_t id = 1000;
      a.id = ++id;
      a.trick = t;
      a.known = engine::posture_moment(KILO_POSTURE_STAND, &a.from);
      engine::move_predict(*body, a, &p);
      engine::CheckAsk ask;
      ask.trick = t;
      ask.from = KILO_POSTURE_STAND;
      engine::Checked c;
      engine::move_check(*body, ask, p, &c);
      std::printf("made all the same: %s, %s: found %u, the edge %.1f mm, expected %u\n", body == &heavy ? "his weight 25 mm to the right" : "weak servos",
                  t->name, c.found, (double)p.result().edge, c.expects);
      CHECKF(c.done && c.refused == KILO_MOVE_CHECK_NONE, "%s: refused %u", t->name, c.refused);
      CHECKF(((c.found & KILO_MOVE_FOUND_EDGE) != 0) == (p.result().edge < body->watch.com_uncertain_mm), "%s", t->name);
      found += (c.found & (KILO_MOVE_FOUND_EDGE | KILO_MOVE_FOUND_TIPS)) != 0;
    }
    CHECKF(found >= 1, "%d of the four", found);
  }
}

// Where a stop would take him (engine/stops.h): from each frame that differs, into the way down where it has one, else
// straight back; each followed from the attitude he is in there.
void test_where_a_stop_takes_him() {
  const Trick& hi = test::skill("hi", KILO_POSTURE_STAND);
  static engine::Predictor p, q;
  state::Moment stand;
  CHECK(engine::posture_moment(KILO_POSTURE_STAND, &stand) && p.build(kBody, hi, false, &stand));
  static engine::StopWays w;
  auto run = [&](const Trick& t) {
    w.begin(t, kSpeedUnity, p.result(), {}, kBody);
    int straight = 0, landing = 0;
    while (const engine::Foresee* a = w.next()) {
      CHECK(a->known && a->settled && a->corners && w.next() == a);  // (the same until it is taken)
      straight += a->trick->n_frames == 1;
      landing += a->trick->n_frames > 1;
      engine::move_predict(kBody, *a, &q);
      // it starts where the move has him: his attitude there, not the one those joints find from level
      w.took(q.result());
    }
    CHECK(w.found().done && w.found().ways == straight + landing && w.next() == nullptr);
    return landing;
  };
  CHECK(run(hi) > 0 && w.found().tips == 0 && w.found().frame < 0 && w.found().edge > 3);
  std::printf("stops: hi: %u ways, the nearest %.1f mm inside (frame %d)\n", w.found().ways, (double)w.found().edge, w.found().edge_frame);
  // a body whose weight is far to the right goes over where Kilo does not, but not from every frame: the ways say which stop
  state::Body* odd = new state::Body(power::MoveTable{nullptr, 0, 7400});
  odd->com_dy_mm -= 30;
  w.begin(hi, kSpeedUnity, p.result(), {}, kBody);
  while (const engine::Foresee* a = w.next()) {
    engine::move_predict(*odd, *a, &q);
    w.took(q.result());
  }
  std::printf("stops: hi with his weight 30 mm to the right: %u of %u tip him, the first in frame %d\n", w.found().tips, w.found().ways, w.found().frame);
  CHECK(w.found().tips > 0 && w.found().tips < w.found().ways && w.found().nominal > 0 && w.found().frame >= 0 && w.found().tip.point >= 0);
  delete odd;
  // a get-up has none: he lies, and stops where he is
  static engine::Pop pop;
  CHECK(pop.build(kBody, engine::PopGoal()));
  w.begin(pop.trick(), kSpeedUnity, pop.prediction(), {}, kBody);
  CHECK(w.next() == nullptr && !w.found().done && w.found().ways == 0);
}

int main() {
  return run_cases("tricks", {
      CASE(test_the_one_check),
      CASE(test_where_a_stop_takes_him),
      CASE(test_the_watch_follows_the_bend),
      CASE(test_room_watch),
      CASE(test_losing_on_fewer_than_four_feet),
      CASE(test_not_up),
      CASE(test_too_fast),
      CASE(test_engine_tricks_keep_their_time),
      CASE(test_gates),
      CASE(test_pop_watch),
      CASE(test_timing),
      CASE(test_plays_through_the_stream_to_done),
      CASE(test_stop_and_endings),
      CASE(test_a_stop_anywhere),
      CASE(test_the_rear_up_balances_on_the_tripod),
      CASE(test_every_move_says_what_he_stands_on),
      CASE(test_a_move_is_made_whatever_is_expected_of_it),
      CASE(test_the_body_never_gets_there),
      CASE(test_every_move_is_watched),
      CASE(test_the_error_stream_adapts_the_move),
  });
}
