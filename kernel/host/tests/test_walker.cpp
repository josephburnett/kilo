// The walker (engine/walker) on the real link over a fake Serial and a
// stepped clock: the body clock, the setup (SET_STREAM, STANCE), the stream
// three ticks ahead and its catch-up, every way a stream ends, the planned
// stop's handover and the teardown.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "link/serial_link.h"
#include "engine_access.h"
#include "engine/walker.h"
#include "state/kilo.h"
#include "tests/check.h"
#include "tests/fakes.h"

using namespace kilo;
using namespace kilo::engine;

static const kilo::state::Body kBody{kilo::power::MoveTable{nullptr, 0, 7400}};  // Kilo's body: the (frozen) model as built

namespace {

// ---- the body clock -------------------------------------------------------------------

void test_body_clock_takes_the_least_delayed_frame() {
  BodyClock bc;
  double t;
  CHECK(!bc.now(5000000, &t));
  const uint64_t delays[4] = {4000, 1000, 9000, 2000};
  for (int i = 0; i < 4; i++) bc.add((uint16_t)(100 + i), 10000000u + i * 20000u + delays[i], kBody.feed);
  // the frame of tick 101 arrived 1 ms after its tick: body time = local + (101 x 20 ms - 10.021 s)
  CHECK(bc.now(10021000, &t) && std::fabs(t - 101.0) < 1e-9);
  CHECK(bc.now(10031000, &t) && std::fabs(t - 101.5) < 1e-9);
  bc.add(0xFFFF, 0, kBody.feed);  // backwards: a restart
  CHECK(bc.tick() == 0xFFFF && bc.add(2, 60000, kBody.feed) == 0x10002);  // unwrapped across the u16 wrap
}

void test_body_clock_follows_a_body_stall() {
  BodyClock bc;
  const uint64_t t0 = 10000000;
  const int n = kClockWindow;
  for (int i = 0; i < n; i++) bc.add((uint16_t)i, t0 + i * 20000u + 1000u + (i % 3) * 2000u, kBody.feed);
  double t;
  CHECK(bc.now(t0 + (n - 1) * 20000u + 1000u, &t) && std::fabs(t - (n - 1)) < 1e-9);
  const uint64_t stall = 80000;  // the body's tick falls back 80 ms
  for (int i = n; i < n + kBody.feed.clock_reset_frames; i++) bc.add((uint16_t)i, t0 + i * 20000u + stall + 1000u, kBody.feed);
  uint64_t rx = t0 + (n + kBody.feed.clock_reset_frames - 1) * 20000u + stall + 1000u;
  CHECK(bc.now(rx, &t) && std::fabs(t - (n + kBody.feed.clock_reset_frames - 1)) < 0.15 && bc.resets() == 1);
  // a late frame or two (the reader paused) does not restart it
  bc.add((uint16_t)(n + kBody.feed.clock_reset_frames), rx + 20000 + 50000, kBody.feed);
  bc.add((uint16_t)(n + kBody.feed.clock_reset_frames + 1), rx + 40000 + 1000, kBody.feed);
  CHECK(bc.resets() == 1 && bc.now(rx + 41000, &t) && std::fabs(t - (n + kBody.feed.clock_reset_frames + 1)) < 0.15);
}

// ---- the walk on a link ------------------------------------------------------------------

struct Rig : LinkListener {
  FakeSerial serial;
  FakeClock clock;
  CaptureLog log;
  SerialLink link{serial, clock, log};
  state::Sensed sensed{kBody, kBody.numbers};
  WatchRig watch{clock, kBody};
  Walker walker{link, clock, log, kBody, sensed, watch.runner, watch};
  uint8_t body_seq = 0;
  uint16_t tick = 50;
  uint8_t epoch = 3;
  uint8_t mode = KILO_MODE_IDLE;
  bool enter_gait = true;  // the body starts the stream on the first POSE
  bool alive = true;       // the mind's loop stamps its liveness
  uint64_t body_t0 = 0;    // the clock at body tick 0
  int16_t roll = 0;        // TELEMETRY's, a16
  int16_t rate_yaw = 0;    // what the gyro reads about the up axis (a16, + left)
  std::vector<kilo_pose_t> feet;
  std::vector<Sent> other;

  // How each walk ended (enum key_reason), as the arbiter is told it.
  struct Ends final : request::MoveEnds {
    std::vector<uint8_t> walks;
    void play_ended(const tricks::PlayResult&, uint8_t) override {}
    void walk_ended(uint8_t reason, const char*) override { walks.push_back(reason); }
  } ends;

  Rig() {
    link.set_listener(this);
    walker.set_ends(&ends);
  }
  // Its one walk is over, not as asked, for this reason.
  bool over(uint8_t reason) const {
    return !walker.active() && !walker.ended_ok() && ends.walks == std::vector<uint8_t>{reason};
  }
  void on_telemetry(const kilo_telemetry_t& t) override {
    sensed.still.on_telemetry(link.state().telemetry_at_us, t);
    walker.on_telemetry(watch.heard(link), watch.board.clock);
  }
  void on_event(const kilo_event_t& e) override { walker.on_event(e); }

  void collect() {
    for (const Sent& s : serial.take_sent()) {
      if (s.type == KILO_MSG_POSE && s.payload.size() == sizeof(kilo_pose_t)) {
        kilo_pose_t f;
        std::memcpy(&f, s.payload.data(), sizeof f);
        feet.push_back(f);
        if (enter_gait && mode == KILO_MODE_IDLE) mode = KILO_MODE_STREAM;
      } else {
        other.push_back(s);
      }
    }
  }
  void poll(bool walker_too = true) {
    if (alive) link.mark_alive();
    link.poll();
    if (walker_too) walker.poll();
    collect();
  }
  void telemetry() {
    kilo_telemetry_t t = {};
    t.tick = tick++;
    t.mode = mode;
    t.epoch = epoch;
    t.roll = roll;
    t.rate_yaw = rate_yaw;
    serial.feed_frame(KILO_MSG_TELEMETRY, body_seq++, &t, sizeof t);
  }
  void event(uint8_t code, int16_t arg) { serial.feed_event(body_seq++, code, arg, epoch); }
  // Time passes in 4 ms steps; the body sends TELEMETRY 1 ms after each of its ticks.
  void run_ms(uint32_t ms, bool walker_too = true) {
    for (uint32_t i = 0; i < ms; i += 4) {
      clock.advance_ms(4);
      if (clock.t >= body_t0 + (uint64_t)tick * 20000u + 1000u) telemetry();
      poll(walker_too);
    }
  }
  // Connected, HELLO (epoch 3) answered, TELEMETRY flowing.
  void up() {
    body_t0 = clock.t - (uint64_t)tick * 20000u;
    link.connect();
    poll(false);
    serial.feed_hello(body_seq++, body_hello(epoch));
    run_ms(40, false);
    other.clear();
  }
  const Sent* last_of(uint8_t type) const {
    for (size_t i = other.size(); i-- > 0;)
      if (other[i].type == type) return &other[i];
    return nullptr;
  }
  // start(), ACK the SET_STREAM, STANCE for stance_ms: then the stream runs.
  void walk(const WalkGoal& g = WalkGoal()) {
    const char* err = test::walk(walker, g);
    CHECKF(err == nullptr, "start: %s", err ? err : "");
    poll();
    const Sent* s = last_of(KILO_MSG_SET_STREAM);
    CHECK(s != nullptr && s->payload.size() == 3 && s->payload[0] == 1);
    if (s == nullptr) return;
    kilo_ack_t a = {s->seq, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK};
    serial.feed_frame(KILO_MSG_ACK, body_seq++, &a, sizeof a);
    run_ms(8);
    CHECK(walker.phase() == WalkPhase::Stance);
    const Goal* p = link.goal(KILO_MSG_SET_POSTURE);
    CHECK(p != nullptr && p->payload[1] == KILO_POSTURE_STANCE);
    run_ms((uint32_t)kBody.feed.stance_ms);
    CHECK(walker.phase() == WalkPhase::Streaming && link.goal(KILO_MSG_SET_POSTURE) == nullptr);
  }
  double body_now() const { return ((double)clock.t - (double)body_t0 - 1000.0) / 20000.0; }
};

void test_stream_sends_three_ticks_ahead_and_catches_up() {
  Rig r;
  r.up();
  r.walk();
  CHECK(!r.feet.empty() && r.feet[0].epoch == 3);
  CHECK(r.feet[0].leg[1] == 76 * 4 && r.feet[0].leg[3] == 76 * 4 && r.feet[0].leg[5] == 76 * 4 && r.feet[0].leg[7] == 76 * 4);
  r.run_ms(400);
  CHECK(r.mode == KILO_MODE_STREAM && r.walker.active());
  // consecutive ticks, each sent before its time and at most the look-ahead ahead of the body
  bool consecutive = true;
  for (size_t i = 1; i < r.feet.size(); i++) consecutive = consecutive && r.feet[i].tick == r.feet[i - 1].tick + 1;
  CHECK(consecutive);
  int ahead = (int)r.feet.back().tick - (int)r.body_now();
  CHECKF(ahead >= kLookahead - 1 && ahead <= kLookahead, "last POSE %u, body at %.2f", r.feet.back().tick, r.body_now());
  // a look-ahead's wakes missed (the mind's loop busy, the link polled): the next one catches up (a longer
  // gap than the look-ahead loses ticks: they are past when planned, below)
  size_t n = r.feet.size();
  r.run_ms(kLookahead * 20, false);
  CHECK(r.feet.size() == n);
  r.run_ms(4);
  CHECKF(r.feet.size() >= n + kLookahead && (int)r.walker.stream_stats().max_behind >= kLookahead, "%zu sent, max behind %u",
         r.feet.size() - n, r.walker.stream_stats().max_behind);
  consecutive = true;
  for (size_t i = 1; i < r.feet.size(); i++) consecutive = consecutive && r.feet[i].tick == r.feet[i - 1].tick + 1;
  CHECK(consecutive);
  // far behind: ticks already past are planned (the plan stays continuous) but not sent
  r.run_ms(400, false);
  r.run_ms(4);
  CHECK(r.walker.stream_stats().skipped > 0);
  ahead = (int)r.feet.back().tick - (int)r.body_now();
  CHECKF(ahead >= kLookahead - 1 && ahead <= kLookahead, "after the catch-up %d ahead", ahead);
  CHECK(r.walker.active());
}

void test_stream_ends(int what, uint8_t reason) {
  Rig r;
  r.up();
  r.walk();
  r.run_ms(100);
  r.other.clear();
  switch (what) {
    case 0: r.event(KILO_EVENT_STREAM_STOPPED, 1); break;
    case 1: r.event(KILO_EVENT_STREAM_STOPPED, 0); break;
    case 2: r.event(KILO_EVENT_GOAL_REFUSED, (int16_t)(KILO_MSG_POSE << 8 | KILO_GOAL_REFUSED_REASON_FALLEN)); break;
    case 3: r.event(KILO_EVENT_FELL, 1); break;
    case 4: r.epoch = 9; break;
  }
  r.run_ms(60);
  CHECKF(r.over(reason) && r.walker.stream_stats().sent > 0,
         "%d: ended %s", what, r.walker.ended() ? r.walker.ended() : "(null)");
  // teardown: the telemetry rate back to the default
  const Sent* s = r.last_of(KILO_MSG_SET_STREAM);
  CHECK(s != nullptr && s->payload[0] == KILO_TELEMETRY_DEFAULT_DIV);
  size_t n = r.feet.size();
  r.run_ms(100);
  CHECK(r.feet.size() == n);
}

void test_stream_ends_when_gait_never_comes_or_goes_away() {
  Rig r;
  r.enter_gait = false;
  r.up();
  r.walk();
  r.run_ms(800);
  CHECKF(r.over(KILO_KEY_REASON_OTHER) && r.mode != KILO_MODE_STREAM, "%s",
         r.walker.ended() ? r.walker.ended() : "(null)");
  Rig q;
  q.up();
  q.walk();
  q.run_ms(100);
  CHECK(q.mode == KILO_MODE_STREAM);
  q.mode = KILO_MODE_IDLE;
  q.run_ms(60);
  CHECKF(q.over(KILO_KEY_REASON_BOARD), "%s",
         q.walker.ended() ? q.walker.ended() : "(null)");
}

void test_stream_stops_sending_while_the_mind_stalls() {
  Rig r;
  r.up();
  r.walk();
  r.run_ms(100);
  r.alive = false;  // the link's liveness lasts 1 s, then the stream holds, then ends
  r.run_ms(1000);
  size_t n = r.feet.size();
  r.run_ms(300);
  CHECK(r.feet.size() == n && r.walker.active());
  r.run_ms(300);
  CHECKF(r.over(KILO_KEY_REASON_OTHER), "%s",
         r.walker.ended() ? r.walker.ended() : "(null)");
}

void test_stream_handover_on_the_planned_stop() {
  Rig r;
  r.up();
  r.walk();
  r.run_ms(300);
  r.walker.stop();
  for (int i = 0; i < 400 && !r.walker.solver().done(); i++) r.run_ms(20);
  CHECK(r.walker.solver().done());
  r.run_ms(8);
  const Goal* g = r.link.goal(KILO_MSG_SET_POSTURE);
  CHECK(g != nullptr && g->payload[1] == KILO_POSTURE_STANCE);  // the posture ends the stream
  size_t n = r.feet.size();
  r.mode = KILO_MODE_IDLE;  // the body left the stream for the posture
  r.event(KILO_EVENT_STREAM_STOPPED, 0);
  r.run_ms(60);
  CHECKF(!r.walker.active() && r.walker.ended() && std::strcmp(r.walker.ended(), "stopped") == 0 &&
             r.walker.ended_ok(),
         "%s", r.walker.ended() ? r.walker.ended() : "(null)");
  CHECK(r.feet.size() == n);                                // nothing after the plan's end
  CHECK(r.link.goal(KILO_MSG_SET_POSTURE) == nullptr);       // the STANCE goal cleared again
  const Sent* s = r.last_of(KILO_MSG_SET_STREAM);
  CHECK(s != nullptr && s->payload[0] == KILO_TELEMETRY_DEFAULT_DIV);
  const TickPlan& last = r.walker.solver().last();
  CHECK(last.support == 0xF);
}

void test_changes_while_walking_and_a_start_during_the_stop() {
  Rig r;
  r.up();
  r.walk();
  r.run_ms(100);
  WalkGoal g;
  g.gait = find_gait("walk");
  g.direction = Direction::Left;
  g.speed_mm_s = 8;
  CHECK(test::walk(r.walker, g) == nullptr);
  CHECK(r.walker.solver().changing() && r.walker.solver().direction() == Direction::Left);
  r.walker.stop();
  CHECK(r.walker.solver().stopping() && !r.walker.solver().changing());
  WalkGoal t;  // a trot asked for during the stop: after it
  CHECK(test::walk(r.walker, t) == nullptr);
  for (int i = 0; i < 600 && !r.walker.solver().done(); i++) r.run_ms(20);
  r.mode = KILO_MODE_IDLE;
  r.run_ms(60);
  CHECKF(r.walker.ended_ok() || r.walker.phase() != WalkPhase::Streaming, "%s",
         r.walker.ended() ? r.walker.ended() : "(null)");
  CHECK(r.walker.phase() == WalkPhase::SetStream);  // the queued walk's setup
}

void test_refusals() {
  Rig r;
  CHECK(test::walk(r.walker, WalkGoal()) != nullptr);  // no link, no telemetry
  r.up();
  r.run_ms(400, false);
  r.serial.in.clear();
  r.serial.in_pos = 0;
  r.clock.advance_ms(400);  // TELEMETRY stopped: the body is lost
  r.poll(false);
  const char* err = test::walk(r.walker, WalkGoal());
  CHECK(err != nullptr);
  Rig f;
  f.up();
  f.mode = KILO_MODE_FALLEN;
  f.run_ms(40, false);
  err = test::walk(f.walker, WalkGoal());
  CHECK(err != nullptr && f.link.state().telemetry.mode == KILO_MODE_FALLEN);  // (he is heard, and down)
  // a SET_STREAM refused ends the setup
  Rig s;
  s.up();
  CHECK(test::walk(s.walker, WalkGoal()) == nullptr);
  s.poll();
  const Sent* q = s.last_of(KILO_MSG_SET_STREAM);
  CHECK(q != nullptr);
  if (q) {
    kilo_ack_t a = {q->seq, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_BUSY};
    s.serial.feed_frame(KILO_MSG_ACK, s.body_seq++, &a, sizeof a);
  }
  s.run_ms(20);
  CHECKF(s.over(KILO_KEY_REASON_OTHER) && s.feet.empty(), "%s",
         s.walker.ended() ? s.walker.ended() : "(null)");
}

// The heading hold (engine/heading.h): the gyro's offset learned standing, then a turn to the left
// read while walking bends the strides right and is learned as the walk's own turn; a steer asked stops
// the hold, the own turn stays steered off; the walk's end logs it and the next walk in the gait starts
// from it; a turn in place is held at the plan's rate, its own turn kept apart from walking straight's.
void test_heading_hold() {
  Rig r;
  r.up();
  r.rate_yaw = -8;  // -0.5 deg/s standing still: the offset
  r.run_ms(5000);
  CHECKF(r.walker.gyro_bias().known() && std::fabs(r.walker.gyro_bias().bias() + 0.5) < 0.02, "offset %.3f",
         (double)r.walker.gyro_bias().bias());
  WalkGoal g;
  g.gait = find_gait("walk");
  g.speed_mm_s = 58;
  r.walk(g);
  CHECK(r.walker.learned_own(*g.gait, Motion::Straight) == kBody.yaw_dps[0]);  // the model's
  r.rate_yaw = (int16_t)((3.0 - 0.5) * 16);  // walking: 3 deg/s to the left
  r.run_ms(3000);
  const HeadingHold& h = r.walker.heading();
  CHECKF(h.holding() && h.heading() > 7 && h.heading() < 10, "heading %.2f", (double)h.heading());
  CHECKF(r.walker.solver().trim() < -0.1 && r.walker.solver().trim() == h.trim(), "trim %.3f",
         (double)r.walker.solver().trim());
  CHECK(h.learned() > kBody.yaw_dps[0] + 0.02 && h.trim() >= -kBody.heading.trim_max);
  const real* s = r.walker.solver().strides();
  CHECKF(s[0] > s[1] + 3, "strides left %.1f right %.1f", (double)s[0], (double)s[1]);  // bent right
  // a steer asked: no hold, the heading he has is the one held after; the own turn stays steered off
  real learned = h.learned();
  g.steer = (real)0.25;
  CHECK(test::walk(r.walker, g) == nullptr);
  r.run_ms(400);
  const real off = r.walker.straight_trim(*g.gait, r.walker.solver().timing().speed_mm_s);
  CHECKF(!h.holding() && std::fabs(h.trim() - off) < 1e-4 && r.walker.solver().trim() == h.trim() &&
             std::fabs(h.learned() - learned) < 0.01 && off < -0.1,
         "holding %d trim %.4f learned %.4f then %.4f", (int)h.holding(), (double)h.trim(), (double)learned,
         (double)h.learned());
  g.steer = 0;
  CHECK(test::walk(r.walker, g) == nullptr);
  r.rate_yaw = -8;  // straight again (only the offset)
  r.run_ms(200);
  CHECKF(h.holding() && std::fabs(h.error()) < 0.5, "error %.2f", (double)h.error());
  r.walker.abort("test", true);
  CHECKF(std::fabs(r.walker.learned_own(*g.gait, Motion::Straight) - h.learned()) < 1e-6 &&
             r.walker.learned_own(*g.gait, Motion::Straight) > kBody.yaw_dps[0] + 0.02,
         "learned %.3f", (double)r.walker.learned_own(*g.gait, Motion::Straight));
  // each gait and motion its own
  CHECK(r.walker.learned_own(*find_gait("trot"), Motion::Straight) == kBody.yaw_dps[1]);
  CHECK(r.walker.learned_own(*g.gait, Motion::Turn) == kBody.turn_yaw_dps[0]);
  // the next walk in the gait starts from it
  learned = r.walker.straight_trim(*g.gait, 58);
  r.mode = KILO_MODE_IDLE;
  r.run_ms(100);
  const Sent* back = r.last_of(KILO_MSG_SET_STREAM);  // the telemetry rate put back: ACK it
  CHECK(back != nullptr);
  if (back != nullptr) {
    kilo_ack_t a = {back->seq, KILO_MSG_SET_STREAM, KILO_ACK_STATUS_OK};
    r.serial.feed_frame(KILO_MSG_ACK, r.body_seq++, &a, sizeof a);
  }
  r.run_ms(100);
  r.other.clear();
  r.walk(g);
  r.run_ms(100);
  CHECKF(std::fabs(r.walker.solver().trim() - learned) < 0.05, "trim %.3f, learned %.3f",
         (double)r.walker.solver().trim(), (double)learned);
}

// A turn in place (A6 from standing): held at the model's rate; a body that turns slower than the plan
// asks gets longer turn strides, and that is learned as an own turn the other way (the turning one, not
// walking straight's); turning more than the hold may answer reaches the trim's bound.
void test_turn_in_place_hold() {
  Rig r;
  r.up();
  r.rate_yaw = 0;
  r.run_ms(3000);
  WalkGoal g;
  g.gait = find_gait("walk");
  g.speed_mm_s = 58;
  g.direction = Direction::Left;
  r.walk(g);
  r.rate_yaw = (int16_t)(15 * 16);  // turning as planned
  r.run_ms(1500);
  const HeadingHold& h = r.walker.heading();
  CHECKF(h.holding() && h.motion() == Motion::Turn && h.plan_dps() > 14 && h.plan_dps() < 16.5, "plan %.2f",
         (double)h.plan_dps());
  // the model's own turn steered off from the start: a trim to the right
  CHECKF(r.walker.solver().trim() < -0.15, "trim %.3f", (double)r.walker.solver().trim());
  r.rate_yaw = (int16_t)(5 * 16);  // he turns only 5 deg/s to the left: far short of the plan
  r.run_ms(6000);
  CHECKF(h.learned() < kBody.turn_yaw_dps[0] - (real)0.3 && r.walker.solver().trim() > 0,
         "own %.2f trim %.3f", (double)h.learned(), (double)r.walker.solver().trim());
  const real* s = r.walker.solver().strides();
  CHECKF(s[0] < 0 && s[1] > 0 && s[1] > kBody.heading.turn_stride_frac * r.walker.solver().timing().stride_mm, "strides %.1f %.1f",
         (double)s[0], (double)s[1]);
  CHECK(r.walker.learned_own(*g.gait, Motion::Straight) == kBody.yaw_dps[0]);  // not this one
  CHECK(h.at_bound());
  r.walker.abort("test", true);
  CHECK(r.walker.learned_own(*g.gait, Motion::Turn) < kBody.turn_yaw_dps[0] - (real)0.3);
}

// The watch follows a walk by the model's sway, both axes predicted, the residual there on both. A roll past what he
// stands on is judged by the rules a play is, and the rule named; however far he rolls it asks for nothing, and it lets
// go when the walk is over.
void test_the_watch_compares_the_walk_and_stops_nothing() {
  Rig r;
  r.up();
  r.walk();
  r.run_ms(600);
  CHECK(r.watch.path().move == KILO_WATCH_MOVE_WALK && r.watch.readings() > 10);
  CHECK(r.watch.expected().any && r.watch.expected().predicted[watch::kPitch] && r.watch.expected().predicted[watch::kRoll]);
  CHECK((r.watch.judged().flags & KILO_JUDGED_FLAGS_WATCHED) != 0 && r.watch.judged().rule == KILO_WATCH_RULE_NONE);
  r.roll = -40 * 16;
  r.run_ms(200);
  CHECK(r.watch.off().off[watch::kRoll] < -30 * 16);
  CHECK(r.watch.judged().action == KILO_WATCH_ACTION_NONE && r.watch.judged().rule == KILO_WATCH_RULE_ROOM && r.walker.active());
  r.event(KILO_EVENT_FELL, 0);
  r.run_ms(100);
  uint32_t n = r.watch.readings();
  r.run_ms(200);
  CHECK(!r.walker.active() && r.watch.path().n == 0 && r.watch.readings() == n);
}

// What holds a lift back and lands a foot early asks nothing of the watch: with the watch ended in the middle of a walk
// (as the trick player ends it) every reading still has its lean, as it has him now, and the same poses go out as with
// the watch on, through a push and after it.
void test_the_gates_do_not_go_by_the_watch() {
  struct Out {
    std::vector<kilo_pose_t> feet;
    uint32_t leaned = 0, compared = 0;
    real pushed = 0, after = 0;
  };
  auto walk = [](bool ended) {
    Rig r;
    r.up();
    r.walk();
    r.run_ms(1500);
    if (ended) r.watch.end();
    const uint32_t leans = r.walker.lean().n, readings = r.watch.readings();
    r.roll = -12 * 16;
    r.run_ms(400);
    Out o;
    o.pushed = r.walker.lean().err[kRollAxis];
    r.roll = 0;
    r.run_ms(3000);
    CHECK(r.walker.active());
    o.after = r.walker.lean().err[kRollAxis];
    o.leaned = r.walker.lean().n - leans;
    o.compared = r.watch.readings() - readings;
    o.feet = r.feet;
    return o;
  };
  const Out on = walk(false), off = walk(true);
  CHECKF(on.compared > 150 && off.compared == 0, "compared %u and %u", (unsigned)on.compared, (unsigned)off.compared);
  CHECKF(off.leaned == on.leaned && off.leaned > 150, "leaned %u and %u", (unsigned)on.leaned, (unsigned)off.leaned);
  CHECKF(off.pushed < -5 && std::fabs(off.after) < 5, "%.1f pushed, %.1f after", (double)off.pushed, (double)off.after);
  CHECK(on.feet.size() == off.feet.size() && std::memcmp(on.feet.data(), off.feet.data(), on.feet.size() * sizeof(kilo_pose_t)) == 0);
  bool held = false;  // (the push does act on the walk: without it other poses go out)
  Rig calm;
  calm.up();
  calm.walk();
  calm.run_ms(4900);
  for (size_t i = 0; i < calm.feet.size() && i < off.feet.size(); i++)
    held = held || std::memcmp(calm.feet[i].leg, off.feet[i].leg, sizeof calm.feet[i].leg) != 0;
  CHECK(held);
}

}  // namespace

int main() {
  test_the_gates_do_not_go_by_the_watch();
  test_the_watch_compares_the_walk_and_stops_nothing();
  test_body_clock_takes_the_least_delayed_frame();
  test_body_clock_follows_a_body_stall();
  test_stream_sends_three_ticks_ahead_and_catches_up();
  test_stream_ends(0, KILO_KEY_REASON_OTHER);
  test_stream_ends(1, KILO_KEY_REASON_BOARD);
  test_stream_ends(2, KILO_KEY_REASON_OTHER);
  test_stream_ends(3, KILO_KEY_REASON_FALLEN);
  test_stream_ends(4, KILO_KEY_REASON_BOARD);
  test_stream_ends_when_gait_never_comes_or_goes_away();
  test_stream_stops_sending_while_the_mind_stalls();
  test_stream_handover_on_the_planned_stop();
  test_changes_while_walking_and_a_start_during_the_stop();
  test_refusals();
  test_heading_hold();
  test_turn_in_place_hold();
  return report("walker");
}
