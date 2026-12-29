// What he senses and what he makes of it, as recorded: how still he is (STILL) and how far off what is ahead of him
// is (RANGE), whole: at every reading the last record says what the stage has, and the stage run over the recording
// (core/replay.h) says the same; and the loop of touch run over it (perception/touch.h, percepts.h) makes the records he
// made: what he expected, the seconds' largest residuals, each percept, his own moves being in the recording.
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>
#include "core/replay.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;

namespace {

struct Rig : MindRig {
  explicit Rig(bool light_sleep = false) : MindRig(config(light_sleep)) { body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH; }
  static MindConfig config(bool light_sleep) {
    MindConfig c = remote_cfg();
    c.battery_moves = kFreshPack;
    c.light_sleep = light_sleep;
    return c;
  }
  void press(const char* grid) {
    for (const remote::Key& k : remote::kKeyTable)
      if (std::strcmp(k.grid, grid) == 0) body.event(KILO_EVENT_IR_KEY, (int16_t)k.command);
  }
  std::vector<uint8_t> settled() {  // each SETTLED's how
    std::vector<uint8_t> out;
    for (const auto& x : all<kilo_rec_settled_t>(records(), KILO_WALK_RECORD_SETTLED)) out.push_back(x.v.how);
    return out;
  }
};

template <class T>
bool same(const T& a, const std::string& payload) {
  return payload.size() == sizeof a && std::memcmp(&a, payload.data(), sizeof a) == 0;
}

struct Seen {
  uint32_t readings = 0, still = 0, range = 0;  // records of each
  uint32_t red = 0, hold = 0, floor = 0, moving = 0, near = 0;
  std::vector<Rec> touched, touched_again;  // TOUCH_EXPECTED, TOUCH_RESIDUAL, PERCEPT as he recorded them; as they are made again
};

// The recording through the stages, reading by reading.
Seen replayed(const std::vector<Rec>& rs) {
  auto run = std::make_unique<Replay>(ModelNumbers(), MindRig::kFreshPack);
  Seen n;
  kilo_rec_still_t still = {};
  kilo_rec_range_t range = {};
  kilo_rec_touch_expected_t expects = {};
  uint64_t at = 0;
  // the last records say what the stage had at the reading that is over
  auto told = [&] {
    if (at == 0) return;
    const kilo_rec_still_t s = state::still_record(run->reading(), run->sensed());
    const kilo_rec_range_t r = state::range_record(run->reading(), run->sensed());
    CHECKF(!state::says_else(s, still), "tick %u: still 0x%x, last recorded 0x%x", s.tick, s.still, still.still);
    CHECKF(!state::says_else(r, range), "tick %u: %u mm seen %u, last recorded %u mm seen %u", r.tick, r.range_mm, r.seen,
           range.range_mm, range.seen);
  };
  for (const Rec& x : rs) {
    const bool frame = x.kind == KILO_WALK_RECORD_RX || x.kind == KILO_WALK_RECORD_TX;
    if (frame) told();  // (what a reading's stage made is recorded before the next frame)
    run->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (run->felt()) {
      const uint16_t tick = run->reading().t.tick;
      const auto made = [&](uint8_t kind, const auto& rec) {
        n.touched_again.push_back({kind, 0, std::string((const char*)&rec, sizeof rec)});
      };
      const kilo_rec_touch_expected_t e = run->touch_expected().record(tick);
      if (run->reading().count == 1 || state::says_else(e, expects)) made(KILO_WALK_RECORD_TOUCH_EXPECTED, e);
      expects = e;
      if (run->touch_residual().due) made(KILO_WALK_RECORD_TOUCH_RESIDUAL, run->touch_residual().second);
      const perception::PerceptEvents& f = run->percepts().events();
      for (int i = 0; i < f.n; i++) {
        n.near += f.e[i].kind == perception::Percept::Near;
        made(KILO_WALK_RECORD_PERCEPT, run->percepts().record(i, tick));
      }
    }
    if (x.kind == KILO_WALK_RECORD_TOUCH_EXPECTED || x.kind == KILO_WALK_RECORD_TOUCH_RESIDUAL || x.kind == KILO_WALK_RECORD_PERCEPT)
      n.touched.push_back(x);
    at = run->reading().at_us;
    if (x.kind == KILO_WALK_RECORD_STILL) {
      still = fields<kilo_rec_still_t>(x);
      n.still++;
      n.moving += !(still.still & KILO_STILL_FLAGS_REST);
      CHECKF(same(state::still_record(run->reading(), run->sensed()), x.payload), "STILL of tick %u", still.tick);
    } else if (x.kind == KILO_WALK_RECORD_RANGE) {
      range = fields<kilo_rec_range_t>(x);
      n.range++;
      n.red += range.stand == KILO_GUARD_ZONE_RED;
      n.hold += (range.flags & KILO_RANGE_FLAGS_CLOSE_HOLD) != 0;
      n.floor += range.seen == KILO_RANGE_SEEN_FLOOR;
      CHECKF(same(state::range_record(run->reading(), run->sensed()), x.payload), "RANGE of tick %u", range.tick);
    }
  }
  n.readings = (uint32_t)run->reading().count;
  return n;
}

// Standing, something comes close, closer than the sensor measures, and goes; he is shaken; then he lies down, and
// the floor under his nose is no reading.
void test_still_and_range() {
  Rig r;
  r.body.support = 0xF;
  r.start();
  r.key(0x02, 200);  // B6: stand
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.run_ms(1500);
  r.body.dist_mm = 1000;
  r.run_ms(1000);
  r.body.dist_mm = 60;
  r.run_ms(400);
  r.body.dist_mm = 0;
  r.run_ms(600);
  r.body.dist_mm = 1000;
  r.run_ms(2000);
  r.body.rate_roll = 100 * 16;
  r.run_ms(100);
  r.body.rate_roll = 0;
  r.run_ms(1000);
  CHECK(r.until_player_free());
  uint32_t near = 0;
  const perception::Percepts& p = r.mind.percepts();
  r.body.support = 0;
  r.key(0xA2, 200);  // A7: lie down
  CHECK(r.until_posture(KILO_POSTURE_REST));
  r.run_ms(1000);
  r.body.dist_mm = 58;
  r.run_ms(3000);
  r.body.dist_mm = 0;  // (the last reading's records are in before the next frame)
  r.run_ms(100);
  for (int i = 0; i < p.recent_count(); i++) near += p.recent_event(i).kind == perception::Percept::Near;
  CHECKF(p.event_total() <= perception::Percepts::kRecent, "%u events", (unsigned)p.event_total());
  const std::vector<Rec> rs = r.records();
  const Seen n = replayed(rs);
  CHECKF(n.readings > 500 && n.still >= 3 && n.range >= 6, "%u readings, %u STILL, %u RANGE", n.readings, n.still, n.range);
  CHECKF(n.still + n.range < n.readings / 4, "recorded on a change only: %u and %u of %u readings", n.still, n.range, n.readings);
  CHECKF(n.red > 0 && n.hold > 0 && n.floor > 0 && n.moving > 0, "red %u, held %u, floor %u, moving %u", n.red, n.hold,
         n.floor, n.moving);
  CHECKF(near == 1 && n.near == near, "%u near in the mind, %u over the recording", near, n.near);
  CHECKF(count_kind(rs, KILO_WALK_RECORD_OWN_MOVE) >= 2 && n.touched.size() >= 12, "%zu of touch", n.touched.size());
  CHECKF(n.touched.size() == n.touched_again.size(), "%zu recorded, %zu made again", n.touched.size(), n.touched_again.size());
  for (size_t i = 0; i < n.touched.size() && i < n.touched_again.size(); i++) {
    const Rec &a = n.touched[i], &b = n.touched_again[i];
    CHECKF(a.kind == b.kind && a.payload == b.payload, "%s %zu is another at %.3f s", a.kind == KILO_WALK_RECORD_PERCEPT ? "PERCEPT" : "TOUCH", i, (double)a.t_us / 1e6);
  }
}

// A pass of the loop held up in a play until two readings have come: both are compared and judged, in their order, and the
// watch run over the recording says the same of each.
void test_two_readings_in_a_pass() {
  Rig r;
  r.body.support = 0xF;
  r.start();
  r.key(0x02, 200);
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.run_ms(1500);
  r.key(0xA2, 0);  // A7: a planned move down
  for (int i = 0; i < 2000 && !r.mind.kilo().now.owner.playing(); i++) r.run_ms(4);
  r.run_ms(400);
  CHECK(r.mind.kilo().now.owner.playing());
  for (int i = 0; i < 12; i++) r.body.step();  // 48 ms with nobody listening
  CHECK(r.until_posture(KILO_POSTURE_REST));
  r.run_ms(200);
  auto run = std::make_unique<Replay>(ModelNumbers(), MindRig::kFreshPack);
  int together = 0, compared = 0, first = -1, last = -1;
  std::vector<uint16_t> heard;
  uint64_t said_us = 0;
  for (const Rec& x : r.records()) {
    run->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (x.kind == KILO_WALK_RECORD_RX && (uint8_t)x.payload[0] == KILO_MSG_TELEMETRY) 
      heard.push_back((uint16_t)((uint8_t)x.payload[2] | (uint8_t)x.payload[3] << 8));
    if (x.kind != KILO_WALK_RECORD_EXPECTED) continue;
    const auto e = fields<kilo_rec_expected_t>(x);
    CHECKF(run->watched() != nullptr && same(run->watched()->e, x.payload), "EXPECTED of tick %u", e.tick);
    together += compared != 0 && x.t_us == said_us;  // (its pass had another)
    said_us = x.t_us;
    compared++;
    if (first < 0) first = e.tick;
    last = e.tick;
  }
  int there = 0;
  for (uint16_t t : heard) there += t >= first && t <= last;
  CHECKF(together >= 1 && together <= 2 && compared == there, "%d with another, %d compared of %d", together, compared, there);
}

// While the board says its attitude is settling nothing is made of it: 50 degrees over he is in no posture and feels
// nothing. Then he is where he is.
void test_the_attitude_settles() {
  Rig r;
  r.body.roll = 50 * 16;
  r.body.flags |= KILO_TELEMETRY_FLAGS_SETTLING;
  r.start();
  r.run_ms(3000);
  const state::Sensed& s = r.mind.kilo().now.sensed;
  CHECK(!r.mind.kilo().now.reading.settled && s.is() == intent::State::Moving && !s.down() && !r.mind.percepts().tilted());
  CHECK(count_kind(r.records(), KILO_WALK_RECORD_PERCEPT) == 0);
  r.body.roll = 0;
  r.body.flags &= (uint16_t)~KILO_TELEMETRY_FLAGS_SETTLING;
  r.run_ms(2500);
  CHECK(r.mind.kilo().now.reading.settled && s.is() != intent::State::Moving && !s.down() && !r.mind.percepts().tilted());
  CHECK(count_kind(r.records(), KILO_WALK_RECORD_PERCEPT) == 0);
}

// A board that never says its attitude has settled, its accelerometer 20 degrees off it: until the most is over he is not
// ready (dark) and a key is refused; then the attitude is taken as it is, which is recorded and shown as a refusal, and
// he can be commanded and is watched. Down, he does not get up by himself, but does when asked.
void test_the_attitude_never_settles() {
  Rig r;
  r.body.tick = 5;
  r.body.flags |= KILO_TELEMETRY_FLAGS_SETTLING;
  r.body.accel_off_roll = 20;
  const auto run = [&](uint32_t ms) { r.run_ms(ms); };
  const auto press = [&](const char* grid) { r.press(grid); };
  const auto most_ms = (uint32_t)ModelNumbers().board_imu.settled_most_ticks * KILO_TICK_MS;
  const state::Kilo& he = r.mind.kilo();
  r.start(0);
  run(1500);
  press("B6");  // a posture, a trick, a walk: none starts, each is refused
  run(3500);
  CHECKF(r.signals(signals::Signal::Refused) == 1, "%u refused", r.signals(signals::Signal::Refused));
  press("A3");
  run(3800);
  press("C4");
  run(200);
  CHECK(!he.now.reading.settled && !r.mind.ready() && he.now.sensed.is() == intent::State::Moving);
  CHECK(r.recs().last("A3", KILO_KEY_OUTCOME_REFUSED) && r.recs().last("C4", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BOARD));
  CHECK(r.signals(signals::Signal::Refused) == 3 && r.body.streams == 0);
  run(most_ms - 8500);
  CHECK(he.now.reading.settled && r.mind.ready() && he.now.sensed.is() != intent::State::Moving);
  CHECKF(r.signals(signals::Signal::Refused) == 4, "%u refused", r.signals(signals::Signal::Refused));

  std::vector<kilo_rec_settled_t> said;
  auto replay = std::make_unique<Replay>(ModelNumbers(), MindRig::kFreshPack);
  std::vector<std::string> again;
  for (const Rec& x : r.records()) {
    replay->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (x.kind == KILO_WALK_RECORD_RX && replay->checked().settle != nullptr)
      again.push_back(std::string((const char*)&replay->checked().settle->record, sizeof(kilo_rec_settled_t)));
    if (x.kind != KILO_WALK_RECORD_SETTLED) continue;
    said.push_back(fields<kilo_rec_settled_t>(x));
    CHECKF(said.size() <= again.size() && again[said.size() - 1] == x.payload, "SETTLED %zu", said.size());
  }
  CHECKF(said.size() == 2 && again.size() == 2 && said[0].how == KILO_SETTLED_HOW_WAITS && said[1].how == KILO_SETTLED_HOW_TAKEN, "%zu, %zu", said.size(), again.size());
  CHECKF(said.back().waited_ms == most_ms && said.back().failed == said.back().compared && said.back().failed > 400 && std::abs(said.back().off_roll - 20 * 256) < 2 * 256,
         "%u ms, %u of %u, roll %d", said.back().waited_ms, said.back().failed, said.back().compared, said.back().off_roll);

  // a move by a key, held against the model at each reading, and stopped when he is not where it has him
  press("B6");
  run(6000);
  CHECKF(r.recs().last("B6", KILO_KEY_OUTCOME_DONE), "he stands as asked");
  press("A3");
  for (int i = 0; i < 1000 && !r.mind.player().playing(); i++) run(4);
  CHECK(r.mind.player().playing());
  run(400);
  const std::vector<Rec> before = r.records();
  CHECKF(count_kind(before, KILO_WALK_RECORD_EXPECTED) >= 10 && count_kind(before, KILO_WALK_RECORD_RESIDUAL) == count_kind(before, KILO_WALK_RECORD_EXPECTED),
         "%zu readings held against the model", (size_t)count_kind(before, KILO_WALK_RECORD_EXPECTED));
  r.body.roll = 35 * 16;
  run(1500);
  int stops = 0;
  for (const Rec& x : r.records()) stops += x.kind == KILO_WALK_RECORD_JUDGED && fields<kilo_rec_judged_t>(x).rule != KILO_WATCH_RULE_NONE;
  CHECKF(stops > 0, "%d verdicts to stop", stops);

  // on his side: left lying, for as long as nobody asks
  r.body.roll = -89 * 16;
  run(kSpec.loops.righting.boot_ms + 3 * kSpec.loops.righting.lie_ms);
  CHECK(he.now.sensed.down() && he.now.owner.started() && !he.now.owner.getting_up());
  press("B1");
  bool up = false;
  for (int i = 0; i < 1000 && !up; i++) run(4), up = he.now.owner.getting_up();
  CHECKF(up, "asked, he gets up");
}

// A mind that starts when the board's wait is over does not know how that ended: he can be commanded, and gets up by himself
// only once the accelerometer has said the same as long as the board asks.
void test_the_wait_nobody_saw() {
  for (const double off : {0.0, 20.0}) {
    Rig r;
    r.body.accel_off_roll = off;
    r.start(0);
    r.run_ms(200);
    CHECK(r.mind.kilo().now.reading.settled && r.settled() == std::vector<uint8_t>{KILO_SETTLED_HOW_UNSEEN});
    r.run_ms(800);
    const std::vector<uint8_t> want = off == 0 ? std::vector<uint8_t>{KILO_SETTLED_HOW_UNSEEN, KILO_SETTLED_HOW_PROVEN} : std::vector<uint8_t>{KILO_SETTLED_HOW_UNSEEN};
    CHECKF(r.settled() == want, "off %.0f: %zu records", off, r.settled().size());
    CHECK(r.mind.ready() && r.signals(signals::Signal::Refused) == 0);
    r.press("B6");
    CHECK(r.until_posture(KILO_POSTURE_STAND));
    r.run_ms(kSpec.loops.righting.boot_ms);
    r.press("B6");
    r.run_ms(100);
    r.body.roll = -89 * 16;  // on his side, a person having moved him
    bool up = false;
    for (int i = 0; i < (int)(3 * kSpec.loops.righting.lie_ms / 4) && !up; i++) r.pass(), up = r.mind.kilo().now.owner.getting_up();
    CHECKF(up == (off == 0), "off %.0f: by himself %d", off, up);
  }
}

// What came of a motion sensor that failed: the last SETTLED, that no play or walk began after it but the way down, and
// that nothing was held against an attitude that stands still.
void nothing_but_down(Rig& r, uint64_t from_us, size_t downs) {
  size_t down = 0, other = 0, walks = 0, expected = 0;
  for (const Rec& x : r.records()) {
    if (x.t_us <= from_us) continue;
    if (x.kind == KILO_WALK_RECORD_PLAY_BEGIN) (texts(x, sizeof(kilo_rec_play_begin_t))[0] == "be_resting" ? down : other)++;
    if (x.kind == KILO_WALK_RECORD_WALK_ASK) walks += (fields<kilo_rec_walk_ask_t>(x).flags & KILO_WALK_ASK_FLAGS_BEGINS) != 0;
    expected += x.kind == KILO_WALK_RECORD_EXPECTED;
  }
  CHECKF(down == downs && other == 0 && walks == 0 && expected == 0, "%zu down (%zu), %zu other plays, %zu walks, %zu held against the model", down, downs, other, walks, expected);
}
uint64_t failed_at(Rig& r) {
  uint64_t t = 0;
  for (const auto& x : all<kilo_rec_settled_t>(r.records(), KILO_WALK_RECORD_SETTLED))
    if (x.v.how == KILO_SETTLED_HOW_FAULT) t = x.t_us;
  CHECK(t != 0);
  return t;
}

// Dead from the start, and for good: never ready, whatever the time; every move key is refused, and why is recorded; he
// is limp and stays so.
void test_a_sensor_dead_from_the_start() {
  Rig r;
  r.body.tick = 5;
  r.body.mode = KILO_MODE_LIMP;
  r.body.imu_fault = true;
  r.start(0);
  r.run_ms(2 * (uint32_t)ModelNumbers().board_imu.settled_most_ticks * KILO_TICK_MS);
  CHECK(r.settled() == std::vector<uint8_t>{KILO_SETTLED_HOW_FAULT});
  CHECK(!r.mind.kilo().now.reading.settled && !r.mind.ready() && r.signals(signals::Signal::Refused) == 1);
  uint32_t refused = 1;
  for (const char* grid : {"B6", "A3", "A1", "C4", "B7", "A6", "A7", "C5", "A5"}) {
    r.press(grid);
    r.run_ms(8000);
    CHECKF(r.recs().last(grid, KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_NO_SENSOR), "%s", grid);
    CHECKF(r.signals(signals::Signal::Refused) == ++refused, "%s: %u refused", grid, r.signals(signals::Signal::Refused));
  }
  CHECK(r.body.streams == 0 && r.body.mode == KILO_MODE_LIMP);
  nothing_but_down(r, 0, 0);
}

// It dies in a trick: the ordinary stop, back to standing by the model's way, then he lies down as by A7; keys refused but
// A7.
void test_a_sensor_that_dies_in_a_trick() {
  Rig r;
  r.body.support = 0xF;
  r.start();
  r.press("B6");
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.run_ms(1500);
  r.press("B2");
  for (int i = 0; i < 2000 && !(r.mind.player().playing() && r.body.mode == KILO_MODE_STREAM); i++) r.pass();
  r.run_ms(600);
  CHECK(r.mind.kilo().now.owner.trick() && r.mind.kilo().now.owner.playing());
  r.body.imu_fault = true;
  r.run_ms(60);
  uint8_t from = 0, to = 0;
  CHECK((r.mind.player().stopping() || r.mind.player().landing(&from, &to)) && !r.mind.kilo().now.reading.settled);
  const uint64_t at = failed_at(r);
  CHECK(r.until_posture(KILO_POSTURE_REST, 10000));
  r.run_ms(1000);
  const std::vector<Rec> rs = r.records();
  const auto stops = all<kilo_rec_play_stop_t>(rs, KILO_WALK_RECORD_PLAY_STOP);
  CHECKF(stops.size() == 1 && stops[0].v.cause == KILO_STOP_CAUSE_NO_SENSOR && !stops[0].v.off_balance, "%zu stops", stops.size());
  CHECK(r.recs().accepted(KILO_REQUEST_ASKER_MIND, KILO_REQUEST_WHAT_POSTURE) == 1);
  const auto& plays = r.recs().plays;
  CHECK(plays.size() >= 2 && plays[plays.size() - 2].end == KILO_PLAY_END_STOPPED && plays.back().name == "be_resting" && plays.back().end == KILO_PLAY_END_DONE);
  nothing_but_down(r, at, 1);
  CHECK(r.signals(signals::Signal::Refused) == 1);
  r.press("A2");
  r.run_ms(8000);
  CHECK(r.recs().last("A2", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_NO_SENSOR) && r.signals(signals::Signal::Refused) == 2);
  r.press("A7");
  r.run_ms(1000);
  CHECK(r.recs().last("A7", KILO_KEY_OUTCOME_DONE));
}

// It dies in a walk: the quick stop, then he lies down.
void test_a_sensor_that_dies_in_a_walk() {
  Rig r;
  r.body.support = 0xF;
  r.start();
  r.press("B6");
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.run_ms(1500);
  r.press("C4");
  r.run_ms(3000);
  CHECK(r.mind.walker().active());
  r.body.imu_fault = true;
  r.run_ms(60);
  CHECK(r.mind.walker().solver().stopping());
  const uint64_t at = failed_at(r);
  CHECK(r.until_posture(KILO_POSTURE_REST, 15000));
  r.run_ms(1000);
  const auto ends = all<kilo_rec_walk_end_t>(r.records(), KILO_WALK_RECORD_WALK_END);
  CHECKF(ends.size() == 1 && ends[0].v.ok, "%zu walks ended", ends.size());
  size_t released = 0;
  for (const auto& a : r.recs().asks) released += a.r.what == KILO_REQUEST_WHAT_RELEASE && a.r.reason == KILO_KEY_REASON_NO_SENSOR;
  CHECKF(released == 1, "%zu released for it", released);
  nothing_but_down(r, at, 1);
}

// Standing, and nothing moves him (the alive layer's small moves may).
void stand(Rig& r) {
  r.body.support = 0xF;
  r.start();
  r.press("B6");
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  for (int i = 0; i < 1000 && r.mind.kilo().now.owner.mover() != KILO_ACTIVITY_IDLE; i++) r.pass();
  CHECKF(r.mind.kilo().now.owner.mover() == KILO_ACTIVITY_IDLE, "%s", state::Owner::words(r.mind.kilo().now.owner.mover()));
}
// What the mind asked for him to lie down: granted, and the reasons it was refused for.
struct AskedDown {
  int granted = 0;
  std::vector<uint8_t> refused;
  explicit AskedDown(const Records& recs) {
    for (const auto& a : recs.asks) {
      if (a.r.asker != KILO_REQUEST_ASKER_MIND || a.r.what != KILO_REQUEST_WHAT_POSTURE) continue;
      CHECK(a.r.posture == KILO_POSTURE_REST);
      if (a.r.accepted) granted++;
      else refused.push_back(a.r.reason);
    }
  }
};

// It dies while nothing moves him and he is up, in whatever posture: he lies down by himself, once, by the way A7 has.
struct Up {
  const char* name;
  void (*enter)(Rig& r);
};
const Up kUp[] = {
    {"standing", [](Rig&) {}},
    {"sitting", [](Rig& r) {
       CHECK(r.mind.requests().posture(request::Asker::Laptop, "sit", -1, "test").accepted);
       CHECK(r.until_posture(KILO_POSTURE_SIT));
       r.run_ms(1500);
     }},
    {"his head held to a side", [](Rig& r) {
       CHECK(r.mind.behaviour_body().look(30, -10));
       r.run_ms(600);
       CHECK(r.mind.link().goal(KILO_MSG_SET_HEAD) != nullptr);
     }},
    {"the random mode on", [](Rig& r) {
       r.press("A5");
       r.run_ms(3000);
       CHECK(r.mind.kilo().now.owner.random());
     }},
};
void test_a_sensor_that_dies_while_he_is_up(const Up& up) {
  Rig r;
  stand(r);
  up.enter(r);
  r.body.imu_fault = true;
  r.run_ms(60);
  const uint64_t at = failed_at(r);
  CHECKF(r.until_posture(KILO_POSTURE_REST, 15000), "%s: not laid down", up.name);
  r.run_ms(10000);
  const state::Kilo& he = r.mind.kilo();
  CHECKF(r.posture_goal() == KILO_POSTURE_REST && he.now.owner.mover() == KILO_ACTIVITY_IDLE && !he.now.owner.random(), "%s: lying, and nothing after it", up.name);
  const AskedDown asked(r.recs());
  CHECKF(asked.granted == 1 && asked.refused.empty(), "%s: asked %d times", up.name, asked.granted);
  CHECKF(r.recs().plays.back().name == "be_resting" && r.recs().plays.back().end == KILO_PLAY_END_DONE, "%s: %s", up.name, r.recs().plays.back().name.c_str());
  CHECKF(r.signals(signals::Signal::Refused) == 1 && r.signals(signals::Signal::GaveUp) == 0, "%s: %u signals", up.name, r.signals(signals::Signal::Refused));
  nothing_but_down(r, at, 1);
}

// Laid down by himself he lies in REST with his servos on, and the board starts its sensor again only once he is limp. Each
// way there: A7 and a few seconds, two minutes with nobody at him, maintenance. Until then his keys are refused; after it he
// is waited for, and they are taken again.
struct Back {
  const char* name;
  void (*ask)(Rig& r);
  uint32_t not_before_ms, by_ms;  // from the asking until he is limp
};
const Back kBack[] = {
    {"A7", [](Rig& r) { r.press("A7"); }, (uint32_t)kSpec.loops.sleep.limp_ms, (uint32_t)kSpec.loops.sleep.limp_ms + 1000},
    {"nobody at him", [](Rig&) {}, (uint32_t)kSpec.loops.sleep.idle_ms - 5000, (uint32_t)kSpec.loops.sleep.idle_ms + 1000},
    {"maintenance", [](Rig& r) {
       kilo_host_maintenance_status_t st = {};
       CHECK(r.mind.maintenance(1, &st) == nullptr);
     }, (uint32_t)kSpec.loops.sleep.limp_ms, (uint32_t)kSpec.loops.sleep.limp_ms + 1000},
};
void test_the_way_back_from_a_failed_sensor(const Back& way) {
  Rig r(true);
  stand(r);
  r.body.sensor_starts_ms = 500;
  r.body.imu_fault = true;
  r.run_ms(60);
  CHECKF(r.until_posture(KILO_POSTURE_REST, 15000), "%s: not laid down", way.name);
  r.body.support = 0;  // (the board balances through nothing in REST)
  r.run_ms(1000);
  const state::Kilo& he = r.mind.kilo();
  const auto limp = [&] { return r.body.mode == KILO_MODE_LIMP; };
  CHECKF(!limp() && r.body.imu_fault && he.now.owner.mover() == KILO_ACTIVITY_IDLE, "%s: at rest, his servos on, the sensor still failed", way.name);
  if (std::strcmp(way.name, "nobody at him") != 0) {  // (a key starts that wait again)
    r.press("B6");
    r.run_ms(8000);
    CHECKF(r.recs().last("B6", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_NO_SENSOR) && !limp(), "%s: B6 before it", way.name);
  }
  const uint64_t asked = r.body.clock.t;
  way.ask(r);
  while (!limp() && r.body.clock.t - asked < way.by_ms * 1000ull) r.pass();
  const uint32_t took = (uint32_t)((r.body.clock.t - asked) / 1000u);
  CHECKF(limp() && took >= way.not_before_ms, "%s: limp %d after %u ms", way.name, (int)limp(), took);
  CHECKF(r.body.imu_fault && r.posture_goal() == KILO_POSTURE_LIMP, "%s: made limp by the mind", way.name);
  // B6 before the sensor is back is refused, and he stays limp, or the board would try it no more
  const size_t keys = r.recs().keys.size();
  r.press("B6");
  r.run_ms(200);
  const Records recs = r.recs();
  CHECKF(recs.keys.size() > keys && recs.last("B6", KILO_KEY_OUTCOME_REFUSED, he.now.owner.maintenance() ? KILO_KEY_REASON_MAINTENANCE : KILO_KEY_REASON_NO_SENSOR),
         "%s: B6 while he is limp", way.name);
  CHECKF(limp() && r.body.imu_fault && r.posture_goal() == KILO_POSTURE_LIMP, "%s: and he stays limp", way.name);
  r.run_ms(2000);
  CHECKF(!r.body.imu_fault && he.now.reading.settled && !he.now.reading.failed(), "%s: the sensor started again", way.name);
  const std::vector<uint8_t> want = {KILO_SETTLED_HOW_UNSEEN, KILO_SETTLED_HOW_PROVEN, KILO_SETTLED_HOW_FAULT, KILO_SETTLED_HOW_WAITS, KILO_SETTLED_HOW_AGREED};
  CHECKF(r.settled() == want, "%s: %zu records", way.name, r.settled().size());
  kilo_host_maintenance_status_t st = {};
  if (he.now.owner.maintenance()) CHECK(r.mind.maintenance(0, &st) == nullptr);
  r.press("B6");
  CHECKF(r.until_posture(KILO_POSTURE_STAND, 15000), "%s: B6 after it", way.name);
}

// Lying already, his servos on or off: nothing is asked of him.
void test_a_sensor_that_dies_while_he_lies() {
  for (const bool limp : {false, true}) {
    Rig r;
    stand(r);
    r.press("A7");
    CHECK(r.until_posture(KILO_POSTURE_REST));
    r.run_ms(1000);
    if (limp) CHECK(r.mind.requests().posture(request::Asker::Laptop, "limp", -1, "test").accepted);
    r.run_ms(200);
    const uint32_t streams = r.body.streams;
    r.body.imu_fault = true;
    r.run_ms(8000);
    const AskedDown asked(r.recs());
    CHECKF(asked.granted == 0 && asked.refused.empty() && r.body.streams == streams, "limp %d: asked %d", (int)limp, asked.granted);
    CHECK(r.signals(signals::Signal::Refused) == 1);
    nothing_but_down(r, failed_at(r), 0);
  }
}

// In the calibration pose he stays, for a hand may be on his legs: refused once, with why; A7 lays him down from it.
void test_a_sensor_that_dies_in_the_calibration_pose() {
  Rig r;
  stand(r);
  r.press("C5");
  CHECK(r.until_posture(KILO_POSTURE_CALIB));
  r.run_ms(1000);
  const uint32_t streams = r.body.streams;
  r.body.imu_fault = true;
  r.run_ms(8000);
  const AskedDown held(r.recs());
  CHECK(held.granted == 0 && held.refused == std::vector<uint8_t>{KILO_KEY_REASON_HELD});
  CHECK(r.posture_goal() == KILO_POSTURE_CALIB && r.body.streams == streams);
  CHECK(r.signals(signals::Signal::Refused) == 1 && r.signals(signals::Signal::GaveUp) == 0);
  r.press("A7");
  CHECK(r.until_posture(KILO_POSTURE_REST, 15000));
  r.run_ms(3000);
  CHECK(r.recs().last("A7", KILO_KEY_OUTCOME_DONE) && AskedDown(r.recs()).granted == 0);
  nothing_but_down(r, failed_at(r), 1);
}

// Who holds him by a mode keeps him, recorded once with who; as they let go he is laid down.
void test_a_sensor_that_dies_while_he_is_held() {
  {
    Rig r;
    stand(r);
    r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
    const uint32_t streams = r.body.streams;
    r.body.imu_fault = true;
    r.run_ms(8000);
    const AskedDown held(r.recs());
    CHECK(held.granted == 0 && held.refused == std::vector<uint8_t>{KILO_KEY_REASON_LAPTOP} && r.body.streams == streams && r.posture_goal() == KILO_POSTURE_STAND);
    r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, false);
    CHECK(r.until_posture(KILO_POSTURE_REST, 10000));
    r.run_ms(3000);
    CHECK(AskedDown(r.recs()).granted == 1 && AskedDown(r.recs()).refused.size() == 1);
    nothing_but_down(r, failed_at(r), 1);
  }
  for (const char* key : {"B6", "A7"}) {
    Rig r;
    stand(r);
    r.press("C7");
    r.run_ms(200);
    CHECK(r.mind.kilo().now.owner.frozen());
    r.body.imu_fault = true;
    r.run_ms(8000);
    const AskedDown held(r.recs());
    CHECK(held.granted == 0 && held.refused == std::vector<uint8_t>{KILO_KEY_REASON_FROZEN} && r.mind.kilo().now.owner.frozen() && r.posture_goal() == KILO_POSTURE_STAND);
    r.press(key);
    CHECKF(r.until_posture(KILO_POSTURE_REST, 10000), "%s", key);
    r.run_ms(3000);
    const bool person = std::strcmp(key, "A7") == 0;  // (A7 asks it itself)
    CHECKF(AskedDown(r.recs()).granted == (person ? 0 : 1), "%s: %d", key, AskedDown(r.recs()).granted);
    CHECKF(person ? r.recs().last(key, KILO_KEY_OUTCOME_DONE) : r.recs().last(key, KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_NO_SENSOR), "%s", key);
    nothing_but_down(r, failed_at(r), 1);
  }
  {
    Rig r;
    stand(r);
    kilo_host_maintenance_status_t st = {};
    CHECK(r.mind.maintenance(1, &st) == nullptr);
    r.run_ms(40);
    r.body.imu_fault = true;
    CHECK(r.until_posture(KILO_POSTURE_REST, 10000));
    r.run_ms(3000);
    CHECK(AskedDown(r.recs()).granted == 0 && AskedDown(r.recs()).refused.empty());
  }
}

// It dies in a pose nothing leads out of: he is let go limp, which is told once.
void test_a_sensor_that_dies_where_no_way_leads_down() {
  Rig r;
  stand(r);
  CHECK(r.mind.requests().posture(request::Asker::Laptop, "zero", -1, "test").accepted);
  r.run_ms(1000);
  r.body.imu_fault = true;
  r.run_ms(8000);
  CHECK(r.body.mode == KILO_MODE_LIMP && r.posture_goal() == KILO_POSTURE_LIMP);
  CHECK(r.signals(signals::Signal::GaveUp) == 1 && r.signals(signals::Signal::Refused) == 1);
  CHECK(AskedDown(r.recs()).granted == 1);
  nothing_but_down(r, failed_at(r), 0);
}

// It dies in the get-up: that gives up as one that failed, and he is left limp, which is told.
void test_a_sensor_that_dies_in_the_get_up() {
  Rig r;
  r.start();
  r.press("B6");
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.run_ms(1500);
  r.body.posture_model = false;
  r.body.roll = -89 * 16;
  r.run_ms(kSpec.loops.righting.lie_ms + 1000);
  r.press("B1");
  for (int i = 0; i < 2000 && !(r.mind.kilo().now.owner.getting_up() && r.mind.player().playing()); i++) r.pass();
  r.run_ms(200);
  CHECK(r.mind.kilo().now.owner.getting_up());
  r.body.imu_fault = true;
  r.run_ms(200);
  CHECK(!r.mind.kilo().now.owner.getting_up() && r.body.mode == KILO_MODE_LIMP);
  CHECK(r.signals(signals::Signal::GaveUp) == 1);
  const uint64_t at = failed_at(r);
  r.press("B1");
  r.run_ms(8000);
  CHECK(r.recs().last("B1", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_NO_SENSOR));
  nothing_but_down(r, at, 0);
}

// The loop stands still: past what the board waits it is recorded with its length; a shorter one is not.
void test_a_silence_of_the_mind() {
  Rig r;
  r.start();
  r.run_ms(3000);
  const uint32_t wait = (uint32_t)kSpec.params.wd_stop_ms;
  r.body.clock.advance_ms(wait - 150);
  r.run_ms(1000);
  CHECK(count_kind(r.records(), KILO_WALK_RECORD_SILENCE) == 0);
  r.body.clock.advance_ms(3 * wait);
  r.run_ms(1000);
  const auto said = all<kilo_rec_silence_t>(r.records(), KILO_WALK_RECORD_SILENCE);
  CHECKF(said.size() == 1 && said[0].v.why == KILO_SILENCE_WHY_PASS && said[0].v.ms >= 3 * wait && said[0].v.ms < 4 * wait, "%zu said", said.size());
}

// The board's word that he went over as it lays him down on a low pack: he is down at once, not once he lies still, stays so
// while he comes to rest, and nothing is started into it: no key, nothing by himself.
void test_what_the_board_says_of_him_down() {
  Rig r;
  r.start();
  r.run_ms(1500);
  const state::Sensed& s = r.mind.kilo().now.sensed;
  CHECK(!s.board_says.down && !s.down());
  r.body.roll = 90 * 16;
  r.body.mode = KILO_MODE_LOW_BATT;
  r.body.flags |= KILO_TELEMETRY_FLAGS_DOWN;
  r.run_ms(100);
  CHECK(s.board_says.would && s.board_says.lies == intent::State::OnLeftSide && s.down() && s.down_words() != nullptr);
  CHECK(state::posture_now(r.mind.kilo().now).down == 1);
  request::Requests& req = r.mind.requests();
  for (int what = 0; what < 2; what++) {
    const request::Answer a = what == 0 ? req.ask(request::Request::walking(request::Asker::Key, engine::WalkGoal()))
                                        : req.posture(request::Asker::Key, "stand", -1, "test");
    CHECKF(!a.accepted && a.reason == (what == 0 ? KILO_KEY_REASON_BOARD : KILO_KEY_REASON_FALLEN), "%d: %d %u", what, a.accepted, a.reason);
  }
  r.run_ms(3 * kSpec.loops.righting.lie_ms);
  CHECK(s.down() && !r.mind.kilo().now.owner.getting_up());
  CHECK(!req.get_up(request::Asker::Key, "test").accepted && req.last().reason == KILO_KEY_REASON_BOARD);
  r.body.mode = KILO_MODE_STREAM;  // a roll is past those angles by design
  r.run_ms(100);
  CHECK(s.board_says.down && !s.board_says.would);
  auto run = std::make_unique<Replay>(ModelNumbers(), MindRig::kFreshPack);
  std::vector<kilo_rec_board_down_t> said;
  for (const Rec& x : r.records()) {
    run->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (x.kind != KILO_WALK_RECORD_BOARD_DOWN) continue;
    said.push_back(fields<kilo_rec_board_down_t>(x));
    CHECKF(same(state::board_down_record(run->reading(), run->sensed()), x.payload), "BOARD_DOWN of tick %u", said.back().tick);
  }
  CHECKF(said.size() >= 2 && !said[0].says && said[1].would && said[1].down, "%zu records", said.size());
}

}  // namespace

int main() {
  test_still_and_range();
  test_the_attitude_settles();
  test_the_attitude_never_settles();
  test_the_wait_nobody_saw();
  test_a_sensor_dead_from_the_start();
  test_a_sensor_that_dies_in_a_trick();
  test_a_sensor_that_dies_in_a_walk();
  for (const Up& up : kUp) test_a_sensor_that_dies_while_he_is_up(up);
  for (const Back& way : kBack) test_the_way_back_from_a_failed_sensor(way);
  test_a_sensor_that_dies_while_he_lies();
  test_a_sensor_that_dies_in_the_calibration_pose();
  test_a_sensor_that_dies_while_he_is_held();
  test_a_sensor_that_dies_where_no_way_leads_down();
  test_a_sensor_that_dies_in_the_get_up();
  test_a_silence_of_the_mind();
  test_what_the_board_says_of_him_down();
  test_two_readings_in_a_pass();
  return report("senses");
}
