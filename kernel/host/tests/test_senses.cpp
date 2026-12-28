// What he senses and what he makes of it, as recorded: how still he is (STILL) and how far off what is ahead of him
// is (RANGE), whole: at every reading the last record says what the stage has, and the stage run over the recording
// (core/replay.h) says the same; and the loop of touch run over it (perception/touch.h, percepts.h) makes the records he
// made: what he expected, the seconds' largest residuals, each percept, his own moves being in the recording.
#include <cstring>
#include <memory>
#include <vector>
#include "core/replay.h"
#include "tests/check.h"
#include "tests/mind_rig.h"

using namespace kilo;

namespace {

struct Rig : MindRig {
  Rig() : MindRig(config()) { body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH; }
  static MindConfig config() {
    MindConfig c = remote_cfg();
    c.battery_moves = kFreshPack;
    return c;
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

// The board's word that he is down on a low pack is recorded with what would follow from it, and nothing follows.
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
  CHECK(s.board_says.would && s.board_says.lies == intent::State::OnLeftSide && !s.down());  // (the attitude alone, once he is still)
  r.run_ms(1500);
  CHECK(s.down());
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
  CHECKF(said.size() >= 3 && !said[0].says && said[1].would && !said[1].down && said[2].down, "%zu records", said.size());
}

}  // namespace

int main() {
  test_still_and_range();
  test_the_attitude_settles();
  test_what_the_board_says_of_him_down();
  test_two_readings_in_a_pass();
  return report("senses");
}
