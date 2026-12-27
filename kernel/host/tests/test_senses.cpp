// What he senses and what he makes of it, as recorded: how still he is (STILL) and how far off what is ahead of him
// is (RANGE), whole: at every reading the last record says what the stage has, and the stage run over the recording
// (core/replay.h) says the same; the detectors run over it feel what the mind's felt, for the recording says when the
// floor is under his nose.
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
};

// The recording through the stages, reading by reading.
Seen replayed(const std::vector<Rec>& rs) {
  auto run = std::make_unique<Replay>(ModelNumbers(), MindRig::kFreshPack);
  Seen n;
  kilo_rec_still_t still = {};
  kilo_rec_range_t range = {};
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
    if (const perception::PerceptEvents* f = run->felt())
      for (int i = 0; i < f->n; i++) n.near += f->e[i].kind == perception::Percept::Near;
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
}

}  // namespace

int main() {
  test_still_and_range();
  return report("senses");
}
