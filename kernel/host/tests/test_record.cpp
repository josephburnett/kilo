// The flight recorder: the block store (seal, CRC, ring overwrite, time
// lookup), the recorder in the Mind on a scripted body (everything from
// boot, a walk run, a trick run and what stopped it, a refused trick, the
// session metrics), what the RAM log keeps of a 15-minute play session
// (and why the old 64-line ring lost it), and the card saver on a fake card
// with a simulated second core for its saves (fake_card.h SimCardCore): saves
// during walks and tricks with the loop never waiting and the board's
// look-ahead untouched, writes of a block at most, a slow write, a power cut at any pass, a
// card that falls behind, the card taken by an update, the next boot's scan,
// the cap, the bench, reading back, deleting.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "core/replay.h"
#include "flash/crc32.h"
#include "mind.h"
#include "power/battery.h"
#include "proto/kilo_names.h"
#include "record/flight.h"
#include "record/recorder.h"
#include "record/saver.h"
#include "tests/records.h"
#include "tests/check.h"
#include "tests/fake_card.h"
#include "tests/mind_rig.h"
#include "tests/moves.h"

using namespace kilo;
using record::FlightStore;

namespace {

// ---- the block store --------------------------------------------------------------------

void test_flight_store() {
  std::vector<uint8_t> mem(4 * record::kBlockBytes + 100);
  FlightStore f;
  f.attach(mem.data(), (uint32_t)mem.size());
  CHECK(f.ready() && f.empty() && f.capacity() == 4 * record::kBlockBytes);
  uint8_t p[200];
  for (int i = 0; i < 200; i++) p[i] = (uint8_t)i;
  uint64_t t = 5000000;
  // 300 records of 206 B: about 3.8 blocks
  for (int i = 0; i < 300; i++, t += 20000) CHECK(f.append(KILO_WALK_RECORD_RX, t, p, sizeof p));
  CHECK(f.blocks() == 4 && f.first_seq() == 0 && f.open() && f.dropped_blocks() == 0 && f.records() == 300);
  for (uint32_t s = 0; s < 3; s++) {
    std::vector<Block> bs;
    CHECK(f.sealed(s) && parse_blocks(f.block(s), f.used(s), &bs) && bs[0].h.crc32 != 0 && bs[0].h.seq == s);
  }
  CHECK(!f.sealed(3));
  // more: the oldest blocks go whole
  for (int i = 0; i < 300; i++, t += 20000) f.append(KILO_WALK_RECORD_TX, t, p, 50, p, 50);
  CHECK(f.blocks() == 4 && f.first_seq() > 0 && f.dropped_blocks() == f.first_seq() && !f.has(0) &&
        f.block(0) == nullptr);
  // the time lookup
  uint32_t mid = f.first_seq() + 1;
  CHECK(f.seq_at(f.t0(mid)) == mid && f.seq_at(f.t0(mid) + 1) == mid && f.seq_at(f.t0(mid) - 1) == mid - 1);
  CHECK(f.seq_at(0) == f.first_seq() && f.seq_at(UINT64_MAX) == f.last_seq());
  // a long silence opens a new block (t_us is 32 bits)
  uint32_t before = f.last_seq();
  f.append(KILO_WALK_RECORD_MARK, t + FlightStore::kMaxSpanUs + 1000, "late", 4);
  CHECK(f.last_seq() == before + 1 && f.t0(f.last_seq()) == t + FlightStore::kMaxSpanUs + 1000);
  // heartbeats: counted in the open block
  f.count_skipped(t + FlightStore::kMaxSpanUs + 2000);
  kilo_record_block_header_t h;
  std::memcpy(&h, f.block(f.last_seq()), sizeof h);
  CHECK(h.skipped == 1 && f.skipped() == 1);
  // the boot's number, stamped into the blocks in RAM (the CRC does not cover it)
  f.set_boot(7);
  for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) {
    std::memcpy(&h, f.block(s), sizeof h);
    CHECK(h.boot == 7);
  }
  std::vector<Block> bs;
  CHECK(parse_blocks(f.block(f.first_seq()), f.used(f.first_seq()), &bs));
  // too long a record, too small a store
  CHECK(!f.append(KILO_WALK_RECORD_MARK, t, p, 200, p, 100));
  FlightStore tiny;
  tiny.attach(mem.data(), record::kBlockBytes);
  CHECK(!tiny.ready() && !tiny.append(KILO_WALK_RECORD_RX, 0, p, 1));
}

// ---- the recorder in the Mind -----------------------------------------------------------

struct Rig : MindRig {
  explicit Rig(const MindConfig& cfg, uint32_t store = 4u << 20) : MindRig(cfg) {
    attach_history();
    attach_recorder(store);
  }
  // A CARD record says this (enum card_event, card_why).
  bool card_said(uint8_t event, uint8_t why) {
    for (const auto& c : all<kilo_rec_card_t>(records(), KILO_WALK_RECORD_CARD))
      if (c.v.event == event && c.v.why == why) return true;
    return false;
  }
  // The recording's blocks as the card would hold them, to $KILO_RECORD_OUT/<name>.blocks when that is set:
  // tools/tests/test_logs_events.py reads them with the laptop's reader (kernel/host/test.sh sets it).
  void dump(const char* name) {
    const char* dir = std::getenv("KILO_RECORD_OUT");
    const FlightStore& f = mind.recorder().flight();
    if (dir == nullptr || f.empty()) return;
    std::string path = std::string(dir) + "/" + name + ".blocks";
    FILE* out = std::fopen(path.c_str(), "wb");
    CHECKF(out != nullptr, "cannot write %s", path.c_str());
    if (out == nullptr) return;
    for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) std::fwrite(f.block(s), 1, f.used(s), out);
    std::fclose(out);
  }
};

void test_records_from_boot() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.start();
  r.run_ms(2000);
  std::vector<Rec> rs = r.records();
  size_t tel = count_kind(rs, KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  CHECKF(tel >= 95 && tel <= 106, "%zu TELEMETRY in 2.1 s idle", tel);
  CHECK(count_kind(rs, KILO_WALK_RECORD_TX, KILO_MSG_HEARTBEAT) == 0 && r.mind.recorder().flight().skipped() > 5);
  CHECK(count_kind(rs, KILO_WALK_RECORD_TX, KILO_MSG_HELLO_REQ) == 1 && count_kind(rs, KILO_WALK_RECORD_RX, KILO_MSG_HELLO) == 1);
  // each line of the log, its level before it
  std::vector<std::string> logged;
  for (const Rec& x : rs)
    if (x.kind == KILO_WALK_RECORD_LOG) logged.push_back(x.payload.substr(1));
  CHECKF(!logged.empty() && logged == r.log.lines, "%zu LOG records, %zu lines", logged.size(), r.log.lines.size());
  CHECK(r.mind.recorder().runs_total() == 0);
  // a key no remote action takes: in the stream (EVENT)
  r.body.event(KILO_EVENT_IR_KEY, 0x45);
  r.run_ms(20);
  rs = r.records();
  CHECK(count_kind(rs, KILO_WALK_RECORD_RX, KILO_MSG_EVENT) >= 1);
  // ... and its typed record: IGNORED
  const Rec* k = typed(rs, KILO_WALK_RECORD_KEY);
  CHECK(k != nullptr && fields<kilo_rec_key_t>(*k).arg == 0x45 && fields<kilo_rec_key_t>(*k).outcome == KILO_KEY_OUTCOME_IGNORED &&
        texts(*k, sizeof(kilo_rec_key_t)).at(0) == "?");
}

// Kilo's battery (power/battery.h Battery) is recorded when it changes, not with every reading: a PACK_STATE
// record with the pack at rest and the level, which the laptop reads
// (kilo.logs.battery.Pack). A sag under a load is no change.
// In maintenance nothing happens: the board's streams are kept once in [loops.record] quiet_every_s and counted
// otherwise, from quiet_after_s after the last thing that changed. A key is a change: it and the seconds after it are
// kept in full. Out of maintenance every frame is kept again at once.
void test_less_is_kept_while_nothing_happens() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg, 16u << 20);
  const auto& n = kSpec.loops.record;
  r.start();
  r.run_ms(3000);
  // how many of a kind were kept in a stretch (the recording's own times)
  const auto kept = [&r](uint8_t msg, uint64_t from_us, uint64_t to_us) {
    int k = 0;
    for (const Rec& x : r.records()) k += x.kind == KILO_WALK_RECORD_RX && x.t_us >= from_us && x.t_us < to_us && !x.payload.empty() && (uint8_t)x.payload[0] == msg;
    return k;
  };
  const uint64_t s = 1000000;
  // (the recording's own clock: the time of its last record)
  const auto now = [&r] { return r.records().back().t_us; };
  uint64_t t = now();
  const int awake = kept(KILO_MSG_TELEMETRY, t - 2 * s, t);  // every one: two seconds' worth
  CHECKF(awake >= 45, "%d TELEMETRY kept in 2 s awake", awake);
  kilo_host_maintenance_status_t m = {};
  CHECK(r.mind.maintenance(1, &m) == nullptr);
  // the change itself, and quiet_after_s after it: in full
  r.run_ms((uint32_t)(n.quiet_after_s * 1000) - 1000);
  t = now();
  CHECKF(kept(KILO_MSG_TELEMETRY, t - 2 * s, t) >= awake - 5, "%d TELEMETRY kept in 2 s just after maintenance began", kept(KILO_MSG_TELEMETRY, t - 2 * s, t));
  // ... then, quiet_after_s after the last thing that changed as he went into it (his servos off, the board's mode),
  // once in quiet_every_s
  r.run_ms((uint32_t)(n.quiet_after_s * 1000) + 3000);
  const uint32_t skipped = r.mind.recorder().flight().skipped();
  r.run_ms(20000);
  t = now();
  const int quiet = kept(KILO_MSG_TELEMETRY, t - 20 * s, t);
  const double due = 20 / n.quiet_every_s;
  CHECKF(quiet >= due - 2 && quiet <= due + 2, "%d TELEMETRY kept in 20 s of maintenance (one in %.1f s: %.0f)", quiet, n.quiet_every_s, due);
  CHECKF(r.mind.recorder().flight().skipped() - skipped >= (uint32_t)(20 * (awake / 2) - due - 60), "%u frames counted and not kept", (unsigned)(r.mind.recorder().flight().skipped() - skipped));
  // what the loop itself makes goes on as it did: he is still judged at every reading
  CHECK(r.mind.kilo().now.owner.maintenance());
  // a key: kept, and what follows it in full
  const size_t events = count_kind(r.records(), KILO_WALK_RECORD_RX, KILO_MSG_EVENT);
  r.key(0x02);
  r.run_ms(2000);
  t = now();
  CHECKF(count_kind(r.records(), KILO_WALK_RECORD_RX, KILO_MSG_EVENT) > events && kept(KILO_MSG_TELEMETRY, t - 2 * s, t) >= awake - 5,
         "after a key: %zu events more, %d TELEMETRY kept in 2 s", count_kind(r.records(), KILO_WALK_RECORD_RX, KILO_MSG_EVENT) - events, kept(KILO_MSG_TELEMETRY, t - 2 * s, t));
  // out of maintenance: every frame at once, however quiet it was just before
  r.run_ms((uint32_t)(n.quiet_after_s * 1000) + 3000);
  t = now();
  const int before = kept(KILO_MSG_TELEMETRY, t - 2 * s, t);
  CHECK(r.mind.maintenance(0, &m) == nullptr);
  r.run_ms(2000);
  t = now();
  CHECKF(before <= 2 / n.quiet_every_s + 2 && kept(KILO_MSG_TELEMETRY, t - 2 * s, t) >= awake - 5, "%d TELEMETRY in the 2 s before maintenance ended, %d in the 2 s after", before,
         kept(KILO_MSG_TELEMETRY, t - 2 * s, t));
}

void test_battery_records() {
  MindConfig cfg;
  Rig r(cfg);
  r.start();
  r.run_ms(2000);
  std::vector<Rec> rs = r.records();
  size_t n = count_kind(rs, KILO_WALK_RECORD_PACK_STATE);
  CHECKF(n >= 1 && n <= 4, "%zu PACK_STATE records in 2 s", n);
  const Rec* last = nullptr;
  for (const Rec* b = typed(rs, KILO_WALK_RECORD_PACK_STATE); b != nullptr;
       b = typed(rs, KILO_WALK_RECORD_PACK_STATE, (size_t)(b - rs.data()) + 1))
    last = b;
  CHECK(last != nullptr && last->payload.size() == sizeof(kilo_rec_pack_state_t));
  kilo_rec_pack_state_t nb = fields<kilo_rec_pack_state_t>(*last);
  CHECK(nb.level == KILO_PACK_LEVEL_OK && nb.tired == 0 && nb.rested_mv == 8000);
  // a sag for a second: the reading follows it, nothing recorded
  r.body.batt_mv = 7000;
  r.run_ms(1000);
  CHECK(count_kind(r.records(), KILO_WALK_RECORD_PACK_STATE) == n && r.mind.kilo().now.battery.reading_mv() == 7000);
  // USB power: a change, recorded
  r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
  r.run_ms(200);
  rs = r.records();
  CHECK(count_kind(rs, KILO_WALK_RECORD_PACK_STATE) == n + 1);
  last = nullptr;
  for (const Rec* b = typed(rs, KILO_WALK_RECORD_PACK_STATE); b != nullptr;
       b = typed(rs, KILO_WALK_RECORD_PACK_STATE, (size_t)(b - rs.data()) + 1))
    last = b;
  CHECK(last != nullptr && fields<kilo_rec_pack_state_t>(*last).level == KILO_PACK_LEVEL_USB &&
        fields<kilo_rec_pack_state_t>(*last).rested_mv == 0);
}

// The behaviour's choices are typed records (CHOICE); Kilo's posture (POSTURE) is recorded on
// each change of what was asked or what he is, one per change of the estimate's state, and who
// has the body (ACTIVITY) on each change: the behaviour runner from its start.
void test_choice_and_state_records() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.seed = 3;
  Rig r(cfg);
  r.start();
  r.key(0xE0, 4100);  // A5
  const uint32_t ticks = r.mind.runner().ticks(), want = 4100 / 100;
  CHECKF(ticks + 1 >= want && ticks <= want + 1, "%u ticks of the behaviour in 4.1 s: not 10 a second", (unsigned)ticks);
  std::vector<Rec> rs = r.records();
  size_t choices = 0, states = 0, activities = 0;
  bool idle = false, behaviour = false;
  int last_state = -1;
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_CHOICE) {
      choices++;
      std::vector<std::string> t = texts(x, sizeof(kilo_rec_choice_t));
      idle = idle || (t.size() == 2 && t[0] == "idle" && t[1] == "free");
    }
    CHECK(x.kind != KILO_WALK_RECORD_STATE);  // POSTURE in its place
    if (x.kind == KILO_WALK_RECORD_POSTURE) {
      kilo_now_posture_t p = fields<kilo_now_posture_t>(x);
      if (last_state < 0 ? p.state != p.before : p.state != last_state) states++;
      last_state = p.state;
      CHECK(p.down == 0 && p.reflex == 0);
    }
    if (x.kind == KILO_WALK_RECORD_ACTIVITY) {
      activities++;
      kilo_now_activity_t a = fields<kilo_now_activity_t>(x);
      behaviour = behaviour || (a.flags & KILO_ACTIVITY_FLAGS_BEHAVIOUR) != 0;
      // the holder is the first flag set (enum activity: flag bit n is activity n + 1)
      int first = 0;
      for (int b = 0; b < 16 && first == 0; b++)
        if (a.flags & (1u << b)) first = b + 1;
      CHECK(a.holder == first);
    }
  }
  CHECKF(choices >= 1 && idle, "%zu CHOICE", choices);
  const uint32_t changes = r.mind.estimator().changes();
  CHECKF(states >= 1 && states == changes, "%zu POSTURE state changes, the estimate changed %u times", states, (unsigned)changes);
  CHECKF(activities >= 1 && behaviour, "%zu ACTIVITY", activities);
  r.dump("behaviour");
}

// The stages of the control loop are functions of what is recorded: the recording's own readings and priors, run
// through the same code (core/replay.h), give every state and battery he recorded; with other numbers, others.
// Their timing is a record a second for each.
void test_the_recording_replays() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.start();
  r.run_ms(1000);
  r.body.dist_mm = 90;
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stand
  r.run_ms(5000);
  r.body.batt_mv = 6900;
  r.run_ms(25000);
  r.body.roll = 95 * 16;  // on his left side, the reflex holding him, then not
  r.body.mode = KILO_MODE_FALLEN;
  r.run_ms(1500);
  r.body.mode = KILO_MODE_IDLE;
  r.run_ms(500);
  ModelNumbers other;
  other.loops.posture.side_deg = 100;  // (no lying on a side then)
  other.loops.battery.rested_window_s = 5;
  Replay same(ModelNumbers(), cfg.battery_moves), changed(other, cfg.battery_moves);
  uint32_t postures = 0, batteries = 0, unlike = 0, sides = 0, other_sides = 0, times[streams::kStages] = {}, runs[streams::kStages] = {};
  const std::vector<Rec> rs = r.records();
  for (const Rec& x : rs) {
    const uint8_t* p = (const uint8_t*)x.payload.data();
    same.feed(x.kind, x.t_us, p, (uint32_t)x.payload.size());
    changed.feed(x.kind, x.t_us, p, (uint32_t)x.payload.size());
    other_sides += changed.sensed().is() == intent::State::OnLeftSide;
    unlike += power::differs(power::record(same.battery().now()), power::record(changed.battery().now()));
    if (x.kind == KILO_WALK_RECORD_POSTURE) {
      const kilo_now_posture_t rec = fields<kilo_now_posture_t>(x);
      const state::Sensed& s = same.sensed();
      postures++;
      sides += rec.state == KILO_ESTIMATE_STATE_ON_LEFT_SIDE;
      CHECKF(rec.state == (uint8_t)s.is() && rec.down == (s.down() ? 1 : 0) && rec.reflex == (s.reflex ? 1 : 0) &&
                 rec.resting == (uint8_t)s.estimator.resting() && rec.confidence == s.turn.confidence,
             "at %.3f s: recorded %u, replayed %u", (double)x.t_us / 1e6, rec.state, (unsigned)s.is());
    } else if (x.kind == KILO_WALK_RECORD_PACK_STATE) {
      const kilo_rec_pack_state_t rec = fields<kilo_rec_pack_state_t>(x);
      batteries++;
      CHECKF(!power::differs(rec, power::record(same.battery().now())), "at %.3f s: %u mV at rest, replayed %u", (double)x.t_us / 1e6,
             rec.rested_mv, same.battery().now().rested_mv);
    } else if (x.kind == KILO_WALK_RECORD_TIMES) {
      const kilo_rec_times_t t = fields<kilo_rec_times_t>(x);
      times[t.stage]++;
      runs[t.stage] += t.runs;
    }
  }
  CHECKF(postures > 4 && batteries >= 2 && sides > 0 && other_sides == 0 && unlike > 0, "%u postures, %u on a side, %u batteries, %u unlike",
         postures, sides, batteries, unlike);
  const uint32_t readings = (uint32_t)count_kind(rs, KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  for (uint8_t id : {KILO_STAGE_STATE_ESTIMATE, KILO_STAGE_BATTERY_NOW})
    CHECKF(times[id] >= 30 && times[id] <= 35 && runs[id] + 60 > readings && runs[id] <= readings + 5,
           "%s: %u TIMES, %u runs of %u readings", kilo_stage_name(id), times[id], runs[id], readings);
}

// What the laptop makes of the recording is what the watch made on Kilo: the stages over the recorded paths, readings
// and clocks (kernel/host/core/replay.h) give every EXPECTED, RESIDUAL and JUDGED byte for byte. How many readings.
size_t same_watch_again(const std::vector<Rec>& rs) {
  auto run = std::make_unique<Replay>();
  Replay& again = *run;
  size_t n = 0;
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_START) continue;  // (a block may begin between an EXPECTED and its RESIDUAL)
    if (x.kind == KILO_WALK_RECORD_RESIDUAL || x.kind == KILO_WALK_RECORD_JUDGED) {
      const Replay::Watched* w = again.watched();
      CHECK(w != nullptr);
      if (w == nullptr) continue;
      CHECK(x.kind == KILO_WALK_RECORD_RESIDUAL
                ? x.payload.size() == sizeof w->r && std::memcmp(x.payload.data(), &w->r, sizeof w->r) == 0
                : x.payload.size() == sizeof w->j && std::memcmp(x.payload.data(), &w->j, sizeof w->j) == 0);
      continue;
    }
    again.feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (x.kind != KILO_WALK_RECORD_EXPECTED) continue;
    const kilo_rec_expected_t e = fields<kilo_rec_expected_t>(x);
    const Replay::Watched* w = again.watched();
    CHECKF(w != nullptr && std::memcmp(&w->e, &e, sizeof e) == 0, "move %u at %u ms", (unsigned)e.move, (unsigned)e.at_ms);
    n += w != nullptr;
  }
  return n;
}

// So is a walk's plan and its loops: every PLAN, SWAY, LEAN, HEADING and GYRO_OFFSET made again from what was asked and
// what he read. How many of each.
struct WalkAgain {
  size_t plan = 0, lean = 0, heading = 0, offset = 0;
};
WalkAgain same_walk_again(const std::vector<Rec>& rs) {
  auto run = std::make_unique<Replay>();
  WalkAgain n;
  std::string sway;
  auto same = [](const auto& a, const std::string& p) { return p.size() == sizeof a && std::memcmp(p.data(), &a, sizeof a) == 0; };
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_SWAY) sway = x.payload;
    run->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    const Replay::Walked& w = run->walked();
    if (x.kind == KILO_WALK_RECORD_PLAN) {
      const uint32_t tick = fields<kilo_walk_plan_t>(x).tick;
      CHECKF(w.tick && same(w.p, x.payload), "the plan of tick %u: roll %d again %d", tick, fields<kilo_walk_plan_t>(x).roll, w.p.roll);
      CHECKF(w.tick && same(w.s, sway), "the sway of tick %u", tick);
      n.plan += w.tick;
    } else if (x.kind == KILO_WALK_RECORD_LEAN) {
      CHECKF(w.lean && same(w.l, x.payload), "the lean at %.3f s", (double)x.t_us / 1e6);
      n.lean += w.lean;
    } else if (x.kind == KILO_WALK_RECORD_HEADING) {
      const kilo_rec_heading_t h = fields<kilo_rec_heading_t>(x);
      CHECKF(w.heading && same(w.h, x.payload), "the heading of tick %u: trim %d again %d", h.tick, (int)h.trim, (int)w.h.trim);
      n.heading += w.heading;
    } else if (x.kind == KILO_WALK_RECORD_GYRO_OFFSET) {
      CHECKF(w.offset && same(w.o, x.payload), "the gyro's offset at %.3f s", (double)x.t_us / 1e6);
      n.offset += w.offset;
    }
  }
  return n;
}

// The same recording with one number of the model another: how many of its plans (with their sway) and headings come out otherwise. This is
// how a number is measured, so each of them has to reach the walk's code (kilo.logs stages --set).
template <class Change>
size_t walk_moved_by(const std::vector<Rec>& rs, Change change) {
  auto numbers = std::make_unique<ModelNumbers>();
  change(*numbers);
  auto run = std::make_unique<Replay>(*numbers);
  size_t moved = 0;
  std::string sway;
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_SWAY) sway = x.payload;
    run->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    const Replay::Walked& w = run->walked();
    if (x.kind == KILO_WALK_RECORD_PLAN) moved += w.tick && (std::memcmp(x.payload.data(), &w.p, sizeof w.p) != 0 || std::memcmp(sway.data(), &w.s, sizeof w.s) != 0);
    if (x.kind == KILO_WALK_RECORD_HEADING) moved += w.heading && std::memcmp(x.payload.data(), &w.h, sizeof w.h) != 0;
  }
  return moved;
}

void test_walk_run() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.mind_build = 0x12345678;
  Rig r(cfg);
  r.start();
  r.body.pitch = 3 * 16;
  r.run_ms(2000);
  r.body.event(KILO_EVENT_IR_KEY, 0x68);  // A4: trot
  r.run_ms(40);
  record::Recorder& rec = r.mind.recorder();
  CHECK(r.mind.walker().active() && rec.in_run() && rec.recording());
  r.run_ms(3000);
  r.body.event(KILO_EVENT_IR_KEY, 0x62);  // B7: faster
  r.run_ms(1500);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: the planned stop, then stand
  for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
  CHECK(!r.mind.walker().active() && !rec.in_run() && rec.recording());  // the post-roll
  r.run_ms((uint32_t)(record::Recorder::kPostRollUs / 1000) + 100);
  CHECK(!rec.recording() && rec.runs_kept() == 1);
  const record::Run* run = rec.find(1);
  CHECK(run != nullptr && run->kind == KILO_RUN_KIND_WALK && (run->flags & KILO_WALK_FLAGS_STREAMED) &&
        (run->flags & KILO_WALK_FLAGS_ENDED_OK) && !(run->flags & KILO_WALK_FLAGS_RECORDING));
  std::string text(run->text, run->text_len);
  CHECKF(text.find("gait=trot dir=forward speed=") == 0 && text.find(" end=stopped") != std::string::npos, "%s", text.c_str());
  uint32_t a, b;
  CHECK(rec.span(*run, &a, &b) && a <= b);
  std::vector<Rec> rs = r.records();
  // the walk as records of its run: what was asked, what the planner chose at its start and at the change, the stop, the sums
  const auto begun = all<kilo_rec_walk_begin_t>(rs, KILO_WALK_RECORD_WALK_BEGIN);
  CHECK(begun.size() == 1 && begun[0].v.run == 1 && begun[0].v.mind_build == 0x12345678 && begun[0].v.battery_mv == 8000);
  const auto goals = all<kilo_rec_walk_goal_t>(rs, KILO_WALK_RECORD_WALK_GOAL);
  CHECK(goals.size() >= 2 && goals[0].v.step == KILO_WALK_GOAL_STEP_SETUP && goals[0].text.at(0) == "trot" &&
        goals[0].v.direction == KILO_WALK_DIRECTION_FORWARD && goals[1].v.step == KILO_WALK_GOAL_STEP_CHANGE);
  const auto timed = all<kilo_rec_walk_timing_t>(rs, KILO_WALK_RECORD_WALK_TIMING);
  CHECK(timed.size() >= 2 && timed[0].v.begins == 1 && timed[1].v.begins == 0 && timed.back().v.speed_set > timed[0].v.speed_set);
  const auto ends = all<kilo_rec_walk_end_t>(rs, KILO_WALK_RECORD_WALK_END);
  CHECK(ends.size() == 1 && ends[0].v.run == 1 && ends[0].v.ok == 1 && ends[0].v.streamed == 1 && ends[0].text.at(0) == "stopped");
  CHECK(count_kind(rs, KILO_WALK_RECORD_WALK_ODOMETRY) == 2);  // so far at the change, and at the end
  CHECK(count_kind(rs, KILO_WALK_RECORD_WALK_STOP) >= 1);  // (planned again when the timing changes under it)
  CHECK(count_kind(rs, KILO_WALK_RECORD_WALK_HEADING) == 1 && count_kind(rs, KILO_WALK_RECORD_WALK_ERROR) == 0);
  const auto start = all<kilo_rec_start_t>(rs, KILO_WALK_RECORD_START);
  CHECK(start.size() == rec.flight().blocks() && start[0].v.walk_format == KILO_HOST_WALK_FORMAT &&
        start[0].v.body == KILO_BODY && start[0].v.board_spec == KILO_BOARD_SPEC);  // each block says it
  CHECK(count_kind(rs, KILO_WALK_RECORD_RUN) == 2);
  const engine::StreamStats& ss = r.mind.walker().stream_stats();
  CHECK(count_kind(rs, KILO_WALK_RECORD_PLAN) == ss.sent + ss.skipped && run->feet == ss.sent &&
        count_kind(rs, KILO_WALK_RECORD_TX, KILO_MSG_POSE) == ss.sent && ends[0].v.sent == ss.sent);
  // the keys that drove it are marked in the run, and the walk's summary is in the log
  const Rec* k = typed(rs, KILO_WALK_RECORD_KEY);
  bool b7 = false;  // B7 arrived (ACCEPTED), then its outcome DONE
  for (; k != nullptr; k = typed(rs, KILO_WALK_RECORD_KEY, (size_t)(k - rs.data()) + 1)) {
    std::vector<std::string> x = texts(*k, sizeof(kilo_rec_key_t));
    if (x.size() == 3 && x[0] == "B7" && x[1] == "faster") b7 = b7 || fields<kilo_rec_key_t>(*k).outcome == KILO_KEY_OUTCOME_DONE;
  }
  CHECK(b7);
  size_t expected = 0;  // the walk's own readings, every one compared again
  for (const Rec& x : rs)
    if (x.kind == KILO_WALK_RECORD_EXPECTED) expected += fields<kilo_rec_expected_t>(x).move == KILO_WATCH_MOVE_WALK;
  const size_t again = same_watch_again(rs);
  CHECKF(expected > 100 && again >= expected, "%u of %u", (unsigned)again, (unsigned)expected);
  const auto stops = all<kilo_rec_walk_stop_t>(rs, KILO_WALK_RECORD_WALK_STOP);
  CHECK(!stops.empty() && stops[0].v.quick == 1 && stops[0].v.replanned > 0);  // ticks planned twice are among them
  const WalkAgain w = same_walk_again(rs);
  CHECKF(w.plan == ss.sent + ss.skipped && w.lean == expected && w.heading >= expected && w.offset > 0,
         "again: %zu ticks, %zu leans, %zu headings, %zu offsets", w.plan, w.lean, w.heading, w.offset);
  CHECK(walk_moved_by(rs, [](ModelNumbers&) {}) == 0);
  CHECK(walk_moved_by(rs, [](ModelNumbers& n) { n.loops.walk.trot_stance_plus_ticks += 1; }) > 50);  // the solver's
  CHECK(walk_moved_by(rs, [](ModelNumbers& n) { n.loops.gaits.stride_slew_mm[1] /= 2; }) > 50);     // the gait's own
  CHECK(walk_moved_by(rs, [](ModelNumbers& n) { n.loops.heading.trim_max = 0; }) > 50);             // the hold's
  CHECK(walk_moved_by(rs, [](ModelNumbers& n) { n.model.travel.trot_yaw_dps += 3; }) > 50);          // how he travels
  CHECK(walk_moved_by(rs, [](ModelNumbers& n) { n.model.correction.imu_roll_deg += 1; }) > 50);      // his body's
  CHECK(r.metric("walks", "started") == "1" && r.metric("walks", "ok") == "1" && r.metric("walks", "stopped") == "1");
  CHECK(r.metric("keys", "pressed") == "3" && r.metric("keys", "acted") == "3" && r.metric("keys", "A4") == "1");
}


// A trot run: its label and its records (+4: the timing at the change has the new speed set and the
// swing it has then: the swing grows a tick a step from there).
void test_trot_runs() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.start();
  r.run_ms(2000);
  record::Recorder& rec = r.mind.recorder();
  r.body.event(KILO_EVENT_IR_KEY, 0x68);  // A4: the trot at +3
  r.run_ms(3000);
  r.body.event(KILO_EVENT_IR_KEY, 0x62);  // B7: +4
  r.run_ms(2500);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: the quick stop
  for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
  r.run_ms((uint32_t)(record::Recorder::kPostRollUs / 1000) + 100);
  const record::Run* run = rec.find(1);
  CHECK(run != nullptr && run->kind == KILO_RUN_KIND_WALK && (run->flags & KILO_WALK_FLAGS_ENDED_OK));
  std::vector<Rec> rs = r.records();
  const auto goals = all<kilo_rec_walk_goal_t>(rs, KILO_WALK_RECORD_WALK_GOAL);
  CHECK(goals.size() == 2 && goals[0].text.at(0) == "trot" && goals[0].v.speed_asked > 0 &&
        goals[1].v.speed_asked > goals[0].v.speed_asked);
  if (goals.size() != 2) return;
  const int asked = goals[1].v.speed_asked;  // 0.1 mm/s
  std::string text(run->text, run->text_len);
  const std::string label = "gait=trot dir=forward speed=" + std::to_string(asked / 10) + "." + std::to_string(asked % 10);
  CHECKF(text.find(label) == 0 && text.find(" end=stopped") != std::string::npos, "%s", text.c_str());
  bool at_it = false;
  for (const auto& t : all<kilo_rec_walk_timing_t>(rs, KILO_WALK_RECORD_WALK_TIMING)) {
    CHECK(t.text.at(0) == "trot");
    at_it = at_it || (!t.v.begins && t.v.speed_set == asked && t.v.swing_ticks > 0);
  }
  CHECK(at_it);
}

void test_trick_runs() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.battery_moves = MindRig::kFreshPack;
  Rig r(cfg);
  r.start();
  r.run_ms(500);
  record::Recorder& rec = r.mind.recorder();
  // 1. A1: the rear-up (made by the engine a slice a pass) plays and ends DONE
  r.body.event(KILO_EVENT_IR_KEY, 0x42);
  r.run_ms(200);
  for (int i = 0; i < 500 && !r.mind.player().playing(); i++) r.run_ms(4);  // (the model's prediction first)
  CHECK(r.mind.player().playing() && rec.in_run());
  r.run_ms(400);  // still in the look and the crouch: the path watch starts when the paws fold
  r.body.skip_ticks(1000);  // the rest of the trick at once: its last key reached
  r.run_ms(100);
  CHECK(!rec.in_run() && r.mind.player().result().state == tricks::PlayState::Done);
  r.run_ms(2200);
  const record::Run* run = rec.find(1);
  CHECK(run != nullptr && run->kind == KILO_RUN_KIND_TRICK && (run->flags & KILO_WALK_FLAGS_TRICK) &&
        (run->flags & KILO_WALK_FLAGS_STREAMED) && (run->flags & KILO_WALK_FLAGS_ENDED_OK) &&
        !(run->flags & KILO_WALK_FLAGS_RECORDING));
  CHECKF(std::string(run->text, run->text_len) == "trick=rear_up end=DONE", "%.*s", (int)run->text_len,
         run->text);
  std::vector<Rec> rs = r.records();
  const Rec* t = typed(rs, KILO_WALK_RECORD_PLAY_BEGIN);
  CHECK(t != nullptr);
  if (t != nullptr) {
    kilo_rec_play_begin_t h = fields<kilo_rec_play_begin_t>(*t);
    std::vector<std::string> x = texts(*t, sizeof h);
    CHECKF(h.run == 1 && h.play != 0 && h.battery_mv == 8000 && h.mode != 0xFF && h.by == KILO_PLAY_BY_REMOTE &&
               x.size() == 1 && x[0] == "rear_up",
           "run %u play %u mv %u by %u", (unsigned)h.run, (unsigned)h.play, (unsigned)h.battery_mv, (unsigned)h.by);
    // the move's design number (spec [designs]), as kilo log battery reads it
    CHECK(h.design == tricks::move_design("rear_up"));
  }
  const tricks::Trick* trick = r.mind.player().trick();  // the engine's
  const auto frames = all<kilo_rec_play_frame_t>(rs, KILO_WALK_RECORD_PLAY_FRAME);
  CHECKF(frames.size() == trick->n_frames, "%zu frames of %u", frames.size(), (unsigned)trick->n_frames);
  for (size_t i = 0; i < frames.size() && i < trick->n_frames; i++)
    CHECK(frames[i].v.run == 1 && frames[i].v.frame == i && frames[i].v.dur == trick->frames[i].dur &&
          frames[i].v.hold == trick->frames[i].hold);
  const Rec* play = typed(rs, KILO_WALK_RECORD_PLAY_START);
  const Rec* end = typed(rs, KILO_WALK_RECORD_PLAY_END);
  CHECK(play != nullptr && fields<kilo_rec_play_start_t>(*play).run == 1 && fields<kilo_rec_play_start_t>(*play).speed == 64 && play->t_us == r.mind.player().played_at_us());
  CHECK(end != nullptr && fields<kilo_rec_play_end_t>(*end).reason == KILO_PLAY_END_DONE &&
        fields<kilo_rec_play_end_t>(*end).battery_mv == 8000 && fields<kilo_rec_play_end_t>(*end).elapsed_ms > 0 &&
        texts(*end, sizeof(kilo_rec_play_end_t)).at(0) == "rear_up");
  CHECK(typed(rs, KILO_WALK_RECORD_PATH) != nullptr && typed(rs, KILO_WALK_RECORD_PATH)->t_us >= play->t_us);
  CHECK(same_watch_again(rs) >= 10);
  // the watch's streams for each reading of the play: what the model expected (both axes predicted) and how far off
  // it the reading was, what was made of it; and the stages' times, a second's together
  size_t expected = 0, residuals = 0, judged = 0, timed[3] = {}, times[streams::kStages] = {};
  for (const Rec& x : rs) {
    if (x.t_us < play->t_us || x.t_us > end->t_us + 40000) continue;
    if (x.kind == KILO_WALK_RECORD_EXPECTED) {
      kilo_rec_expected_t e = fields<kilo_rec_expected_t>(x);
      expected++;
      CHECK(e.move == KILO_WATCH_MOVE_PLAY && (e.flags & ~KILO_EXPECTED_FLAGS_KEYS_LEFT) == (KILO_EXPECTED_FLAGS_ROLL | KILO_EXPECTED_FLAGS_PITCH));
    }
    if (x.kind == KILO_WALK_RECORD_RESIDUAL) residuals++;
    if (x.kind == KILO_WALK_RECORD_JUDGED && (fields<kilo_rec_judged_t>(x).flags & KILO_JUDGED_FLAGS_WATCHED)) judged++;
  }
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_TIMING) CHECK(!streams::kLoop[fields<kilo_rec_timing_t>(x).stage]);  // (none over its budget)
    if (x.kind != KILO_WALK_RECORD_TIMES || x.t_us < play->t_us || x.t_us > end->t_us + 1040000) continue;
    kilo_rec_times_t t = fields<kilo_rec_times_t>(x);
    times[t.stage]++;
    // once a reading; the arbiter besides at each thing it is told; the makers and the predictor a slice a pass
    const size_t told = t.stage == KILO_STAGE_ARBITER ? count_kind(rs, KILO_WALK_RECORD_TURN) + count_kind(rs, KILO_WALK_RECORD_WANT) : 0;
    CHECK(t.runs > 0 && (t.stage == KILO_STAGE_MOVE_MAKE || t.stage == KILO_STAGE_MOVE_PREDICT || t.runs <= 51 + told) && t.max_us <= t.sum_us);
    if (t.stage >= KILO_STAGE_PLAY_EXPECT && t.stage <= KILO_STAGE_PLAY_JUDGE) timed[t.stage - KILO_STAGE_PLAY_EXPECT] += t.runs;
  }
  for (uint32_t id = 0; id < streams::kStages; id++)  // (each stage's once a second)
    CHECKF(times[id] <= (size_t)((end->t_us - play->t_us) / 1000000 + 3), "%s: %zu TIMES", kilo_stage_name((uint8_t)id), times[id]);
  CHECKF(expected >= 10 && residuals == expected && judged >= 1 && timed[0] >= expected && timed[1] >= expected &&
             timed[2] >= expected,
         "%zu EXPECTED, %zu RESIDUAL, %zu judged, timed %zu %zu %zu", expected, residuals, judged, timed[0], timed[1], timed[2]);
  CHECK(count_kind(rs, KILO_WALK_RECORD_TX, KILO_MSG_POSE) >= 2);  // the trick's keys went out (and are recorded)
  const size_t end_i = (size_t)(end - rs.data());
  size_t tel_in = 0;  // the measured pitch at every tick of the play
  for (const Rec& x : rs)
    if (x.kind == KILO_WALK_RECORD_RX && (uint8_t)x.payload[0] == KILO_MSG_TELEMETRY && x.t_us >= play->t_us && x.t_us <= end->t_us)
      tel_in++;
  CHECKF(tel_in >= 15, "%zu TELEMETRY during the play", tel_in);

  // 2. A1 again, then B6: stopped by B6, the key marked in the run (the rear-up is made first: the stand's
  // search too, about half a second of passes)
  r.body.event(KILO_EVENT_IR_KEY, 0x42);
  for (int i = 0; i < 750 && !r.mind.player().playing(); i++) r.pass();
  r.run_ms(300);
  CHECK(r.mind.player().playing());
  r.run_ms(100);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6
  for (int i = 0; i < 750 && r.mind.player().playing() && r.mind.player().trick() != nullptr &&
                  std::strcmp(r.mind.player().trick()->name, "rear_up") == 0; i++)
    r.pass();
  CHECK(std::strcmp(r.mind.player().trick()->name, "rear_up") != 0 || !r.mind.player().playing());  // stopped
  r.run_ms(4000);  // (the rear-up ends standing: B6 has nothing more to do)
  rs = r.records();
  const Rec* t2 = typed(rs, KILO_WALK_RECORD_PLAY_BEGIN, end_i + 1);
  CHECK(t2 != nullptr && fields<kilo_rec_play_begin_t>(*t2).run == 2);
  size_t from = (size_t)(t2 - rs.data());
  const Rec* k2 = nullptr;  // B6 arrived
  for (const Rec* k = typed(rs, KILO_WALK_RECORD_KEY, from); k != nullptr && k2 == nullptr;
       k = typed(rs, KILO_WALK_RECORD_KEY, (size_t)(k - rs.data()) + 1))
    if (texts(*k, sizeof(kilo_rec_key_t)).at(0) == "B6" && fields<kilo_rec_key_t>(*k).outcome == KILO_KEY_OUTCOME_ACCEPTED)
      k2 = k;
  const Rec* e2 = typed(rs, KILO_WALK_RECORD_PLAY_END, from);
  CHECK(k2 != nullptr && e2 != nullptr && k2->t_us <= e2->t_us &&
        fields<kilo_rec_play_end_t>(*e2).reason == KILO_PLAY_END_STOPPED);
  // the stop recorded once, after the key, before the end (the landing's keys after it), a key's newer wish
  // (REPLACED: not the watch, not failed); none in run 1
  const Rec* s2 = typed(rs, KILO_WALK_RECORD_PLAY_STOP, from);
  CHECK(s2 != nullptr && k2 != nullptr && e2 != nullptr && s2->t_us >= k2->t_us && s2->t_us <= e2->t_us &&
        fields<kilo_rec_play_stop_t>(*s2).cause == KILO_STOP_CAUSE_REPLACED && fields<kilo_rec_play_stop_t>(*s2).run == 2);
  const Rec* s2b = s2 != nullptr ? typed(rs, KILO_WALK_RECORD_PLAY_STOP, (size_t)(s2 - rs.data()) + 1) : nullptr;
  CHECK(s2b == nullptr || e2 == nullptr || s2b->t_us > e2->t_us);
  CHECK(typed(rs, KILO_WALK_RECORD_PLAY_STOP) == s2);

  // 3. a low battery: A1 refused, a REFUSED run (the battery at rest under the rear-up's for 20 s)
  uint16_t plays = 0;
  uint16_t need = r.mind.requests().move_min_mv("rear_up", &plays);
  uint16_t low = need - 100 < 7000 ? (uint16_t)(need - 100) : (uint16_t)7000;
  r.body.batt_mv = low;
  r.run_ms(21000);
  r.body.event(KILO_EVENT_IR_KEY, 0x42);
  r.run_ms(3000);  // refused once made (power/battery.h move_min_mv)
  const record::Run* run3 = rec.find(rec.runs_total());  // (B6 after the stop: he is standing already, no run)
  CHECK(run3 != nullptr && std::string(run3->text, run3->text_len) == "trick=rear_up end=REFUSED" &&
        !(run3->flags & KILO_WALK_FLAGS_STREAMED));
  rs = r.records();
  const Rec* e3 = nullptr;  // the newest run's end
  for (const Rec* e = typed(rs, KILO_WALK_RECORD_PLAY_END); e != nullptr;
       e = typed(rs, KILO_WALK_RECORD_PLAY_END, (size_t)(e - rs.data()) + 1))
    if (fields<kilo_rec_play_end_t>(*e).run == rec.runs_total()) e3 = e;
  char why3[96];
  power::battery_refusal(why3, sizeof why3, low, true, need, plays);
  CHECKF(e3 != nullptr && fields<kilo_rec_play_end_t>(*e3).reason == KILO_PLAY_END_REFUSED &&
             texts(*e3, sizeof(kilo_rec_play_end_t)).at(1) == why3,
         "%s", e3 != nullptr ? texts(*e3, sizeof(kilo_rec_play_end_t)).at(1).c_str() : "-");
  // the key that asked for it: REFUSED, the battery's reason
  bool refused_key = false;
  for (const Rec& x : rs)
    if (x.kind == KILO_WALK_RECORD_KEY && fields<kilo_rec_key_t>(x).outcome == KILO_KEY_OUTCOME_REFUSED &&
        fields<kilo_rec_key_t>(x).reason == KILO_KEY_REASON_BATTERY && texts(x, sizeof(kilo_rec_key_t)).at(0) == "A1")
      refused_key = true;
  CHECK(refused_key);
  const struct {
    const char *group, *key;
    std::string value;
  } want[] = {{"tricks", "started", "3"}, {"tricks", "DONE", "1"}, {"tricks", "STOPPED", "1"}, {"tricks", "REFUSED", "1"},
              {"tricks", "off_balance", "0"}, {"tricks", "model_refused", "0"}, {"tricks", "adapted", "0"},
              {"tricks", "rear_up", "3"}, {"refusals", "total", "1"}};
  for (const auto& w : want)
    CHECKF(r.metric(w.group, w.key) == w.value, "%s %s=%s", w.group, w.key, r.metric(w.group, w.key).c_str());
  CHECK(r.metric("body", "battery_mv") == std::to_string(low) && r.metric("body", "battery_min_mv") == std::to_string(low));
  r.dump("tricks");
}

// A "hi" played to its end: what the laptop's rebuild of its path is held against (tools/tests/test_logs_events.py).
void test_hi_run() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.battery_moves = MindRig::kFreshPack;
  Rig r(cfg);
  r.start();
  r.run_ms(500);
  kilo_set_posture_t stand = {};
  stand.posture = KILO_POSTURE_STAND;
  r.mind.link().set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&stand, sizeof stand);  // (standing because he was asked to: the prediction starts there)
  r.run_ms(500);
  r.body.event(KILO_EVENT_IR_KEY, 0x30);  // A3
  for (int i = 0; i < 1000 && !r.mind.player().playing(); i++) r.run_ms(4);
  CHECK(r.mind.player().playing());
  for (int i = 0; i < 2000 && r.mind.player().playing(); i++) r.run_ms(4);
  r.run_ms(500);
  const std::vector<Rec> rs = r.records();
  const Rec* end = typed(rs, KILO_WALK_RECORD_PLAY_END);
  CHECK(end != nullptr && fields<kilo_rec_play_end_t>(*end).reason == KILO_PLAY_END_DONE &&
        texts(*end, sizeof(kilo_rec_play_end_t)).at(0) == "hi");
  CHECK(same_watch_again(rs) >= 50);
  r.dump("hi");
}

// ---- the log of a play session ----------------------------------------------------------

// What the Circle kernel adds around the Mind's own lines (kernel.cpp): the
// once-a-second stats lines (status: link, body, loop), and when the
// Ethernet cable goes in, Circle's and the net task's lines.
const std::vector<std::string>& stats_said() {
  static const std::vector<std::string> kLines = {
      "link ttyS1 (PL011, GPIO14/15): telemetry 50/s (total 4500) rx 4600 frames, tx 900 (450 heartbeats)",
      "body: mode IDLE epoch 4 tick 4500 rx_err 0 overruns 0/50",
      "loop 890/s: period max 1500 mean 1123 us, work max 300 mean 40 us, mind.poll max 280 mean 25 us; 0 clients"};
  return kLines;
}
void stats_lines(Mind& m) {
  for (const std::string& l : stats_said()) logf(m.log().status(), LogLevel::Info, "%s", l.c_str());
}

// The rear-up from the remote (engine/rear.h): its run is labelled "trick=rear_up" and
// carries its frames' names (PLAY_FRAME) and the path the model predicts (PATH, WAY); no MARK. The battery at rest decides the refusal: a sag
// right after a walk does not refuse it.
void test_rear_up_run() {
  MindConfig cfg;
  cfg.remote = true;
  auto label = [](Rig& r) {  // the newest rear-up run's text (B6's stand after it is a run of its own)
    for (uint32_t id = r.mind.recorder().runs_total(); id >= 1; id--) {
      const record::Run* x = r.mind.recorder().find(id);
      if (x != nullptr && std::string(x->text, x->text_len).rfind("trick=rear_up", 0) == 0)
        return std::string(x->text, x->text_len);
    }
    return std::string("-");
  };
  Rig r(cfg);
  r.start();
  r.run_ms(500);
  r.body.batt_mv = 7300;  // the sag right after a walk: at rest it was 8000 a moment ago
  r.run_ms(200);
  r.body.event(KILO_EVENT_IR_KEY, 0x42);  // A1
  for (int i = 0; i < 100 && !r.mind.player().playing(); i++) r.run_ms(20);
  CHECK(r.mind.player().playing());
  r.body.batt_mv = 8000;
  r.run_ms(100);
  CHECKF(label(r) == "trick=rear_up", "%s", label(r).c_str());
  r.run_ms(1500);  // the watch has readings to judge
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6 brings him down
  r.run_ms(4000);
  std::vector<Rec> rs = r.records();
  CHECK(same_watch_again(rs) >= 30);  // (the play's and, stopped, the way down's)
  CHECK(typed(rs, KILO_WALK_RECORD_PLAY_BEGIN) != nullptr &&
        texts(*typed(rs, KILO_WALK_RECORD_PLAY_BEGIN), sizeof(kilo_rec_play_begin_t)).at(0) == "rear_up");
  const char* names[] = {"look", "crouch", "settle", "gather", "rear"};
  const auto frames = all<kilo_rec_play_frame_t>(rs, KILO_WALK_RECORD_PLAY_FRAME);
  for (size_t i = 0; i < 5; i++) CHECK(i < frames.size() && frames[i].text.at(0) == names[i]);
  CHECK(typed(rs, KILO_WALK_RECORD_MARK) == nullptr);  // (nothing is said in words only)
  CHECK(typed(rs, KILO_WALK_RECORD_PATH) != nullptr && typed(rs, KILO_WALK_RECORD_PLAY_END) != nullptr &&
        fields<kilo_rec_play_end_t>(*typed(rs, KILO_WALK_RECORD_PLAY_END)).reason == KILO_PLAY_END_STOPPED);
  CHECKF(label(r) == "trick=rear_up end=STOPPED", "%s", label(r).c_str());
  // the watch's account of the play: the model's servo load, which servo and the least margin it gave it
  // (kilo.logs.learn: strength against voltage, the tipping margin)
  const Rec* w = typed(rs, KILO_WALK_RECORD_VERDICT);
  CHECK(w != nullptr);
  if (w != nullptr) {
    kilo_rec_verdict_t v = fields<kilo_rec_verdict_t>(*w);
    CHECKF(v.loaded == 1 && v.refused == KILO_MOVE_CHECK_NONE && v.load > 0 && v.margin != 0, "load %u margin %d", (unsigned)v.load, (int)v.margin);
    // how far it got, and the frame of the load's peak (the rise onto the stand): stopped before it, so
    // kilo.logs.battery does not count this play's dip
    CHECKF(v.reached >= 1 && v.reached < v.load_frame && v.load_frame == 4, "reached %u load_frame %u",
           (unsigned)v.reached, (unsigned)v.load_frame);
  }
  r.dump("rear_up");
}

void test_play_session_log() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.stats_period_ms = 1000;
  Rig r(cfg, 8u << 20);
  r.start();
  LogRing& ring = r.mind.log();
  uint64_t next_stats = r.body.clock.t + 1000000;
  auto run_s = [&](double s) {
    uint64_t until = r.body.clock.t + (uint64_t)(s * 1e6);
    while (r.body.clock.t < until) {
      r.pass();
      if (r.body.clock.t >= next_stats) {
        next_stats += 1000000;
        stats_lines(r.mind);
      }
    }
  };
  auto hold = [&](uint16_t code, int repeats) {  // a key pressed and held: repeats every ~110 ms
    r.body.event(KILO_EVENT_IR_KEY, (int16_t)code);
    run_s(0.11);
    for (int i = 0; i < repeats; i++) {
      r.body.event(KILO_EVENT_IR_KEY, (int16_t)(code | 0x100));
      run_s(0.11);
    }
  };
  // 15 minutes without a laptop: 8 walks (trot, faster, stop), a few
  // postures, a trick, a hand near the sensor, keys held down
  run_s(20);
  for (int w = 0; w < 8; w++) {
    hold(0x68, 3);  // A4: trot
    run_s(15);
    hold(0x62, 2);  // B7: faster
    run_s(20);
    hold(0x02, 5);  // B6: stop and stand
    run_s(25);
    r.body.pitch = (int16_t)(w % 2 ? 40 * 16 : 0);  // picked up, put down: percepts
    run_s(20);
    r.body.pitch = 0;
    run_s(10);
  }
  r.body.follow_model = false;  // a body that stays level (not the keys' attitude)
  hold(0x42, 1);  // A1: the rear-up (the body stays level: behind the move, it plays to its end)
  run_s(60);
  uint32_t session_lines = ring.next_seq();
  // the cable goes in: Circle's and the net task's lines
  const char* net[] = {"smsc951x: Link is up", "dhcp: Sending DHCPDISCOVER", "dhcp: Received DHCPOFFER",
                       "dhcp: Lease is 3600 s", "Ethernet link up, 912000 ms after the net task started",
                       "listening on 192.168.88.9:5300 (DHCP lease): kilo status --host 192.168.88.9",
                       "mDNS: kilo.local answers with this address",
                       "mDNS: announced kilo._kilo._tcp.local, port 5300, at 192.168.88.9"};
  for (const char* l : net) logf(ring, LogLevel::Info, "%s", l);
  // a laptop watches the log for a minute (the status lines go to it)
  ring.set_watched(true);
  run_s(60);
  ring.set_watched(false);

  // The history is what the platform's log got, in order, less the routine lines (per-second stats, held-key
  // repeats, percepts): most of what the session made.
  const uint32_t total = ring.next_seq();
  CHECK(ring.first_seq() == 0 && total < LogRing::kLines);
  uint32_t kept = 0;
  for (const std::string& l : r.log.lines) kept += kept < total && l == ring.get(kept)->text;
  CHECKF(kept == total, "%u of the history's %u lines are the platform's, in order", (unsigned)kept, (unsigned)total);
  const size_t routine = r.log.lines.size() - total;
  std::printf("  a 15-minute session: %u history lines (%u before the cable), %zu routine lines not among them\n",
              (unsigned)total, (unsigned)session_lines, routine);
  CHECK(routine > 2000);
  std::string history;
  for (uint32_t s = 0; s < total; s++) history += std::string(ring.get(s)->text) + "\n";
  for (const std::string& l : stats_said()) CHECKF(history.find(l) == std::string::npos, "in the history: %s", l.c_str());
  // Nothing of the session is lost: what became of every key is recorded, and every walk and the trick were made.
  const std::vector<Rec> rs = r.records();
  size_t acted = 0;
  for (const auto& k : all<kilo_rec_key_t>(rs, KILO_WALK_RECORD_KEY)) acted += k.v.outcome == KILO_KEY_OUTCOME_DONE;
  size_t stopped = 0;
  for (const auto& w : all<kilo_rec_walk_end_t>(rs, KILO_WALK_RECORD_WALK_END)) stopped += w.v.ok;
  const Records did = r.recs();
  CHECKF(acted == 8 * 3 + 1 && stopped == 8 && did.played("rear_up") == 1, "keys %zu walks %zu rear-ups %zu", acted, stopped,
         did.played("rear_up"));
  // the flight recorder has every line, the routine ones as well
  CHECKF(count_kind(rs, KILO_WALK_RECORD_LOG) == r.log.lines.size() && r.mind.recorder().flight().dropped_blocks() == 0,
         "%zu lines in the flight recorder of %zu", count_kind(rs, KILO_WALK_RECORD_LOG), r.log.lines.size());
}

// ---- the card saver ---------------------------------------------------------------------

// The Mind with a card saver: its saves' calls run on a simulated second core (fake_card.h SimCardCore), the
// loop's own calls (the scan, read-backs, deletes, the bench) take the rig's time.
struct CardRig : Rig {
  FakeCard& card;
  record::CardHand hand;
  SimCardCore core;
  record::Saver saver;
  CardRig(const MindConfig& cfg, FakeCard& c, bool attach = true, uint32_t store = 4u << 20)
      : Rig(cfg, store), card(c), core(hand, c, body.clock), saver(body.clock, mind.log(), mind.recorder(), mind.log(), c, hand) {
    c.set_clock(body.clock);  // the loop's calls take the rig's time
    card_core = &core;
    if (attach) mind.attach_saver(saver);
  }
  // The card calls the loop made itself (the core's are counted apart).
  uint32_t loop_calls() const { return card.calls - card.core_calls; }
};

// A clock that has moved on at every reading, as the Pi's has (the rig's stands still within a pass).
struct CreepClock : Clock {
  Clock& c;
  uint64_t n = 0;
  explicit CreepClock(Clock& c_) : c(c_) {}
  uint64_t now_us() override { return c.now_us() + (n += 3); }
};

// A save that ends within a pass is stamped later than that pass began: nothing has waited, and the saver
// does not call itself BEHIND for it.
void test_saver_clock_moves_within_a_pass() {
  MindConfig cfg;
  FakeCard card;
  Rig r(cfg, 4u << 20);
  record::CardHand hand;
  SimCardCore core(hand, card, r.body.clock);
  CreepClock creep(r.body.clock);
  record::Saver saver(creep, r.mind.log(), r.mind.recorder(), r.mind.log(), card, hand);
  card.set_clock(r.body.clock);
  r.card_core = &core;
  r.mind.attach_saver(saver);
  r.start();
  r.run_ms(8000);
  CHECK(saver.scanned() && !saver.behind() && saver.behind_max_s() < 30);
}

struct Sink : record::BenchSink {
  std::vector<kilo_host_bench_result_t> got;
  void bench_result(const kilo_host_bench_result_t& r) override { got.push_back(r); }
};

std::vector<std::string> names(const FakeCard& c, const char* ext) {
  std::vector<std::string> out;
  for (auto& kv : c.files)
    if (kv.first.size() > 4 && kv.first.compare(kv.first.size() - 4, 4, ext) == 0) out.push_back(kv.first);
  return out;
}

// The newest record of boot's blocks on the card (the mind's clock, seconds); 0 if none. What a power cut now
// would leave: a file being written counts up to its last close (FakeCard::synced).
double card_newest_s(FakeCard& c, uint32_t boot) {
  char pre[24];
  std::snprintf(pre, sizeof pre, "kilorec/b%05u-s", (unsigned)boot);
  double newest = 0;
  for (const std::string& n : names(c, ".krc")) {
    if (n.compare(0, std::strlen(pre), pre) != 0) continue;
    std::vector<Block> bs;
    size_t len = c.files[n].size();
    if (c.synced.count(n) != 0 && c.synced[n] < len) len = c.synced[n];
    CHECKF(parse_blocks(c.files[n].data(), len, &bs), "%s does not parse", n.c_str());
    for (const Block& b : bs)
      for (const Rec& x : b.recs)
        if ((double)x.t_us / 1e6 > newest) newest = (double)x.t_us / 1e6;
  }
  return newest;
}

std::string card_text(FakeCard& c, const char* name) {
  return c.has(name) ? std::string(c.files[name].begin(), c.files[name].end()) : std::string();
}

// The lines of the log's history before seq `to` that a saved log does not have.
size_t lines_not_in(const std::string& saved, const LogRing& ring, uint32_t to) {
  size_t n = 0;
  for (uint32_t s = ring.first_seq(); s < to; s++) n += saved.find(ring.get(s)->text) == std::string::npos;
  return n;
}

void walk_once(Rig& r) {
  r.body.event(KILO_EVENT_IR_KEY, 0x68);  // A4
  r.run_ms(3000);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6
  for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
}

void test_saver() {
  MindConfig cfg;
  cfg.remote = true;
  std::map<std::string, std::vector<uint8_t>> after_boot1;
  {
    // boot 1: the card is empty; saving is always on, and nothing on the card says so
    FakeCard card;
    CardRig r(cfg, card);
    r.start();
    r.run_ms(3000);
    record::Saver& s = r.saver;
    CHECK(s.scanned() && s.boot() == 1 && s.state() != KILO_RECORD_CARD_STATE_NONE && !card.has("kilorec/SAVE_ON"));
    // Standing still, a power cut at any moment loses about a second: what the card holds (stream and log)
    // reaches to within 1.5 s of now, whenever it is looked at.
    {
      double worst_stream = 0, worst_log = 0;
      std::vector<std::pair<double, std::string>> lines;  // a log line every 0.3 s: when each reaches the card
      for (int k = 0; k < 40; k++) {
        char text[40];
        std::snprintf(text, sizeof text, "a line to save %d", k);
        logf(r.mind.log(), LogLevel::Info, "%s", text);
        lines.push_back({(double)r.body.clock.t / 1e6, std::string(" I ") + text + "\n"});
        r.run_ms(250 + 37 * (k % 5));
        double now = (double)r.body.clock.t / 1e6;
        double newest = card_newest_s(card, 1);
        if (now - newest > worst_stream) worst_stream = now - newest;
        std::string log = card_text(card, "kilorec/b00001.log");
        for (auto& l : lines)
          if (log.find(l.second) == std::string::npos && now - l.first > worst_log) worst_log = now - l.first;
      }
      std::printf("  standing still: the card's newest record at most %.2f s old; a log line not yet on it at "
                  "most %.2f s old\n", worst_stream, worst_log);
      CHECKF(worst_stream < 1.5 && worst_log < 1.5, "stream %.2f s, log %.2f s behind", worst_stream, worst_log);
      CHECKF(names(card, ".krc").size() == 1, "%zu block files: one, appended to", names(card, ".krc").size());
    }
    uint32_t before = card.calls;
    // while walking the loop makes no card call; the card's core saves what he does, once a second
    r.body.event(KILO_EVENT_IR_KEY, 0x68);
    r.run_ms(200);
    uint32_t at_walk = r.loop_calls(), core_at_walk = card.core_calls;
    double worst_walk = 0;
    for (int k = 0; k < 15; k++) {
      r.run_ms(200);
      double behind = (double)r.body.clock.t / 1e6 - card_newest_s(card, 1);
      if (k >= 5 && behind > worst_walk) worst_walk = behind;
    }
    CHECKF(r.mind.walker().active() && r.loop_calls() == at_walk && card.core_calls > core_at_walk + 5,
           "%u loop calls, %u core calls during the walk", r.loop_calls() - at_walk, card.core_calls - core_at_walk);
    CHECKF(worst_walk < 1.6, "walking: the card's newest record %.2f s old", worst_walk);
    std::printf("  walking: the card's newest record at most %.2f s old\n", worst_walk);
    r.body.event(KILO_EVENT_IR_KEY, 0x02);
    for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
    // the walk's end on the card about a second after it (the post-roll no longer waits)
    uint64_t walk_end = r.body.clock.t;
    for (int k = 0; k < 1000 && s.run_saves() == 0; k++) r.pass();
    double after_s = (double)(r.body.clock.t - walk_end) / 1e6;
    CHECKF(s.run_saves() == 1 && after_s < 1.5, "the walk's end saved %.2f s after it", after_s);
    r.run_ms(3000);  // the post-roll's end too
    CHECKF(card.calls > before && names(card, ".krc").size() >= 1 && card.has("kilorec/b00001.run") &&
               card.has("kilorec/b00001.log") && card.max_write <= record::Saver::kChunk,
           "calls %u, %zu krc, max write %u", card.calls - before, names(card, ".krc").size(), card.max_write);
    // the saved blocks parse, the walk's RUN marks are in them, the CRCs hold
    std::vector<Block> bs;
    size_t runs = 0;
    for (const std::string& n : names(card, ".krc")) {
      CHECK(parse_blocks(card.files[n].data(), card.files[n].size(), &bs));
    }
    for (const Block& b : bs) {
      CHECK(b.h.boot == 1 && b.h.crc32 != 0);
      runs += count_kind(b.recs, KILO_WALK_RECORD_RUN);
    }
    CHECK(runs == 2);
    std::string log(card.files["kilorec/b00001.log"].begin(), card.files["kilorec/b00001.log"].end());
    CHECKF(lines_not_in(log, r.mind.log(), r.mind.log().next_seq()) == 0, "the saved log lacks lines: %s", log.substr(0, 300).c_str());
    CHECK(log.find(" M walks: started=" + r.metric("walks", "started")) != std::string::npos);  // (and the metrics)
    kilo_host_rec_status_t st = {};
    s.fill_status(st);
    CHECK(st.card_state == KILO_RECORD_CARD_STATE_IDLE && st.saved_seq > 0 && st.writes > 0 && st.card_files >= 1);

    // a slow write (the card core's): a warning, and the saving goes on
    card.slow_once_us = 150000;
    walk_once(r);
    r.run_ms(6000);
    CHECK(s.slow_writes() == 1 && s.write_max_us() >= 150000);
    st = {};
    s.fill_status(st);
    CHECK(st.card_state == KILO_RECORD_CARD_STATE_IDLE || st.card_state == KILO_RECORD_CARD_STATE_SAVING);
    CHECKF((double)r.body.clock.t / 1e6 - card_newest_s(card, 1) < 1.5, "behind after a slow write");
    CHECK(s.troubles() == 0);

    // the bench, the body limp
    r.body.flags = 0;  // no servo power
    r.run_ms(3000);
    Sink sink;
    const char* why = nullptr;
    CHECKF(s.start_bench(4, sink, true, &why), "%s", why ? why : "");
    for (int k = 0; k < 200 && s.bench_running(); k++) r.pass();
    CHECKF(sink.got.size() == 4 && sink.got[0].write_bytes == 512 && sink.got[1].write_bytes == 4096 &&
               sink.got[2].write_bytes == 16384 && sink.got[0].count == 4 && sink.got[0].min_us == card.write_us &&
               sink.got[3].write_bytes == 0 && sink.got[3].close_us > 0 && sink.got[3].remove_us > 0 && !card.has("kilorec/bench.tmp"),
           "%zu results", sink.got.size());
    CHECK(!s.start_bench(4, sink, false, &why) && !s.bench_running());  // (not limp)
    r.body.flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED;

    // a walk, then the power goes in the middle of its save, between two chunks of a block
    walk_once(r);
    std::string krc = names(card, ".krc").front();
    for (int k = 0; k < 5000; k++) {
      size_t had = card.files[krc].size();
      r.pass();
      if (card.busy() && card.files[krc].size() > had) break;
    }
    CHECK(card.busy() && card.files[krc].size() > card.synced[krc]);
    card.power_cut();
    after_boot1 = card.files;
    // what the cut leaves: every block whole (the file as the last save closed it)
    std::vector<Block> left;
    CHECK(parse_blocks(after_boot1[krc].data(), after_boot1[krc].size(), &left) && !left.empty());
  }
  {
    // boot 2: boot 1's runs are listed, its blocks read back; an older mind's SAVE_ON on the card is ignored
    FakeCard card_;
    FakeCard* card = &card_;
    CardRig r(cfg, *card);
    card->files = after_boot1;
    card->files["kilorec/SAVE_ON"] = {};
    r.start();
    r.run_ms(3000);
    record::Saver& s = r.saver;
    CHECKF(s.scanned() && s.boot() == 2 && card->count_ext(".tmp") + card->count_ext(".rtm") == 0 &&
               s.saved_seq() > 0 && card->files["kilorec/SAVE_ON"].empty(),
           "boot %u saved_seq %u", (unsigned)s.boot(), (unsigned)s.saved_seq());
    CHECK(s.card_runs() >= 2);
    const record::CardRun& c0 = s.card_run(0);
    CHECK(c0.boot == 1 && c0.run.id == 1 && (c0.run.flags & KILO_WALK_FLAGS_EARLIER_BOOT) && c0.run.kind == KILO_RUN_KIND_WALK);
    // read back boot 1's first walk's span from the card
    uint64_t from = c0.run.start_us - 2000000, to = c0.run.end_us + 2000000;
    CHECK(s.read_blocks(1, from, to, 0xFFFFFFFFu, 7));
    std::vector<uint8_t> got;
    uint8_t buf[200];
    int32_t n = -2;
    for (int k = 0; k < 20000 && n != 0 && n != -1; k++) {
      r.pass();
      n = s.read(7, buf, sizeof buf);
      if (n > 0) got.insert(got.end(), buf, buf + n);
    }
    std::vector<Block> bs;
    CHECK(n == 0 && parse_blocks(got.data(), got.size(), &bs) && !bs.empty());
    bool begin = false, ended = false;
    for (const Block& b : bs)
      for (const Rec& x : b.recs) {
        if (x.kind == KILO_WALK_RECORD_RUN) {
          kilo_run_mark_t m;
          std::memcpy(&m, x.payload.data(), sizeof m);
          begin = begin || (m.id == 1 && m.event == KILO_RUN_EVENT_BEGIN);
          ended = ended || (m.id == 1 && m.event == KILO_RUN_EVENT_END);
        }
      }
    uint64_t t0 = ((uint64_t)bs.front().h.t0_us_hi << 32) | bs.front().h.t0_us_lo;
    CHECKF(begin && ended && t0 <= from + 1 && bs.back().recs.back().t_us >= c0.run.end_us, "begin %d end %d", begin, ended);
    // boot 1's log
    CHECK(s.read_log(1, 7));
    std::string log;
    n = -2;
    for (int k = 0; k < 2000 && n != 0 && n != -1; k++) {
      r.pass();
      n = s.read(7, buf, sizeof buf);
      if (n > 0) log.append((const char*)buf, (size_t)n);
    }
    CHECK(!log.empty() && log == card_text(*card, "kilorec/b00001.log"));
    // a reader that starts while a save is under way waits for that save, which ends, and then reads
    r.run_ms(1500);  // something new to save
    s.save_now();
    r.pass();
    r.pass();  // the save has begun
    uint32_t writes0 = s.writes();
    CHECK(s.read_log(1, 7));
    log.clear();
    n = -2;
    for (int k = 0; k < 20000 && n != 0 && n != -1; k++) {
      r.pass();
      n = s.read(7, buf, sizeof buf);
      if (n > 0) log.append((const char*)buf, (size_t)n);
    }
    CHECKF(n == 0 && !log.empty() && log == card_text(*card, "kilorec/b00001.log") && s.writes() > writes0,
           "a read during a save: n %d, %u writes before, %u after", (int)n, (unsigned)writes0, (unsigned)s.writes());
    // the cap: a small one, the oldest files go
    r.body.imu_raw = false;  // (what one file holds of the walk below is what the bound allows it)
    s.set_cap(40000);
    walk_once(r);
    r.run_ms(10000);
    CHECKF(s.card_bytes() <= 40000 + 75000 && s.files() >= 1, "%u B in %u files", (unsigned)s.card_bytes(), (unsigned)s.files());
    // delete every earlier boot's
    uint32_t files = 0;
    CHECK(s.request_delete(0xFFFFFFFFu, &files));
    r.run_ms(3000);
    bool any1 = false;
    for (auto& kv : card->files) any1 = any1 || kv.first.find("kilorec/b00001") == 0;
    CHECK(!any1 && s.card_runs() == 0 && !s.request_delete(2, &files));  // never this boot's
  }
}

// Every block of boot's files on the card, in file order (the names sort by first seq), as headers; false if a
// file does not parse (a torn or damaged block).
bool card_blocks(FakeCard& c, uint32_t boot, std::vector<Block>* out) {
  char pre[24];
  std::snprintf(pre, sizeof pre, "kilorec/b%05u-s", (unsigned)boot);
  for (const std::string& n : names(c, ".krc")) {
    if (n.compare(0, std::strlen(pre), pre) != 0) continue;
    if (!parse_blocks(c.files[n].data(), c.files[n].size(), out)) return false;
  }
  return true;
}

// The board's look-ahead: each POSE's key tick against the board's tick when it arrives (FakeBody.tick, one a
// TELEMETRY); the smallest lead seen in the passes it is watched.
struct LeadWatch {
  size_t seen = 0;
  int least = 1 << 30;
  uint32_t poses = 0;
  void after_pass(FakeBody& b) {
    for (; seen < b.sent.size(); seen++) {
      const Sent& s = b.sent[seen];
      if (s.type != KILO_MSG_POSE || s.payload.size() != sizeof(kilo_pose_t)) continue;
      kilo_pose_t k;
      std::memcpy(&k, s.payload.data(), sizeof k);
      int lead = (int16_t)(k.tick - b.tick);
      if (lead < least) least = lead;
      poses++;
    }
  }
};

// A trot and a trick with the card at boot 20's speed (30 ms a call, one write 95.6 ms): a save's calls run on
// the card's own core, so the loop goes on. Each second's data reaches the card about a second later, moving
// or not; the loop makes no card call while he moves and no pass of it waits for the card (every pass takes
// the rig's 4 ms); the board's look-ahead (each POSE's lead over the board's tick) is what it is with no saving
// at all; and a power cut at any pass leaves every block on the card whole, the newest within about two
// seconds of the cut.
void test_saver_during_moves() {
  MindConfig cfg;
  cfg.remote = true;
  struct Run {
    double worst_behind = 0;   // the card's newest record behind the clock, from 2 s into the walk on
    uint64_t worst_pass_us = 0;  // the longest pass while he moves
    uint32_t loop_calls = 0;     // the loop's own card calls while he moves
    uint32_t core_calls = 0;
    uint32_t cuts = 0, cuts_bad = 0;
    double cut_worst = 0;
    LeadWatch lead;
  };
  auto session = [&](bool saving, Run* out) {
    FakeCard card;
    card.write_us = 30000;
    card.sync_us = 30000;
    CardRig r(cfg, card, saving);
    r.start();
    r.run_ms(4000);  // the scan, the first saves
    uint32_t loop0 = r.loop_calls(), core0 = card.core_calls;
    uint64_t walk_at = r.body.clock.t;
    r.body.event(KILO_EVENT_IR_KEY, 0x68);  // A4: the trot
    for (int k = 0; k < 2500; k++) {        // 10 s of walking, then B6, then A1 (the rear-up)
      if (k == 2500 - 1) r.body.event(KILO_EVENT_IR_KEY, 0x02);
      if (k == 600) card.slow_once_us = 95600;
      uint64_t t = r.body.clock.t;
      r.pass();
      bool moving = r.mind.walker().active() || r.mind.player().busy();
      if (moving && r.body.clock.t - t > out->worst_pass_us) out->worst_pass_us = r.body.clock.t - t;
      out->lead.after_pass(r.body);
      if (saving && r.body.clock.t - walk_at > 2000000) {
        double behind = (double)r.body.clock.t / 1e6 - card_newest_s(card, 1);
        if (behind > out->worst_behind) out->worst_behind = behind;
      }
      if (saving && k % 97 == 0) {  // the power goes now: what the card keeps
        FakeCard cut = card;
        cut.power_cut();
        std::vector<Block> bs;
        out->cuts++;
        if (!card_blocks(cut, 1, &bs) || bs.empty()) out->cuts_bad++;
        double behind = (double)r.body.clock.t / 1e6 - card_newest_s(cut, 1);
        if (behind > out->cut_worst) out->cut_worst = behind;
      }
    }
    for (int k = 0; k < 400 && r.mind.walker().active(); k++) {
      r.pass();
      out->lead.after_pass(r.body);
    }
    r.run_ms(1000);
    r.key(0x42, 4);  // A1: the rear-up
    for (int k = 0; k < 2000 && (r.mind.remote().busy() || r.mind.player().busy()); k++) {
      uint64_t t = r.body.clock.t;
      r.pass();
      if (r.body.clock.t - t > out->worst_pass_us) out->worst_pass_us = r.body.clock.t - t;
      out->lead.after_pass(r.body);
      if (saving) {
        double behind = (double)r.body.clock.t / 1e6 - card_newest_s(card, 1);
        if (behind > out->worst_behind) out->worst_behind = behind;
      }
    }
    out->loop_calls = r.loop_calls() - loop0;
    out->core_calls = card.core_calls - core0;
    CHECK(!r.saver.behind());
    if (saving) {
      r.run_ms(3000);
      CHECKF(r.saver.write_max_us() >= 95600 && std::strcmp(r.saver.write_max_what(), "writing blocks") == 0, "%s %u",
             r.saver.write_max_what(), (unsigned)r.saver.write_max_us());
      CHECKF(r.saver.behind_max_s() <= 2 && r.core.out_of_order == 0, "unsaved_max_s %u, %u out of order",
             (unsigned)r.saver.behind_max_s(), (unsigned)r.core.out_of_order);
      CHECK(!r.metric("card_calls", "core").empty());
    }
  };
  Run with, without;
  session(true, &with);
  session(false, &without);
  std::printf("  moving with the card at boot 20's speed: the card's newest record at most %.2f s old (a power cut: "
              "%.2f s, %u cuts, %u damaged); the longest pass %u us; the loop's card calls %u, the core's %u; the "
              "least POSE lead %d ticks (%d without saving, %u and %u POSEs)\n",
              with.worst_behind, with.cut_worst, (unsigned)with.cuts, (unsigned)with.cuts_bad,
              (unsigned)with.worst_pass_us, (unsigned)with.loop_calls, (unsigned)with.core_calls, with.lead.least,
              without.lead.least, (unsigned)with.lead.poses, (unsigned)without.lead.poses);
  CHECKF(with.worst_behind < 2.2, "the card %.2f s behind while he moves", with.worst_behind);
  CHECKF(with.cuts > 20 && with.cuts_bad == 0 && with.cut_worst < 2.2, "%u of %u cuts damaged, %.2f s lost",
         (unsigned)with.cuts_bad, (unsigned)with.cuts, with.cut_worst);
  CHECKF(with.loop_calls == 0 && with.core_calls > 30, "loop %u core %u", (unsigned)with.loop_calls,
         (unsigned)with.core_calls);
  CHECKF(with.worst_pass_us == 4000 && without.worst_pass_us == 4000, "the longest pass %u us (%u without saving)",
         (unsigned)with.worst_pass_us, (unsigned)without.worst_pass_us);
  CHECKF(with.lead.poses == without.lead.poses && with.lead.least == without.lead.least && with.lead.least >= 0,
         "POSEs %u against %u, least lead %d against %d", (unsigned)with.lead.poses, (unsigned)without.lead.poses,
         with.lead.least, without.lead.least);
}

// A card slower than the recorder fills it (every call a second more) through a long walk: the save falls
// behind and catches up once he stands; nothing is lost or written twice (the card's blocks are every seq
// from the first, once each, byte for byte what RAM holds), and the calls reached the card's core in order.
// Then a RAM ring so small that blocks are overwritten before the slow card has them: the saver says so,
// starts a file of its own after the gap, and still writes nothing twice.
void test_saver_falls_behind() {
  MindConfig cfg;
  cfg.remote = true;
  {
    FakeCard card;
    CardRig r(cfg, card);
    r.start();
    r.run_ms(3000);
    r.core.extra_us = 1000000;
    r.body.event(KILO_EVENT_IR_KEY, 0x68);
    r.run_ms(20000);
    double behind_walking = (double)r.body.clock.t / 1e6 - card_newest_s(card, 1);
    r.body.event(KILO_EVENT_IR_KEY, 0x02);
    for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
    r.core.extra_us = 0;
    r.run_ms(20000);
    std::vector<Block> bs;
    CHECK(card_blocks(card, 1, &bs) && !bs.empty());
    const FlightStore& f = r.mind.recorder().flight();
    uint32_t dup = 0, gap = 0, differ = 0;
    for (size_t i = 0; i < bs.size(); i++) {
      if (i > 0 && bs[i].h.seq <= bs[i - 1].h.seq) dup++;
      if (i > 0 && bs[i].h.seq > bs[i - 1].h.seq + 1) gap++;
      uint32_t s = bs[i].h.seq;
      if (f.has(s) && f.sealed(s) && (f.used(s) != bs[i].h.used || bs[i].h.crc32 != ((const kilo_record_block_header_t*)f.block(s))->crc32))
        differ++;
    }
    std::printf("  a card 1 s a call slower: %.1f s behind after 20 s of walking; then %zu blocks on the card, "
                "seq %u..%u, %u written twice, %u gaps, %u unlike RAM\n",
                behind_walking, bs.size(), (unsigned)bs.front().h.seq, (unsigned)bs.back().h.seq, (unsigned)dup,
                (unsigned)gap, (unsigned)differ);
    CHECKF(behind_walking > 3, "%.1f s: the slow card did not fall behind", behind_walking);
    CHECK(dup == 0 && gap == 0 && differ == 0 && bs.front().h.seq <= 1);
    CHECKF((double)r.body.clock.t / 1e6 - card_newest_s(card, 1) < 1.5, "not caught up");
    CHECK(r.core.out_of_order == 0 && r.core.served == r.hand.posted());
  }
  {
    // 64 KB of RAM: four blocks; the card's core 12 s a call
    FakeCard card;
    CardRig r(cfg, card, true, 4 * record::kBlockBytes);
    r.start();
    r.run_ms(3000);
    r.core.extra_us = 12000000;
    r.body.event(KILO_EVENT_IR_KEY, 0x68);
    r.run_ms(30000);
    r.body.event(KILO_EVENT_IR_KEY, 0x02);
    for (int k = 0; k < 400 && r.mind.walker().active(); k++) r.run_ms(20);
    r.core.extra_us = 0;
    r.run_ms(30000);
    // each file's whole blocks (a block the ring took back while it was being written ends its file cut short:
    // its CRC tells the reader, and nothing after it is in that file)
    std::vector<Block> bs;
    uint32_t cut_short = 0;
    for (const std::string& n : names(card, ".krc")) {
      const std::vector<uint8_t>& d = card.files[n];
      size_t at = 0;
      while (at + KILO_RECORD_BLOCK_HEADER_SIZE <= d.size()) {
        kilo_record_block_header_t h;
        std::memcpy(&h, d.data() + at, sizeof h);
        std::vector<Block> one;
        if (h.used < sizeof h || at + h.used > d.size() || !parse_blocks(d.data() + at, h.used, &one)) {
          cut_short++;
          CHECKF(at + h.used >= d.size(), "%s: a bad block before its end", n.c_str());
          break;
        }
        bs.insert(bs.end(), one.begin(), one.end());
        at += h.used;
      }
    }
    uint32_t dup = 0;
    for (size_t i = 1; i < bs.size(); i++) dup += bs[i].h.seq <= bs[i - 1].h.seq;
    std::printf("  64 KB of RAM, the card 12 s a call: %zu whole blocks on the card in %zu files, %u cut short, %u "
                "written twice\n", bs.size(), names(card, ".krc").size(), (unsigned)cut_short, (unsigned)dup);
    // the blocks the RAM lost are recorded by number, and none of them is whole on the card (a CARD record can be lost
    // with its own block: the gap in the numbers is then all there is)
    uint32_t lost = 0, there = 0;
    for (const Block& b : bs)
      for (const auto& c : all<kilo_rec_card_t>(b.recs, KILO_WALK_RECORD_CARD)) {
        if (c.v.event != KILO_CARD_EVENT_BLOCKS_LOST) continue;
        lost += c.v.count;
        for (const Block& x : bs) there += x.h.seq - c.v.first < c.v.count;
      }
    CHECKF(lost > 0 && there == 0, "%u said lost, %u of them on the card", lost, there);
    CHECKF(dup == 0 && !bs.empty() &&
               names(card, ".krc").size() >= 2,
           "%u written twice, %zu files", (unsigned)dup, names(card, ".krc").size());
    CHECK(r.core.out_of_order == 0);
  }
}

// The card taken by another user (a kernel update, a body flash: Moment::card_free false): no save's call goes
// to the card's core meanwhile, a call already there ends first, and after 30 s it is BEHIND, saying by what;
// free again, the save goes on. (The saver driven by hand here, beside a Mind that records.)
void test_saver_card_taken() {
  MindConfig cfg;
  cfg.remote = true;
  FakeCard card;
  CardRig r(cfg, card, false);
  r.start();
  record::Saver::Moment m = {true, true, false, nullptr, nullptr};
  auto run = [&](uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 4) {
      r.pass();
      r.saver.poll(m);
    }
  };
  run(3000);
  CHECK(r.saver.scanned() && card.core_calls > 0);
  // a save under way: the card is taken with a call at the core
  for (int k = 0; k < 2000 && !r.saver.handed(); k++) {
    r.pass();
    r.saver.poll(m);
  }
  CHECK(r.saver.handed());
  m.card_free = false;
  m.taken = "a kernel update";
  run(100);
  uint32_t core = card.core_calls;
  CHECK(!r.saver.handed() && r.hand.free());  // the call under way ended, its result taken
  run(35000);
  CHECKF(card.core_calls == core && r.saver.behind() && r.card_said(KILO_CARD_EVENT_BEHIND, KILO_CARD_WHY_TAKEN),
         "%u calls, behind %d", card.core_calls - core, (int)r.saver.behind());
  m.card_free = true;
  m.taken = nullptr;
  run(3000);
  CHECKF(!r.saver.behind() && card.core_calls > core &&
             (double)r.body.clock.t / 1e6 - card_newest_s(card, 1) < 1.5,
         "behind %d", (int)r.saver.behind());
}

// Boot 25's session: stand, three rear-ups 5 s apart, B6, then the tricks of rows 2 and 3 back to
// back, then the power off at once. With the old saver (a save only after a run's 2 s post-roll and 2 s of
// quiet, the log only at a save's end) the card kept nothing after the last 4 s gap and the log nothing
// after the last whole save. Now what the card holds at the cut reaches to the start of the last move or to
// within about a second of the cut, the log as well.
void test_saver_boot25_session() {
  MindConfig cfg;
  cfg.remote = true;
  FakeCard card;
  CardRig r(cfg, card);
  r.start();
  r.run_ms(5000);
  r.key(0x02);  // B6
  r.run_ms(3000);
  for (int i = 0; i < 3; i++) {  // A1 three times, 5 s apart (205, 210, 215 s)
    r.key(0x42);
    r.run_ms(5000);
  }
  r.key(0x02);  // B6 (221.6 s)
  r.run_ms(2500);
  // rows 3 and 2, each pressed 0.3 s after the one before ended
  const uint16_t keys[] = {0x30, 0x18, 0x7A, 0x10, 0x38, 0x5A};
  uint64_t last_start = 0;
  for (uint16_t k : keys) {
    last_start = r.body.clock.t;
    r.key(k, 20);
    // its trick under way (hi is made in about 2.5 s of 4 ms passes; a key pressed meanwhile would replace it)
    for (int i = 0; i < 1500 && (r.mind.remote().busy() || !r.mind.kilo().now.owner.asked_trick()); i++) r.pass();
    CHECK(r.until_player_free(15000));
    r.run_ms(300);
  }
  logf(r.mind.log(), LogLevel::Info, "the last line before the power goes");
  uint64_t cut = r.body.clock.t;
  card.power_cut();
  double newest = card_newest_s(card, 1);
  std::string log = card_text(card, "kilorec/b00001.log");
  std::printf("  boot 25's session cut %.1f s after the last trick's start: the card's newest record %.2f s before "
              "the cut\n", (double)(cut - last_start) / 1e6, (double)cut / 1e6 - newest);
  CHECKF(newest * 1e6 >= (double)last_start - 1.5e6 || (double)cut / 1e6 - newest < 1.5,
         "the card's newest record %.1f s before the cut, the last move began %.1f s before it",
         (double)cut / 1e6 - newest, (double)(cut - last_start) / 1e6);
  uint32_t upto = r.mind.log().first_seq();  // every line up to the last move's start, with the plays before it
  while (upto < r.mind.log().next_seq() && r.mind.log().start_us() + r.mind.log().get(upto)->t_ms * 1000ull < last_start) upto++;
  CHECKF(upto > 0 && lines_not_in(log, r.mind.log(), upto) == 0, "the log on the card lacks lines: %s", log.substr(log.size() > 400 ? log.size() - 400 : 0).c_str());
  CHECK(r.saver.troubles() == 0);
}

// A card that fails is never silent: each failed call a CARD record (the card: metrics line's troubles=),
// no eye signal (the person beside him can do nothing about it then), and the save tried again (2 s, doubling to 60 s) for as long as it takes; nothing saved for 30 s is BEHIND,
// said with its reason (and again every minute), until a save ends.
void test_saver_failures() {
  MindConfig cfg;
  cfg.remote = true;
  {
    FakeCard card_;
    FakeCard* card = &card_;
    CardRig r(cfg, *card);
    r.body.eyes = true;
    r.start();
    r.run_ms(3000);
    CHECK(r.saver.troubles() == 0);
    card->fail_writes = 1000000;  // the card refuses every write
    r.run_ms(3000);
    CHECKF(r.saver.errors() >= 1 && r.saver.troubles() >= 1 && all<kilo_rec_signal_t>(r.records(), KILO_WALK_RECORD_SIGNAL).size() == r.signals(signals::Signal::Ready),
           "errors %u", (unsigned)r.saver.errors());
    kilo_host_rec_status_t st = {};
    r.saver.fill_status(st);
    CHECKF(st.card_state == KILO_RECORD_CARD_STATE_BACKOFF, "state %u", st.card_state);
    r.run_ms(40000);
    CHECKF(r.saver.behind() && r.card_said(KILO_CARD_EVENT_BEHIND, KILO_CARD_WHY_CALLS_FAIL),
           "behind %d", (int)r.saver.behind());
    st = {};
    r.saver.fill_status(st);
    CHECK(st.card_state == KILO_RECORD_CARD_STATE_BEHIND);
    uint32_t errors = r.saver.errors();
    r.run_ms(200000);
    CHECKF(r.saver.errors() > errors + 2, "%u errors: it keeps trying", (unsigned)r.saver.errors());
    // the card works again: everything is saved at the next try (60 s at most), BEHIND over
    card->fail_writes = 0;
    r.run_ms(62000);
    CHECKF(!r.saver.behind() && r.card_said(KILO_CARD_EVENT_SAVING_AGAIN, KILO_CARD_WHY_NONE) &&
               (double)r.body.clock.t / 1e6 - card_newest_s(*card, 1) < 1.5,
           "behind %d, newest %.1f s old", (int)r.saver.behind(),
           (double)r.body.clock.t / 1e6 - card_newest_s(*card, 1));
  }
  {
    // no quiet moment: the body in a mode of its own (here BOOT) for 40 s. The card once read, the saves go
    // on meanwhile (the card's core makes them); never read, the loop has no moment to read it in: BEHIND,
    // saying what with.
    FakeCard card;
    CardRig r(cfg, card);
    r.start();
    r.run_ms(3000);
    r.body.mode = KILO_MODE_BOOT;
    r.run_ms(40000);
    CHECKF(!r.saver.behind() && (double)r.body.clock.t / 1e6 - card_newest_s(card, 1) < 1.5, "behind %d",
           (int)r.saver.behind());
    FakeCard card2;
    CardRig r2(cfg, card2);
    r2.body.mode = KILO_MODE_BOOT;
    r2.start();
    r2.run_ms(40000);
    CHECKF(r2.saver.behind() && !r2.saver.scanned() &&
               r2.card_said(KILO_CARD_EVENT_BEHIND, KILO_CARD_WHY_NO_MOMENT),
           "behind %d", (int)r2.saver.behind());
    r2.body.mode = KILO_MODE_IDLE;
    r2.run_ms(2000);
    CHECK(!r2.saver.behind());
  }
  {
    // no card at all: nothing touches it, the recorder runs on, and after 30 s it says so
    FakeCard none_;
    FakeCard* none = &none_;
    none->present = false;
    CardRig n(cfg, *none);
    n.start();
    n.run_ms(3000);
    CHECK(!n.saver.scanned() && none->calls == 0 && n.mind.recorder().flight().records() > 100);
    n.run_ms(30000);
    CHECK(n.saver.behind() && n.card_said(KILO_CARD_EVENT_BEHIND, KILO_CARD_WHY_NO_CARD) && n.saver.troubles() >= 1);
  }
}

}  // namespace

// The body's first HELLO lost (on the Pi the SD card's mount stalled the loop 1.5 s right after
// the first HELLO_REQ, and the PL011 dropped the answer): the mind asks again once a second, so
// the HELLO comes and with it the body build and the eyes (caps EYES). The card is not touched
// before the HELLO, so its mount no longer falls on the first exchange.
void test_hello_lost_at_boot() {
  MindConfig cfg;
  cfg.remote = true;
  FakeCard card;
  CardRig r(cfg, card);
  r.body.eyes = true;
  r.body.drop_hellos = 1;
  r.start();
  r.run_ms(800);
  CHECK(!r.mind.link().state().has_hello && card.ready_calls == 0 && !r.mind.guard().eyes_driven());
  r.run_ms(500);  // 1.4 s: asked again at 1 s
  CHECK(r.mind.link().state().has_hello && r.mind.guard().eyes_driven());
  CHECK(r.mind.link().stats().hello_polls == 2 && r.body.count(KILO_MSG_SET_EYES) >= 1);
  r.run_ms(4000);  // then the card (2 s of quiet after the HELLO)
  CHECK(card.ready_calls > 0 && r.saver.scanned());
  CHECK(r.mind.link().stats().hello_polls == 2);  // and no more HELLO_REQ
  {  // no body answering at all: the card waits 3 s, not forever; HELLO_REQ at 1 Hz at most
    FakeCard card2;
    CardRig r2(cfg, card2);
    r2.body.drop_hellos = 1000;
    r2.start();
    r2.run_ms(2800);
    CHECK(card2.ready_calls == 0);
    r2.run_ms(3000);
    CHECK(card2.ready_calls > 0);
    CHECKF(r2.mind.link().stats().hello_polls <= 7, "%u HELLO_REQ in 5.9 s", (unsigned)r2.mind.link().stats().hello_polls);
  }
}

// The boot count a card write leaves (kilo card: kilorec/bN.known, N the highest boot data/ knows): a fresh
// card goes on from it, a card with newer boots of its own than it keeps its own, and deleting every earlier
// boot's recordings leaves it.
void test_saver_boot_count() {
  MindConfig cfg;
  auto boot_on = [&](FakeCard& card, uint32_t delete_all) {
    CardRig r(cfg, card);
    r.start();
    r.run_ms(3000);
    if (delete_all) {
      uint32_t files = 0;
      CHECK(r.saver.request_delete(0xFFFFFFFFu, &files));
      r.run_ms(3000);
    }
    CHECK(r.saver.scanned());
    return r.saver.boot();
  };
  {  // a fresh card, written after boots 1..32: boot 33, then 34
    FakeCard card;
    card.files["kilorec/b00032.known"] = {'x'};
    uint32_t b = boot_on(card, 0);
    CHECKF(b == 33, "a fresh card after boot 32: boot %u", (unsigned)b);
    b = boot_on(card, 1);  // and every earlier boot's recordings deleted in it
    CHECKF(b == 34 && card.has("kilorec/b00032.known"), "boot %u; the count left: %d", (unsigned)b,
           (int)card.has("kilorec/b00032.known"));
  }
  {  // a card with newer boots than the write knew: its own count
    FakeCard card;
    card.files["kilorec/b00032.known"] = {'x'};
    card.files["kilorec/b00040.log"] = {'1', ' ', 'I', ' ', 'x', '\n'};
    uint32_t b = boot_on(card, 0);
    CHECKF(b == 41, "newer boots on the card: boot %u", (unsigned)b);
  }
}

int main() {
  std::printf("  sizeof(Recorder) %zu B, sizeof(Saver) %zu B, sizeof(Mind) %zu B, LogEntry %zu B\n",
              sizeof(record::Recorder), sizeof(record::Saver), sizeof(Mind), sizeof(LogEntry));
  return run_cases("record", {
      CASE(test_flight_store),
      CASE(test_records_from_boot),
      CASE(test_less_is_kept_while_nothing_happens),
      CASE(test_battery_records),
      CASE(test_the_recording_replays),
      CASE(test_choice_and_state_records),
      CASE(test_walk_run),
      CASE(test_trot_runs),
      CASE(test_trick_runs),
      CASE(test_hi_run),
      CASE(test_rear_up_run),
      CASE(test_play_session_log),
      CASE(test_saver),
      CASE(test_saver_during_moves),
      CASE(test_saver_clock_moves_within_a_pass),
      CASE(test_saver_falls_behind),
      CASE(test_saver_card_taken),
      CASE(test_saver_failures),
      CASE(test_saver_boot25_session),
      CASE(test_saver_boot_count),
      CASE(test_hello_lost_at_boot),
  });
}
