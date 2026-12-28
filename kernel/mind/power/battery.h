// battery: the pack as the mind knows it now (Battery, Kilo::now.battery), made by the stage battery_now
// (protocol/streams.toml) of every TELEMETRY and of what the board said of its supply besides (BoardSaid), and
// the rules that judge it: a move's battery (move_min_mv), the marks (BatteryMarks), tired. Its numbers: spec
// [battery] and [loops.battery], as the body it is given has them.
#ifndef KILO_MIND_POWER_BATTERY_H
#define KILO_MIND_POWER_BATTERY_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "state/reading.h"

namespace kilo {
namespace state {
struct Body;
}
namespace power {

// A move's battery (spec [battery], [battery.pack.moves]): the lowest pack voltage at rest (RestedBattery)
// the move `move` may start at, by the name the key table and the log use ("hi", "rear_up", "pop"). A
// table holds per move the limit its recorded plays on this pack give (kilo log battery: each play moves it
// halfway toward the spec's move_floor_mv plus that play's dip), how many plays that rests on and the
// move's design they were of. No move starts with the pack at rest below empty (the
// resting curve's first point): the cells must not sit discharged.
struct MoveLimit {
  const char* name;
  uint16_t limit_mv;
  uint16_t plays;
  uint16_t design;
};
// A table of them: the mind judges by the one its MindConfig gives (MindConfig::battery_moves), on Kilo
// spec_moves(); the host tests give theirs.
struct MoveTable {
  const MoveLimit* moves;
  uint32_t n;
  uint16_t unrun_mv = 0;  // what a move with no entry needs (0, as anything under it: empty)
};
// The spec's table, compiled in (spec [battery.pack.moves]): written after every run from the recordings.
MoveTable spec_moves();
// What a move of design `design` (tricks/model.h move_design) needs in `table`: its limit, never less than
// empty; and the plays the limit rests on (*plays). A move with no entry, or whose entry is of another design
// (the move was redesigned since): the table's unrun_mv, *plays 0.
uint16_t move_min_mv(const MoveTable& table, uint16_t empty_mv, const char* move, uint16_t design,
                     uint16_t* plays = nullptr);
// The battery at rest every move on a key needs (remote/keys.h key_move, each at its current design): the
// highest move_min_mv of them in `table`. Under it some key's move is refused.
uint16_t keys_need_mv(const MoveTable& table, uint16_t empty_mv);
// The marks the pack at rest is judged against (spec [battery]), in mV: what Kilo's pack is.
struct BatteryMarks {
  uint16_t empty_mv;        // curve_mv's first point: no move by name under it; at or under it he winds down
  uint16_t need_mv;         // what every move on a key needs (keys_need_mv)
  uint16_t tired_mv;        // tired under it: tired_margin_mv above need_mv
  uint16_t clear_mv;        // ... until it: tired_clear_mv more
  uint16_t flash_min_mv;    // a body flash or a kernel update refused under it
  uint16_t measure_min_mv;  // the self-measurement refused under it
};
BatteryMarks battery_marks(const ModelNumbers& n, const MoveTable& table);

// Tired: the one answer to "is the battery low", for the eyes' orange (the guard) and the behaviour's rest
// (behaviour/library.cpp). Tired when the body is in LOW_BATT (`low_mode`), or the pack at rest (`has`,
// `rested_mv`: RestedBattery; none on USB power) is under tired_mv: just above where the keys' moves would be
// refused. Once tired (`was`), he stays so until the body is out of LOW_BATT and the pack at rest reaches
// clear_mv, or there is no reading.
bool tired(bool was, bool low_mode, bool has, uint16_t rested_mv, const BatteryMarks& m);
// A refusal's why, for the log: "battery 7000 mV at rest (needs 7400: no play on this pack)", "... (needs
// 6376: 3 plays on this pack)"; " at rest" when mv is RestedBattery's.
void battery_refusal(char* out, uint32_t cap, uint16_t mv, bool at_rest, uint16_t need, uint16_t plays);

// What is a reading of the pack, for everything that goes by one (the draw's stages, the run card's lowest, the bounds, what
// the plays teach). TELEMETRY's: there is one, and the board does not say it has no battery (USB power, or a conversion of
// its reference taken for the pack).
inline bool reads_pack(const kilo_telemetry_t& t) { return t.batt_mv != 0 && (t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY) == 0; }
// BATTERY_RAW's: its two counts are of two inputs. Where a conversion was late (the board's first after a start, or its
// tick's wrap) both are of the same one, the pack or the reference, and neither can be told from the other.
inline bool reads_pack(const kilo_battery_raw_t& r, const ModelNumbers& n) {
  const int apart = r.pack_counts > r.supply_counts ? r.pack_counts - r.supply_counts : r.supply_counts - r.pack_counts;
  return r.pack_counts != 0 && apart > n.loops.battery.one_input_counts;
}

// The pack at rest (Battery keeps one; at a wall the guard
// backed Kilo off, then the behaviour runner's low-battery branch laid him
// down in REST: lying still he read 7408 mV, above the 20 % mark of
// 7300 mV, so the reading that tripped it was most likely the sag while
// the legs moved). Moving legs only pull the pack's voltage down, and it
// comes back within about a second once they stop or between steps, so
// the highest reading of the last window_s is what the pack holds at rest,
// give or take its drain over those seconds (about 30 mV at
// 90 mV a minute). Kept as the highest reading of each second, for the last
// window_s seconds. A body on USB power (NO_BATTERY) or no reading for
// window_s: none. During a walk that never pauses for window_s the
// estimate is the walk's lightest moment, still a little low.
//
// Every mark of [battery] judges it (Battery). What shows the reading (kilo
// status, the metrics' mv=, the trend) keeps the raw reading.
// (its window: spec [loops.battery] rested_window_s)
class RestedBattery {
 public:
  static constexpr uint32_t kMaxS = 60;  // the longest window there is room for

  explicit RestedBattery(uint32_t window_s) : window_s_(window_s < kMaxS ? window_s : kMaxS) {}
  // A TELEMETRY at now_us: its reading (0: none), or USB power (none at all: everything forgotten).
  void add(uint64_t now_us, uint16_t mv, bool no_battery);
  // The highest reading of the last window_s seconds; false if none.
  bool mv(uint64_t now_us, uint16_t* out) const;

 private:
  uint32_t window_s_;
  uint16_t max_[kMaxS] = {};   // by second (now_s % kMaxS), 0: none
  uint32_t sec_[kMaxS] = {};   // ... which second it holds
};

// BatteryTrend: the pack's voltage over the last half hour, from TELEMETRY, so
// that one can compare how fast it falls awake and asleep (Kilo has
// no current sensor: the voltage's slope is the only measure of the draw
// there is).
//
// Light sleep keeps it (sleep.h). Every reading (the body's filtered one) goes into a
// 10 s bucket; each full bucket is one sample: its mean and the power
// state it was taken in. The last kSamples samples (30 min) stay.
//
// trend(): the least-squares slope in mV per minute over the samples of
// the last window, in tenths (-84 is -8.4 mV/min), or kNoTrend with fewer
// than kMinSamples. Segments: a stretch of one power state; when it ends
// its slope is kept (the last kSegments), measured from kSettleUs after
// the state began, because the voltage jumps when the load changes (it
// sags under load and climbs back after) and that jump is not the drain.
class BatteryTrend {
  static constexpr ModelNumbers::Loops::Battery kNumbers{};  // (they size the memory below)
 public:
  static constexpr uint64_t kBucketUs = kNumbers.trend_sample_s * 1000000ull;   // one sample: the mean of 10 s of TELEMETRY
  static constexpr uint32_t kSamples = kNumbers.trend_samples;
  static constexpr uint32_t kMinSamples = kNumbers.trend_min_samples;
  static constexpr uint64_t kSettleUs = kNumbers.trend_settle_s * 1000000ull;  // a segment's slope leaves this out
  static constexpr uint32_t kSegments = kNumbers.trend_segments;
  static constexpr int32_t kNoTrend = 0x7FFFFFFF;

  struct Sample {
    uint32_t t_s;   // the clock's seconds at the bucket's end
    uint16_t mv;    // the bucket's mean
    uint8_t state;  // the power state (sleep.h State) it was taken in
  };
  struct Segment {
    uint8_t state;
    uint32_t start_s, end_s;
    uint16_t first_mv, last_mv;  // the first and last sample in it
    int32_t slope_x10;           // mV/min x 10 after kSettleUs; kNoTrend if too short
  };

  // A reading at now_us in power state `state`. 0 mV (no reading) is skipped.
  void add(uint64_t now_us, uint16_t mv, uint8_t state);
  // The power state changed at now_us: the running segment ends.
  void state_changed(uint64_t now_us, uint8_t state);

  // mV/min x 10 over the samples of the last window_s seconds (any state).
  int32_t trend(uint64_t now_us, uint32_t window_s) const;
  // ... over the running segment, after its first kSettleUs.
  int32_t segment_trend() const;
  uint32_t samples() const { return n_; }
  const Sample& sample(uint32_t i) const;  // 0 = the oldest kept
  uint32_t ended() const { return ended_; }  // segments that ended since the start
  uint32_t segments() const { return n_seg_; }
  const Segment& segment(uint32_t i) const { return seg_[i]; }  // 0 = the most recent finished one

 private:
  int32_t slope(uint32_t from_s, uint32_t to_s, bool any_state, uint8_t state) const;

  Sample ring_[kSamples] = {};
  uint32_t head_ = 0, n_ = 0;     // the oldest sample's slot, samples kept
  uint64_t bucket_end_us_ = 0;    // 0: no bucket open
  uint32_t bucket_sum_ = 0, bucket_n_ = 0;
  uint8_t bucket_state_ = 0;
  // the running segment
  uint8_t cur_state_ = 0;
  uint32_t cur_start_s_ = 0;
  Segment seg_[kSegments] = {};
  uint32_t n_seg_ = 0, ended_ = 0;
};

// A segment as it is recorded (PACK_STRETCH).
kilo_rec_pack_stretch_t record(const BatteryTrend::Segment& s, bool asleep);

// What the board says of its supply besides TELEMETRY: its EVENTs and its starts, held by the Mind.
struct BoardSaid {
  uint64_t at_us = 0;        // the mind's clock now: the pack at rest's window moves on with time
  bool critical = false;     // EVENT LOW_BATTERY CRITICAL since the board's start (it goes limp until a restart)
  uint32_t started_at = 0;   // the readings there were when the board started last: its mode in them is over
};

// The pack as it is now. What the mind makes of it is recorded when it changes (record(): PACK_STATE); the board's words
// and the reading are its own, in its frames.
struct PackNow {
  uint8_t level = KILO_PACK_LEVEL_UNKNOWN;  // enum pack_level
  bool tired = false, board_low = false, board_critical = false;
  uint16_t rested_mv = 0;   // 0: none
  uint16_t reading_mv = 0;  // the last one, kept across a board restart; 0: none
};
kilo_rec_pack_state_t record(const PackNow& now);
bool differs(const kilo_rec_pack_state_t& a, const kilo_rec_pack_state_t& b);

// The battery now, one owner: everything that asks about the pack reads it (the eyes, the
// behaviour, a move's refusal, the flash and update refusal, the self-measurement, the metrics, the trend, the
// warnings).
//   level   USB on USB power; else EMPTY at or under empty, or after the board's CRITICAL trip (until it
//           starts again); TIRED while tired; OK with a reading; UNKNOWN without one.
//   tired   power::tired on the pack at rest and the board's LOW_BATT mode.
// The last reading is kept across a board restart (what the warnings say of a supply that gave out); the
// board's own LOW_BATT and CRITICAL go with its restart.
class Battery {
 public:
  // marks: Kilo's (state/kilo.h Body::battery), which outlive it.
  Battery(const ModelNumbers& n, const BatteryMarks& marks);
  // The reading and what the board said, as they are now: a new reading is taken, and the whole of it judged.
  void step(const state::Reading& r, const BoardSaid& said);

  const PackNow& now() const { return now_; }
  const BatteryMarks& marks() const { return marks_; }
  bool usb() const { return usb_; }  // the last TELEMETRY said USB power (no pack to read)
  uint32_t readings() const { return readings_; }  // so far (0 mV and USB power are none)
  bool tired() const { return now_.tired; }
  uint8_t level() const { return now_.level; }
  // The pack at rest; false if none (no reading for rested_window_s, or USB power).
  bool rested_mv(uint16_t* mv) const;
  // The pack a rule judges: at rest (*at_rest true), else the last reading; false: no reading at all.
  bool judge_mv(uint16_t* mv, bool* at_rest) const;
  uint16_t reading_mv() const { return now_.reading_mv; }  // 0: none yet
  uint16_t min_mv() const { return min_mv_; }              // the lowest reading since the start, 0: none

 private:
  const BatteryMarks& marks_;
  PackNow now_;
  RestedBattery rested_;
  uint32_t seen_ = 0;  // the reading taken last
  uint32_t readings_ = 0;
  uint16_t min_mv_ = 0;
  bool usb_ = false;
};

// The stage. battery: what it made last.
void battery_now(const state::Body& body, const state::Reading& reading, const BoardSaid& said, Battery* battery);

}  // namespace power
}  // namespace kilo

#endif
