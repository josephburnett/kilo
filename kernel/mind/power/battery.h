// battery: the pack, as the mind knows it now (Battery, Kilo::now.battery: state/kilo.h), and the rules
// that judge it: a move's battery (move_min_mv), the marks (BatteryMarks), tired.
#ifndef KILO_MIND_POWER_BATTERY_H
#define KILO_MIND_POWER_BATTERY_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace power {

// A move's battery (spec [battery], [battery.pack.moves]): the lowest pack voltage at rest (RestedBattery)
// the move `move` may start at, by the name the key table and the log use ("hi", "rear_up", "pop"). A
// table holds per move the limit its recorded plays on this pack give (kilo log battery: each play moves it
// halfway toward the spec's move_floor_mv plus that play's dip), how many plays that rests on and the
// move's design they were of. No move starts with the pack at rest below empty (KILO_BATTERY_EMPTY_MV, the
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
  uint16_t unrun_mv = KILO_BATTERY_EMPTY_MV;  // what a move with no entry needs (the spec's: empty)
};
// The spec's table, compiled in (KILO_BATTERY_MOVES_INIT): written after every run from the recordings.
MoveTable spec_moves();
// What a move of design `design` (tricks/model.h move_design) needs in `table`: its limit, never less than
// empty; and the plays the limit rests on (*plays). A move with no entry, or whose entry is of another design
// (the move was redesigned since): the table's unrun_mv, *plays 0.
uint16_t move_min_mv(const MoveTable& table, const char* move, uint16_t design, uint16_t* plays = nullptr);
// The battery at rest every move on a key needs (remote/keys.h key_move, each at its current design): the
// highest move_min_mv of them in `table`. Under it some key's move is refused.
uint16_t keys_need_mv(const MoveTable& table);
// Tired: the one answer to "is the battery low", for the eyes' orange (the guard) and the behaviour's rest
// (behaviour/library.cpp). Tired when the body is in LOW_BATT (`low_mode`), or the pack at rest (`has`,
// `rested_mv`: RestedBattery; none on USB power) is under need_mv + KILO_BATTERY_TIRED_MARGIN_MV (spec
// [battery] tired_margin_mv): just above where the keys' moves would be refused. Once tired (`was`), he
// stays so until the body is out of LOW_BATT and the pack at rest reaches KILO_BATTERY_TIRED_CLEAR_MV more,
// or there is no reading. `need_mv`: keys_need_mv.
bool tired(bool was, bool low_mode, bool has, uint16_t rested_mv, uint16_t need_mv);
// The pack at rest under which he becomes tired, and at or above which he stops being so.
inline uint32_t tired_under_mv(uint16_t need_mv) { return (uint32_t)need_mv + KILO_BATTERY_TIRED_MARGIN_MV; }
inline uint32_t tired_clear_mv(uint16_t need_mv) { return tired_under_mv(need_mv) + KILO_BATTERY_TIRED_CLEAR_MV; }
// A refusal's why, for the log: "battery 7000 mV at rest (needs 7400: no play on this pack)", "... (needs
// 6376: 3 plays on this pack)"; " at rest" when mv is RestedBattery's.
void battery_refusal(char* out, uint32_t cap, uint16_t mv, bool at_rest, uint16_t need, uint16_t plays);

// The pack at rest (Battery keeps one; at a wall the guard
// backed Kilo off, then the behaviour runner's low-battery branch laid him
// down in REST: lying still he read 7408 mV, above the 20 % mark of
// 7300 mV, so the reading that tripped it was most likely the sag while
// the legs moved). Moving legs only pull the pack's voltage down, and it
// comes back within about a second once they stop or between steps, so
// the highest reading of the last kWindowS is what the pack holds at rest,
// give or take its drain over those seconds (about 30 mV at
// 90 mV a minute). Kept as the highest reading of each second, for the last
// kWindowS seconds. A body on USB power (NO_BATTERY) or no reading for
// kWindowS: none. During a walk that never pauses for kWindowS the
// estimate is the walk's lightest moment, still a little low.
//
// Every mark of [battery] judges it (Battery). What shows the reading (kilo
// status, the metrics' mv=, the trend) keeps the raw reading.
// (its window and the trend's numbers: spec [loops.battery])
class RestedBattery {
 public:
  static constexpr uint32_t kWindowS = KILO_LOOP_BATTERY_RESTED_WINDOW_S;

  // A TELEMETRY at now_us: its reading (0: none), or USB power (none at all: everything forgotten).
  void add(uint64_t now_us, uint16_t mv, bool no_battery);
  // The highest reading of the last kWindowS seconds; false if none.
  bool mv(uint64_t now_us, uint16_t* out) const;

 private:
  uint16_t max_[kWindowS] = {};   // by second (now_s % kWindowS), 0: none
  uint32_t sec_[kWindowS] = {};   // ... which second it holds
};

// BatteryTrend: the pack's voltage over the last half hour, from TELEMETRY, so
// that one can compare how fast it falls awake and asleep (Kilo has
// no current sensor: the voltage's slope is the only measure of the draw
// there is).
//
// Every reading Battery takes (the body's filtered reading) goes into a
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
 public:
  static constexpr uint64_t kBucketUs = KILO_LOOP_BATTERY_TREND_SAMPLE_S * 1000000ull;   // one sample: the mean of 10 s of TELEMETRY
  static constexpr uint32_t kSamples = KILO_LOOP_BATTERY_TREND_SAMPLES;
  static constexpr uint32_t kMinSamples = KILO_LOOP_BATTERY_TREND_MIN_SAMPLES;
  static constexpr uint64_t kSettleUs = KILO_LOOP_BATTERY_TREND_SETTLE_S * 1000000ull;  // a segment's slope leaves this out
  static constexpr uint32_t kSegments = KILO_LOOP_BATTERY_TREND_SEGMENTS;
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
  uint32_t n_seg_ = 0;
};

// The battery percent on the resting curve (spec [battery] curve_mv, curve_pct, interpolated and clamped):
// a reading to show, never a mark.
double battery_percent(uint16_t mv);

// The marks the pack at rest is judged against (spec [battery]), in mV: what Kilo's pack is.
struct BatteryMarks {
  uint16_t empty_mv;        // curve_mv's first point: no move by name under it; at or under it he winds down
  uint16_t need_mv;         // what every move on a key needs (keys_need_mv)
  uint16_t tired_mv;        // tired under it (tired_under_mv)
  uint16_t clear_mv;        // ... until it (tired_clear_mv)
  uint16_t flash_min_mv;    // a body flash or a kernel update refused under it
  uint16_t measure_min_mv;  // the self-measurement refused under it
};
BatteryMarks battery_marks(const MoveTable& table);

// The battery now (spec now_battery), one owner: every reading of the board's stream goes in here, and
// everything that asks about the pack reads it (the eyes, the behaviour, a move's refusal, the flash and
// update refusal, the self-measurement, the metrics, the trend, the warnings). Each entry point judges
// the whole of it again (judge: the pack at rest against the marks, the tired latch, the level) and says
// whether that changed since recorded(): the Mind records it then (the BATTERY record).
//   level   USB on USB power; else EMPTY at or under empty, or after the board's CRITICAL trip (until it
//           starts again); TIRED while tired; OK with a reading; UNKNOWN without one.
//   tired   power::tired on the pack at rest and the board's LOW_BATT mode.
// The last reading is kept across a board restart (what the warnings say of a supply that gave out); the
// board's own LOW_BATT and CRITICAL go with its restart.
class Battery {
 public:
  // marks: Kilo's (state/kilo.h Body::battery), which outlive it.
  explicit Battery(const BatteryMarks& marks);
  // A TELEMETRY: its reading (0: none), USB power, the board's mode.
  bool on_telemetry(uint64_t now_us, const kilo_telemetry_t& t);
  // An EVENT: LOW_BATTERY CRITICAL (the board goes limp until a restart).
  bool on_event(uint64_t now_us, const kilo_event_t& e);
  // The board started again.
  bool on_reboot(uint64_t now_us);
  // Once a pass: the pack at rest's window moves on with time.
  bool tick(uint64_t now_us);
  // The power state changed (sleep.h State, as BatteryTrend takes it): the trend's segment ends.
  void power_state(uint64_t now_us, uint8_t state);
  // The state as recorded: changed() says whether it moved since the last recorded().
  bool changed() const;
  void recorded() { rec_ = now_; }
  const kilo_now_battery_t& last_recorded() const { return rec_; }

  const kilo_now_battery_t& now() const { return now_; }
  const BatteryMarks& marks() const { return marks_; }
  bool usb() const { return usb_; }  // the last TELEMETRY said USB power (no pack to read)
  bool tired() const { return now_.tired != 0; }
  uint8_t level() const { return now_.level; }
  // The pack at rest; false if none (no reading for RestedBattery::kWindowS, or USB power).
  bool rested_mv(uint16_t* mv) const;
  // The pack a rule judges: at rest (*at_rest true), else the last reading; false: no reading at all.
  bool judge_mv(uint16_t* mv, bool* at_rest) const;
  uint16_t reading_mv() const { return now_.reading_mv; }  // 0: none yet
  uint16_t min_mv() const { return min_mv_; }              // the lowest reading since the start, 0: none
  const BatteryTrend& trend() const { return trend_; }

 private:
  bool judge(uint64_t now_us);

  const BatteryMarks& marks_;
  kilo_now_battery_t now_ = {};
  kilo_now_battery_t rec_ = {};
  RestedBattery rested_;
  BatteryTrend trend_;
  uint8_t trend_state_ = 0;
  uint16_t min_mv_ = 0;
  bool usb_ = false;
};

}  // namespace power
}  // namespace kilo

#endif
