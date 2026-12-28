// pack: what the recordings teach of the battery: the pack at rest before a moment, what a play took from it, the
// battery each move needs, how fast he empties it in each state, and how far each state draws its reading down
// ([battery.draw], which the mind predicts the reading by: power/draw.h).
//
// Reads, of a whole recording, what the mind's own stages make of it (kernel/host/core/pack.cpp runs them): each
// TELEMETRY's battery reading, what draws on the pack (power/draw.h load_of), whether the servos are on, and the pack at
// rest (power/battery.h: as he recorded it, BATTERY, or as battery_now makes it of an older recording). Its numbers are
// [loops.pack]'s. What was read in maintenance (the charger's as much as the pack's) teaches nothing.
#ifndef KILO_MIND_LEARN_PACK_H
#define KILO_MIND_LEARN_PACK_H
#include <stdint.h>
#include <array>
#include <string>
#include <vector>
#include "learn/numbers.h"
#include "learn/stats.h"
#include "power/draw.h"
#include "record/plays.h"

namespace kilo {
namespace learn {

using power::kLoads;
constexpr int kLevels = sizeof kSpec.loops.pack.level_mv / sizeof kSpec.loops.pack.level_mv[0] + 1;  // 0: the full pack, then down

inline int64_t play_after_us() { return (int64_t)(numbers().loops.pack.play_after_s * 1e6); }  // a play's draw shows until this long after its end

struct PackReading {
  int64_t t_us;
  uint16_t mv;        // 0: none (USB power, no reading)
  uint8_t load;       // enum pack_load
  bool servos;
};
struct PackRest {
  int64_t t_us;
  uint16_t mv;        // from then on; 0: none
};

class Pack {
 public:
  // recorded: the rests are the mind's own.
  Pack(std::vector<PackReading> readings, std::vector<PackRest> rests, bool recorded, std::vector<recording::Span> maintenance);
  const std::vector<PackReading>& all() const { return all_; }
  const std::vector<PackReading>& pack() const { return pack_; }  // those that read the pack, outside maintenance
  bool recorded() const { return recorded_; }
  // The pack at rest just before t_us; 0: not known, or it rests on readings of maintenance.
  uint16_t at(int64_t t_us) const;
  // The recording holds what that rests on: a record before it, or its window of readings (or the boot's start).
  bool covers(int64_t t_us, bool boot_start) const;
  int64_t maintenance_from() const;  // the first maintenance (INT64_MAX: none): a pack charged since no longer falls with time
  bool serviced(int64_t t_us) const;

 private:
  std::vector<PackReading> all_, pack_;
  std::vector<PackRest> rests_;
  bool recorded_;
  std::vector<recording::Span> maintenance_;
};

// ---- what a play took ---------------------------------------------------------------------------------------------
// The pack at rest before it less the lowest reading from its start to play_after_s after its end, or to the next
// move's start if that is sooner.
enum class DipWhy : uint8_t { Known, NoRest, NotCovered, EndsEarly, NoReading };
struct Dip {
  DipWhy why = DipWhy::NoRest;
  uint16_t rested_mv = 0, low_mv = 0;
  int64_t low_us = 0, until_us = 0;
  bool cut = false;  // the next move cut it short
};
Dip dip_of(const Pack& p, int64_t begin_us, int64_t end_us, int64_t next_us, bool boot_start);  // next_us kNoTime: none

// The battery a move needs (power/battery.h move_min_mv): from empty, halfway toward the floor and the dip with each play
// (rounded up).
inline int limit_after(int limit_mv, int dip_mv, int floor_mv) { return (limit_mv + floor_mv + dip_mv + 1) / 2; }
struct Need {
  std::string move;
  int limit_mv = 0, plays = 0, design = 0, first_boot = 0, last_boot = 0;
  int64_t last_ms = 0;
};
struct Taken {
  std::string move;
  int boot = 0;
  int64_t t_us = 0;
  int dip_mv = 0, design = 0;
  int design_now = 0;      // the move's (tricks/model.h move_design); 0: no move the battery judges by its name
  bool whole = false;      // it had the move's hardest part: ran to its end, or past the frame of its peak load
};
enum class NotCounted : uint8_t { Counted, NotJudged, NotWhole, OtherDesign, BeforeThePack, Already };
// The plays (in time order) put to the table, each one's limit after it. Entries of another design than their move's are
// the caller's to drop.
struct Counted {
  NotCounted why = NotCounted::Counted;
  int limit_mv = 0;
  int before_mv = 0;  // the limit it met; 0: the first of its move
};
std::vector<Counted> count(std::vector<Need>* table, const std::vector<Taken>& plays, int floor_mv, int empty_mv, int since_boot);

// ---- how fast he empties it ---------------------------------------------------------------------------------------
double charge_pct(double mv);  // by the spec's curve ([battery] curve_mv, curve_pct)

struct Spell {
  uint8_t load;
  double start_s, span_s;      // since the mind's start
  int first_mv, last_mv;       // the pack at rest a window into it (the first all its own), and at its end
  double mv_per_min;           // its fall
};
struct BootCharge {
  double span_s = 0;
  struct Point {
    double t_s;                // since the mind's start
    int mv;                    // the pack at rest
    std::array<double, kLoads> spent;  // s in each state so far
  };
  std::vector<Point> points;
  std::vector<double> servo_steps;     // s: when the servos' power changed (the reading steps there)
  std::vector<Spell> spells;
};
// False: nothing to read.
bool charge_of(const Pack& p, int64_t start_us, BootCharge* out);

// Each step's fall = its state's fall on a full pack x its level's factor, over every step of every boot together: the
// pack falls faster for the same work the emptier it is, and the states are not spread evenly over its charge.
struct Charge {
  bool enough = false;
  int used = 0;                                    // the states fitted
  std::array<bool, kLoads> fitted{};
  std::array<double, kLoads> seconds{}, full_s{}, untold_s{};  // over the steps; on a full pack; at a level whose factor is not told
  std::array<double, kLoads> mv_per_min{}, mv_per_min_sd{};    // sd NAN: too few boots
  std::array<std::array<int, 3>, kLoads> quartiles{};          // of the pack over its seconds, mV
  std::array<bool, kLevels> told{};
  std::array<double, kLevels> factor{}, factor_sd{}, spec{};   // spec: the curve's own steepness, against the full pack's
  double left_out_s = 0;                           // of steps across a change of the servos' power
  int widest_mv = 0, curve_span_mv = 0;
  bool curve_enough = false;
};
Charge charge(const std::vector<BootCharge>& boots);

// ---- how far each state draws the reading down ----------------------------------------------------------------------
// The reading = a line that may bend every drift_s (the charge, and how the pack comes back) less each state's sag through
// the board's filter, by least squares over each boot; the sums of one boot, which add up over boots.
struct SagSums {
  std::array<std::array<double, kLoads>, kLoads> xx{};
  std::array<double, kLoads> xy{}, seconds{};
  double yy = 0, n = 0;
};
SagSums sag_of(const Pack& p);
struct Sag {
  int boots = 0;                                   // with something drawn
  std::array<double, kLoads> seconds{}, mv{}, sd{};  // LIMP is what the others are held against; sd NAN: too few boots
  std::array<bool, kLoads> known{};
  double rms = NAN, rms_without = NAN;             // what is left of the readings about the line, mV, with the sags and without
};
Sag sag(const std::vector<SagSums>& boots);
// What is left of a boot's readings about its line with these sags taken off: the sum of the squares, mV^2.
double sag_leaves(const SagSums& boot, const std::array<double, kLoads>& mv);

}  // namespace learn
}  // namespace kilo

#endif
