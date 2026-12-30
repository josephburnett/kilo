// floor: what the distance sensor reads of a floor it looks down at, measured from a recording: the numbers of
// [model.sensor] that the one rule of the floor's echo goes by (state/view.h floor_echo). The laptop's only.
//
// What it reads: every new reading of the sensor taken while he stood in the standing posture (his legs put out as that
// posture has them, by the board's own word before and after), his body as near level as it has it, with the beam
// looking down at the floor (learn/gathered.h Sounded: where the keys had the head as
// late as the servos follow, his attitude, how high he stood), that came from where a floor can answer from at all: no
// nearer than [loops.floor] band's share of where the cone's near rim meets the floor, no further than its second number
// times where the axis does. The owner's measuring run for it is the slow nod (`kilo measure nod`), on a floor with
// nothing near.
//
// The rule: a reading of late + high / sin(down + answer). The two numbers that leave least of the readings (the mean
// distance: a weak echo is timed some waves late, and the squares would follow those) are the boot's; their spread is
// over the looks down drawn again. The window: within what of the rule all but [loops.floor] band_pct of the readings
// lay, either side.
//
// What the readings can tell apart, and what not. They give one curve, the reading against how steeply the beam looked.
// Its level is told well. Its slope tells `answer` only where the beam looked down over span_min_deg or more, and then
// only by this rule's form: the part of the cone that answers, the sensor's own zero, and its place in the head (how
// high it is with the head down) each move the curve alike over the angles a neck reaches. So `late` holds all three,
// and where on the floor an echo came from is not learned.
#ifndef KILO_MIND_LEARN_FLOOR_H
#define KILO_MIND_LEARN_FLOOR_H
#include <vector>
#include "learn/gathered.h"
#include "learn/stats.h"

namespace kilo {
namespace learn {

struct FloorRule {
  double answer = 0, late = 0;  // [model.sensor] floor_answer_deg, floor_late_mm
  static FloorRule of(const ModelNumbers& n) { return {n.model.sensor.floor_answer_deg, n.model.sensor.floor_late_mm}; }
};

// One reading that counts.
struct FloorHeard {
  double at_us, mm;
  double down, high;  // the beam: degrees below level, and how high above the floor it left
  int look = 0;       // which look down it is of: one further than [loops.floor] gap_s from the one before begins a new one
};

struct FloorSeen {
  std::vector<FloorHeard> heard;
  int looked = 0;                // new readings taken standing with the beam at the floor, whatever they read
  int looks = 0;
  double down_lo = NAN, down_hi = NAN;  // how steeply the beam looked over those that count, all but [loops.floor] band_pct of them at each end
};

struct FloorFit {
  bool any = false;              // false: too few readings
  bool told_answer = false;      // the beam looked down over enough for the slope to tell it; else it is the model's
  FloorRule is, sd;              // sd NAN: not told, or fewer than three looks
  double under = NAN, over = NAN;  // mm: all but band_pct of the readings lay no further below and above the rule
  double left_mm = NAN;          // the mean distance of a reading from the rule
  double left_model_mm = NAN;    // ... and from the model's rule
  double tied = NAN;             // how the two numbers go together over the draws, -1 to 1
};

FloorSeen floor_seen(const Gathered& g);
FloorFit floor_fit(const state::Body& body, const FloorSeen& seen);
// What a rule leaves of the readings: the mean distance, mm; NAN: none.
double floor_leaves(const state::Body& body, const FloorSeen& seen, const FloorRule& rule);

}  // namespace learn
}  // namespace kilo

#endif
