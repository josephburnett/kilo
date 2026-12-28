// lag: how late, how noisy and how far off his sources are against each other, measured from a recording: the numbers of
// [sources] (protocol/model.toml), which the checks on Kilo (cross/checks.h) are told. The laptop's only.
//
// One way for every two sources that say the same thing. A source says something changed by so much between two moments
// (Pair::seen); the other says how much that should have been, had the first been late by each of a row of lags
// (Pair::said). The lag is the one at which the two are most alike (their correlation, then likest() for the part of a
// step), found for each part of the recording by itself: the middle of the parts' is the answer and their spread is how
// well it is known. At that lag the line through the two gives the scale, what the source adds by itself, and what is
// left: its noise. A part in which nothing moved, or in which the two are not alike at any lag, says nothing.
//
// Reads TELEMETRY, IMU_RAW, JOINTS, POSE, SET_HEAD, MOTION, FRAME and BATTERY_RAW. What the others say comes from the
// checks' own code (cross/). The numbers are [loops.cross]'s.
#ifndef KILO_MIND_LEARN_LAG_H
#define KILO_MIND_LEARN_LAG_H
#include <vector>
#include "learn/stats.h"
#include "record/reader.h"
#include "state/kilo.h"

namespace kilo {
namespace learn {

// Where two sources are most alike, of the comparisons from..to: the place among the lags with its fraction, and the correlation
// there. The place is the lag of the largest correlation; the part of a step beyond it is how much of the way to the next lag
// what is seen still lacks, by least squares. A lag that is one of the row comes out as it is; one between two of them to within
// a sixth of the square of how far a wave turns in a step (radians): 0.04 ms for a cycle of 50 ticks. NAN: none known, or it is the
// first or the last lag: the likest may lie beyond.
// (Not a parabola through the correlations: the ends of the comparisons put its top 0.05 ms off a lag of the row, and on recordings
// what it said moved with where the row began: over 1 ms in 9 of 45 pairs and 3.8 at worst, where this does in 2 and 1.1.)
struct Likest {
  double at = NAN, corr = NAN;
};
Likest likest(const std::vector<Values>& said, const Values& seen, size_t from, size_t to);

struct Pair {
  const char* name;     // "gyro roll"
  const char* source;   // the source whose lag it is ([stream_sources]) ...
  const char* against;  // ... and what it is held to
  const char* unit;
  double told_ms;       // the model's lag (NAN: it has none)
  Values at_s;                // when each comparison ended, on the mind's clock
  Values seen;
  std::vector<Values> said;   // by lag (lags()), by comparison; NAN: not known
};
Values lags(const ModelNumbers& n);  // ms

struct Lag {
  int n = 0, parts = 0;          // comparisons; the parts that gave a lag
  double lag_ms = NAN, pm_ms = NAN;  // NAN: too few parts
  // at the lag found, else at the model's, else at none: seen = scale x said + offset, give or take noise
  double corr = NAN, scale = NAN, offset = NAN, noise = NAN;
  double moved = NAN;            // rms of what was seen
  double worst = 0, worst_at_s = NAN;  // the comparison furthest from the line
};
Lag lag_of(const Pair& p, const ModelNumbers& n);

// Every pair the recording has something of; one with nothing to compare has n 0. motions: how its pictures moved, for a
// recording with none of that (MOTION), worked out from the pictures themselves.
std::vector<Pair> pairs(const recording::Recording& r, const state::Body& body, const std::vector<kilo_rec_motion_t>& motions = {});

// A source by itself while nothing moves it: its middle and its noise from one reading to the next.
struct Quiet {
  const char* name;
  const char* source;
  const char* unit;
  int n = 0;
  double middle = NAN, noise = NAN;
};
std::vector<Quiet> quiets(const recording::Recording& r, const state::Body& body);

}  // namespace learn
}  // namespace kilo

#endif
