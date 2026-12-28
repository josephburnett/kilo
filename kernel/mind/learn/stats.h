// stats: what every fit of the laptop's (learn/) counts with: middles, spreads and lines. One definition of each.
// NAN is "not known" throughout learn/.
#ifndef KILO_MIND_LEARN_STATS_H
#define KILO_MIND_LEARN_STATS_H
#include <math.h>
#include <vector>

namespace kilo {
namespace learn {

constexpr double kPi = 3.14159265358979323846;
inline double radians(double deg) { return deg * (kPi / 180); }

using Values = std::vector<double>;

// To `digits` decimals, a tie as the exact number lies. A result is rounded once, to what its source can tell, and
// what is worked out from it further uses the rounded one, so that a table's columns add up.
double rounded(double v, int digits);

double mean(const Values& v);    // NAN: none
double sd(const Values& v);      // over one less than their number; NAN: under two
double median(Values v);         // the mean of the middle two; NAN: none
// The spread of white noise as the median says it (1.4826 x the median distance from the median): one wild value
// does not move it.
double robust_sd(const Values& v);
constexpr double kMedianSd = 1.2533;  // a median's own spread is this times the values' over the root of their number

// y = a + b x by least squares.
struct Line {
  bool any = false;  // false: under three points, or x all one
  double a = 0, b = 0, b_se = 0, rms = 0;
};
Line line(const Values& x, const Values& y);
// The same twice more without what lies further off than three times the rms, or `least` where that is larger.
Line robust_line(Values x, Values y, double least);

// y = slope x + at0 by weighted least squares.
struct Weighted {
  bool any = false;  // false: x spreads less than asked (rms about its mean)
  double slope = 0, at0 = 0, rms = 0;
};
struct Point {
  double x, y, weight;
};
Weighted weighted_line(const std::vector<Point>& points, double least_spread);

double percentile(Values v, double share);  // between the two nearest, by their distance; NAN: none
// The spread of a number over draws of the boots: half the range of the middle 68 % of them (a draw without the boot that
// anchors a number is wild, and a standard deviation would be its). NAN draws tell nothing; NAN: fewer than half told.
double spread_of_draws(const Values& draws);

// a x = b for a symmetric a (its rows), what a cannot tell at 0: a pivot under 1e-9 of its diagonal.
Values solve_told(std::vector<Values> a, Values b);

// One reading's noise from its neighbours: the robust spread of the second differences (a steady approach cancels in
// them; white noise gives sqrt(6) times its own). 0: too few.
double neighbours_noise(const Values& v);
// ... of values that are each the median of the last three readings: such neighbours share two of them, so their
// differences show the noise this many times too small (for white noise).
constexpr double kMedianOfThreeHides = 2.21;

}  // namespace learn
}  // namespace kilo

#endif
