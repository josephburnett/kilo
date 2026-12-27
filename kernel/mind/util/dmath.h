// dmath: double-precision helpers for perception and behaviour, which
// compute in double (they run at 10-50 Hz; the Cortex-A7's VFPv4 does double
// in hardware).
//
// sqrt and fabs are instructions (-fno-math-errno). exp (the drives' arousal
// decay) and sin (the distance guard's floor) are libm calls: Circle links
// libm, and kernel/host's freestanding check allows exactly these.
#ifndef KILO_MIND_UTIL_DMATH_H
#define KILO_MIND_UTIL_DMATH_H
#include <stdint.h>

namespace kilo {

inline double d_sqrt(double x) { return __builtin_sqrt(x); }
inline double d_fabs(double x) { return __builtin_fabs(x); }
inline double d_exp(double x) { return __builtin_exp(x); }
inline double d_sin(double x) { return __builtin_sin(x); }
inline double d_min(double a, double b) { return b < a ? b : a; }
inline double d_max(double a, double b) { return b > a ? b : a; }
inline double d_clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
inline bool d_isfinite(double x) { return x - x == 0.0; }
constexpr double kNegInf = -__builtin_inf();

// The nearest int, halves away from zero (C's lround, without libm).
inline int d_iround(double v) { return (int)(v < 0 ? v - 0.5 : v + 0.5); }

// The nearest whole number for |x| < 2^52, halves away from zero.
inline double d_round(double x) {
  return x >= 0 ? (double)(int64_t)(x + 0.5) : -(double)(int64_t)(-x + 0.5);
}

}  // namespace kilo

#endif
