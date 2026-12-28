// angle: how far one attitude is from another, for everyone who takes the difference (the percepts, the estimate, the
// watch, the learning): the one place that knows the circle closes at 180 degrees and how TELEMETRY's pitch folds.
//
// TELEMETRY's roll goes once round. Its pitch is reflected once he is upside down (body/src/core/attitude.h): 2 degrees
// nose down on his side at a roll of 89 reads 178 at a roll of 91, and past the vertical the pitch goes on past 90 while
// the roll jumps by 180. So one attitude has two readings beside each other at each of the two crossings, and the
// difference is the lesser of the two ways across. With nothing crossed it is the plain difference.
// Near the vertical (pitch about 90) a roll says little and a small move turns it far: that is not mended here.
#ifndef KILO_MIND_UTIL_ANGLE_H
#define KILO_MIND_UTIL_ANGLE_H
#include <stdint.h>

namespace kilo {

// An angle the shorter way round: (-half, half], for half a turn in the caller's unit.
template <class T>
constexpr T shorter_way(T d, T half) {
  while (d > half) d -= 2 * half;
  while (d <= -half) d += 2 * half;
  return d;
}
inline int32_t wrap_a16(int32_t d) { return shorter_way<int32_t>(d, 180 * 16); }
template <class T>
constexpr T wrap_deg(T d) { return shorter_way<T>(d, 180); }

template <class T>
struct PitchRoll {
  T pitch, roll;
  constexpr T most() const {
    const T p = pitch < 0 ? -pitch : pitch, r = roll < 0 ? -roll : roll;
    return p > r ? p : r;
  }
};

// a less b, both as TELEMETRY has them; half: 180 degrees in their unit.
template <class T>
constexpr PitchRoll<T> tilt_off(PitchRoll<T> a, PitchRoll<T> b, T half) {
  const auto over = [half](T p) { return (p < 0 ? -p : p) > half / 2; };
  const auto unfolded = [&](T p) { return !over(p) ? p : p > 0 ? half - p : -half - p; };
  const PitchRoll<T> as_read = {shorter_way<T>(a.pitch - b.pitch, half), shorter_way<T>(a.roll - b.roll, half)};
  if (over(a.pitch) == over(b.pitch)) return as_read;
  const PitchRoll<T> by_side = {unfolded(a.pitch) - unfolded(b.pitch), as_read.roll};
  const PitchRoll<T> by_end = {as_read.pitch, shorter_way<T>(as_read.roll + half, half)};
  return by_side.most() <= by_end.most() ? by_side : by_end;
}
inline PitchRoll<int32_t> tilt_off_a16(int32_t pitch, int32_t roll, int32_t from_pitch, int32_t from_roll) {
  return tilt_off<int32_t>({pitch, roll}, {from_pitch, from_roll}, 180 * 16);
}
inline PitchRoll<double> tilt_off_deg(double pitch, double roll, double from_pitch, double from_roll) {
  return tilt_off<double>({pitch, roll}, {from_pitch, from_roll}, 180);
}

}  // namespace kilo

#endif
