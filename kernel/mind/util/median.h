// median: the middle of n values, the mean of the middle two of an even number: the one there is (sorted in place, for the
// few values of a window; n > 0).
#ifndef KILO_MIND_UTIL_MEDIAN_H
#define KILO_MIND_UTIL_MEDIAN_H

namespace kilo {

inline double median(double* v, int n) {
  for (int i = 1; i < n; i++) {
    const double x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

}  // namespace kilo

#endif
