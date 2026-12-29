// num: the little linear algebra the estimator needs, in double: a symmetric positive matrix of up to kMost a side,
// factored (Cholesky), solved and inverted in place. Nothing is allocated.
#ifndef KILO_MIND_MAP_NUM_H
#define KILO_MIND_MAP_NUM_H
#include "util/dmath.h"

namespace kilo {
namespace map {

constexpr int kSolveMost = 24;
constexpr double kPi = 3.14159265358979323846, kRad = kPi / 180;

inline double wrapped(double a) {  // an angle into -pi .. pi
  while (a > kPi) a -= 2 * kPi;
  while (a < -kPi) a += 2 * kPi;
  return a;
}

// A (n x n, row after row, symmetric, positive) into its lower factor L, A = L L'. False: it is not positive.
inline bool factor(double* A, int n) {
  for (int j = 0; j < n; j++) {
    double d = A[j * n + j];
    for (int k = 0; k < j; k++) d -= A[j * n + k] * A[j * n + k];
    if (!(d > 0)) return false;
    d = d_sqrt(d);
    A[j * n + j] = d;
    for (int i = j + 1; i < n; i++) {
      double s = A[i * n + j];
      for (int k = 0; k < j; k++) s -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = s / d;
    }
  }
  return true;
}
// L L' x = b, x in place of b.
inline void solve(const double* L, int n, double* b) {
  for (int i = 0; i < n; i++) {
    double s = b[i];
    for (int k = 0; k < i; k++) s -= L[i * n + k] * b[k];
    b[i] = s / L[i * n + i];
  }
  for (int i = n - 1; i >= 0; i--) {
    double s = b[i];
    for (int k = i + 1; k < n; k++) s -= L[k * n + i] * b[k];
    b[i] = s / L[i * n + i];
  }
}
// A into its inverse. False: it is not positive, and A is spoilt.
inline bool invert(double* A, int n) {
  double L[kSolveMost * kSolveMost], col[kSolveMost];
  if (n > kSolveMost) return false;
  for (int i = 0; i < n * n; i++) L[i] = A[i];
  if (!factor(L, n)) return false;
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) col[i] = i == j ? 1 : 0;
    solve(L, n, col);
    for (int i = 0; i < n; i++) A[i * n + j] = col[i];
  }
  for (int i = 0; i < n; i++)  // the rounding's lopsidedness taken out
    for (int j = i + 1; j < n; j++) A[i * n + j] = A[j * n + i] = (A[i * n + j] + A[j * n + i]) / 2;
  return true;
}

}  // namespace map
}  // namespace kilo

#endif
