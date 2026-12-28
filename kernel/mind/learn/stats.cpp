#include "learn/stats.h"
#include <stdio.h>
#include <stdlib.h>
#include <algorithm>
#include "util/median.h"

namespace kilo {
namespace learn {

double rounded(double v, int digits) {
  if (!isfinite(v)) return v;
  char s[360];
  snprintf(s, sizeof s, "%.*f", digits, v);
  return strtod(s, nullptr);
}

double mean(const Values& v) {
  double s = 0;
  for (double x : v) s += x;
  return v.empty() ? NAN : s / (double)v.size();
}

double sd(const Values& v) {
  if (v.size() < 2) return NAN;
  const double m = mean(v);
  double s = 0;
  for (double x : v) s += (x - m) * (x - m);
  return sqrt(s / (double)(v.size() - 1));
}

double median(Values v) { return v.empty() ? NAN : kilo::median(v.data(), (int)v.size()); }

double robust_sd(const Values& v) {
  if (v.size() < 2) return 0;
  const double m = median(v);
  Values off;
  for (double x : v) off.push_back(fabs(x - m));
  return 1.4826 * median(off);
}

Line line(const Values& x, const Values& y) {
  Line l;
  const size_t n = x.size();
  if (n < 3) return l;
  const double mx = mean(x), my = mean(y);
  double sxx = 0, sxy = 0, s2 = 0;
  for (size_t i = 0; i < n; i++) sxx += (x[i] - mx) * (x[i] - mx), sxy += (x[i] - mx) * (y[i] - my);
  if (sxx <= 0) return l;
  l.any = true;
  l.b = sxy / sxx;
  l.a = my - l.b * mx;
  for (size_t i = 0; i < n; i++) s2 += (y[i] - l.a - l.b * x[i]) * (y[i] - l.a - l.b * x[i]);
  s2 /= (double)(n - 2);
  l.b_se = sqrt(s2 / sxx);
  l.rms = sqrt(s2);
  return l;
}

Line robust_line(Values x, Values y, double least) {
  Line l = line(x, y);
  for (int again = 0; again < 2 && l.any; again++) {
    Values kx, ky;
    for (size_t i = 0; i < x.size(); i++)
      if (fabs(y[i] - l.a - l.b * x[i]) <= std::max(3 * l.rms, least)) kx.push_back(x[i]), ky.push_back(y[i]);
    if (kx.size() == x.size()) break;
    x = kx, y = ky;
    l = line(x, y);
  }
  return l;
}

Weighted weighted_line(const std::vector<Point>& points, double least_spread) {
  Weighted l;
  double sw = 0, mx = 0, my = 0, sxx = 0, sxy = 0;
  for (const Point& p : points) sw += p.weight, mx += p.x * p.weight, my += p.y * p.weight;
  if (points.size() < 2 || sw <= 0) return l;
  mx /= sw, my /= sw;
  for (const Point& p : points) sxx += p.weight * (p.x - mx) * (p.x - mx), sxy += p.weight * (p.x - mx) * (p.y - my);
  if (sxx < sw * least_spread * least_spread) return l;
  l.any = true;
  l.slope = sxy / sxx;
  l.at0 = my - l.slope * mx;
  for (const Point& p : points) l.rms += p.weight * (p.y - l.slope * p.x - l.at0) * (p.y - l.slope * p.x - l.at0);
  l.rms = sqrt(l.rms / sw);
  return l;
}

double percentile(Values v, double share) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const double at = share * (double)(v.size() - 1);
  const size_t i = (size_t)at;
  return i + 1 < v.size() ? v[i] + (v[i + 1] - v[i]) * (at - (double)i) : v[i];
}

double spread_of_draws(const Values& draws) {
  Values told;
  for (double x : draws)
    if (isfinite(x)) told.push_back(x);
  if (told.empty() || told.size() < draws.size() / 2) return NAN;
  return (percentile(told, 0.84) - percentile(told, 0.16)) / 2;
}

Values solve_told(std::vector<Values> a, Values b) {
  const size_t n = b.size();
  Values diagonal(n);
  std::vector<bool> told(n, false);
  for (size_t k = 0; k < n; k++) diagonal[k] = a[k][k];
  for (size_t k = 0; k < n; k++) {  // (Gauss-Jordan on the diagonal: a is positive but for what it cannot tell)
    if (!(a[k][k] > 1e-9 * diagonal[k])) continue;
    told[k] = true;
    for (size_t i = 0; i < n; i++) {
      if (i == k) continue;
      const double f = a[i][k] / a[k][k];
      for (size_t j = k; j < n; j++) a[i][j] -= f * a[k][j];
      b[i] -= f * b[k];
    }
  }
  for (size_t k = 0; k < n; k++) b[k] = told[k] ? b[k] / a[k][k] : 0;
  return b;
}

double neighbours_noise(const Values& v) {
  Values d2;
  for (size_t i = 1; i + 1 < v.size(); i++) d2.push_back(fabs(v[i - 1] - 2 * v[i] + v[i + 1]));
  return d2.size() < 3 ? 0 : 1.4826 * median(d2) / sqrt(6);
}

}  // namespace learn
}  // namespace kilo
