#include "learn/fit.h"
#include "learn/numbers.h"
#include <algorithm>
#include <atomic>
#include <map>
#include <thread>
#include "util/angle.h"

namespace kilo {
namespace learn {

namespace {
constexpr double kTickS = KILO_TICK_MS / 1000.0;
constexpr int kLeg[4][2] = {{8, 12}, {9, 13}, {10, 14}, {11, 15}};  // each leg's shoulder and knee (the board's joint ids)

double lin(double x) { return x * x; }

// Weighted so that a long run does not swamp the others: a run counts as run_max_ticks at most.
double weight(size_t ticks) { return std::min(1.0, numbers().loops.fit.run_max_ticks / (double)ticks); }

Values weighted(const std::vector<Played>& runs, const std::vector<Attitudes>& predicted) {
  Values out;
  for (size_t i = 0; i < runs.size(); i++) {
    const Attitudes r = residuals(runs[i].read, predicted[i]);
    const double w = r.empty() ? 0 : sqrt(weight(r.size()));
    for (const Attitude& a : r) out.push_back(a.pitch * w), out.push_back(a.roll * w);
  }
  return out;
}

double dot(const Values& a, const Values& b) {
  double s = 0;
  for (size_t i = 0; i < a.size(); i++) s += a[i] * b[i];
  return s;
}

// A x = b, by elimination with the largest pivot (A is the normal equations': positive definite with the ridge).
Values solve(std::vector<Values> a, Values b) {
  const size_t n = b.size();
  for (size_t k = 0; k < n; k++) {
    size_t p = k;
    for (size_t i = k + 1; i < n; i++)
      if (fabs(a[i][k]) > fabs(a[p][k])) p = i;
    std::swap(a[k], a[p]), std::swap(b[k], b[p]);
    for (size_t i = k + 1; i < n; i++) {
      const double f = a[i][k] / a[k][k];
      for (size_t j = k; j < n; j++) a[i][j] -= f * a[k][j];
      b[i] -= f * b[k];
    }
  }
  for (size_t k = n; k-- > 0;) {
    for (size_t j = k + 1; j < n; j++) b[k] -= a[k][j] * b[j];
    b[k] /= a[k][k];
  }
  return b;
}

// Where the parabola nearest the costs has its least; NAN: it has none.
double least_of(const Values& at, const Values& cost) {
  const double mid = mean(at);
  double s[5] = {}, m[3][3], v[3] = {}, c[3];
  for (size_t i = 0; i < at.size(); i++) {
    const double x = at[i] - mid;
    double p = 1;
    for (int k = 0; k < 5; k++, p *= x) {
      s[k] += p;
      if (k < 3) v[k] += p * cost[i];
    }
  }
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) m[i][j] = s[i + j];
  if (!planner::solve3(m, v, c) || !(c[2] > 0)) return NAN;
  return mid - c[1] / (2 * c[2]);
}

using Costs = std::map<uint32_t, double>;
Known known(const Values& at, const std::vector<Costs>& costs, const std::function<double(double)>& allow) {
  Known k;
  Values all;
  for (const auto& [part, first] : costs[0]) {
    Values c;
    for (const Costs& x : costs) c.push_back(x.at(part));
    const double best = allow(least_of(at, c));
    if (isnan(best)) continue;
    k.parts.push_back({part, best});
    all.push_back(best);
  }
  k.middle = median(all);
  if (all.size() > 1) k.pm = sd(all) / sqrt((double)all.size());
  return k;
}

Param param(const char* name, const char* what, const double (&n)[3]) { return {name, what, n[0], n[1], n[2]}; }

const std::vector<Param>& table() {
  static const std::vector<Param> all = {
      param("com_x", "centre of mass forward (mm, the correction com_dx_mm)", numbers().loops.fit.com_x),
      param("com_y", "centre of mass to the left (mm, com_dy_mm)", numbers().loops.fit.com_y),
      param("com_z", "centre of mass up (mm, com_dz_mm)", numbers().loops.fit.com_z),
      param("length", "feet front to back (mm, LEG_LB_MM)", numbers().loops.fit.length),
      param("track", "feet left to right (mm, LEG_W_MM)", numbers().loops.fit.track),
      param("imu_pitch", "tilt sensor reads this nose down on a level body (deg)", numbers().loops.fit.imu_pitch),
      param("imu_roll", "...and this right side up (deg)", numbers().loops.fit.imu_roll),
      param("lag", "every servo's dead time (ms)", numbers().loops.fit.lag),
      param("tau", "every servo's time constant (ms)", numbers().loops.fit.tau),
      param("sag", "every leg servo's give (deg per kg cm)", numbers().loops.fit.sag),
      param("twist", "LF and RB legs longer than RF and LB (mm in all: +t/2 and -t/2, leg_dz_mm)", numbers().loops.fit.twist),
      param("dz_lf", "the LF leg longer than commanded (mm, leg_dz_mm)", numbers().loops.fit.leg_dz),
      param("dz_rf", "the RF leg longer than commanded (mm, leg_dz_mm)", numbers().loops.fit.leg_dz),
      param("dz_rb", "the RB leg longer than commanded (mm, leg_dz_mm)", numbers().loops.fit.leg_dz),
      param("dz_lb", "the LB leg longer than commanded (mm, leg_dz_mm)", numbers().loops.fit.leg_dz),
      param("give_lf", "the LF leg's servos give this many times the others (servo_give)", numbers().loops.fit.leg_give),
      param("give_rf", "the RF leg's servos give this many times the others (servo_give)", numbers().loops.fit.leg_give),
      param("give_rb", "the RB leg's servos give this many times the others (servo_give)", numbers().loops.fit.leg_give),
      param("give_lb", "the LB leg's servos give this many times the others (servo_give)", numbers().loops.fit.leg_give),
      param("lag_lf", "the LF leg's servos start this much later (ms, servo_lag_d_ms)", numbers().loops.fit.leg_lag),
      param("lag_rf", "the RF leg's servos start this much later (ms, servo_lag_d_ms)", numbers().loops.fit.leg_lag),
      param("lag_rb", "the RB leg's servos start this much later (ms, servo_lag_d_ms)", numbers().loops.fit.leg_lag),
      param("lag_lb", "the LB leg's servos start this much later (ms, servo_lag_d_ms)", numbers().loops.fit.leg_lag)};
  return all;
}
constexpr int kTwistAt = 10, kFirstDz = 11, kFirstGive = 15, kFirstLag = 19;
// The numbers of the table that are one of the model's, in its order.
constexpr real BodyModel::*kPlain[kTwistAt] = {
    &BodyModel::com_dx_mm,     &BodyModel::com_dy_mm,    &BodyModel::com_dz_mm,    &BodyModel::length_mm,    &BodyModel::track_mm,
    &BodyModel::imu_pitch_deg, &BodyModel::imu_roll_deg, &BodyModel::servo_lag_ms, &BodyModel::servo_tau_ms, &BodyModel::sag_deg_per_kgcm};

}  // namespace

Attitudes replay(const Played& p, const BodyModel& m) {
  sim::Ask ask;
  for (const sim::Row& r : p.sent) {
    sim::Frame f;
    std::copy(std::begin(r.a), std::end(r.a), f.ang);
    f.dur = 1, f.hold = 0, f.easing = tricks::kLinear;
    ask.frames.push_back(f);
  }
  real R[3][3];
  ask.from(m, p.start, &R[0]);
  if (!p.lying) ask.R0 = nullptr;  // (on his feet he comes to rest from level, by the same dynamics)
  std::fill(std::begin(ask.end), std::end(ask.end), 0);
  ask.t_end = (double)p.sent.size() * kTickS;
  const sim::Played was = sim::play(sim::Params(m, p.lying), ask);
  Attitudes out;
  const double fell = was.fell_t < 0 || p.lying ? INFINITY : floor(was.fell_t / kTickS);
  for (size_t i = 0; i < was.nose_up.size(); i++)
    out.push_back((double)i < fell ? Attitude{-was.nose_up[i], was.roll[i]} : Attitude{NAN, NAN});
  return out;
}

Attitudes residuals(const Attitudes& read, const Attitudes& predicted, double most_deg) {
  Attitudes out;
  for (size_t i = numbers().loops.fit.skip_ticks; i < read.size(); i++) {
    const Attitude& r = read[i];
    if (!r.any() || fabs(r.pitch) >= most_deg || fabs(r.roll) >= most_deg) continue;
    if (!predicted[i].any()) {
      out.push_back({numbers().loops.fit.lost_deg, numbers().loops.fit.lost_deg});
      continue;
    }
    const PitchRoll<double> off = tilt_off_deg(r.pitch, r.roll, predicted[i].pitch, predicted[i].roll);
    out.push_back({off.pitch, off.roll});
  }
  return out;
}

Score score(const Attitudes& r) {
  Score s;
  s.n = (int)r.size();
  for (int a = 0; a < 2 && s.n > 0; a++) {
    double sum = 0, square = 0;
    for (const Attitude& x : r) sum += a ? x.roll : x.pitch, square += lin(a ? x.roll : x.pitch);
    s.bias[a] = sum / s.n;
    s.rms[a] = sqrt(square / s.n);
    double about = 0;
    for (const Attitude& x : r) about += lin((a ? x.roll : x.pitch) - s.bias[a]);
    s.shape[a] = sqrt(about / s.n);
  }
  return s;
}

Score score(const Attitudes& read, const Attitudes& predicted, double most_deg) {
  Score s = score(residuals(read, predicted, most_deg));
  const Score level = score(residuals(read, Attitudes(read.size(), {0, 0}), most_deg));
  std::copy(std::begin(level.shape), std::end(level.shape), s.swing);
  return s;
}

Score total(const std::vector<Score>& runs) {
  Score t;
  for (const Score& s : runs) {
    t.n += s.n;
    for (int a = 0; a < 2; a++) t.rms[a] += s.n * lin(s.rms[a]), t.bias[a] += s.n * s.bias[a], t.swing[a] += s.n * lin(s.swing[a]);
  }
  for (int a = 0; a < 2 && t.n > 0; a++) {
    t.bias[a] /= t.n;
    t.shape[a] = sqrt(std::max(0.0, t.rms[a] / t.n - lin(t.bias[a])));
    t.rms[a] = sqrt(t.rms[a] / t.n);
    t.swing[a] = sqrt(t.swing[a] / t.n);
  }
  return t;
}

int params(const Param** out) {
  *out = table().data();
  return (int)table().size();
}

double value_of(const BodyModel& m, int p) {
  const real* dz = m.leg_dz_mm;
  if (p < kTwistAt) return m.*kPlain[p];
  if (p == kTwistAt) return (dz[0] + dz[2] - dz[1] - dz[3]) / 2;
  if (p < kFirstGive) return dz[p - kFirstDz];
  const real* of = p < kFirstLag ? m.servo_give : m.servo_lag_d_ms;
  const auto& leg = kLeg[p < kFirstLag ? p - kFirstGive : p - kFirstLag];
  return (of[leg[0]] + of[leg[1]]) / 2;
}

void set_value(BodyModel* m, int p, double v) {
  if (p < kTwistAt) {
    m->*kPlain[p] = v;
  } else if (p == kTwistAt) {  // the twist part of the legs' lengths, the rest kept
    const double d = (v - value_of(*m, p)) / 2;
    for (int leg = 0; leg < 4; leg++) m->leg_dz_mm[leg] += leg % 2 ? -d : d;
  } else if (p < kFirstGive) {
    m->leg_dz_mm[p - kFirstDz] = v;
  } else {
    real* of = p < kFirstLag ? m->servo_give : m->servo_lag_d_ms;
    const auto& leg = kLeg[p < kFirstLag ? p - kFirstGive : p - kFirstLag];
    of[leg[0]] = of[leg[1]] = v;
  }
}

std::vector<std::vector<Attitudes>> Evaluator::predict(const std::vector<BodyModel>& models) const {
  std::vector<std::vector<Attitudes>> out(models.size(), std::vector<Attitudes>(runs.size()));
  std::atomic<size_t> next{0};
  const size_t jobs = models.size() * runs.size();
  auto work = [&] {
    for (size_t j; (j = next++) < jobs;) out[j / runs.size()][j % runs.size()] = replay(runs[j % runs.size()], models[j / runs.size()]);
  };
  std::vector<std::thread> others;
  for (int i = 1; i < threads_ && (size_t)i < jobs; i++) others.emplace_back(work);
  work();
  for (std::thread& t : others) t.join();
  return out;
}

Fitted fit(const Evaluator& e, const BodyModel& m, const std::vector<int>& numbers, int rounds, const Say& say) {
  const size_t n = numbers.size();
  const std::vector<Param>& all = table();
  Fitted f;
  Values x, step, lo, hi;
  for (int p : numbers) {
    x.push_back(value_of(m, p));
    step.push_back(all[(size_t)p].step), lo.push_back(all[(size_t)p].least), hi.push_back(all[(size_t)p].most);
  }
  f.start = x;
  auto tried = [&](const std::vector<Values>& xs) {
    std::vector<BodyModel> models(xs.size(), m);
    for (size_t k = 0; k < xs.size(); k++)
      for (int p = 0; p < (int)all.size(); p++)  // (in the table's order: params())
        for (size_t i = 0; i < n; i++)
          if (numbers[i] == p) set_value(&models[k], p, xs[k][i]);
    std::vector<Values> r;
    for (const auto& predicted : e.predict(models)) r.push_back(weighted(e.runs, predicted));
    return r;
  };
  Values r = tried({x})[0];
  double best = f.cost0 = dot(r, r);
  int narrower = 0;
  for (int round = 1; round <= rounds; round++) {
    std::vector<Values> ends;
    Values width;
    for (size_t i = 0; i < n; i++) {
      Values up = x, down = x;
      up[i] = std::min(hi[i], x[i] + step[i]), down[i] = std::max(lo[i], x[i] - step[i]);
      width.push_back(up[i] - down[i]);
      ends.push_back(up), ends.push_back(down);
    }
    const std::vector<Values> at = tried(ends);
    std::vector<Values> slope(n, Values(r.size()));  // of the residuals, by steps
    for (size_t i = 0; i < n; i++)
      for (size_t k = 0; k < r.size(); k++) slope[i][k] = (at[2 * i][k] - at[2 * i + 1][k]) / width[i] * step[i];
    std::vector<Values> a(n, Values(n));
    Values b(n);
    for (size_t i = 0; i < n; i++) {
      for (size_t j = 0; j < n; j++) a[i][j] = dot(slope[i], slope[j]);
      a[i][i] += learn::numbers().loops.fit.ridge * best;  // a number the readings hardly show is held near where it is
      b[i] = dot(slope[i], r);
    }
    const Values way = solve(a, b);
    std::vector<Values> xs;
    for (double part : {4.0, 2.0, 1.0, 0.5, 0.25, 0.1}) {
      Values y(n);
      for (size_t i = 0; i < n; i++) y[i] = std::clamp(x[i] - way[i] * step[i] * part, lo[i], hi[i]);
      xs.push_back(y);
    }
    const std::vector<Values> rs = tried(xs);
    size_t least = 0;
    for (size_t k = 1; k < rs.size(); k++)
      if (dot(rs[k], rs[k]) < dot(rs[least], rs[least])) least = k;
    const double cost = dot(rs[least], rs[least]);
    if (cost >= best * (1 - 1e-4)) {
      if (++narrower > learn::numbers().loops.fit.halvings) break;
      for (double& s : step) s /= 2;
      continue;
    }
    x = xs[least], r = rs[least], best = cost;
    if (say) say(round, best, f.cost0, x);
  }
  f.cost = best;
  for (double v : x) f.values.push_back(rounded(v, 3));
  return f;
}

Known by_boots(const Evaluator& e, const BodyModel& m, int param, const Values& at) {
  std::vector<BodyModel> models(at.size(), m);
  for (size_t i = 0; i < at.size(); i++) set_value(&models[i], param, at[i]);
  std::vector<Costs> costs;
  for (const auto& predicted : e.predict(models)) {
    Costs c;
    for (size_t i = 0; i < e.runs.size(); i++) {
      const Attitudes r = residuals(e.runs[i].read, predicted[i]);
      double& sum = c[e.runs[i].boot];
      for (const Attitude& a : r) sum += (lin(a.pitch) + lin(a.roll)) * weight(r.size());
    }
    costs.push_back(c);
  }
  const auto [lo, hi] = std::minmax_element(at.begin(), at.end());
  const double from = *lo - 2 * (*hi - *lo), to = *hi + 2 * (*hi - *lo);
  // (a boot whose best is far outside the values tried tells nothing of it)
  return known(at, costs, [&](double v) { return v > from && v < to ? v : NAN; });
}

Known by_blocks(const Evaluator& e, const BodyModel& m, int param) {
  const Param& p = table()[(size_t)param];
  const double best = value_of(m, param);
  Values at;
  for (int d = -2; d <= 2; d++) {
    const double v = std::clamp(best + d * p.step, p.least, p.most);
    if (at.empty() || v != at.back()) at.push_back(v);
  }
  if (at.size() < 3) return Known();
  std::vector<BodyModel> models(at.size(), m);
  for (size_t i = 0; i < at.size(); i++) set_value(&models[i], param, at[i]);
  std::vector<Costs> costs;
  for (const auto& predicted : e.predict(models)) {
    Costs c;
    uint32_t block = 0;
    for (size_t i = 0; i < e.runs.size(); i++) {
      const Attitudes r = residuals(e.runs[i].read, predicted[i]);
      for (size_t b = 0; b + (size_t)numbers().loops.fit.block_ticks <= r.size(); b += (size_t)numbers().loops.fit.block_ticks, block++)
        for (size_t k = b; k < b + (size_t)numbers().loops.fit.block_ticks; k++) c[block] += lin(r[k].pitch) + lin(r[k].roll);
    }
    costs.push_back(c);
  }
  Known k = known(at, costs, [&](double v) { return isnan(v) ? v : std::clamp(v, at.front() - 2 * p.step, at.back() + 2 * p.step); });
  k.pm *= numbers().loops.fit.block_pm_scale;
  return k;
}

Part part_of(uint32_t boot, uint32_t run) {
  const auto& n = numbers().loops.fit;
  for (const auto b : n.left_out_boots)
    if ((uint32_t)b == boot) return Part::Neither;
  for (const auto b : n.held_out_boots)
    if ((uint32_t)b == boot) return Part::HeldOut;
  return (uint32_t)n.held_out_run[0] == boot && (uint32_t)n.held_out_run[1] == run ? Part::HeldOut : Part::Fit;
}

bool differs(double was, double found, double pm) { return pm > 0 && fabs(found - was) >= numbers().loops.fit.differs_pms * pm; }

void share_give(double* sag, double give[4]) {
  const double all = (give[0] + give[1] + give[2] + give[3]) / 4;
  *sag = rounded(*sag * all, 3);
  for (int leg = 0; leg < 4; leg++) give[leg] = rounded(give[leg] / all, 3);
}

Swing swing(const std::vector<int>& side, const Values& roll) {
  Values plus, minus;
  for (size_t i = 0, to; i < side.size(); i = to) {
    for (to = i + 1; to < side.size() && side[to] == side[i];) to++;
    Values held;
    for (size_t k = i + numbers().loops.fit.swing_skip_ticks; k < to && side[i] != 0; k++)
      if (isfinite(roll[k])) held.push_back(roll[k]);
    if (held.size() >= (size_t)numbers().loops.fit.swing_readings) (side[i] > 0 ? plus : minus).push_back(mean(held));
  }
  Swing s;
  s.pairs = (int)std::min(plus.size(), minus.size());
  if (s.pairs == 0) return s;
  Values d;
  for (int i = 0; i < s.pairs; i++) d.push_back(plus[(size_t)i] - minus[(size_t)i]);
  s.diff = mean(d);
  if (s.pairs < 2) return s;
  s.pm = std::max(sd(d) / sqrt(s.pairs), numbers().loops.fit.reading_noise_deg / sqrt(s.pairs * 10));
  if (fabs(s.diff) >= numbers().loops.fit.swing_sigmas * s.pm && fabs(s.diff) >= numbers().loops.fit.swing_min_deg) s.sign = s.diff > 0 ? 1 : -1;
  return s;
}

}  // namespace learn
}  // namespace kilo
