#include "learn/lag.h"
#include "learn/gathered.h"

namespace kilo {
namespace learn {

using cross::Sample;
using recording::Item;
using recording::Recording;

Values lags(const ModelNumbers& n) {
  Values out;
  const auto& c = n.loops.cross;
  for (int ms = c.lag_from_ms; ms <= c.lag_to_ms; ms += c.lag_step_ms) out.push_back(ms);
  return out;
}

namespace {

// ---- one pair ----------------------------------------------------------------------------------------------
double corr_of(const Values& x, const Values& y) {
  const double mx = mean(x), my = mean(y);
  double sxx = 0, syy = 0, sxy = 0;
  for (size_t i = 0; i < x.size(); i++) sxx += (x[i] - mx) * (x[i] - mx), syy += (y[i] - my) * (y[i] - my), sxy += (x[i] - mx) * (y[i] - my);
  return sxx > 0 && syy > 0 ? sxy / sqrt(sxx * syy) : NAN;
}

// The comparisons from..to at a lag that is known for each: false when under four fifths of them are.
bool known(const Values& at_lag, const Values& all, size_t from, size_t to, Values* said, Values* seen) {
  said->clear(), seen->clear();
  for (size_t i = from; i < to; i++)
    if (isfinite(at_lag[i])) said->push_back(at_lag[i]), seen->push_back(all[i]);
  return said->size() >= 3 && said->size() * 5 >= (to - from) * 4;
}

struct Fitted {
  double corr = NAN, noise = NAN, moved = NAN;
  Line line;
  Values left;
};
Fitted at_lag(const Pair& p, size_t lag, size_t from, size_t to) {
  Values said, seen;
  Fitted f;
  if (!known(p.said[lag], p.seen, from, to, &said, &seen)) return f;
  f.corr = corr_of(said, seen);
  f.line = line(said, seen);
  for (size_t i = 0; i < said.size(); i++) f.left.push_back(seen[i] - f.line.a - f.line.b * said[i]);
  f.noise = robust_sd(f.left);
  double s = 0;
  for (double x : seen) s += x * x;
  f.moved = sqrt(s / (double)seen.size());
  return f;
}

// Where a part's two sources are most alike (a place among the lags, with its fraction); NAN: it does not say.
double best_of(const Pair& p, size_t from, size_t to, const ModelNumbers& n) {
  const Likest l = likest(p.said, p.seen, from, to);
  if (isnan(l.at) || l.corr < n.loops.cross.corr_min) return NAN;
  const Fitted f = at_lag(p, (size_t)lrint(l.at), from, to);
  return f.moved > n.loops.cross.moved_min * f.noise ? l.at : NAN;
}

}  // namespace

Likest likest(const std::vector<Values>& all, const Values& all_seen, size_t from, size_t to) {
  Values c, said, seen;
  for (const Values& at_lag : all) c.push_back(known(at_lag, all_seen, from, to, &said, &seen) ? corr_of(said, seen) : NAN);
  int top = -1;
  for (int l = 0; l < (int)c.size(); l++)
    if (isfinite(c[l]) && (top < 0 || c[l] > c[top])) top = l;
  if (top < 1 || top + 1 >= (int)c.size() || !isfinite(c[top - 1]) || !isfinite(c[top + 1])) return {};
  // the comparisons known at the likest lag and either side of it: seen = scale x (said, moved on by a part of a step) + offset
  std::vector<Values> x(2);
  seen.clear();
  for (size_t i = from; i < to; i++) {
    const double before = all[(size_t)top - 1][i], at = all[(size_t)top][i], after = all[(size_t)top + 1][i];
    if (isfinite(before) && isfinite(at) && isfinite(after)) x[0].push_back(at), x[1].push_back((after - before) / 2), seen.push_back(all_seen[i]);
  }
  std::vector<Values> a(2, Values(2, 0));
  Values b(2, 0);
  const double y = mean(seen), m[2] = {mean(x[0]), mean(x[1])};
  for (size_t i = 0; i < seen.size(); i++)
    for (size_t j = 0; j < 2; j++) {
      b[j] += (x[j][i] - m[j]) * (seen[i] - y);
      for (size_t k = 0; k < 2; k++) a[j][k] += (x[j][i] - m[j]) * (x[k][i] - m[k]);
    }
  const Values by = solve_told(a, b);
  return {top + (by[0] != 0 ? std::clamp(by[1] / by[0], -1.0, 1.0) : 0), c[(size_t)top]};
}

Lag lag_of(const Pair& p, const ModelNumbers& n) {
  Lag o;
  const auto& c = n.loops.cross;
  const Values ls = lags(n);
  o.n = (int)p.seen.size();
  Values parts;
  for (size_t i = 0; i + (size_t)c.part_pairs <= p.seen.size(); i += (size_t)c.part_pairs) {
    const double best = best_of(p, i, i + (size_t)c.part_pairs, n);
    if (isfinite(best)) parts.push_back(ls[0] + best * c.lag_step_ms);
  }
  o.parts = (int)parts.size();
  if (o.parts >= c.parts_min) {
    o.lag_ms = median(parts);
    o.pm_ms = kMedianSd * robust_sd(parts) / sqrt((double)o.parts);
  }
  const double at = isfinite(o.lag_ms) ? o.lag_ms : isfinite(p.told_ms) ? p.told_ms : 0;
  const size_t l = (size_t)std::clamp((at - ls[0]) / c.lag_step_ms + 0.5, 0.0, (double)ls.size() - 1);
  const Fitted f = at_lag(p, l, 0, p.seen.size());
  if (!f.line.any) return o;
  o.corr = f.corr, o.scale = f.line.b, o.offset = f.line.a, o.noise = f.noise, o.moved = f.moved;
  for (size_t i = 0; i < p.seen.size(); i++) {
    const double left = p.seen[i] - f.line.a - f.line.b * p.said[l][i];
    if (isfinite(left) && fabs(left) > fabs(o.worst)) o.worst = left, o.worst_at_s = p.at_s[i];
  }
  return o;
}

// ---- what a recording has --------------------------------------------------------------------------------------
double between(const std::vector<Way>& w, double us, double Way::*v) {
  const auto b = std::upper_bound(w.begin(), w.end(), us, [](double t, const Way& x) { return t < (double)x.at_us; });
  if (b == w.begin() || b == w.end()) return NAN;
  const Way &p = *std::prev(b), &q = *b;
  return p.*v + (us - (double)p.at_us) / (double)(q.at_us - p.at_us) * (q.*v - p.*v);
}

namespace {

Pair empty(const char* name, const char* source, const char* against, const char* unit, double told, size_t n_lags) {
  Pair p{name, source, against, unit, told, {}, {}, {}};
  p.said.resize(n_lags);
  return p;
}

// The board's attitude turned as the gyro says over each window (tilt_check's), against the attitude it then has.
void tilts(const Gathered& g, Pair* pitch, Pair* roll) {
  const auto& c = g.body.numbers.loops.cross;
  size_t from = 0;
  for (size_t i = 1; i < g.attitudes.size(); i++) {
    const Attitude &a = g.attitudes[from], &b = g.attitudes[i];
    const int64_t over = b.at_us - a.at_us;
    if (over < c.window_ms * 1000) continue;
    const cross::Up up = cross::up_of(a.pitch, a.roll);
    double p, r;
    cross::apart(cross::up_of(b.pitch, b.roll), up, &p, &r);
    from = i;
    if (over > 2 * c.window_ms * 1000 || sqrt(p * p + r * r) < c.least_deg) continue;
    pitch->at_s.push_back((double)b.at_us / 1e6), roll->at_s.push_back((double)b.at_us / 1e6);
    pitch->seen.push_back(p), roll->seen.push_back(r);
    for (size_t l = 0; l < g.ls.size(); l++) {
      cross::Up u = up;
      const double late = g.ls[l] * 1000;  // the gyro's: what the attitude has at a moment the gyro says that much later
      const bool any = cross::carry(g.samples, (double)a.at_us + late, (double)b.at_us + late, c.gap_ms * 1000, &u);
      if (any) cross::apart(u, up, &p, &r);
      pitch->said[l].push_back(any ? p : NAN), roll->said[l].push_back(any ? r : NAN);
    }
  }
}

// How far the keys moved the head between two moments (degrees: the pan's and the tilt's span together); NAN: not known.
double head_moved(const std::vector<Way>& w, double from_us, double to_us) {
  double lo[2] = {between(w, from_us, &Way::pan), between(w, from_us, &Way::tilt)}, hi[2] = {lo[0], lo[1]};
  const double end[2] = {between(w, to_us, &Way::pan), between(w, to_us, &Way::tilt)};
  if (!isfinite(lo[0]) || !isfinite(end[0])) return NAN;
  for (int k = 0; k < 2; k++) lo[k] = std::min(lo[k], end[k]), hi[k] = std::max(hi[k], end[k]);
  auto at = std::lower_bound(w.begin(), w.end(), from_us, [](const Way& x, double t) { return (double)x.at_us < t; });
  for (; at != w.end() && (double)at->at_us <= to_us; ++at)
    lo[0] = std::min(lo[0], at->pan), hi[0] = std::max(hi[0], at->pan), lo[1] = std::min(lo[1], at->tilt), hi[1] = std::max(hi[1], at->tilt);
  return hi[0] - lo[0] + hi[1] - lo[1];
}

// How each picture moved against how the camera turned, by who turned it. While his head is still (its keys move it nowhere
// over the pictures and every lag looked at) only his body turns the picture, and the gyro says how: that is the camera's
// own lag (x, y, roll). While his body is still (the gyro turns it less than [loops.cross] least_deg) and the keys move
// his head, the picture follows the head: how much later than the model has the head follow its keys (head: three pairs,
// with the camera's own lag in them). A picture both turned says neither.
void sights(const Gathered& g, Pair* const camera[3], Pair* const head[3]) {
  const auto& c = g.body.numbers.loops.cross;
  const auto when = [&](uint32_t seq) {
    const auto f = std::lower_bound(g.frames.begin(), g.frames.end(), std::make_pair(seq, INT64_MIN));
    return f != g.frames.end() && f->first == seq ? (double)f->second : NAN;
  };
  for (const kilo_rec_motion_t& m : g.motions) {
    const double a = when(m.before), b = when(m.seq);
    if (m.quality == 0 || !(b > a)) continue;
    std::vector<std::array<double, 3>> by(g.ls.size());
    double most = 0, body_most = 0;
    for (size_t l = 0; l < g.ls.size(); l++) {
      const double from = a - g.ls[l] * 1000, to = b - g.ls[l] * 1000;
      double turned[3] = {0, 0, 0}, way[3];
      const bool any = cross::over(g.samples, from, to, c.gap_ms * 1000, [&](double dt, const double* rate) {
        for (int k = 0; k < 3; k++) turned[k] += rate[k] * dt;
      });
      cross::picture_turn(g.body, turned, {between(g.ways, from, &Way::pan), between(g.ways, from, &Way::tilt)},
                          {between(g.ways, to, &Way::pan), between(g.ways, to, &Way::tilt)}, way);
      for (size_t k = 0; k < 3; k++) by[l][k] = any ? way[k] : NAN, most = std::max(most, any && isfinite(way[k]) ? fabs(way[k]) : 0);
      for (int k = 0; k < 3; k++) body_most = std::max(body_most, any ? fabs(turned[k]) : 0);
    }
    if (most < c.least_deg) continue;
    const double moved = head_moved(g.ways, a - g.ls.back() * 1000, b - g.ls.front() * 1000);
    if (!isfinite(moved)) continue;
    Pair* const* to = moved == 0 ? camera : body_most < c.least_deg ? head : nullptr;
    if (to == nullptr) continue;
    const double seen[3] = {m.shift_x / 256.0, m.shift_y / 256.0, m.roll / 256.0};
    for (size_t k = 0; k < 3; k++) {
      to[k]->at_s.push_back(b / 1e6), to[k]->seen.push_back(seen[k]);
      for (size_t l = 0; l < g.ls.size(); l++) to[k]->said[l].push_back(by[l][k]);
    }
  }
}

// How much nearer something came against how far his feet pushed him, while his beam stayed where it was.
void range(const Gathered& g, Pair* p) {
  const auto& c = g.body.numbers.loops.cross;
  const auto& n = g.body.numbers.loops.range;
  const double window_us = perception::speed_window_s(g.body.numbers) * 1e6;
  size_t next = 0;
  for (size_t i = 0; i < g.ranges.size(); i++) {
    const Way& b = g.ranges[i];
    while (next < i && (double)(b.at_us - g.ranges[next].at_us) > window_us) next++;
    const Way& a = g.ranges[next];
    if (next == 0 || (double)(b.at_us - a.at_us) < 0.8 * window_us) continue;
    double lo[2] = {INFINITY, INFINITY}, hi[2] = {-INFINITY, -INFINITY}, yaw = 0;
    for (size_t k = next; k <= i; k++) {
      lo[0] = std::min(lo[0], g.ranges[k].pan), hi[0] = std::max(hi[0], g.ranges[k].pan);
      lo[1] = std::min(lo[1], g.ranges[k].tilt), hi[1] = std::max(hi[1], g.ranges[k].tilt);
    }
    if (!cross::over(g.samples, (double)a.at_us, (double)b.at_us, c.gap_ms * 1000, [&](double dt, const double* rate) { yaw += rate[2] * dt; }))
      continue;
    if (hi[0] - lo[0] + fabs(yaw) > n.own_sweep_deg || hi[1] - lo[1] > n.own_sweep_deg) continue;
    Values said;
    double most = 0;
    for (double ms : g.ls) {
      said.push_back(between(g.ways, (double)a.at_us - ms * 1000, &Way::ahead) - between(g.ways, (double)b.at_us - ms * 1000, &Way::ahead));
      if (isfinite(said.back())) most = std::max(most, fabs(said.back()));
    }
    if (most < c.least_mm) continue;
    p->at_s.push_back((double)b.at_us / 1e6);
    p->seen.push_back(b.ahead - a.ahead);
    for (size_t l = 0; l < g.ls.size(); l++) p->said[l].push_back(said[l]);
    next = i;  // (each stretch once)
  }
}

}  // namespace

std::vector<Pair> pairs(const Recording& r, const state::Body& body, const std::vector<kilo_rec_motion_t>& motions) {
  Gathered g(r, body);
  if (g.motions.empty()) g.motions = motions;
  const auto& s = body.numbers.sources;
  const char* const attitude = "the board's attitude (PITCH, ROLL)";
  const char* const camera = "the gyro, while his head is still";
  const char* const head = "its keys as late as the model has the head follow them, while his body is still";
  const size_t n = g.ls.size();
  // (held against the head as the model's servos alone have it follow; its pictures carry the camera's own lag too)
  const double head_ms = body.numbers.model.head.late_ms + s.camera.lag_ms;
  std::vector<Pair> out = {empty("gyro pitch", "gyro", attitude, "deg", s.gyro.lag_ms, n), empty("gyro roll", "gyro", attitude, "deg", s.gyro.lag_ms, n),
                           g.joints,
                           empty("picture x", "camera", camera, "px", s.camera.lag_ms, n), empty("picture y", "camera", camera, "px", s.camera.lag_ms, n),
                           empty("picture roll", "camera", camera, "deg", s.camera.lag_ms, n),
                           empty("distance", "ultrasonic", "his feet's push (POSE)", "mm", s.ultrasonic.lag_ms, n),
                           empty("head x", "head", head, "px", head_ms, n), empty("head y", "head", head, "px", head_ms, n),
                           empty("head roll", "head", head, "deg", head_ms, n)};
  tilts(g, &out[0], &out[1]);
  Pair* const of_camera[3] = {&out[3], &out[4], &out[5]};
  Pair* const of_head[3] = {&out[7], &out[8], &out[9]};
  sights(g, of_camera, of_head);
  range(g, &out[6]);
  return out;
}

std::vector<Quiet> quiets(const Recording& r, const state::Body& body) {
  const Gathered g(r, body);
  const auto& c = body.numbers.loops.cross;
  const double level = body.numbers.loops.still.level_dps;
  std::vector<Quiet> out = {{"gyro pitch", "gyro", "deg/s"},     {"gyro roll", "gyro", "deg/s"},    {"gyro yaw", "gyro", "deg/s"},
                            {"gravity pitch", "gyro", "deg"},    {"gravity roll", "gyro", "deg"},   {"gravity", "gyro", "g"},
                            {"distance", "ultrasonic", "mm"},    {"pack", "pack", "mV"},            {"frame every", "camera", "ms"},
                            {"clock", "board", "ppm"},           {"read late", "board", "ms"}};
  // the gyro and the accelerometer, over each window in which nothing turned him
  Values middle[3], off[3], tip[2], size, near, near_off;
  size_t from = 0, at = 0, range = 0;
  for (size_t i = 0; i < g.samples.size(); i++) {
    const int64_t over = g.samples[i].at_us - g.samples[from].at_us;
    if (over < c.window_ms * 1000) continue;
    bool still = over <= 2 * c.window_ms * 1000 && i - from >= 5;
    Values v[3];
    for (size_t k = from; k < i; k++)
      for (int a = 0; a < 3; a++) v[a].push_back(g.samples[k].rate[a]), still = still && fabs(g.samples[k].rate[a]) < level;
    if (still) {
      for (int a = 0; a < 3; a++) {
        middle[a].push_back(mean(v[a]));
        for (double x : v[a]) off[a].push_back(x - middle[a].back());
      }
      for (size_t k = from; k < i; k++) {
        if (!g.samples[k].raw) continue;
        while (at + 1 < g.attitudes.size() && g.attitudes[at + 1].at_us <= g.samples[k].at_us + KILO_TICK_MS * 500) at++;
        const double* a = g.samples[k].accel;
        const double size_g = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        if (size_g < c.gravity_from || size_g > c.gravity_to) continue;
        double p, q;
        cross::apart({a[0] / size_g, a[1] / size_g, a[2] / size_g}, cross::up_of(g.attitudes[at].pitch, g.attitudes[at].roll), &p, &q);
        tip[0].push_back(p), tip[1].push_back(q), size.push_back(size_g);
      }
      while (range < g.ranges.size() && g.ranges[range].at_us < g.samples[from].at_us) range++;
      Values mm;
      for (; range < g.ranges.size() && g.ranges[range].at_us < g.samples[i].at_us; range++) mm.push_back(g.ranges[range].ahead);
      if (mm.size() >= 3) near.push_back(median(mm));
      for (double x : mm)
        if (mm.size() >= 3) near_off.push_back(x - near.back());
    }
    from = i;
  }
  const auto put = [&](size_t k, const Values& m, const Values& noise) {
    out[k].n = (int)noise.size();
    out[k].middle = median(m);
    if (noise.size() > 1) out[k].noise = robust_sd(noise);
  };
  for (size_t a = 0; a < 3; a++) put(a, middle[a], off[a]);
  put(3, tip[0], tip[0]), put(4, tip[1], tip[1]), put(5, size, size), put(6, near, near_off);
  // (the pack under no load is not known here: from one sample to the next)
  out[7].n = (int)g.pack_counts.size();
  const double mv = body.numbers.board_battery.mv_per_64 / 64.0;
  if (out[7].n > 2) out[7].middle = median(g.pack_counts) * mv, out[7].noise = neighbours_noise(g.pack_counts) * mv;
  Values every;
  for (size_t i = 1; i < g.frames.size(); i++)
    if (g.frames[i].first == g.frames[i - 1].first + 1) every.push_back((double)(g.frames[i].second - g.frames[i - 1].second) / 1000);
  out[8].n = (int)every.size(), out[8].middle = median(every);
  if (every.size() > 1) out[8].noise = robust_sd(every);
  // his second against the mind's, over a stretch in which a millisecond is a few parts in a million
  if (!g.board_s.empty() && g.board_s.back() - g.board_s.front() > c.clock_min_s) {
    Values x, y;  // (less the start: a line through numbers near 0)
    for (size_t i = 0; i < g.board_s.size(); i++)
      if (g.board_s[i] - g.board_s.front() > c.clock_min_s / 4.0)  // the first readings waited for the loop to begin
        x.push_back(g.board_s[i] - g.board_s.front()), y.push_back((g.mind_s[i] - g.mind_s.front() - x.back()) * 1e6);
    const Line l = robust_line(x, y, 1000);
    out[9].n = (int)x.size(), out[9].middle = l.b, out[9].noise = l.b_se;
  }
  out[10].n = (int)g.late_ms.size(), out[10].middle = median(g.late_ms), out[10].noise = robust_sd(g.late_ms);
  return out;
}

}  // namespace learn
}  // namespace kilo
