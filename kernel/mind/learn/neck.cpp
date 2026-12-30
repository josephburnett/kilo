#include "learn/neck.h"
#include <algorithm>
#include <map>
#include <memory>
#include "camera/camera.h"
#include "cross/turn.h"
#include "learn/gathered.h"
#include "learn/numbers.h"
#include "state/view.h"
#include "util/seeded_random.h"
#include "vision/working.h"

namespace kilo {
namespace learn {

using state::P3;

Neck Neck::of(const ModelNumbers& n) {
  Neck k;
  k.tip = n.model.head.pan_tip_deg, k.lean = n.model.head.pan_lean_deg, k.pan = n.model.head.pan_scale, k.tilt = n.model.head.tilt_scale;
  return k;
}

ModelNumbers Neck::in(ModelNumbers n) const {
  n.model.head.pan_tip_deg = tip, n.model.head.pan_lean_deg = lean, n.model.head.pan_scale = pan, n.model.head.tilt_scale = tilt;
  return n;
}

namespace {

constexpr double kStretchUs = 1e6;  // pairs further apart than this are of two stretches

P3 unit(const P3& p) { return p * (1 / sqrt(dot(p, p))); }
P3 crossed(const P3& a, const P3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// The one turn that takes the rays `a` (of the picture before) to `b` (of the one after) best, a ray that ends further
// than `off` (radians) from where the turn has it left out; deg about the camera's right, down and ahead. False: too few stay.
bool turn_between(const std::vector<P3>& a, const std::vector<P3>& b, double off, size_t least, P3* by) {
  state::Frame3 turn;
  std::vector<bool> in(a.size(), true);
  for (int round = 0; round < 6; round++) {
    std::vector<Values> m(3, Values(3, 0));
    Values v(3, 0);
    size_t n = 0;
    for (size_t i = 0; i < a.size(); i++) {
      const P3 p = turn.turned(a[i]), e = b[i] - p;
      if (round >= 2) in[i] = dot(e, e) <= off * off;
      if (!in[i]) continue;
      n++;
      // (a small turn d more moves p by d x p)
      const P3 g = crossed(p, e);
      const double pp = dot(p, p), q[3] = {p.x, p.y, p.z};
      v[0] += g.x, v[1] += g.y, v[2] += g.z;
      for (size_t r = 0; r < 3; r++)
        for (size_t c = 0; c < 3; c++) m[r][c] += (r == c ? pp : 0) - q[r] * q[c];
    }
    if (n < least || n * 2 < a.size()) return false;
    const Values d = solve_told(m, v);
    turn = state::turned_about({d[0] * 180 / kPi, d[1] * 180 / kPi, d[2] * 180 / kPi}).of(turn);
  }
  *by = state::turn_of(turn);
  return true;
}

double told_at(const std::vector<NeckWay>& w, double us, double NeckWay::*v) {
  const auto b = std::upper_bound(w.begin(), w.end(), us, [](double t, const NeckWay& x) { return t < x.at_us; });
  if (b == w.begin() || b == w.end()) return NAN;
  const NeckWay &p = *std::prev(b), &q = *b;
  return p.*v + (us - p.at_us) / (q.at_us - p.at_us) * (q.*v - p.*v);
}

// What the model with a neck says of a pair. False: the keys do not reach.
bool said(const state::Body& model, const std::vector<NeckWay>& at, const NeckPair& p, const Neck& k, NeckSaid* o) {
  // (as late as head_turned has the servos follow, and later by the neck's own)
  const double early = (model.numbers.sources.camera.lag_ms + model.servo_lag_ms + model.servo_tau_ms + k.late_ms) * 1000;
  o->from = {told_at(at, p.from_us - early, &NeckWay::pan), told_at(at, p.from_us - early, &NeckWay::tilt)};
  o->to = {told_at(at, p.to_us - early, &NeckWay::pan), told_at(at, p.to_us - early, &NeckWay::tilt)};
  o->turn[0] = o->turn[1] = o->turn[2] = NAN;
  if (!isfinite(o->from.pan) || !isfinite(o->to.pan)) return false;
  cross::picture_turn(model, p.body, o->from, o->to, o->turn);
  o->turn[0] *= k.lens, o->turn[1] *= k.lens;
  return true;
}

std::unique_ptr<state::Body> with(const state::Body& body, const Neck& k) {
  return std::make_unique<state::Body>(power::spec_moves(), k.in(body.numbers));
}

// What a neck leaves of every pair: three numbers each; NAN where the keys do not reach.
Values left_by(const state::Body& body, const NeckSeen& s, const Neck& k) {
  const std::vector<NeckSaid> says = neck_says(body, s, k);
  Values out(3 * s.pairs.size(), NAN);
  for (size_t i = 0; i < s.pairs.size(); i++)
    for (size_t a = 0; a < 3; a++) out[3 * i + a] = s.pairs[i].seen[a] - says[i].turn[a];
  return out;
}

double rms_of(const Values& v) {
  double sum = 0;
  size_t n = 0;
  for (double x : v)
    if (isfinite(x)) sum += x * x, n++;
  return n > 0 ? sqrt(3 * sum / (double)n) : NAN;  // (a pair is three of them)
}

// Each of what is left counts whole up to `bend`, and less beyond it: one wild pair does not pull the neck.
double weight(double left, double bend) { return fabs(left) <= bend ? 1 : bend / fabs(left); }

}  // namespace

NeckSeen neck_seen(const recording::Recording& r, const state::Body& body, bool motions_only, bool steady_only) {
  const auto& n = numbers().loops.neck;
  const Gathered g(r, body);
  NeckSeen out;
  out.steady = steady_only;
  // (Gathered has the head as late as head_turned has the servos follow: back to when it was told)
  const double behind = (body.servo_lag_ms + body.servo_tau_ms) * 1000;
  for (const Way& w : g.ways) out.ways.push_back({(double)w.at_us - behind, w.pan, w.tilt, w.held && !w.stream});
  const auto when = [&](uint32_t seq) {
    const auto f = std::lower_bound(g.frames.begin(), g.frames.end(), std::make_pair(seq, INT64_MIN));
    return f != g.frames.end() && f->first == seq ? (double)f->second : NAN;
  };
  const double level = body.numbers.loops.still.level_dps, gap = body.numbers.loops.cross.gap_ms * 1000;
  const double lag = body.numbers.sources.camera.lag_ms * 1000;
  double lo[2] = {INFINITY, INFINITY}, hi[2] = {-INFINITY, -INFINITY}, last = -INFINITY;
  int in_stretch = 0;
  // A pair counts when his body was still between its pictures and the head was told to turn, wherever in the range the
  // head's lateness is looked for in.
  const auto add = [&](NeckPair p) {
    if (!(p.to_us > p.from_us)) return;
    bool still = true;
    if (!cross::over(g.samples, p.from_us - lag, p.to_us - lag, gap, [&](double dt, const double* rate) {
          for (int k = 0; k < 3; k++) p.body[k] += rate[k] * dt, still = still && fabs(rate[k]) < level;
        }) ||
        !still)
      return;
    // (told to turn at any time the head could still be following it)
    const double a = p.from_us - lag - behind - n.late_most_ms * 1000, b = p.to_us - lag - behind + n.late_most_ms * 1000;
    double pans[2] = {INFINITY, -INFINITY}, tilts[2] = {INFINITY, -INFINITY};
    for (const NeckWay& w : out.ways) {
      if (w.at_us < a || w.at_us > b) continue;
      if (!w.held) return;  // (limp or let go: nobody knows where the head is; or a play has his legs: his body is not still)
      pans[0] = std::min(pans[0], w.pan), pans[1] = std::max(pans[1], w.pan), tilts[0] = std::min(tilts[0], w.tilt), tilts[1] = std::max(tilts[1], w.tilt);
    }
    const double pan = told_at(out.ways, p.to_us - lag - behind, &NeckWay::pan), tilt = told_at(out.ways, p.to_us - lag - behind, &NeckWay::tilt);
    if (!isfinite(pan) || !(pans[1] >= pans[0])) return;
    const double most = pans[1] - pans[0] + tilts[1] - tilts[0];
    // steadily: as fast in the first half of that time as in the second. A servo that follows what it is told late, however
    // it does, is then just that much behind, which is all the model has of it; where the telling starts or stops it is not
    if (steady_only) {
      const double mid = (a + b) / 2;
      for (double NeckWay::*v : {&NeckWay::pan, &NeckWay::tilt}) {
        const double first = told_at(out.ways, mid, v) - told_at(out.ways, a, v), second = told_at(out.ways, b, v) - told_at(out.ways, mid, v);
        if (!(fabs(first - second) <= n.steady_pct / 100.0 * (fabs(first) + fabs(second)) / 2 + n.told_min_deg / 10)) return;
      }
    }
    if (most < n.told_min_deg) return;
    if (p.to_us - last > kStretchUs || in_stretch >= n.stretch_pairs) out.stretches++, in_stretch = 0;
    p.stretch = out.stretches - 1, last = p.to_us, in_stretch++;
    lo[0] = std::min(lo[0], pan), hi[0] = std::max(hi[0], pan), lo[1] = std::min(lo[1], tilt), hi[1] = std::max(hi[1], tilt);
    out.pairs.push_back(p);
  };

  // by the points two pictures share
  kilo_rec_tracks_t before = {}, now;
  bool any = false;
  const double off = n.point_off_px / (body.numbers.model.camera.focal * vision::kWorkingW);
  for (const recording::Item& i : r.items()) {
    if (motions_only || i.kind != KILO_WALK_RECORD_TRACKS || i.len < sizeof now) continue;
    memcpy(&now, r.payload(i), sizeof now);
    out.by_points = true;
    if (any && now.seq == before.seq + 1 && now.say == KILO_TRACKS_SAY_OK && before.say == KILO_TRACKS_SAY_OK) {
      std::map<uint16_t, int> was;
      for (int k = 0; k < before.n; k++) was[before.id[k]] = k;
      std::vector<P3> a, b;
      for (int k = 0; k < now.n; k++) {
        const auto w = was.find(now.id[k]);
        if (w == was.end() || now.age[k] == 0) continue;
        a.push_back(unit(state::looks_along(body, before.x[w->second] / 16.0 / vision::kWorkingW, before.y[w->second] / 16.0 / vision::kWorkingH)));
        b.push_back(unit(state::looks_along(body, now.x[k] / 16.0 / vision::kWorkingW, now.y[k] / 16.0 / vision::kWorkingH)));
      }
      P3 by;
      if (a.size() >= (size_t)n.points_min && turn_between(a, b, off, (size_t)n.points_min, &by)) {
        NeckPair p;
        p.from_us = when(before.seq), p.to_us = when(now.seq);
        p.seen[0] = by.y, p.seen[1] = -by.x, p.seen[2] = by.z;
        add(p);
      }
    }
    before = now, any = true;
  }
  const auto done = [&] {
    out.pan_deg = hi[0] > lo[0] ? hi[0] - lo[0] : 0, out.tilt_deg = hi[1] > lo[1] ? hi[1] - lo[1] : 0;
    Values far;
    size_t at = 0;
    for (const Way& w : g.ranges) {  // (in time order, as the pairs are)
      while (at < out.pairs.size() && out.pairs[at].to_us + kStretchUs < (double)w.at_us) at++;
      if (at < out.pairs.size() && out.pairs[at].from_us - kStretchUs <= (double)w.at_us) far.push_back(w.ahead);
    }
    out.far_mm = far.empty() ? (double)body.numbers.loops.range.max_mm : median(far);
  };
  if (out.by_points) {
    done();
    return out;
  }
  // by each picture's own motion
  const double px = state::px_per_deg(body, (int)camera::kWidth / body.numbers.loops.sight.picture_bin);
  for (const kilo_rec_motion_t& m : g.motions) {
    if (m.quality == 0) continue;
    NeckPair p;
    p.from_us = when(m.before), p.to_us = when(m.seq);
    p.seen[0] = m.shift_x / 256.0 / px, p.seen[1] = m.shift_y / 256.0 / px, p.seen[2] = m.roll / 256.0;
    add(p);
  }
  done();
  return out;
}

std::vector<NeckSaid> neck_says(const state::Body& body, const NeckSeen& seen, const Neck& neck) {
  const auto model = with(body, neck);
  std::vector<NeckSaid> out(seen.pairs.size());
  for (size_t i = 0; i < seen.pairs.size(); i++) said(*model, seen.ways, seen.pairs[i], neck, &out[i]);
  return out;
}

double neck_leaves(const state::Body& body, const NeckSeen& seen, const Neck& neck) { return rms_of(left_by(body, seen, neck)); }

NeckFit neck_fit(const state::Body& body, const NeckSeen& seen, bool hold_lens) {
  const auto& n = numbers().loops.neck;
  constexpr int kN = Neck::kNumbers;
  NeckFit f;
  f.is = Neck(), f.is.lens = 1;
  for (int k = 0; k < kN; k++) f.sd[k] = NAN;
  Values moved;
  for (const NeckPair& p : seen.pairs)
    for (double x : p.seen) moved.push_back(x);
  f.moved_deg = rms_of(moved), f.left_plain_deg = neck_leaves(body, seen, Neck());
  if ((int)seen.pairs.size() < n.pairs_min || seen.pan_deg < n.span_min_deg) return f;
  // the tilt's share and the lens are told apart by pans at more tilts than one; without them the lens stays the model's
  // and each share is the product with it
  const bool tilts = seen.tilt_deg >= n.span_min_deg;
  // ... and how late the head is shows where a turn begins and ends: about a steady one, being late changes nothing
  const bool told[kN] = {true, true, true, tilts, tilts && !hold_lens, !seen.steady};
  const double step[kN] = {0.05, 0.05, 0.001, 0.001, 0.001, 0.5};
  f.any = true;
  std::copy(told, told + kN, f.told);

  Neck at = f.is;
  Values left = left_by(body, seen, at);
  double bend = 3 * robust_sd(left), damp = 1e-3;
  const auto cost = [&](const Values& l) {
    double sum = 0;
    for (double x : l)
      if (isfinite(x)) sum += fabs(x) <= bend ? x * x : bend * (2 * fabs(x) - bend);
    return sum;
  };
  std::vector<Values> slope(kN);  // of what is left, by each number
  const auto slopes = [&] {
    for (int k = 0; k < kN; k++) {
      if (!told[k]) continue;
      Neck more = at;
      more[k] += step[k];
      slope[(size_t)k] = left_by(body, seen, more);
      for (size_t i = 0; i < left.size(); i++) slope[(size_t)k][i] = (slope[(size_t)k][i] - left[i]) / step[k];
    }
  };
  // The normal equations over the pairs of some stretches (count[s] times each).
  const auto normal = [&](const std::vector<int>& count, std::vector<Values>* m, Values* v) {
    m->assign(kN, Values(kN, 0)), v->assign(kN, 0);
    for (size_t i = 0; i < left.size(); i++) {
      const int times = count.empty() ? 1 : count[(size_t)seen.pairs[i / 3].stretch];
      if (times == 0 || !isfinite(left[i])) continue;
      const double w = times * weight(left[i], bend);
      for (int a = 0; a < kN; a++) {
        if (!told[a] || !isfinite(slope[(size_t)a][i])) continue;
        (*v)[(size_t)a] -= w * slope[(size_t)a][i] * left[i];
        for (int b = 0; b < kN; b++)
          if (told[b] && isfinite(slope[(size_t)b][i])) (*m)[(size_t)a][(size_t)b] += w * slope[(size_t)a][i] * slope[(size_t)b][i];
      }
    }
  };
  for (f.rounds = 0; f.rounds < n.rounds; f.rounds++) {
    slopes();
    std::vector<Values> m;
    Values v;
    normal({}, &m, &v);
    bool better = false;
    double moved_by = 0;
    for (int tries = 0; tries < 8 && !better; tries++, damp *= 10) {
      std::vector<Values> d = m;
      for (size_t a = 0; a < (size_t)kN; a++) d[a][a] *= 1 + damp;
      const Values by = solve_told(d, v);
      Neck next = at;
      for (int k = 0; k < kN; k++) next[k] += by[(size_t)k];
      next.late_ms = std::clamp(next.late_ms, -(double)n.late_most_ms, (double)n.late_most_ms);
      const Values l = left_by(body, seen, next);
      if (!(cost(l) < cost(left))) continue;
      moved_by = 0;
      for (int k = 0; k < kN; k++) moved_by = std::max(moved_by, fabs(next[k] - at[k]) / step[k]);
      at = next, left = l, better = true;
    }
    if (!better) break;
    damp = std::max(damp / 100, 1e-6);
    bend = std::max(3 * robust_sd(left), 1e-3);
    if (moved_by < 0.02) break;
  }
  f.is = at, f.left_deg = rms_of(left);

  // its spread: the stretches drawn again, each draw one step on from the answer
  slopes();
  std::vector<Values> m;
  Values v;
  normal({}, &m, &v);
  double tie = 0;
  for (int a = 0; a < kN; a++)
    for (int b = a + 1; b < kN; b++) {
      if (!told[a] || !told[b] || !(m[(size_t)a][(size_t)a] > 0) || !(m[(size_t)b][(size_t)b] > 0)) continue;
      // (how the best of one moves with the other held elsewhere: minus their share of the equations)
      const double by = -m[(size_t)a][(size_t)b] / sqrt(m[(size_t)a][(size_t)a] * m[(size_t)b][(size_t)b]);
      if (fabs(by) > fabs(tie)) tie = by, f.tied[0] = a, f.tied[1] = b;
    }
  f.tied_by = tie;
  if (seen.stretches >= 3) {
    SeededRandom chance(1);
    std::vector<Values> draws(kN);
    for (int i = 0; i < n.draws; i++) {
      std::vector<int> count((size_t)seen.stretches, 0);
      for (int k = 0; k < seen.stretches; k++) count[(size_t)(chance.random() * seen.stretches)]++;
      normal(count, &m, &v);
      const Values by = solve_told(m, v);
      for (int k = 0; k < kN; k++) draws[(size_t)k].push_back(by[(size_t)k]);
    }
    // ... and what the lens off the axes may add: a share of a share or of the lens; of an angle, of what a turn is told by
    // (the roll against the shift: half a radian's worth at most)
    const double* place = body.numbers.model.camera.place_mm;
    f.off_axis = sqrt(place[0] * place[0] + place[1] * place[1] + place[2] * place[2]) / seen.far_mm;
    // (and a share read from the picture's own motion is known no better than that motion reads a turn)
    const double share = seen.by_points ? f.off_axis : hypot(f.off_axis, n.picture_pm);
    const double may[kN] = {f.off_axis / 2 * 180 / kPi, f.off_axis / 2 * 180 / kPi, share, share, share, 0};
    for (int k = 0; k < kN; k++)
      if (told[k]) f.sd[k] = hypot(spread_of_draws(draws[(size_t)k]), may[k]);
  }
  return f;
}

}  // namespace learn
}  // namespace kilo
