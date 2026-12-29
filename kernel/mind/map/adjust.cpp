#include "map/adjust.h"
#include "map/num.h"
#include "planner/fmath.h"

namespace kilo {
namespace map {

namespace {

using planner::real;
float fsqrt(float a) { return (float)planner::m_sqrt((real)a); }
float fcos(double a) { return (float)planner::m_cos((real)a); }
float fsin(double a) { return (float)planner::m_sin((real)a); }
constexpr float kRhoLeast = 1e-6f;
constexpr int kPoses = AdjustWork::kPoses;

uint16_t u16(double v) { return (uint16_t)d_round(v < 0 ? 0 : v > 65535 ? 65535 : v); }
int16_t s16(double v) { return (int16_t)d_round(v < -32768 ? -32768 : v > 32767 ? 32767 : v); }

// The last keyframes and the landmarks seen from them, together.
bool bundle(const state::Body& body, const Estimate& e, AdjustWork* w, Adjusted* out) {
  const ModelNumbers& n = body.numbers;
  const auto& k = n.loops.map;
  // which keyframes: the newest, in the order they were taken; the first of them stays where it is
  int win[Adjusted::kKeysMost], keys = 0;
  const int most = k.adjust_keys < Adjusted::kKeysMost ? (k.adjust_keys < 2 ? 2 : k.adjust_keys) : Adjusted::kKeysMost;
  for (int i = 0; i < kKeys; i++) {
    if (!e.key[i].used) continue;
    int at = keys;
    while (at > 0 && e.key[win[at - 1]].id > e.key[i].id) at--;  // its place among those kept, by id
    if (keys == most) {
      if (at == 0) continue;  // older than all kept
      for (int j = 0; j + 1 < at; j++) win[j] = win[j + 1];  // the oldest goes
      win[at - 1] = i;
    } else {
      for (int j = keys; j > at; j--) win[j] = win[j - 1];
      win[at] = i, keys++;
    }
  }
  if (keys < 2) return false;
  int of_slot[kKeys];
  for (int i = 0; i < kKeys; i++) of_slot[i] = kNone;
  double px[Adjusted::kKeysMost], py[Adjusted::kKeysMost], pth[Adjusted::kKeysMost];
  for (int i = 0; i < keys; i++) of_slot[win[i]] = i, px[i] = e.key[win[i]].x, py[i] = e.key[win[i]].y, pth[i] = e.key[win[i]].th;
  const int P = 3 * (keys - 1);

  // every sighting of a landmark from those keyframes, other than from the one it was first seen in
  int sightings = 0, landmarks = 0;
  for (int i = 0; i < kLandmarks; i++) w->first[i] = kNone;
  for (int wi = 0; wi < keys; wi++) {
    const Key& key = e.key[win[wi]];
    for (int o = 0; o < key.n && sightings < AdjustWork::kObs; o++) {
      const Key::Obs& ob = key.obs[o];
      const Landmark& l = e.landmark[ob.slot];
      if (!l.used() || l.id != ob.id || l.key == win[wi] || !e.key[l.key].used) continue;
      if (w->first[ob.slot] == kNone) landmarks++, w->rho[ob.slot] = l.rho, w->var[ob.slot] = l.var;
      w->obs_key[sightings] = (uint8_t)wi, w->obs_u[sightings] = ob.u, w->obs_v[sightings] = ob.v;
      w->next[sightings] = w->first[ob.slot], w->first[ob.slot] = (int16_t)sightings++;
    }
  }
  if (landmarks == 0) return false;

  const double weight = 1 / (k.seen_px * k.seen_px);
  double S[kPoses * kPoses], b[kPoses], first_sum = 0, last_sum = 0;
  int counted = 0;
  Camera cam[kKeys];
  for (int i = 0; i < kKeys; i++)
    if (e.key[i].used) cam[i] = camera_at(e.key[i].x, e.key[i].y, e.key[i].th, e.key[i].view, e.scale);
  // (one round more than asked: the last only measures what is left)
  for (int round = 0; round <= k.adjust_rounds; round++) {
    for (int i = 0; i < keys; i++) cam[win[i]] = camera_at(px[i], py[i], pth[i], e.key[win[i]].view, e.scale);
    for (int i = 0; i < P * P; i++) S[i] = 0;
    for (int i = 0; i < P; i++) b[i] = 0;
    // each keyframe to the one before it, by his steps and the gyro
    for (int wi = 1; wi < keys; wi++) {
      const Key::Came& came = e.key[win[wi]].came;
      const int j = 3 * (wi - 1);
      const int from = came.any && e.key[came.from].used && e.key[came.from].id == came.from_id ? of_slot[came.from] : kNone;
      if (from == kNone) {
        // nothing says how he came here: it is held where it is, loosely, so that the equations have an answer
        for (int a = 0; a < 3; a++) S[(j + a) * P + j + a] += a < 2 ? 1e-4 : 1e-2;
        continue;
      }
      const int i = from > 0 ? 3 * (from - 1) : kNone;
      const double c = fcos(pth[from]), s = fsin(pth[from]), dx = px[wi] - px[from], dy = py[wi] - py[from];
      const double ex = c * dx + s * dy - came.x, ey = -s * dx + c * dy - came.y, eth = wrapped(pth[wi] - pth[from] - came.th);
      // the three, each by this keyframe's place and heading, then by the one before's
      const double J[3][6] = {{c, s, 0, -c, -s, ey + came.y}, {-s, c, 0, s, -c, -(ex + came.x)}, {0, 0, 1, 0, 0, -1}};
      const double r[3] = {ex, ey, eth}, wt[3] = {1 / came.var_place, 1 / came.var_place, 1 / came.var_th};
      const int at[6] = {j, j + 1, j + 2, i == kNone ? kNone : i, i == kNone ? kNone : i + 1, i == kNone ? kNone : i + 2};
      for (int q = 0; q < 3; q++)
        for (int a = 0; a < 6; a++) {
          if (at[a] == kNone) continue;
          b[at[a]] -= wt[q] * J[q][a] * r[q];
          for (int c2 = 0; c2 < 6; c2++)
            if (at[c2] != kNone) S[at[a] * P + at[c2]] += wt[q] * J[q][a] * J[q][c2];
        }
    }
    // each landmark's sightings; its own unknown taken out of the equations as it goes
    double sum = 0;
    counted = 0;
    for (int slot = 0; slot < kLandmarks; slot++) {
      if (w->first[slot] == kNone) continue;
      const Landmark& l = e.landmark[slot];
      const int ai = of_slot[l.key] > 0 ? 3 * (of_slot[l.key] - 1) : kNone;
      // held to what the filter has of it, loosely: one sighting more must not throw it far
      const double held = 1 / (4.0 * w->var[slot] + 1e-30);
      double hrr = held, br = held * (l.rho - w->rho[slot]);
      float* hpr = w->hpr[slot];
      for (int i = 0; i < P; i++) hpr[i] = 0;
      for (int o = w->first[slot]; o != kNone; o = w->next[o]) {
        const int wi = w->obs_key[o], ci = wi > 0 ? 3 * (wi - 1) : kNone;
        float u, v, Jc[2][3], Ja[2][3], Jr[2];
        if (!landing(body, cam[l.key], cam[win[wi]], l.m, w->rho[slot], &u, &v, Jc, Ja, Jr)) continue;
        const double ru = w->obs_u[o] - u, rv = w->obs_v[o] - v, off = d_sqrt((ru * ru + rv * rv) * weight);
        sum += ru * ru + rv * rv, counted++;
        const double wt = weight * (off <= k.soft_sd ? 1 : k.soft_sd / off);
        for (int q = 0; q < 2; q++) {
          const double r = q == 0 ? ru : rv;
          hrr += wt * Jr[q] * Jr[q], br += wt * Jr[q] * r;
          for (int a = 0; a < 3; a++) {
            if (ci != kNone) {
              b[ci + a] += wt * Jc[q][a] * r, hpr[ci + a] += (float)(wt * Jc[q][a] * Jr[q]);
              for (int c2 = 0; c2 < 3; c2++) {
                S[(ci + a) * P + ci + c2] += wt * Jc[q][a] * Jc[q][c2];
                if (ai != kNone) S[(ci + a) * P + ai + c2] += wt * Jc[q][a] * Ja[q][c2], S[(ai + c2) * P + ci + a] += wt * Jc[q][a] * Ja[q][c2];
              }
            }
            if (ai != kNone) {
              b[ai + a] += wt * Ja[q][a] * r, hpr[ai + a] += (float)(wt * Ja[q][a] * Jr[q]);
              for (int c2 = 0; c2 < 3; c2++) S[(ai + a) * P + ai + c2] += wt * Ja[q][a] * Ja[q][c2];
            }
          }
        }
      }
      w->hrr[slot] = (float)hrr, w->br[slot] = (float)br;
      for (int i = 0; i < P; i++) {
        if (hpr[i] == 0) continue;
        b[i] -= hpr[i] * br / hrr;
        for (int j = 0; j < P; j++) S[i * P + j] -= hpr[i] * hpr[j] / hrr;
      }
    }
    if (round == 0) first_sum = counted > 0 ? sum / counted : 0;
    last_sum = counted > 0 ? sum / counted : 0;
    if (round == k.adjust_rounds) break;
    double L[kPoses * kPoses];
    for (int i = 0; i < P * P; i++) L[i] = S[i];
    if (!factor(L, P)) return false;
    solve(L, P, b);
    for (int wi = 1; wi < keys; wi++) px[wi] += b[3 * (wi - 1)], py[wi] += b[3 * (wi - 1) + 1], pth[wi] = wrapped(pth[wi] + b[3 * (wi - 1) + 2]);
    for (int slot = 0; slot < kLandmarks; slot++) {
      if (w->first[slot] == kNone) continue;
      double step = w->br[slot];
      for (int i = 0; i < P; i++) step -= w->hpr[slot][i] * b[i];
      w->rho[slot] += (float)(step / w->hrr[slot]);
    }
  }
  if (!invert(S, P)) return false;  // (of the last round: how sure the keyframes are of each other)

  out->adjusted = true;
  out->keys = 0, out->landmarks = 0;
  double moved = 0;
  for (int wi = 1; wi < keys; wi++) {
    const Key& key = e.key[win[wi]];
    out->key[out->keys++] = {(uint8_t)win[wi], key.id, px[wi], py[wi], pth[wi]};
    const double far = d_sqrt((px[wi] - key.x) * (px[wi] - key.x) + (py[wi] - key.y) * (py[wi] - key.y));
    moved = far > moved ? far : moved;
  }
  for (int slot = 0; slot < kLandmarks; slot++) {
    if (w->first[slot] == kNone) continue;
    const Landmark& l = e.landmark[slot];
    // how unsure its distance is left: by its own sightings, and by how unsure the keyframes are
    double var = 1 / w->hrr[slot], with = 0;
    for (int i = 0; i < P; i++)
      for (int j = 0; j < P; j++) with += w->hpr[slot][i] * S[i * P + j] * w->hpr[slot][j];
    var += with / ((double)w->hrr[slot] * w->hrr[slot]);
    Adjusted::LandmarkTo& to = out->landmark[out->landmarks++];
    to.slot = (uint16_t)slot, to.id = l.id, to.rho = w->rho[slot], to.var = (float)var;
    to.placed = to.rho > kRhoLeast && fsqrt(to.var) * 100 <= (float)k.placed_pct * to.rho;
  }
  kilo_rec_map_adjusted_t& r = out->record;
  r = {};
  r.frame = e.frame, r.keys = (uint8_t)(keys - 1), r.rounds = (uint8_t)k.adjust_rounds, r.landmarks = u16(landmarks);
  r.before = u16(d_sqrt(first_sum) * 256), r.after = u16(d_sqrt(last_sum) * 256);
  r.moved = u16(moved * e.scale * 10), r.turned = s16(wrapped(pth[keys - 1] - e.key[win[keys - 1]].th) / kRad * 100);
  return true;
}

// Himself found again: the looks of the picture's tracks against the looks of the landmarks he does not follow.
bool find(const state::Body& body, const Estimate& e, AdjustWork* work, Adjusted* out) {
  const ModelNumbers& n = body.numbers;
  const auto& k = n.loops.map;
  if (!e.last_looks || !e.last_level || e.last_n < k.found_min) return false;
  // the landmarks tried: placed ones he does not follow, which should be in the picture or near it from where he
  // holds himself to be; lost, any of them
  Camera cams[kKeys];
  for (int i = 0; i < kKeys; i++)
    if (e.key[i].used) cams[i] = camera_at(e.key[i].x, e.key[i].y, e.key[i].th, e.key[i].view, e.scale);
  const Camera here = camera_at(e.x, e.y, e.th, e.last_view, e.scale);
  bool* tried = work->free_rho;
  for (int j = 0; j < kLandmarks; j++) {
    const Landmark& l = e.landmark[j];
    // (adrift, he looks for himself in the map he was given, not in the piece he has made since)
    tried[j] = l.placed() && (l.flags & Landmark::kLook) && (e.adrift ? !e.key[l.key].adrift : l.track == kNoTrack);
    if (!tried[j] || e.astray()) continue;
    float u, v;
    tried[j] = landing(body, cams[l.key], here, l.m, l.rho, &u, &v, nullptr, nullptr, nullptr) && u > -kWide / 4 && u < kWide * 5 / 4 &&
               v > -kHigh / 4 && v < kHigh * 5 / 4;
  }
  // each track's landmark by its look: the most alike, when clearly more alike than the next
  struct Pair {
    uint8_t at;
    int16_t slot;
  } pair[kSeen];
  int pairs = 0, of_key[kKeys] = {};
  for (int i = 0; i < e.last_n; i++) {
    // (it holds on to the map already)
    if (!e.last_looked[i] || (!e.adrift && e.last[i].slot != kNone && e.landmark[e.last[i].slot].placed())) continue;
    int best = kNone, least = 257, next = 257;
    for (int j = 0; j < kLandmarks; j++) {
      if (!tried[j]) continue;
      const int bits = unlike(e.landmark[j].look, e.last_look[i]);
      if (bits < least) next = least, least = bits, best = j;
      else if (bits < next) next = bits;
    }
    if (best == kNone || least > k.look_bits || next - least < k.look_lead_bits) continue;
    pair[pairs++] = {(uint8_t)i, (int16_t)best}, of_key[e.landmark[best].key]++;
  }
#ifdef KILO_MAP_DEBUG
  { int tried_n = 0, looked = 0; for (int j = 0; j < kLandmarks; j++) tried_n += tried[j]; for (int i = 0; i < e.last_n; i++) looked += e.last_looked[i];
    __builtin_printf("find at %u: tracks %d looked %d tried %d pairs %d lost %d adrift %d\n", e.frame, e.last_n, looked, tried_n, pairs, e.lost, e.adrift); }
#endif
  if (pairs < k.found_min) return false;
  int most = 0;
  for (int i = 0; i < kKeys; i++)
    if (of_key[i] > of_key[most]) most = i;
  // one place of his that puts them where the tracks are: looked for from where he holds himself to be, and from
  // where that keyframe was taken
  const double starts[2][3] = {{e.x, e.y, e.th}, {e.key[most].x, e.key[most].y, e.key[most].th}};
  const double noise = k.seen_px * k.seen_px, gate = k.gate_sd * k.gate_sd;
  int best_in = 0;
  double best[3] = {}, best_P[9] = {};
  for (int st = 0; st < 2; st++) {
    double x = starts[st][0], y = starts[st][1], th = starts[st][2], H[9];
    int in = 0;
    for (int round = 0; round < 10; round++) {
      const Camera cam = camera_at(x, y, th, e.last_view, e.scale);
      double b[3] = {0, 0, 0};
      for (int i = 0; i < 9; i++) H[i] = i % 4 == 0 ? 1e-9 : 0;
      in = 0;
      for (int p = 0; p < pairs; p++) {
        const Landmark& l = e.landmark[pair[p].slot];
        float u, v, Jc[2][3], Jr[2];
        if (!landing(body, cams[l.key], cam, l.m, l.rho, &u, &v, Jc, nullptr, Jr)) continue;
        const double ru = e.last[pair[p].at].u - u, rv = e.last[pair[p].at].v - v;
        const double sd2 = noise + l.var * (Jr[0] * Jr[0] + Jr[1] * Jr[1]), off = (ru * ru + rv * rv) / sd2;
        in += off <= gate;
        // (far from the answer nearly all miss: each counts for less the further off, none for nothing)
        const double wt = 1 / (sd2 * (1 + off / gate));
        for (int a = 0; a < 3; a++) {
          b[a] += wt * (Jc[0][a] * ru + Jc[1][a] * rv);
          for (int c = 0; c < 3; c++) H[a * 3 + c] += wt * (Jc[0][a] * Jc[0][c] + Jc[1][a] * Jc[1][c]);
        }
      }
      double L[9];
      for (int i = 0; i < 9; i++) L[i] = H[i];
      if (!factor(L, 3)) break;
      solve(L, 3, b);
      x += b[0], y += b[1], th = wrapped(th + b[2]);
    }
    if (in > best_in && invert(H, 3)) {
      best_in = in, best[0] = x, best[1] = y, best[2] = th;
      for (int i = 0; i < 9; i++) best_P[i] = H[i];
    }
  }
#ifdef KILO_MAP_DEBUG
  __builtin_printf("  best_in %d\n", best_in);
#endif
  if (best_in < k.found_min) return false;
  // Where he held himself to be, to within what the two can be apart: those landmarks are only followed again. Else he
  // is somewhere else than he held, which is believed when he is lost, or when more landmarks say so than hold now.
  double cov[3][3], x_mm, y_mm;
  e.world(&x_mm, &y_mm, cov);
  const double dx = best[0] - e.x, dy = best[1] - e.y, dth = wrapped(best[2] - e.th);
  const double far2 = k.gate_sd * k.gate_sd * (e.P[0][0] + e.P[1][1] + best_P[0] + best_P[4] + k.key_place_mm * k.key_place_mm / (e.scale * e.scale));
  const double turn2 = k.gate_sd * k.gate_sd * (e.P[2][2] + best_P[8] + e.view_var);
  out->again = !e.astray() && dx * dx + dy * dy <= far2 && dth * dth <= turn2;
  if (!out->again && !e.astray()) {
    // (not lost, he is believed to be somewhere else only where he says he may be, and by twice what holds now)
    const double jump2 = k.gate_sd * k.gate_sd * (cov[0][0] + cov[1][1]) / (e.scale * e.scale);
    if (best_in < 2 * e.last_placed || dx * dx + dy * dy > jump2 + far2 || dth * dth > k.gate_sd * k.gate_sd * cov[2][2] + turn2) return false;
  }
  out->found = !out->again, out->found_frame = e.frame;
  out->x = best[0], out->y = best[1], out->th = best[2];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) out->P[i][j] = best_P[i * 3 + j] * (pairs > k.seen_like ? (double)pairs / k.seen_like : 1);
  out->key_slot = (uint8_t)most, out->alike = (uint8_t)pairs, out->held = (uint8_t)best_in, out->binds = 0;
  const Camera cam = camera_at(best[0], best[1], best[2], e.last_view, e.scale);
  for (int p = 0; p < pairs; p++) {
    const Landmark& l = e.landmark[pair[p].slot];
    float u, v, Jr[2];
    if (!landing(body, cams[l.key], cam, l.m, l.rho, &u, &v, nullptr, nullptr, Jr)) continue;
    const double ru = e.last[pair[p].at].u - u, rv = e.last[pair[p].at].v - v;
    if (ru * ru + rv * rv > gate * (noise + l.var * (Jr[0] * Jr[0] + Jr[1] * Jr[1]))) continue;
    out->bind[out->binds++] = {e.last[pair[p].at].track, (uint16_t)pair[p].slot, l.id};
  }
  return true;
}

}  // namespace

bool adjust(const state::Body& body, const Estimate& e, AdjustWork* work, Adjusted* out) {
  if (!e.key_new && !e.astray()) return false;
  out->adjusted = out->found = out->again = false;
  bool any = false;
  if (e.key_new) any = bundle(body, e, work, out);
  any = find(body, e, work, out) || any;
  if (any) out->serial++;
  return any;
}

}  // namespace map
}  // namespace kilo
