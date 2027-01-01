#include "map/estimate.h"
#include "map/num.h"
#include "planner/fmath.h"
#include "util/mem.h"

namespace kilo {
namespace map {

namespace {

using planner::real;
float fcos(double a) { return (float)planner::m_cos((real)a); }
float fsin(double a) { return (float)planner::m_sin((real)a); }
float fsqrt(float a) { return (float)planner::m_sqrt((real)a); }
double clamped(double v, double lo, double hi) { return d_round(v < lo ? lo : v > hi ? hi : v); }
int16_t s16(double v) { return (int16_t)clamped(v, -32768, 32767); }
uint16_t u16(double v) { return (uint16_t)clamped(v, 0, 65535); }
int32_t s32(double v) { return (int32_t)clamped(v, -2147483647.0, 2147483647.0); }
uint8_t u8(double v) { return (uint8_t)clamped(v, 0, 255); }

constexpr float kRhoLeast = 1e-6f;  // a landmark is no further than a kilometre: its inverse distance stays positive
constexpr int kHash = 4096;         // more than twice the landmarks
constexpr float kUnknown = 1e4f;    // a distance not known is taken to be unsure by a hundred times itself

// Which landmark each track is, for one picture.
struct Bound {
  int16_t slot[kHash];
  void build(const Estimate& e) {
    for (int i = 0; i < kHash; i++) slot[i] = kNone;
    for (int i = 0; i < kLandmarks; i++) {
      const Landmark& l = e.landmark[i];
      if (!l.used() || l.track == kNoTrack) continue;
      int h = l.track % kHash;
      while (slot[h] != kNone) h = (h + 1) % kHash;
      slot[h] = (int16_t)i;
    }
  }
  int of(const Estimate& e, uint16_t track) const {
    for (int h = track % kHash; slot[h] != kNone; h = (h + 1) % kHash)
      if (e.landmark[slot[h]].track == track) return slot[h];
    return kNone;
  }
};

// One track held against its landmark.
struct Held {
  int16_t slot;
  uint8_t at;         // which track of the picture
  bool in;            // it lands where a place of his can put it
  bool front;         // it is before the camera at all
  float u, v;         // where the track is
  float ru, rv;       // ... less where the landmark should land
  float Jc[2][3], Jr[2];
  float Ri[3];        // the inverse of its noise: xx, xy, yy
  float Rc[3];        // ... and of its noise as the covariance counts it, when its landmark's distance is not known
  bool heading_only;
  float w;
};

void inverse2(float a, float b, float c, float out[3]) {  // of [[a, b], [b, c]]
  const float det = a * c - b * b, i = det > 1e-20f ? 1 / det : 0;
  out[0] = c * i, out[1] = -b * i, out[2] = a * i;
}
float quad(const float m[3], float x, float y) { return m[0] * x * x + 2 * m[1] * x * y + m[2] * y * y; }

void told_landmark(Estimate* e, int slot, uint8_t flags) {
  Landmark& l = e->landmark[slot];
  if (e->told.landmarks >= Estimate::Told::kLandmarksMost) return;  // (kTell stays: it is told at a later picture)
  kilo_rec_landmark_t& r = e->told.landmark[e->told.landmarks++];
  r = {};
  r.id = l.id, r.key = e->key[l.key].id, r.track = l.first_track;
  float p[3] = {0, 0, 0};
  e->place(l, p);
  r.x = s16(p[0]), r.y = s16(p[1]), r.z = s16(p[2]);
  // its distance's deviation: that of the inverse distance, over its square
  r.sd = l.rho > kRhoLeast ? u16(e->scale * fsqrt(l.var) / (l.rho * l.rho)) : 65535;
  r.flags = (uint8_t)(flags | ((l.flags & Landmark::kFloor) ? KILO_MAP_ITEM_FLAGS_FLOOR : 0));
  l.flags = (uint8_t)((l.flags & ~(Landmark::kTell | Landmark::kMoved)) | Landmark::kTold);
}

void forget_landmark(Estimate* e, int slot) {
  Landmark& l = e->landmark[slot];
  if (l.flags & Landmark::kTold) told_landmark(e, slot, KILO_MAP_ITEM_FLAGS_FORGOTTEN);
  l.flags = 0, l.track = kNoTrack;
}

void told_key(Estimate* e, int slot, uint8_t flags) {
  if (e->told.keys >= Estimate::Told::kKeysMost) return;
  const Key& k = e->key[slot];
  kilo_rec_keyframe_t& r = e->told.key[e->told.keys++];
  r = {};
  r.id = k.id, r.frame = k.frame;
  r.x = s32(k.x * e->scale * 10), r.y = s32(k.y * e->scale * 10), r.heading = s16(k.th / kRad * 100);
  r.sd_x = u16(e->scale * d_sqrt(k.C[0][0]) * 10), r.sd_y = u16(e->scale * d_sqrt(k.C[1][1]) * 10);
  r.sd_heading = u16(d_sqrt(k.C[2][2]) / kRad * 100);
  int begun = 0;
  for (int i = 0; i < kLandmarks; i++) begun += e->landmark[i].used() && e->landmark[i].key == slot;
  r.begun = u8(begun), r.seen = k.n, r.flags = flags;
}

void forget_key(Estimate* e, int slot) {
  told_key(e, slot, KILO_MAP_ITEM_FLAGS_FORGOTTEN);  // its landmarks go with it, and are not told one by one
  for (int i = 0; i < kLandmarks; i++)
    if (e->landmark[i].used() && e->landmark[i].key == slot) e->landmark[i].flags = 0, e->landmark[i].track = kNoTrack;
  e->key[slot].used = false;
  if (e->ref == slot) e->ref = kNone;
}

// A slot for a keyframe. When the map he goes by is full one of its own goes: never the first, nor one of the last few (the
// adjustment's); of the rest the older of two that are as good as each other (nearer than key_like_mm, looking the same way
// to key_like_deg; one that hangs on the rest by his steps alone is not as good: young), else the one fewest placed
// landmarks hang on. Adrift, the piece he makes has room of its own (kPieceKeys) and takes nothing from the map he is
// looking for himself in.
int key_slot(const ModelNumbers& n, Estimate* e) {
  const auto& k = n.loops.map;
  int own = 0, free = kNone;
  uint16_t newest = 0, first = 0xFFFF;
  for (int i = 0; i < kKeys; i++) {
    const Key& a = e->key[i];
    if (!a.used) free = free == kNone ? i : free;
    if (e->by_now(a)) own++, newest = a.id > newest ? a.id : newest, first = a.id < first ? a.id : first;
  }
  if (free != kNone && own < (e->adrift ? kPieceKeys : kMapKeys)) return free;
  const auto may_go = [&](const Key& a) { return e->by_now(a) && a.id != first && a.id + k.adjust_keys <= newest; };
  const double like = k.key_like_mm / e->scale, turn = k.key_like_deg * kRad;
  int goes = kNone;
  for (int i = 0; i < kKeys && goes == kNone; i++) {
    const Key& a = e->key[i];
    if (!may_go(a)) continue;
    for (int j = 0; j < kKeys; j++) {
      const Key& b = e->key[j];
      if (j == i || b.id < a.id || !e->by_now(b) || (e->young(b) && !e->young(a))) continue;
      const double dx = a.x - b.x, dy = a.y - b.y;
      if (dx * dx + dy * dy < like * like && d_fabs(wrapped(a.th - b.th)) < turn) goes = i;
    }
  }
  if (goes == kNone) {
    int count[kKeys] = {}, least = 1 << 30;
    for (int i = 0; i < kLandmarks; i++) count[e->landmark[i].key] += e->landmark[i].placed();
    for (int i = 0; i < kKeys; i++)
      if (may_go(e->key[i]) && count[i] < least) least = count[i], goes = i;
  }
  if (goes == kNone) return kNone;
  forget_key(e, goes);
  return goes;
}

// A slot for a landmark. When the map is full one that is not followed now goes: one never placed before a placed
// one, and of those the one seen longest ago.
int landmark_slot(Estimate* e) {
  int goes = kNone;
  for (int i = 0; i < kLandmarks; i++) {
    const Landmark& l = e->landmark[i];
    if (!l.used()) return i;
    if (l.track != kNoTrack) continue;
    if (goes == kNone) {
      goes = i;
      continue;
    }
    const Landmark& g = e->landmark[goes];
    if (l.placed() != g.placed() ? !l.placed() : l.seen_frame < g.seen_frame) goes = i;
  }
  if (goes == kNone) return kNone;
  // one the recording knows is said to be forgotten: when there is no room left to say so at this picture, it stays
  if ((e->landmark[goes].flags & Landmark::kTold) && e->told.landmarks >= Estimate::Told::kLandmarksMost) return kNone;
  forget_landmark(e, goes);
  return goes;
}

// The covariance of where he is in the map's own mm (x, y, heading): the filter's and the keyframe's he hangs on.
void in_world(const Estimate& e, double cov[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) cov[i][j] = e.P[i][j];
  if (e.ref == kNone || !e.key[e.ref].used) return;
  const Key& k = e.key[e.ref];
  // a keyframe off by a turn puts him off by that turn times how far from it he is
  const double J[3][3] = {{1, 0, -(e.y - k.y)}, {0, 1, e.x - k.x}, {0, 0, 1}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      for (int a = 0; a < 3; a++)
        for (int b = 0; b < 3; b++) cov[i][j] += J[i][a] * k.C[a][b] * J[j][b];
}

// The scale told by something that knows a real length: z mm a map mm, its variance, and how well that source can
// know it at all (a share: the camera's height, the beam's width). What it is off by is the same at every picture,
// so its word is not counted again and again: it is taken only while the scale is less sure than the source can be.
void scale_told(const ModelNumbers& n, Estimate* e, double z, double var, double least, uint32_t from) {
  // Until his steps have carried him some way the map's size is the camera's own swing on the neck, which is known
  // in real mm, and by as much as the scale is wrong that swing is taken wrong: the map would follow the scale it
  // is asked for. So nothing tells the scale before then.
  if (e->pushed < n.loops.map.scale_push_mm || !share_holds(n, e->gain * z)) return;
  e->scale_from = from;
  least *= e->scale;
  if (e->scale_var <= least * least) return;
  const double gain = e->scale_var / (e->scale_var + var + least * least);
  e->scale += gain * (z - e->scale);
  e->scale_var *= 1 - gain;
  if (e->scale_var < least * least) e->scale_var = least * least;
}

// The landmarks on the floor say how long a map mm is: the camera's height gives each one's real distance. Which are
// on the floor is not known, but nothing is under it: of the landmarks seen below level, those the floor's plane
// would put furthest agree with each other, and the rest are nearer (on things). So the band of floor_band_pct
// that most of them share (floor_min at least), with few beyond it, is the floor.
void scale_by_floor(const ModelNumbers& n, Estimate* e) {
  const auto& k = n.loops.map;
  static constexpr int kMost = 96;
  float q[kMost];
  int16_t who[kMost];
  int m = 0;
  const float band = (float)k.floor_band_pct / 100;
  for (int i = 0; i < kLandmarks; i++) {
    Landmark& l = e->landmark[i];
    l.flags &= (uint8_t)~Landmark::kFloor;
    if (!l.placed() || !(l.floor_rho > 0) || fsqrt(l.var) > band * l.rho) continue;
    if (m == kMost) break;
    const float v = l.rho / l.floor_rho;
    int at = m++;
    for (; at > 0 && q[at - 1] > v; at--) q[at] = q[at - 1], who[at] = who[at - 1];  // in order, the least first
    q[at] = v, who[at] = (int16_t)i;
  }
  int best = kNone, most = 0;
  for (int i = 0; i + k.floor_min <= m; i++) {
    int j = i;
    while (j < m && q[j] <= q[i] * (1 + band)) j++;
    if (j - i >= k.floor_min && i * 4 <= j - i && j - i > most) best = i, most = j - i;
  }
  if (best == kNone) return;
  double sum = 0;
  for (int a = best; a < best + most; a++) sum += q[a], e->landmark[who[a]].flags |= Landmark::kFloor;
  const double z = sum / most;
  scale_told(n, e, z, z * z * band * band / most, k.height_sd_pct / 100.0, (uint32_t)most);
}

// The distance sensor against the map: its reading is how far off the nearest thing in its beam is, and the map's
// landmarks in the beam say how far that is in map mm. Nothing in the beam: the reading is unexplained, and is not
// forced in.
void range_against_map(const ModelNumbers& n, const Seen& s, const Camera& cam, const Camera* keys, Estimate* e) {
  const auto& k = n.loops.map;
  kilo_rec_range_map_residual_t& r = e->told.r;
  e->told.range = true;
  r = {};
  r.frame = s.frame, r.range = u16(s.range_mm);
  // the beam in the world: his heading's axes turned to it, as the camera's are
  const float cs = fcos(e->th), sn = fsin(e->th), back = (float)(1 / e->scale);
  const float axis[3] = {cs * s.view.beam[0] - sn * s.view.beam[1], sn * s.view.beam[0] + cs * s.view.beam[1], s.view.beam[2]};
  const float leaves[3] = {cam.o[0] + (cs * s.view.beam_at[0] - sn * s.view.beam_at[1]) * back,
                         cam.o[1] + (sn * s.view.beam_at[0] + cs * s.view.beam_at[1]) * back, s.view.beam_at[2] * back};
  if (axis[2] < -fsin(n.model.sensor.ultrasonic_floor_tilt_deg * kRad)) {
    r.flags = KILO_RANGE_MAP_FLAGS_FLOOR;
    return;
  }
  const float cone = fcos(n.model.sensor.ultrasonic_cone_deg * kRad);
  float nearest = 0, nearest_sd = 0;
  int which = kNone;
  static constexpr int kMost = 64;  // landmarks in the beam that are looked at, at most
  float fars[kMost];
  int in_beam = 0;
  for (int i = 0; i < kLandmarks; i++) {
    const Landmark& l = e->landmark[i];
    // (of the map he looks for himself in nothing says where it lies from him: only the piece he has made since counts)
    if (!l.placed() || !e->by_now(l)) continue;
    const Camera& a = keys[l.key];
    float d[3];
    mul(a.R, l.m, d);
    float p[3], far = 0, along = 0;
    for (int c = 0; c < 3; c++) p[c] = a.t[c] + d[c] / l.rho - leaves[c], far += p[c] * p[c], along += p[c] * axis[c];
    far = fsqrt(far);
    if (!(along > cone * far) || (p[2] + leaves[2]) * e->scale < k.range_floor_mm) continue;  // (a mark on the floor gives no echo)
    if (in_beam < kMost) fars[in_beam++] = far;
    if (which != kNone && far >= nearest) continue;
    nearest = far, which = i, nearest_sd = fsqrt(l.var) / (l.rho * l.rho);
  }
  if (which == kNone) {
    r.flags = KILO_RANGE_MAP_FLAGS_UNEXPLAINED;
    return;
  }
  const double in_map = nearest * e->scale, off = s.range_mm - in_map, share = k.range_sd_pct / 100.0;
  r.map = u16(in_map), r.off = s16(off), r.landmark = e->landmark[which].id;
  const double sd2 = share * share * s.range_mm * s.range_mm + e->scale * e->scale * nearest_sd * nearest_sd +
                     e->scale_var * nearest * nearest;
  if (off * off > k.gate_sd * k.gate_sd * sd2) {
    r.flags = KILO_RANGE_MAP_FLAGS_GATED;
    return;
  }
  // One landmark in a beam this wide may be anything; several at one distance are a thing that faces him, and the
  // reading is that thing's: then it says how long a map mm is.
  // (the nearest of several unsure distances is too near as a rule: the middle one of those at one distance is taken)
  for (int i = 1; i < in_beam; i++)
    for (int j = i; j > 0 && fars[j - 1] > fars[j]; j--) {
      const float t = fars[j];
      fars[j] = fars[j - 1], fars[j - 1] = t;
    }
  int from = kNone, same = 0;
  for (int i = 0; i < in_beam && from == kNone; i++) {
    for (same = 0; i + same < in_beam && fars[i + same] <= fars[i] * (1 + share);) same++;
    if (same >= k.range_min) from = i;
  }
  if (from == kNone) return;
  const double thing = fars[from + same / 2], thing_off = s.range_mm - thing * e->scale;
  if (thing_off * thing_off > k.gate_sd * k.gate_sd * sd2) return;
  r.flags = KILO_RANGE_MAP_FLAGS_USED;
  const double z = s.range_mm / thing, rel = nearest_sd / nearest;
  scale_told(n, e, z, z * z * rel * rel, share, e->scale_from + 1);
}

// What a track was begun as since is the same thing as the landmark it is found to be: the old one stays.
void begun_since(Estimate* e, const Adjusted::Bind& b) {
  for (int j = 0; j < kLandmarks; j++) {
    Landmark& l = e->landmark[j];
    if (j == b.slot || !l.used() || l.track != b.track) continue;
    if (l.placed()) l.track = kNoTrack;
    else forget_landmark(e, j);
  }
}

// The slow side's work taken in: the keyframes and landmarks where the adjustment put them, himself with the newest
// keyframe; and himself where a keyframe's looks have him.
void take_in(const Adjusted& a, Estimate* e) {
  if (a.serial == e->taken) return;
  e->taken = a.serial;
  if (a.adjusted) {
    for (int i = 0; i < a.keys; i++) {
      const Adjusted::KeyTo& to = a.key[i];
      Key& k = e->key[to.slot];
      if (!k.used || k.id != to.id) continue;
      if (to.slot == e->newest) {  // he goes with it, as he stands to it
        const double dth = to.th - k.th, c = fcos(dth), s = fsin(dth), rx = e->x - k.x, ry = e->y - k.y;
        e->x = to.x + c * rx - s * ry, e->y = to.y + s * rx + c * ry, e->th = wrapped(e->th + dth);
      }
      k.x = to.x, k.y = to.y, k.th = to.th;
      told_key(e, to.slot, KILO_MAP_ITEM_FLAGS_MOVED);
    }
    for (int i = 0; i < a.landmarks; i++) {
      const Adjusted::LandmarkTo& to = a.landmark[i];
      Landmark& l = e->landmark[to.slot];
      if (!l.used() || l.id != to.id) continue;
      // (the adjustment put a placed one behind its keyframe: it is no place, and no map file holds such a one. One with no
      // distance yet may lie anywhere along its ray, very far too: it is kept, and tells his heading)
      if (!(to.rho > 0) && (l.placed() || to.placed)) {
        forget_landmark(e, to.slot);
        continue;
      }
      l.rho = to.rho, l.var = to.var;
      if (l.flags & Landmark::kTold) l.flags |= Landmark::kTell | Landmark::kMoved;
      else if (!l.placed() && to.placed) l.flags |= Landmark::kPlaced | Landmark::kTell, l.since_s = e->time_s;
    }
    e->told.adjusted = true, e->told.a = a.record;
  }
  if (a.again) {  // landmarks he had lost sight of, where they should be: followed again, nothing else changes
    for (int i = 0; i < a.binds; i++) {
      const Adjusted::Bind& b = a.bind[i];
      Landmark& l = e->landmark[b.slot];
      if (!l.used() || l.id != b.id || l.track != kNoTrack) continue;
      bool free = true;
      for (int j = 0; j < kLandmarks && free; j++) {
        const Landmark& has = e->landmark[j];
        free = !(has.used() && has.track == b.track && !e->older(l, has));
      }
      if (!free) continue;
      begun_since(e, b);
      l.track = b.track, l.stray = 0, l.gone = 0;
    }
  }
  if (a.found && e->key[a.key_slot].used) {
    kilo_rec_found_t& f = e->told.f;
    f = {};
    f.frame = a.found_frame, f.key = e->key[a.key_slot].id, f.alike = a.alike, f.held = a.held;
    f.was_x = s32(e->x * e->scale * 10), f.was_y = s32(e->y * e->scale * 10), f.was_heading = s16(e->th / kRad * 100);
    f.x = s32(a.x * e->scale * 10), f.y = s32(a.y * e->scale * 10), f.heading = s16(a.th / kRad * 100);
    f.lost = e->seeking();
    e->told.found = true;
    // The piece of map he made while adrift hangs on a place that was never in the map: found in the map he had, it is let
    // go, and what he sees from here on is added to that map, from where he is in it. Found in the piece itself, he goes on
    // by it, and the map he had is still looked for.
    if (e->adrift && !e->key[a.key_slot].adrift) {
      for (int i = 0; i < kKeys; i++)
        if (e->key[i].used && e->key[i].adrift) forget_key(e, i);
      if (e->newest != kNone && !e->key[e->newest].used) e->newest = kNone;
      e->adrift = false, e->sought_s = 0;
    }
    e->x = a.x, e->y = a.y, e->th = a.th;
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) e->P[i][j] = a.P[i][j];
      e->P[i][3] = e->P[3][i] = e->P[i][4] = e->P[4][i] = 0;
    }
    for (int i = 0; i < a.binds; i++) {
      const Adjusted::Bind& b = a.bind[i];
      Landmark& l = e->landmark[b.slot];
      if (!l.used() || l.id != b.id) continue;
      begun_since(e, b);
      l.track = b.track, l.stray = 0, l.gone = 0;
    }
    // What else he follows hangs on where he held himself to be, not on where he is: it is let go (a landmark
    // never placed is forgotten), and begun again, or found again, from here.
    for (int j = 0; j < kLandmarks; j++) {
      Landmark& l = e->landmark[j];
      if (!l.used() || l.track == kNoTrack) continue;
      bool bound = false;
      for (int i = 0; i < a.binds && !bound; i++) bound = a.bind[i].slot == j && a.bind[i].id == l.id;
      if (bound) continue;
      l.track = kNoTrack;
      if (!l.placed()) forget_landmark(e, j);
    }
    e->ref = a.key_slot;
    e->lost = false, e->unheld = 0;
    e->finds++;
    e->stretch.flags |= KILO_MAP_RESIDUAL_FLAGS_LOST;  // the stretch has a jump in it: sight says nothing of its steps
  }
}

// His feet's push and the gyro's turn since the picture before carry him on.
void carried(const ModelNumbers& n, const Seen& s, Estimate* e) {
  const auto& k = n.loops.map;
  const double dt = s.dt_s < 1 ? s.dt_s : 1, push = s.body ? s.push_mm : 0;
  const double d = e->gain * push, turn = s.body ? s.turned_rad - e->drift * dt : 0;
  const double mid = e->th + turn / 2, c = fcos(mid), sn = fsin(mid);
  const int N = Estimate::kStates;
  // (How far a push carries him is not learned picture by picture, where a push is a few mm, but from each whole
  // stretch between keyframes (told_stretch): here it is only what makes a step unsure.)
  double F[N][N] = {{1, 0, -d * sn, d * sn * dt / 2, 0}, {0, 1, d * c, -d * c * dt / 2, 0}, {0, 0, 1, -dt, 0}, {0, 0, 0, 1, 0}, {0, 0, 0, 0, 1}};
  e->x += d * c, e->y += d * sn, e->th = wrapped(e->th + turn);
  double FP[N][N], P[N][N];
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) {
      FP[i][j] = 0;
      for (int a = 0; a < N; a++) FP[i][j] += F[i][a] * e->P[a][j];
    }
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) {
      P[i][j] = 0;
      for (int a = 0; a < N; a++) P[i][j] += FP[i][a] * F[j][a];
    }
  const auto& gyro = n.sources.gyro;
  double place = k.slip_mm2_mm * d_fabs(d) + k.rest_mm2_s * dt + push * push * e->P[4][4];
  double heading = (k.turn_deg2_s + gyro.noise_dps * gyro.noise_dps * gyro.sample_ms / 1000) * dt * kRad * kRad;
  // nothing says how he turned or went: he may face anywhere near, and be a step off. (Before the first keyframe there is
  // nothing for him to be off against: where he is then is where the map begins.)
  if (!s.body && e->newest != kNone) {
    heading += kRad * kRad * 30 * 30;
    place += k.tossed_mm * k.tossed_mm;
    e->stretch.flags |= KILO_MAP_RESIDUAL_FLAGS_NO_BODY;
  }
  if (s.rate_dps > k.tossed_dps) place += k.tossed_mm * k.tossed_mm;
  P[0][0] += place, P[1][1] += place, P[2][2] += heading, P[3][3] += k.drift_walk_dps2_s * dt * kRad * kRad;
  P[4][4] += k.share_walk_m * d_fabs(push) / 1000;
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) e->P[i][j] = (P[i][j] + P[j][i]) / 2;
  e->scale_var += k.scale_walk_m * d_fabs(d) * e->scale / 1000 * e->scale * e->scale;
  // the same step and turn from the last keyframe on, by themselves; a drift not known turns him the longer the more
  Estimate::Stretch& st = e->stretch;
  const double om = st.oth + turn / 2, drift_sd = d_sqrt(e->P[3][3]) * (st.s + dt);
  st.ox += d * fcos(om), st.oy += d * fsin(om), st.oth += turn;
  st.var_place += place, st.var_th = st.var_th - st.drifted * st.drifted + heading + drift_sd * drift_sd, st.drifted = drift_sd;
  e->pushed += d_fabs(push);
  e->stepped.ahead += model_share(n) * push, e->stepped.turned += turn;
  if (!s.body) e->stepped.breaks++;
  const bool handled = e->heard.tipped || (!s.stepping && d_fabs(turn) >= n.loops.footing.still_deg * kRad);
  e->handled += handled, e->in_hand = e->in_hand || handled;
  e->stretch.pictures++, e->stretch.push += s.push_mm, e->stretch.gyro += s.body ? s.turned_rad : 0, e->stretch.s += s.dt_s;
}

// Something his steps do not explain has moved him (a fall, a hand, a trick, a get-up; or he has looked for himself in the
// map so long that he can only be elsewhere: step): where he is no longer goes on from where he was. So from this picture he
// is adrift in the map he had, as at a start with the card's: what he follows hangs on a place that is his no more and is
// let go, the piece he made since an earlier throw with it, and what he took since sight lost him (young: only his steps say
// where it lies), and what he takes from here on is a piece of its own until a picture's looks find him in the map (take_in).
void thrown_off(const ModelNumbers& n, Estimate* e) {
  const auto& k = n.loops.map;
  e->thrown++;
  bool map = false;
  for (int i = 0; i < kKeys; i++) {
    if (!e->key[i].used) continue;
    if (e->key[i].adrift || e->young(e->key[i])) forget_key(e, i);
    else map = true;
  }
  e->broke_s = Estimate::kNotHeld;
  e->in_hand = false;
  for (int j = 0; j < kLandmarks; j++) {
    Landmark& l = e->landmark[j];
    if (!l.used()) continue;
    l.track = kNoTrack;
    if (!l.placed()) forget_landmark(e, j);
  }
  // A map with no placed landmark has nothing he could find himself by (he does that by landmarks whose place is
  // known: take_in): adrift in it he would look for himself for good. It is let go at once, and he begins anew from
  // here as at a start, by his steps and the gyro, until what he sees has places again.
  bool placed = false;
  for (int j = 0; j < kLandmarks && !placed; j++) placed = e->landmark[j].used() && e->landmark[j].placed();
  if (map && !placed) {
    for (int i = 0; i < kKeys; i++)
      if (e->key[i].used) forget_key(e, i);
    e->loaded = Estimate::Loaded();
    e->let_go++;
    map = false;
  }
  e->adrift = map;
  e->ref = kNone, e->newest = kNone;
  // (lost is "the map he has does not hold him": with no map left there is none to be lost in)
  e->lost = map, e->unheld = map ? (uint32_t)k.lost_pictures : 0;
  e->stretch = Estimate::Stretch();
  e->stretch.flags = KILO_MAP_RESIDUAL_FLAGS_LOST;
}

// The stretch since the last keyframe, as its two residuals: his steps against sight, the gyro against sight.
void told_stretch(const ModelNumbers& n, const Seen& s, Estimate* e) {
  if (e->newest == kNone) return;
  const Key& from = e->key[e->newest];
  // How far a push carries him in the map, from the stretch as a whole: sight's way along his heading over the
  // push, as sure as his steps' slip and his place at both ends leave it. (Picture by picture the filter learns
  // it too, but slowly: a picture's push is a few mm.)
  if (!(e->stretch.flags & (KILO_MAP_RESIDUAL_FLAGS_LOST | KILO_MAP_RESIDUAL_FLAGS_NO_BODY)) && d_fabs(e->stretch.push) >= n.loops.map.key_move_mm / 2 &&
      !e->lost) {
    const double c0 = fcos(from.th), s0 = fsin(from.th), push = e->stretch.push;
    const double z = (c0 * (e->x - from.x) + s0 * (e->y - from.y)) / push;
    const double var = (n.loops.map.slip_mm2_mm * d_fabs(push * e->gain) + 2 * (e->P[0][0] + e->P[1][1])) / (push * push);
    const double gain = e->P[4][4] / (e->P[4][4] + var);
    e->gain += gain * (z - e->gain);
    for (int i = 0; i < Estimate::kStates; i++) e->P[4][i] = e->P[i][4] = i == 4 ? e->P[4][4] * (1 - gain) : e->P[4][i] * (1 - gain);
  }
  const double share = e->gain * e->scale, c = fcos(from.th), sn = fsin(from.th);
  const double dx = (e->x - from.x) * e->scale, dy = (e->y - from.y) * e->scale, turn = wrapped(e->th - from.th);
  uint8_t flags = e->stretch.flags;
  if (e->scale_from > 0) flags |= KILO_MAP_RESIDUAL_FLAGS_SCALE_HELD;
  kilo_rec_step_residual_t& st = e->told.st;
  st = {};
  st.frame = s.frame, st.pictures = u16(e->stretch.pictures), st.push = s16(e->stretch.push * 10);
  st.ahead = s16((c * dx + sn * dy) * 10), st.aside = s16((c * dy - sn * dx) * 10), st.turn = s16(turn / kRad * 100);
  st.share = u16(share * 1000), st.sd_share = u16(e->share_sd() * 1000);
  st.off = s16((c * dx + sn * dy - e->stretch.push * share) * 10);
  st.floor = u8(e->scale_from), st.flags = flags;
  e->told.step = true;
  kilo_rec_heading_residual_t& h = e->told.h;
  h = {};
  h.frame = s.frame, h.ms = u16(e->stretch.s * 1000);
  h.gyro = s16(e->stretch.gyro / kRad * 100), h.sight = s16(turn / kRad * 100);
  h.off = s16(wrapped(e->stretch.gyro - turn) / kRad * 100);
  h.drift = s16(e->drift / kRad * 1000), h.sd_drift = u16(d_sqrt(e->P[3][3]) / kRad * 1000);
  h.flags = (uint8_t)(flags & ~KILO_MAP_RESIDUAL_FLAGS_SCALE_HELD);
  e->told.heading = true;
}

// Whether a landmark tells how far he has gone: it is placed, and surely not very far. (Of points whose distances are not
// known, all a little nearer than they are, a slide is told as a part of itself.)
bool tells(const Landmark& l) { return l.placed() && 2 * fsqrt(l.var) <= l.rho; }

// Where the landmarks he follows that go back to a time (back_to) have him by themselves, those that miss with those that
// hold (Estimate::says).
void say(const state::Body& body, const Held* held, int helds, const Camera* keys, double since_s, Estimate* e) {
  const ModelNumbers& n = body.numbers;
  Sighted of[kSeen];
  int m = 0;
  for (int i = 0; i < helds; i++) {
    const Landmark& l = e->landmark[held[i].slot];
    if (tells(l) && e->back_to(l) <= since_s) of[m++] = {held[i].at, held[i].slot};
  }
  double P[9], at[3] = {e->x, e->y, e->th};
  if (place_by(body, *e, keys, of, m, n.loops.map.say_rounds, at, P) < n.loops.map.held_min) return;
  const double like = m > n.loops.map.seen_like ? (double)m / n.loops.map.seen_like : 1, leg = n.params.leg_lb_mm;
  e->says[e->says_n++] = {since_s, at[0], at[1], at[2], d_sqrt(like * ((P[0] + P[4]) * e->scale * e->scale + P[8] * leg * leg))};
}

static_assert(kSpec.loops.map.lost_pictures <= Estimate::kBorne, "as many pictures are kept as it takes");
// Where he holds himself to be is where they have him. (What is begun from a place they do not bear out says nothing of the
// time before.)
bool as_held(const ModelNumbers& n, const Estimate& e) {
  const double dx = e.held.x - e.x, dy = e.held.y - e.y;
  return e.held_since_s < Estimate::kNotHeld && 2 * d_sqrt(dx * dx + dy * dy) * e.scale <= n.loops.footing.same_mm;
}

// A keyframe here: where he is, what each landmark in view looked like from here, and a landmark begun for every
// track that has none.
void take_key(const state::Body& body, const Seen& s, const Camera& cam, const Held* held, int helds,
              const Bound& bound, Estimate* e) {
  const ModelNumbers& n = body.numbers;
  const auto& k = n.loops.map;
  const int slot = key_slot(n, e);
  if (slot == kNone) return;
  told_stretch(n, s, e);
  Key& key = e->key[slot];
  key.used = true, key.adrift = e->adrift, key.tell = false, key.id = e->next_key++, key.frame = s.frame, key.time_s = e->time_s;
  key.since_s = d_min(e->borne_since_s, e->time_s), key.doubted = false;
  key.x = e->x, key.y = e->y, key.th = e->th, key.view = s.view;
  in_world(*e, key.C);
  // as he saw from here, so its landmarks lie: the attitude's error then stays in them, and so does what he was off
  // the keyframe he hung on (key_place_mm)
  key.C[2][2] += n.sources.gyro.gravity_noise_deg * n.sources.gyro.gravity_noise_deg * kRad * kRad;
  // ... and, taken in a turn, what the gyro's drift may have turned him since the last one: sight does not show it then
  key.C[0][0] += k.key_place_mm * k.key_place_mm / (e->scale * e->scale), key.C[1][1] += k.key_place_mm * k.key_place_mm / (e->scale * e->scale);
  // (the same drift in every stretch: the deviations add up, not their squares)
  if (e->stretch.turned) key.C[2][2] = (d_sqrt(key.C[2][2]) + e->stretch.drifted) * (d_sqrt(key.C[2][2]) + e->stretch.drifted);
  key.came = Key::Came();
  if (e->newest != kNone && !(e->stretch.flags & (KILO_MAP_RESIDUAL_FLAGS_LOST | KILO_MAP_RESIDUAL_FLAGS_NO_BODY))) {
    const Estimate::Stretch& st = e->stretch;
    key.came.any = true, key.came.from = (uint8_t)e->newest, key.came.from_id = e->key[e->newest].id;
    key.came.x = st.ox, key.came.y = st.oy, key.came.th = st.oth;
    key.came.var_place = st.var_place + 1e-6, key.came.var_th = st.var_th + 1e-12;
  }
  key.n = 0;
  for (int i = 0; i < helds; i++)
    if (held[i].in) key.obs[key.n++] = {(uint16_t)held[i].slot, e->landmark[held[i].slot].id, held[i].u, held[i].v};
  const vision::Tracks& t = *s.tracks;
  // A placed landmark he does not follow, which should be in this picture: with a track near where it should land
  // that looks like it, it is still there (the slow side makes the two one again: map/adjust.h). One not there
  // from gone_keys keyframes in a row is forgotten: nothing in the map is for ever. (Without looks nothing can be
  // said to be missing. Adrift, only of the piece he makes: where the map he had would have its own he does not know.)
  bool taken[kSeen] = {};
  for (int i = 0; i < kLandmarks && s.looks != nullptr && !e->astray(); i++) {
    Landmark& l = e->landmark[i];
    if (!l.placed() || l.track != kNoTrack || !(l.flags & Landmark::kLook) || l.key == slot || !e->by_now(l)) continue;
    float u, v;
    const Camera a = camera_at(e->key[l.key].x, e->key[l.key].y, e->key[l.key].th, e->key[l.key].view, e->scale);
    if (!landing(body, a, cam, l.m, l.rho, &u, &v, nullptr, nullptr, nullptr)) continue;
    const float edge = (float)k.refind_px;
    if (u < edge || v < edge || u > kWide - edge || v > kHigh - edge) continue;
    int best = kNone, least = k.look_bits + 1;
    bool unsaid = false;  // (a track there whose look has not been said yet: whether it is the landmark nothing says)
    for (int j = 0; j < t.n; j++) {
      const float du = t.of[j].x / 16.0f - u, dv = t.of[j].y / 16.0f - v;
      if (du * du + dv * dv > edge * edge || e->is_aside(t.of[j].id)) continue;
      if (!s.looks_of(j)) {
        unsaid = true;
        continue;
      }
      const int bits = unlike(l.look, s.looks[j]);
      if (bits < least) least = bits, best = j;
    }
    if (best != kNone) l.gone = 0;
    else if (!unsaid && ++l.gone >= k.gone_keys) forget_landmark(e, i);
  }
  const float down = -fsin(k.floor_down_deg * kRad);
  // the numbers landmarks of the map have, once a new one may meet one of them
  uint8_t has[8192];
  if (e->numbers_round) {
    mem_zero(has, sizeof has);
    for (int i = 0; i < kLandmarks; i++)
      if (e->landmark[i].used()) has[e->landmark[i].id >> 3] |= (uint8_t)(1u << (e->landmark[i].id & 7));
  }
  for (int i = 0; i < t.n; i++) {
    if (taken[i] || bound.of(*e, t.of[i].id) != kNone || e->is_aside(t.of[i].id)) continue;
    const float u = t.of[i].x / 16.0f, v = t.of[i].y / 16.0f;
    const int at = landmark_slot(e);
    if (at == kNone) break;
    Landmark& l = e->landmark[at];
    l = Landmark();
    while (e->next_landmark == 0 || (e->numbers_round && (has[e->next_landmark >> 3] >> (e->next_landmark & 7) & 1))) {
      if (e->next_landmark == 0 && !e->numbers_round) {  // (come round: from here on the numbers in use are looked up)
        e->numbers_round = true;
        mem_zero(has, sizeof has);
        for (int j = 0; j < kLandmarks; j++)
          if (e->landmark[j].used()) has[e->landmark[j].id >> 3] |= (uint8_t)(1u << (e->landmark[j].id & 7));
      }
      e->next_landmark++;
    }
    if (e->numbers_round) has[e->next_landmark >> 3] |= (uint8_t)(1u << (e->next_landmark & 7));
    l.flags = Landmark::kUsed, l.key = (uint8_t)slot, l.id = e->next_landmark++;
    l.track = l.first_track = t.of[i].id, l.seen_frame = s.frame, l.u = u, l.v = v;
    ray(body, u, v, l.m);
    l.rho = 1 / (float)(k.depth_first_mm / e->scale), l.var = (float)(k.depth_first_sd * k.depth_first_sd) * l.rho * l.rho;
    float d[3];
    mul(cam.R, l.m, d);
    if (d[2] < down && s.view.c[2] > 0) l.floor_rho = -d[2] / s.view.c[2];
    if (s.looks_of(i)) l.look = s.looks[i], l.flags |= Landmark::kLook;
    e->last[i].slot = (int16_t)at;
  }
  e->stretch = Estimate::Stretch();
  e->newest = slot, e->key_new = true;
  if (e->ref == kNone) e->ref = slot;
  scale_by_floor(n, e);
  told_key(e, slot, KILO_MAP_ITEM_FLAGS_NEW);
}

}  // namespace

int unlike(const Look& a, const Look& b) {
  int bits = 0;
  for (int i = 0; i < 32; i += 4) {
    uint32_t x = 0;
    for (int j = 0; j < 4; j++) x |= (uint32_t)(a.b[i + j] ^ b.b[i + j]) << (8 * j);
    x = x - ((x >> 1) & 0x55555555u);
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    bits += (int)((((x + (x >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
  }
  return bits;
}

double model_share(const ModelNumbers& n) {
  const auto& t = n.model.travel;
  return (t.walk_ground_frac + t.trot_ground_frac + t.crawl_ground_frac) / 3;
}

bool share_holds(const ModelNumbers& n, double share) { return d_fabs(share - model_share(n)) <= n.loops.map.gate_sd * n.loops.map.share_sd; }

Camera camera_at(double x, double y, double th, const View& v, double scale) {
  Camera c;
  const float cs = fcos(th), sn = fsin(th), k = (float)(1 / scale);
  for (int j = 0; j < 3; j++) {
    c.R[0][j] = cs * v.A[0][j] - sn * v.A[1][j];
    c.R[1][j] = sn * v.A[0][j] + cs * v.A[1][j];
    c.R[2][j] = v.A[2][j];
  }
  c.o[0] = (float)x, c.o[1] = (float)y;
  c.t[0] = c.o[0] + (cs * v.c[0] - sn * v.c[1]) * k, c.t[1] = c.o[1] + (sn * v.c[0] + cs * v.c[1]) * k, c.t[2] = v.c[2] * k;
  return c;
}

bool landing(const state::Body& body, const Camera& a, const Camera& c, const float m[3], float rho, float* u, float* v,
             float Jc[2][3], float Ja[2][3], float Jr[2]) {
  float d[3], q[3], p[3], Jp[2][3];
  mul(a.R, m, d);
  const float apart[3] = {a.t[0] - c.t[0], a.t[1] - c.t[1], a.t[2] - c.t[2]};
  for (int i = 0; i < 3; i++) q[i] = d[i] + rho * apart[i];
  mul_t(c.R, q, p);
  if (!lands(body, p, u, v, Jp)) return false;
  const auto by = [&](const float dq[3], float* ju, float* jv) {  // how a change dq of q moves the landing
    float dp[3];
    mul_t(c.R, dq, dp);
    *ju = Jp[0][0] * dp[0] + Jp[0][1] * dp[1] + Jp[0][2] * dp[2];
    *jv = Jp[1][0] * dp[0] + Jp[1][1] * dp[1] + Jp[1][2] * dp[2];
  };
  if (Jc != nullptr) {
    const float ex[3] = {-rho, 0, 0}, ey[3] = {0, -rho, 0};
    // the landmark from the floor under him: turning him turns it the other way about up
    const float wx = d[0] + rho * (a.t[0] - c.o[0]), wy = d[1] + rho * (a.t[1] - c.o[1]);
    const float et[3] = {wy, -wx, 0};
    by(ex, &Jc[0][0], &Jc[1][0]), by(ey, &Jc[0][1], &Jc[1][1]), by(et, &Jc[0][2], &Jc[1][2]);
  }
  if (Ja != nullptr) {
    const float ex[3] = {rho, 0, 0}, ey[3] = {0, rho, 0};
    const float wx = d[0] + rho * (a.t[0] - a.o[0]), wy = d[1] + rho * (a.t[1] - a.o[1]);
    const float et[3] = {-wy, wx, 0};
    by(ex, &Ja[0][0], &Ja[1][0]), by(ey, &Ja[0][1], &Ja[1][1]), by(et, &Ja[0][2], &Ja[1][2]);
  }
  if (Jr != nullptr) by(apart, &Jr[0], &Jr[1]);
  return true;
}

int place_by(const state::Body& body, const Estimate& e, const Camera* keys, const Sighted* of, int n, int rounds, double at[3], double P[9]) {
  const auto& k = body.numbers.loops.map;
  const double noise = k.seen_px * k.seen_px, gate = k.gate_sd * k.gate_sd;
  int in = 0;
  for (int round = 0; round < rounds; round++) {
    const Camera cam = camera_at(at[0], at[1], at[2], e.last_view, e.scale);
    double b[3] = {0, 0, 0};
    for (int i = 0; i < 9; i++) P[i] = i % 4 == 0 ? 1e-9 : 0;
    in = 0;
    for (int p = 0; p < n; p++) {
      const Landmark& l = e.landmark[of[p].slot];
      float u, v, Jc[2][3], Jr[2];
      if (!landing(body, keys[l.key], cam, l.m, l.rho, &u, &v, Jc, nullptr, Jr)) continue;
      const double ru = e.last[of[p].at].u - u, rv = e.last[of[p].at].v - v;
      const double sd2 = noise + l.var * (Jr[0] * Jr[0] + Jr[1] * Jr[1]), off = (ru * ru + rv * rv) / sd2;
      in += off <= gate;
      // (far from the answer nearly all miss: each counts for less the further off, none for nothing)
      const double wt = 1 / (sd2 * (1 + off / gate));
      for (int a = 0; a < 3; a++) {
        b[a] += wt * (Jc[0][a] * ru + Jc[1][a] * rv);
        for (int c = 0; c < 3; c++) P[a * 3 + c] += wt * (Jc[0][a] * Jc[0][c] + Jc[1][a] * Jc[1][c]);
      }
    }
    double L[9];
    for (int i = 0; i < 9; i++) L[i] = P[i];
    if (!factor(L, 3)) break;
    solve(L, 3, b);
    at[0] += b[0], at[1] += b[1], at[2] = wrapped(at[2] + b[2]);
  }
  return invert(P, 3) ? in : 0;
}

void Estimate::world(double* x_mm, double* y_mm, double cov[3][3]) const {
  *x_mm = x * scale, *y_mm = y * scale;
  in_world(*this, cov);
  cov[2][2] += view_var;  // which way the camera looks is known no better than his attitude
  const double at[2] = {x, y};
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) cov[i][j] = cov[i][j] * scale * scale + scale_var * at[i] * at[j];
    cov[i][2] *= scale, cov[2][i] *= scale;
  }
}

bool Estimate::place(const Landmark& l, float out[3]) const {
  if (!(l.rho > kRhoLeast)) return false;
  const Key& k = key[l.key];
  const Camera a = camera_at(k.x, k.y, k.th, k.view, scale);
  float d[3];
  mul(a.R, l.m, d);
  for (int i = 0; i < 3; i++) out[i] = (float)((a.t[i] + d[i] / l.rho) * scale);
  return true;
}

void step(const state::Body& body, const Seen& s, const Adjusted& adjusted, Estimate* e) {
  const ModelNumbers& n = body.numbers;
  const auto& k = n.loops.map;
  renew(&e->told);
  e->key_new = false;
  if (!e->began) {
    e->began = true;
    e->P[3][3] = k.drift_sd_dps * k.drift_sd_dps * kRad * kRad;
    // His steps make the map, so at first a map mm is a mm by the model's share, as unsure as that share is. How far
    // a push carries him in the map is unsure by as much: a map he made turning on the spot is in real mm (the
    // camera's swing on the neck is known), and his first steps are then held against it.
    const double share = k.share_sd / model_share(n);
    e->gain = model_share(n), e->scale = 1, e->scale_var = share * share, e->P[4][4] = k.share_sd * k.share_sd;
    e->view_var = n.sources.gyro.gravity_noise_deg * n.sources.gyro.gravity_noise_deg * kRad * kRad;
    if (e->loaded.any) {  // the card's map: its size and his steps in it are as it had them; he is somewhere in it
      const Estimate::Loaded& from = e->loaded;
      e->scale = from.scale, e->scale_var = from.scale_var, e->gain = from.gain, e->P[4][4] = from.gain_var, e->pushed = from.pushed;
      e->adrift = true;
      for (int i = 0; i < kKeys; i++) e->key[i].tell = e->key[i].used;
    }
  } else {
    take_in(adjusted, e);
    carried(n, s, e);
  }
  e->frame = s.frame, e->pictures++, e->time_s += s.dt_s;
  const bool moved = (s.thrown && !e->thrown_now) || (e->in_hand && e->lost), away = !e->adrift && e->sought_s >= k.adrift_seek_s;
  const uint8_t let_go_before = e->let_go;
  if (moved || away) thrown_off(n, e);
  if (moved) e->sought_s = 0;  // (away, he has looked round already, and goes by the piece from here)
  // (the piece he makes from here on begins where he comes to rest: in it that place is known exactly, as at a start. How
  // far off he is in the map he had is what being adrift in it says, and a doubt of that size here would keep every
  // landmark he sees from ever getting a distance)
  if (s.thrown || moved || away)
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < Estimate::kStates; j++) e->P[i][j] = e->P[j][i] = 0;
  e->thrown_now = s.thrown;

  // ---- the picture against the map ----
  static const vision::Tracks kNoTracks = {};
  const vision::Tracks& t = s.tracks != nullptr ? *s.tracks : kNoTracks;
  // (while something his steps do not explain has him, no picture says where he is: he may still be on his way)
  const bool view = s.level && t.say == vision::TracksSay::OK && s.tilt_deg <= k.tilt_most_deg && !s.thrown;
  // A number is a track's only while follow has the track (vision/tracks.h): a track new in this picture has nothing
  // to do with what had its number before, and one not seen for longer than follow keeps it has ended.
  for (int i = 0; i < t.n; i++) {
    if (t.of[i].age != 0) continue;
    for (int j = 0; j < e->asides; j++)
      if (e->aside[j] == t.of[i].id) e->aside[j] = kNoTrack;
    for (int j = 0; j < kLandmarks; j++) {
      Landmark& l = e->landmark[j];
      if (!l.used() || l.track != t.of[i].id) continue;
      l.track = kNoTrack;
      if (!l.placed()) forget_landmark(e, j);
    }
  }
  for (int i = 0; i < t.n; i++)
    for (int j = 0; j < e->asides; j++)
      if (e->aside[j] == t.of[i].id) e->aside_frame[j] = s.frame;
  for (int j = 0; j < e->asides; j++)
    if (e->aside[j] != kNoTrack && s.frame - e->aside_frame[j] > s.number_holds) e->aside[j] = kNoTrack;
  Bound bound;
  bound.build(*e);
  Held held[kSeen];
  int helds = 0;
  float flow[kSeen][2];
  bool flowed[kSeen];
  for (int i = 0; i < t.n; i++) {  // how far each track went since the picture before
    flowed[i] = false;
    for (int j = 0; j < e->last_n && !flowed[i]; j++)
      if (e->last[j].track == t.of[i].id) flowed[i] = true, flow[i][0] = t.of[i].x / 16.0f - e->last[j].u, flow[i][1] = t.of[i].y / 16.0f - e->last[j].v;
  }
  // How far they went against how far the camera's turn alone takes them (the gyro's and the head's, his place
  // apart): while he does not step, what is left over, as a share of how far they went, is the lens's.
  double wide = 0, wide2 = 0;
  if (view && e->last_level && e->pictures > 1) {
    const Camera turned = camera_at(e->x, e->y, e->th, s.view, e->scale);
    for (int i = 0; i < t.n; i++) {
      if (!flowed[i]) continue;
      const float u = t.of[i].x / 16.0f, v = t.of[i].y / 16.0f;
      float was[3], way[3], now[3], pu, pv;
      ray(body, u - flow[i][0], v - flow[i][1], was);
      mul(e->last_camera.R, was, way), mul_t(turned.R, way, now);
      if (!lands(body, now, &pu, &pv)) continue;
      // (against how far the turn says they go, not how far they went: the track's own noise is in that twice)
      const float tu = pu - (u - flow[i][0]), tv = pv - (v - flow[i][1]);
      wide += (u - pu) * tu + (v - pv) * tv, wide2 += tu * tu + tv * tv;
    }
  }
  e->last_n = t.n, e->last_looks = s.looks != nullptr, e->last_level = view, e->last_view = s.view;
  for (int i = 0; i < t.n; i++) {
    const float u = t.of[i].x / 16.0f, v = t.of[i].y / 16.0f;
    const int slot = bound.of(*e, t.of[i].id);
    e->last[i] = {t.of[i].id, (int16_t)slot, u, v};
    e->last_looked[i] = s.looks_of(i);
    if (e->last_looked[i]) e->last_look[i] = s.looks[i];
    if (slot == kNone) continue;
    e->landmark[slot].seen_frame = s.frame;
    if (e->last_looked[i] && !(e->landmark[slot].flags & Landmark::kLook))  // (its look was said after it was begun)
      e->landmark[slot].look = s.looks[i], e->landmark[slot].flags |= Landmark::kLook;
    if (view) held[helds] = Held(), held[helds].slot = (int16_t)slot, held[helds].at = (uint8_t)i, held[helds].u = u, held[helds].v = v, helds++;
  }
  // A track that has ended takes a landmark never placed with it; a placed one waits to be seen again.
  for (int i = 0; i < kLandmarks && s.tracks != nullptr; i++) {
    Landmark& l = e->landmark[i];
    if (!l.used() || l.track == kNoTrack || s.frame - l.seen_frame <= s.number_holds) continue;
    l.track = kNoTrack;
    if (!l.placed()) forget_landmark(e, i);
  }

  Camera keys[kKeys];
  for (int i = 0; i < kKeys; i++)
    if (e->key[i].used) keys[i] = camera_at(e->key[i].x, e->key[i].y, e->key[i].th, e->key[i].view, e->scale);
  Camera cam = camera_at(e->x, e->y, e->th, s.view, e->scale);
  const bool turning = s.dt_s > 0 && d_fabs(s.turned_rad) > k.drift_turn_dps * kRad * s.dt_s;
  if (turning) e->stretch.turned = true;
  const float noise = (float)(k.seen_px * k.seen_px), gate = (float)(k.gate_sd * k.gate_sd), base = (float)(k.depth_base_sd * k.depth_base_sd);
  int in = 0;
  double before = 0;
  if (helds > 0) {
    // the prediction as information; a place known exactly (the start) is one known to a thousandth of a mm
    constexpr int N = Estimate::kStates;
    double prior[N] = {e->x, e->y, e->th, e->drift, e->gain}, Pi[N * N], P0[3][3];
    for (int i = 0; i < N; i++)
      for (int j = 0; j < N; j++) Pi[i * N + j] = e->P[i][j] + (i == j ? (i < 2 ? 1e-6 : 1e-12) : 0);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P0[i][j] = e->P[i][j];
    const bool known = invert(Pi, N);
    double L[N * N] = {}, Lc[N * N] = {};
    for (int round = 0; round < k.rounds && known; round++) {
      cam = camera_at(e->x, e->y, e->th, s.view, e->scale);
      in = 0;
      for (int i = 0; i < helds; i++) {
        Held& h = held[i];
        const Landmark& l = e->landmark[h.slot];
        float pu, pv;
        h.front = landing(body, keys[l.key], cam, l.m, l.rho, &pu, &pv, h.Jc, nullptr, h.Jr);
        if (!h.front) {
          h.in = false;
          continue;
        }
        h.ru = h.u - pu, h.rv = h.v - pv;
        // A landmark counts for less along the line its distance moves it on, by how unsure that distance is; one
        // not placed yet for nothing once the camera has left where it was first seen (kUnknown): it tells his
        // heading while he turns about the camera, and then waits for its distance. How
        // far a step of his moves one whose distance is not known hangs on that distance too: it helps to find
        // where he is, but he is held to know his place no better for it. So the covariance is worked out as if such
        // a landmark told his heading only, with what his place may do to it as noise (Rc); the answer with all of it.
        float R[3] = {noise + l.var * h.Jr[0] * h.Jr[0], l.var * h.Jr[0] * h.Jr[1], noise + l.var * h.Jr[1] * h.Jr[1]};
        if (!l.placed()) {  // (every way, not along that line alone: the line itself is only as good as his place)
          const float any = kUnknown * l.rho * l.rho * (h.Jr[0] * h.Jr[0] + h.Jr[1] * h.Jr[1]);
          R[0] += any, R[2] += any;
        }
        h.heading_only = !l.placed();
        if (h.heading_only) {
          float Rc[3] = {R[0], R[1], R[2]};
          const float more = (l.rho * l.rho + l.var) / (l.rho * l.rho);
          for (int a = 0; a < 2; a++)
            for (int b = 0; b < 2; b++) {
              const float p = more * (float)P0[a][b];
              Rc[0] += h.Jc[0][a] * p * h.Jc[0][b], Rc[1] += h.Jc[0][a] * p * h.Jc[1][b], Rc[2] += h.Jc[1][a] * p * h.Jc[1][b];
            }
          inverse2(Rc[0], Rc[1], Rc[2], h.Rc);
        }
        inverse2(R[0], R[1], R[2], h.Ri);
        if (round == 0) {  // the gate, against the prediction: what no place he may be in explains is out
          float S[3] = {R[0], R[1], R[2]}, Si[3];
          for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++) {
              const float p = (float)P0[a][b];
              S[0] += h.Jc[0][a] * p * h.Jc[0][b], S[1] += h.Jc[0][a] * p * h.Jc[1][b], S[2] += h.Jc[1][a] * p * h.Jc[1][b];
            }
          inverse2(S[0], S[1], S[2], Si);
          h.in = quad(Si, h.ru, h.rv) <= gate;
          if (h.in) before += h.ru * h.ru + h.rv * h.rv;
        }
        if (!h.in) continue;
        const float off = fsqrt(quad(h.Ri, h.ru, h.rv));
        h.w = off <= (float)k.soft_sd ? 1 : (float)k.soft_sd / off;
        in++;
      }
      if (in == 0) break;
      const double like = in > k.seen_like ? (double)k.seen_like / in : 1;
      double rhs[N];
      const double back[N] = {prior[0] - e->x, prior[1] - e->y, wrapped(prior[2] - e->th), prior[3] - e->drift, prior[4] - e->gain};
      for (int i = 0; i < N; i++) {
        rhs[i] = 0;
        for (int j = 0; j < N; j++) L[i * N + j] = Lc[i * N + j] = Pi[i * N + j], rhs[i] += Pi[i * N + j] * back[j];
      }
      for (int i = 0; i < helds; i++) {
        const Held& h = held[i];
        if (!h.in) continue;
        const double w = h.w * like;
        for (int a = 0; a < 3; a++) {
          // J' Ri, one column of the picture at a time
          const double ju = h.Jc[0][a] * h.Ri[0] + h.Jc[1][a] * h.Ri[1], jv = h.Jc[0][a] * h.Ri[1] + h.Jc[1][a] * h.Ri[2];
          rhs[a] += w * (ju * h.ru + jv * h.rv);
          for (int b = 0; b < 3; b++) L[a * N + b] += w * (ju * h.Jc[0][b] + jv * h.Jc[1][b]);
          if (!h.heading_only)
            for (int b = 0; b < 3; b++) Lc[a * N + b] += w * (ju * h.Jc[0][b] + jv * h.Jc[1][b]);
        }
        if (h.heading_only)
          Lc[2 * N + 2] += w * (h.Jc[0][2] * (h.Jc[0][2] * h.Rc[0] + h.Jc[1][2] * h.Rc[1]) + h.Jc[1][2] * (h.Jc[0][2] * h.Rc[1] + h.Jc[1][2] * h.Rc[2]));
      }
      double F[N * N];
      for (int i = 0; i < N * N; i++) F[i] = L[i];
      if (!factor(F, N)) break;
      solve(F, N, rhs);
      e->x += rhs[0], e->y += rhs[1], e->th = wrapped(e->th + rhs[2]), e->drift += rhs[3], e->gain += rhs[4];
    }
    double before_P[N][N];
    for (int i = 0; i < N; i++)
      for (int j = 0; j < N; j++) before_P[i][j] = e->P[i][j];
    if (in > 0 && invert(Lc, N))
      for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) e->P[i][j] = Lc[i * N + j];
    // While he turns, a drift of the gyro and the distances of what he sees look the same (the camera swings
    // sideways on the neck): sight then says nothing of the drift, which stays as it was, as unsure as it was.
    if (turning) {
      e->drift = prior[3];
      for (int i = 0; i < N; i++) e->P[3][i] = e->P[i][3] = i == 3 ? before_P[3][3] : 0;
    }
    cam = camera_at(e->x, e->y, e->th, s.view, e->scale);
  }

  // ---- what is left, and each landmark's distance ----
  if (helds > 0) {
    double sum2 = 0, mx = 0, my = 0, roll = 0, roll2 = 0;
    float misses[kSeen];
    int out = 0;
    in = 0;
    for (int i = 0; i < helds; i++) {
      Held& h = held[i];
      Landmark& l = e->landmark[h.slot];
      float pu = 0, pv = 0;
      if (h.in && landing(body, keys[l.key], cam, l.m, l.rho, &pu, &pv, h.Jc, nullptr, h.Jr)) {
        h.ru = h.u - pu, h.rv = h.v - pv;
        // its distance, as a filter of one number: his own place's uncertainty is noise to it
        float S[3] = {noise + l.var * h.Jr[0] * h.Jr[0], l.var * h.Jr[0] * h.Jr[1], noise + l.var * h.Jr[1] * h.Jr[1]}, Si[3];
        for (int a = 0; a < 3; a++)
          for (int b = 0; b < 3; b++) {
            const float p = (float)e->P[a][b];
            S[0] += h.Jc[0][a] * p * h.Jc[0][b], S[1] += h.Jc[0][a] * p * h.Jc[1][b], S[2] += h.Jc[1][a] * p * h.Jc[1][b];
          }
        // ... and so is what the gyro's drift, as far as it is not known, may have turned him since that keyframe
        // unnoticed: a turn and a distance move a landmark the same way when the camera swings sideways
        const double unnoticed = d_sqrt(e->P[3][3]) * (e->time_s - e->key[l.key].time_s);
        const float turn = (float)(unnoticed * unnoticed);
        S[0] += turn * h.Jc[0][2] * h.Jc[0][2], S[1] += turn * h.Jc[0][2] * h.Jc[1][2], S[2] += turn * h.Jc[1][2] * h.Jc[1][2];
        inverse2(S[0], S[1], S[2], Si);
        h.in = quad(Si, h.ru, h.rv) <= gate;
        // Its distance is told by how far the camera has gone from where it was first seen, and only when that is
        // more than he may be wrong about where he is: a base that is his own error tells a distance that is not there.
        const Camera& a = keys[l.key];
        const float bx = a.t[0] - cam.t[0], by = a.t[1] - cam.t[1], bz = a.t[2] - cam.t[2];
        const bool based = bx * bx + by * by + bz * bz >= base * (float)(e->P[0][0] + e->P[1][1]);
        if (h.in && based && !l.placed() && !e->in_hand) {
          const float gu = l.var * (h.Jr[0] * Si[0] + h.Jr[1] * Si[1]), gv = l.var * (h.Jr[0] * Si[1] + h.Jr[1] * Si[2]);
          const float left = 1 - (gu * h.Jr[0] + gv * h.Jr[1]);
          l.rho += gu * h.ru + gv * h.rv;  // (it may come out as beyond very far: that is very far, unsure)
          l.var *= left > 1e-4f ? left : 1e-4f;
          if (!l.placed() && l.rho > kRhoLeast && fsqrt(l.var) * 100 <= (float)k.placed_pct * l.rho) l.flags |= Landmark::kPlaced | Landmark::kTell, l.since_s = e->time_s;
        }
      } else {
        h.in = false;
      }
      if (!h.in) {
        out++;
        misses[i] = h.front ? fsqrt(h.ru * h.ru + h.rv * h.rv) : 0;
        continue;
      }
      l.stray = 0, l.gone = 0;
      in++;
      sum2 += h.ru * h.ru + h.rv * h.rv, mx += h.ru, my += h.rv;
      const float cu = h.u - (float)n.model.camera.centre[0] * kWide, cv = h.v - (float)n.model.camera.centre[1] * kHigh;
      roll += cu * h.rv - cv * h.ru, roll2 += cu * cu + cv * cv;
    }
    // What missed its place while the rest of the picture held moves by itself (or is a wrong match): after
    // stray_pictures in a row the track is set aside, said so (MOVING), and its landmark is no part of the map.
    // A picture most of which misses says he is somewhere else, not that the room moved: nothing is set aside by it.
    for (int i = 0; i < helds; i++) {
      const Held& h = held[i];
      Landmark& l = e->landmark[h.slot];
      if (h.in || !l.used()) continue;
      if (in < k.held_min || out * 2 > in) continue;
      if (++l.stray < k.stray_pictures) continue;
      if (e->told.movings < Estimate::Told::kMovingMost) {
        kilo_rec_moving_t& m = e->told.moving[e->told.movings++];
        m = {};
        m.frame = s.frame, m.track = l.track, m.landmark = (l.flags & Landmark::kTold) ? l.id : 0;
        m.u = u16(h.u * 16), m.v = u16(h.v * 16), m.miss = u16(misses[i] * 16), m.placed = l.placed();
      }
      e->aside[e->aside_at] = l.track, e->aside_frame[e->aside_at] = s.frame, e->aside_at = (uint8_t)((e->aside_at + 1) % Estimate::kAside);
      if (e->asides < Estimate::kAside) e->asides++;
      e->last[h.at].slot = kNone;
      forget_landmark(e, h.slot);
    }
    kilo_rec_seen_residual_t& r = e->told.s;
    r = {};
    r.frame = s.frame, r.seen = u8(helds), r.out = u8(out);
    if (in > 0) {
      r.rms = u16(d_sqrt(sum2 / in) * 256), r.x = s16(mx / in * 256), r.y = s16(my / in * 256);
      r.before = u16(d_sqrt(before / in) * 256);
      r.wide = wide2 > 0 ? s16(wide / wide2 * 10000) : 0, r.wide_px2 = (uint32_t)clamped(wide2, 0, 4294967295.0);
      r.roll = roll2 > 0 ? s16(roll / roll2 / kRad * 256) : 0;
    }
    e->told.seen = true;
  }

  // ---- lost, or not; which keyframe he hangs on ----
  // Lost once too few landmarks hold for lost_pictures; no longer once enough placed ones do: those of the map he
  // had, when he finds himself in it again (FOUND), or those of the piece he has made since.
  // A picture counts only against a map that has landmarks (adrift: the piece he makes): with none placed there is nothing
  // to be lost in, and he is where his steps have him from where he began.
  e->mapped = false;
  for (int i = 0; i < kLandmarks && !e->mapped; i++) e->mapped = e->landmark[i].placed() && e->by_now(e->landmark[i]);
  e->unheld = !e->mapped || in >= k.held_min ? 0 : e->unheld + 1;
  if (e->unheld == 0) e->held_s = e->time_s;
  if (e->unheld >= (uint32_t)k.lost_pictures) {
    if (!e->lost && e->broke_s == Estimate::kNotHeld) e->broke_s = e->held_s;
    e->lost = true;
  }
  if (!e->mapped) e->lost = false;
  {
    int count[kKeys] = {}, best = kNone, placed = 0;
    for (int i = 0; i < helds; i++)
      if (held[i].in && e->landmark[held[i].slot].placed()) count[e->landmark[held[i].slot].key]++, placed++;
    if (placed >= k.held_min) e->lost = false;
    e->last_placed = u8(placed);
    for (int i = 0; i < kKeys; i++) {
      if (!e->key[i].used || count[i] < k.held_min) continue;
      if (best == kNone || e->key[i].C[0][0] + e->key[i].C[1][1] < e->key[best].C[0][0] + e->key[best].C[1][1]) best = i;
    }
    if (best != kNone) e->ref = best;
    // as far back as those of them that go back so far are enough to say it: the oldest first, then twice as many each time
    double since[kSeen];
    int m = 0;
    for (int i = 0; i < helds; i++) {
      if (!held[i].in || !tells(e->landmark[held[i].slot])) continue;
      const double at = e->back_to(e->landmark[held[i].slot]);
      int j = m++;
      for (; j > 0 && since[j - 1] > at; j--) since[j] = since[j - 1];
      since[j] = at;
    }
    e->says_n = 0, e->held_since_s = Estimate::kNotHeld;
    for (int go = 0, of = k.held_min; go < Estimate::kSays && m >= k.held_min; go++, of *= 2) {
      const bool all = of >= m || go == Estimate::kSays - 1;
      say(body, held, helds, keys, since[all ? m - 1 : of - 1], e);
      if (all) break;
    }
    for (int i = 0; i < e->says_n && e->held_since_s >= Estimate::kNotHeld; i++)
      if (2 * e->says[i].sd_mm <= n.loops.footing.same_mm) e->held = e->says[i], e->held_since_s = e->held.since_s;
    // They have him elsewhere than he holds himself to be, picture after picture, and surely: something moved him. He is
    // where they have him, and what he holds from here on hangs on that.
    const double apart = d_sqrt((e->held.x - e->x) * (e->held.x - e->x) + (e->held.y - e->y) * (e->held.y - e->y)) * e->scale;
    const bool elsewhere = e->held_since_s < Estimate::kNotHeld && apart > n.loops.footing.same_mm && apart > k.gate_sd * e->held.sd_mm;
    e->elsewhere = elsewhere ? e->elsewhere + 1 : 0;
    if (e->elsewhere >= (uint32_t)k.lost_pictures) {
      const double sd = e->held.sd_mm / e->scale, turn = e->held.sd_mm / n.params.leg_lb_mm;
      e->x = e->held.x, e->y = e->held.y, e->th = e->held.th;
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < Estimate::kStates; j++) e->P[i][j] = e->P[j][i] = i != j ? 0 : i < 2 ? sd * sd : turn * turn;
      cam = camera_at(e->x, e->y, e->th, s.view, e->scale);
      e->stretch.flags |= KILO_MAP_RESIDUAL_FLAGS_LOST;  // (the stretch has a jump in it: sight says nothing of its steps)
      // (and what was taken from where he held himself to be, and they never bore out, is no part of the map)
      for (int i = 0; i < kKeys; i++)
        if (e->key[i].used && e->by_now(e->key[i]) && e->key[i].since_s > e->held_since_s) forget_key(e, i);
      for (int i = 0; i < kLandmarks; i++)
        if (e->landmark[i].used() && e->by_now(e->landmark[i]) && e->back_to(e->landmark[i]) > e->held_since_s) forget_landmark(e, i);
      if (e->newest != kNone && !e->key[e->newest].used) e->newest = kNone;
      e->elsewhere = 0, e->handled++;
    }
    for (int i = Estimate::kBorne - 1; i > 0; i--) e->borne[i] = e->borne[i - 1];
    e->borne[0] = as_held(n, *e) ? e->held_since_s : Estimate::kNotHeld;
    e->borne_since_s = e->borne[0];
    for (int i = 1; i < Estimate::kBorne && i < k.lost_pictures; i++) e->borne_since_s = d_max(e->borne_since_s, e->borne[i]);
    // (what was begun, or had its distance told, with fewer of those in view, and holds now together with them, lies where
    // they have it: it can say as far back as they can)
    if (e->borne_since_s < Estimate::kNotHeld) {
      for (int i = 0; i < helds; i++) {
        Landmark& l = e->landmark[held[i].slot];
        if (held[i].in && l.placed()) l.since_s = d_min(l.since_s, e->borne_since_s);
      }
      for (int i = 0; i < kKeys; i++)
        if (count[i] >= k.held_min) e->key[i].since_s = d_min(e->key[i].since_s, e->borne_since_s), e->key[i].doubted = false;
    }
    if (e->newest != kNone && e->stretch.push == 0) {  // (no step since it)
      Key& key = e->key[e->newest];
      for (int i = 0; i < e->says_n && !key.doubted; i++) {
        const Estimate::Says& at = e->says[i];
        const double off = d_sqrt((at.x - key.x) * (at.x - key.x) + (at.y - key.y) * (at.y - key.y)) * e->scale;
        key.doubted = at.since_s < key.since_s && off > n.loops.footing.same_mm && off > 2 * at.sd_mm;
      }
    }
    e->held_lately = e->mapped && e->time_s - e->held_since_s < k.adrift_seek_s;
    if (e->held_since_s <= e->broke_s) e->broke_s = Estimate::kNotHeld;
    if (!e->mapped || as_held(n, *e)) e->in_hand = false;  // (no keyframe is taken meanwhile: what holds is of before)
  }

  // ---- adrift in the map he began with for too long: it is let go, and the piece he made since is his map ----
  bool let_go = e->let_go != let_go_before;  // (thrown with nothing placed: thrown_off)
  // (by the clock, whatever the pictures show: in a dark room none can be held against it, and he would wait for good)
  e->adrift_s = e->adrift && !s.thrown ? e->adrift_s + s.dt_s : 0;
  e->sought_s = !(e->adrift || e->apart()) || s.thrown ? 0 : e->sought_s + (view ? s.dt_s : 0);
  e->sought = e->sought_s >= k.adrift_seek_s;
  if (e->adrift && e->adrift_s >= k.adrift_most_s) {
    for (int i = 0; i < kKeys; i++) {
      if (!e->key[i].used) continue;
      if (e->key[i].adrift) e->key[i].adrift = false;
      else forget_key(e, i);
    }
    e->adrift = false, e->adrift_s = e->sought_s = 0, e->let_go++;
    e->loaded = Estimate::Loaded();
    let_go = true;
  }

  // (lost, what the beam meets is not what the map has before the place he holds himself to be at)
  if (s.range && view && !e->lost) range_against_map(n, s, cam, keys, e);

  // ---- a keyframe, when he has gone or turned enough or too little of the picture is in the map ----
  bool take = false;
  if (view && t.n >= k.held_min && !e->in_hand && e->elsewhere == 0) {
    if (e->newest == kNone) {
      take = true;
    } else if (e->stretch.pictures >= (uint32_t)k.key_gap) {
      const Key& last = e->key[e->newest];
      const Camera& was = keys[e->newest];
      const double dx = (e->x - last.x) * e->scale, dy = (e->y - last.y) * e->scale;
      const float same = was.R[0][2] * cam.R[0][2] + was.R[1][2] * cam.R[1][2] + was.R[2][2] * cam.R[2][2];
      int unbound = 0;
      for (int i = 0; i < t.n; i++) unbound += e->last[i].slot == kNone;
      take = dx * dx + dy * dy >= k.key_move_mm * k.key_move_mm || same < fcos(k.key_turn_deg * kRad) ||
             unbound * 100 >= k.key_new_pct * t.n;
      // lost, a keyframe begins a piece of map of its own; held, it is taken only from a place that is known
      if (!e->lost && in < k.held_min) take = take && unbound * 100 >= k.key_new_pct * t.n;
    }
  }
  if (take) {
    bound.build(*e);
    take_key(body, s, cam, held, helds, bound, e);
  }

  e->last_camera = cam;

  // ---- where he is, said ----
  kilo_rec_where_t& w = e->told.w;
  w = {};
  double x_mm, y_mm, cov[3][3];
  e->world(&x_mm, &y_mm, cov);
  const double share = e->gain;
  w.frame = s.frame, w.x = s32(x_mm * 10), w.y = s32(y_mm * 10), w.heading = s16(e->th / kRad * 100);
  w.speed = s.dt_s > 0 && s.body ? s16(s.push_mm * share * e->scale / s.dt_s) : 0;
  w.drift = s16(e->drift / kRad * 1000), w.share = u16(share * e->scale * 1000);
  const double sx = d_sqrt(cov[0][0]), sy = d_sqrt(cov[1][1]);
  w.sd_x = u16(sx * 10), w.sd_y = u16(sy * 10), w.corr = sx > 0 && sy > 0 ? (int8_t)clamped(cov[0][1] / (sx * sy) * 127, -127, 127) : 0;
  w.sd_heading = u16(d_sqrt(cov[2][2]) / kRad * 100), w.sd_share = u16(e->share_sd() * 1000);
  w.held = u8(in), w.finds = e->finds;
  w.flags = (uint8_t)((e->astray() ? KILO_WHERE_FLAGS_LOST : 0) | (view ? 0 : KILO_WHERE_FLAGS_NO_VIEW) |
                      (s.body || e->pictures == 1 ? 0 : KILO_WHERE_FLAGS_NO_BODY) | (e->scale_from > 0 ? KILO_WHERE_FLAGS_SCALE_HELD : 0) |
                      (e->key_new ? KILO_WHERE_FLAGS_KEYFRAME : 0) | (e->told.found ? KILO_WHERE_FLAGS_FOUND : 0) | (moved || away ? KILO_WHERE_FLAGS_THROWN : 0) | (let_go ? KILO_WHERE_FLAGS_LET_GO : 0));
  e->told.where = true;

  // ---- the keyframes that came with the card's map, then the landmarks that are new to the recording, or moved ----
  for (int i = 0; i < kKeys && e->told.keys < Estimate::Told::kKeysMost; i++)
    if (e->key[i].used && e->key[i].tell) e->key[i].tell = false, told_key(e, i, KILO_MAP_ITEM_FLAGS_NEW);
  for (int i = 0; i < kLandmarks && e->told.landmarks < Estimate::Told::kLandmarksMost; i++) {
    const int at = (e->tell_from + i) % kLandmarks;
    const Landmark& l = e->landmark[at];
    if (!l.used() || !(l.flags & Landmark::kTell)) continue;
    told_landmark(e, at, (l.flags & Landmark::kMoved) ? KILO_MAP_ITEM_FLAGS_MOVED : KILO_MAP_ITEM_FLAGS_NEW);
    e->tell_from = (uint16_t)((at + 1) % kLandmarks);
  }
}

}  // namespace map
}  // namespace kilo
