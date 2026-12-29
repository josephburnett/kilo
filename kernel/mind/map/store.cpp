#include "map/store.h"
#include "flash/crc32.h"
#include "util/mem.h"

namespace kilo {
namespace map {

namespace {

constexpr char kMagic[8] = {'K', 'I', 'L', 'O', 'M', 'A', 'P', 0};
// The header: the magic, then version u16, keys u16, landmarks u16, next_key u16, next_landmark u16, scale_from u32,
// bytes u32, crc u32, scale f64, scale_var f64, gain f64, gain_var f64, pushed f64, grid u8 (1: the grid follows the
// landmarks); the rest 0.
constexpr uint32_t kAtBytes = 8 + 2 * 5 + 4, kAtCrc = kAtBytes + 4, kAtGrid = kAtCrc + 4 + 5 * 8;

struct Out {
  uint8_t* at;
  template <typename T>
  void put(T v) {
    mem_copy(at, &v, sizeof v);
    at += sizeof v;
  }
};
struct In {
  const uint8_t* at;
  template <typename T>
  T get() {
    T v;
    mem_copy(&v, at, sizeof v);
    at += sizeof v;
    return v;
  }
  template <typename T>
  void get(T* v) { *v = get<T>(); }
};

uint32_t u32_at(const uint8_t* p) {
  uint32_t v;
  mem_copy(&v, p, sizeof v);
  return v;
}
uint16_t u16_at(const uint8_t* p) {
  uint16_t v;
  mem_copy(&v, p, sizeof v);
  return v;
}
bool finite(double v) { return v == v && v - v == 0; }

}  // namespace

Stored stored(const uint8_t* file, uint32_t n) {
  Stored s;
  if (file == nullptr || n == 0) return s;
  s.event = KILO_MAP_FILE_EVENT_DAMAGED, s.bytes = n;
  if (n < kHeaderBytes) return s;
  for (uint32_t i = 0; i < sizeof kMagic; i++)
    if (file[i] != (uint8_t)kMagic[i]) return s;
  s.version = u16_at(file + 8), s.keys = u16_at(file + 10), s.landmarks = u16_at(file + 12);
  s.crc = u32_at(file + kAtCrc);
  if (s.version != kVersion && s.version != kVersionNoGrid) {
    s.event = KILO_MAP_FILE_EVENT_OTHER_VERSION;
    return s;
  }
  s.grid = s.version == kVersion && file[kAtGrid] == 1;
  if (u32_at(file + kAtBytes) != n || s.keys > kKeys || s.landmarks > kLandmarks || (s.version == kVersion && file[kAtGrid] > 1) ||
      n != kHeaderBytes + s.keys * kKeyBytes + s.landmarks * kLandmarkBytes + (s.grid ? kGridBytes : 0) ||
      crc32(file + kHeaderBytes, n - kHeaderBytes) != s.crc)
    return s;
  s.event = KILO_MAP_FILE_EVENT_LOADED;
  return s;
}

uint32_t pack(const Estimate& e, const Gridded& grid, uint8_t* out) {
  mem_zero(out, kHeaderBytes);
  // a keyframe's place in the file, by its slot: what a landmark and the keyframe after it name it by
  uint8_t at[kKeys];
  uint16_t keys = 0, landmarks = 0;
  // (what he took while adrift is not in the map yet: map/estimate.h)
  const auto kept = [&e](int i) { return e.key[i].used && !e.key[i].adrift; };
  for (int i = 0; i < kKeys; i++) at[i] = kept(i) ? (uint8_t)keys++ : (uint8_t)0xFF;
  Out o{out + kHeaderBytes};
  for (int i = 0; i < kKeys; i++) {
    const Key& k = e.key[i];
    if (!kept(i)) continue;
    o.put(k.id);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) o.put(k.view.A[a][b]);
    for (int a = 0; a < 3; a++) o.put(k.view.c[a]);
    for (int a = 0; a < 3; a++) o.put(k.view.beam[a]);
    for (int a = 0; a < 3; a++) o.put(k.view.beam_at[a]);
    o.put(k.x), o.put(k.y), o.put(k.th);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) o.put(k.C[a][b]);
    const bool came = k.came.any && kept(k.came.from) && e.key[k.came.from].id == k.came.from_id;
    o.put((uint8_t)came), o.put(came ? at[k.came.from] : (uint8_t)0), o.put(came ? k.came.from_id : (uint16_t)0);
    o.put(k.came.x), o.put(k.came.y), o.put(k.came.th), o.put(k.came.var_place), o.put(k.came.var_th);
    o.put(k.n);
    for (int j = 0; j < kSeen; j++) {
      const Key::Obs obs = j < k.n ? k.obs[j] : Key::Obs{0, 0, 0, 0};
      o.put(obs.slot), o.put(obs.id), o.put(obs.u), o.put(obs.v);
    }
  }
  // (a landmark never placed hangs on the track that began it, which is of this boot: it is not kept)
  for (int i = 0; i < kLandmarks; i++) {
    const Landmark& l = e.landmark[i];
    if (!l.placed() || !kept(l.key) || !(l.rho > 0)) continue;  // (unpack takes none that lies behind its keyframe)
    landmarks++;
    o.put((uint8_t)(l.flags & (Landmark::kUsed | Landmark::kPlaced | Landmark::kFloor | Landmark::kLook)));
    o.put(at[l.key]), o.put(l.gone), o.put(l.id), o.put((uint16_t)i);
    for (int a = 0; a < 3; a++) o.put(l.m[a]);
    o.put(l.rho), o.put(l.var), o.put(l.floor_rho), o.put(l.u), o.put(l.v), o.put((float)0);
    mem_copy(o.at, l.look.b, sizeof l.look.b);
    o.at += sizeof l.look.b;
  }
  const bool gridded = grid_pack(grid, o.at);
  if (gridded) o.at += kGridBytes;
  const uint32_t n = (uint32_t)(o.at - out);
  Out h{out};
  mem_copy(h.at, kMagic, sizeof kMagic);
  h.at += sizeof kMagic;
  h.put(kVersion), h.put(keys), h.put(landmarks), h.put(e.next_key), h.put(e.next_landmark), h.put(e.scale_from);
  h.put(n), h.put(crc32(out + kHeaderBytes, n - kHeaderBytes));
  h.put(e.scale), h.put(e.scale_var), h.put(e.gain), h.put(e.P[4][4]), h.put(e.pushed), h.put((uint8_t)gridded);
  return n;
}

bool unpack(const uint8_t* file, uint32_t n, Estimate* e, Gridded* grid) {
  *e = Estimate();
  if (grid != nullptr) *grid = Gridded();
  const Stored s = stored(file, n);
  if (s.event != KILO_MAP_FILE_EVENT_LOADED) return false;
  In h{file + 8 + 2 * 3};
  h.get(&e->next_key), h.get(&e->next_landmark), h.get(&e->scale_from);
  h.at += 8;
  Estimate::Loaded& from = e->loaded;
  h.get(&from.scale), h.get(&from.scale_var), h.get(&from.gain), h.get(&from.gain_var), h.get(&from.pushed);
  bool ok = finite(from.scale) && from.scale > 0 && finite(from.scale_var) && finite(from.gain) && from.gain > 0 && finite(from.gain_var) && finite(from.pushed);
  In in{file + kHeaderBytes};
  // (the keyframes lie in the slots from 0 on, in the file's order: a place in the file is a slot)
  for (int i = 0; i < s.keys; i++) {
    Key& k = e->key[i];
    k.used = true;
    in.get(&k.id);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) in.get(&k.view.A[a][b]);
    for (int a = 0; a < 3; a++) in.get(&k.view.c[a]);
    for (int a = 0; a < 3; a++) in.get(&k.view.beam[a]);
    for (int a = 0; a < 3; a++) in.get(&k.view.beam_at[a]);
    in.get(&k.x), in.get(&k.y), in.get(&k.th);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) in.get(&k.C[a][b]);
    k.came.any = in.get<uint8_t>() != 0, in.get(&k.came.from), in.get(&k.came.from_id);
    in.get(&k.came.x), in.get(&k.came.y), in.get(&k.came.th), in.get(&k.came.var_place), in.get(&k.came.var_th);
    in.get(&k.n);
    ok = ok && k.n <= kSeen && k.came.from < s.keys && finite(k.x) && finite(k.y) && finite(k.th);
    for (int j = 0; j < kSeen; j++) {
      Key::Obs obs;
      in.get(&obs.slot), in.get(&obs.id), in.get(&obs.u), in.get(&obs.v);
      if (j < k.n) k.obs[j] = obs, ok = ok && obs.slot < kLandmarks;
    }
  }
  for (int i = 0; i < s.landmarks; i++) {
    Landmark l;
    in.get(&l.flags), in.get(&l.key), in.get(&l.gone), in.get(&l.id);
    const uint16_t slot = in.get<uint16_t>();
    for (int a = 0; a < 3; a++) in.get(&l.m[a]);
    in.get(&l.rho), in.get(&l.var), in.get(&l.floor_rho), in.get(&l.u), in.get(&l.v), in.get<float>();
    mem_copy(l.look.b, in.at, sizeof l.look.b);
    in.at += sizeof l.look.b;
    ok = ok && slot < kLandmarks && l.key < s.keys && l.placed() && l.used() && l.rho > 0 && finite(l.rho) && finite(l.var) && !e->landmark[slot < kLandmarks ? slot : 0].used();
    if (!ok) break;
    l.flags |= Landmark::kTell;  // (each is said in this boot's recording as it is his now)
    e->landmark[slot] = l;
  }
  if (ok && s.grid && grid != nullptr) ok = grid_unpack(in.at, grid);
  if (!ok) {
    *e = Estimate();
    if (grid != nullptr) *grid = Gridded();
    return false;
  }
  // The keyframes are numbered anew, 1 on, in the order they were taken: the numbers never come round within a map.
  uint16_t rank[kKeys];
  for (int i = 0; i < s.keys; i++) {
    rank[i] = 1;
    for (int j = 0; j < s.keys; j++) rank[i] = (uint16_t)(rank[i] + (e->key[j].id < e->key[i].id));
  }
  for (int i = 0; i < s.keys; i++) e->key[i].id = rank[i];
  for (int i = 0; i < s.keys; i++) e->key[i].came.from_id = e->key[e->key[i].came.from].id;
  e->next_key = (uint16_t)(s.keys + 1);
  e->numbers_round = true;
  from.any = true, from.keys = s.keys, from.landmarks = s.landmarks;
  return true;
}

}  // namespace map
}  // namespace kilo
