// The library's calls for the map he made of a recording: atlas.h.
#include "atlas.h"
#include <math.h>
#include <string.h>
#include <algorithm>
#include <map>
#include <memory>
#include <vector>
#include "numbers.h"
#include "record/reader.h"
#include "replay.h"
#include "vision/working.h"

using namespace kilo;

namespace {

struct Atlas {
  kl_atlas_says says = {};
  std::vector<kl_view> views;
  std::vector<kl_key> keys;
  std::vector<kl_mark> marks;
  std::vector<kl_sight> sights;
};

kl_stands stands(const state::Frame3& f) {
  kl_stands s;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) s.R[3 * i + j] = f.R[i][j];
  s.at[0] = f.at.x, s.at[1] = f.at.y, s.at[2] = f.at.z;
  return s;
}

kl_stands stands(const map::Camera& c, double mm) {
  kl_stands s;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) s.R[3 * i + j] = (double)c.R[i][j];
    s.at[i] = (double)c.t[i] * mm;
  }
  return s;
}

kl_view view_of(const state::Body& body, const map::Estimate& e, int64_t t_us) {
  kl_view v = {};
  v.frame = e.frame, v.lost = e.astray(), v.level = e.last_level, v.t_us = t_us, v.mm = e.scale;
  state::Where w = e.heard.how;
  double cov[3][3];
  e.world(&w.x, &w.y, cov);
  w.heading = e.th * 180 / M_PI;
  v.camera = stands(state::camera_in_world(body, w, e.heard.head));
  v.sensor = stands(state::sensor_in_world(body, w, e.heard.head));
  v.fresh = e.heard.range_fresh, v.echo = e.heard.range_echo, v.range_mm = (double)e.heard.range_mm;
  return v;
}

// The map as the estimator holds it now.
void hold(const state::Body& body, const map::Estimate& e, Atlas* a) {
  std::map<int, int> key_at, mark_at;  // by slot
  const auto camera = [&e](const map::Key& k) { return map::camera_at(k.x, k.y, k.th, k.view, e.scale); };
  for (int i = 0; i < map::kKeys; i++) {
    const map::Key& k = e.key[i];
    if (!k.used || k.adrift != e.adrift) continue;
    key_at[i] = (int)a->keys.size();
    a->keys.push_back({k.id, k.frame, stands(camera(k), e.scale), 0, 0});
  }
  for (int i = 0; i < map::kLandmarks; i++) {
    const map::Landmark& l = e.landmark[i];
    float at[3];
    if (!l.used() || !l.placed() || key_at.count(l.key) == 0 || !e.place(l, at)) continue;
    mark_at[i] = (int)a->marks.size();
    kl_mark m = {};
    m.id = l.id, m.floor = (l.flags & map::Landmark::kFloor) != 0;
    for (int j = 0; j < 3; j++) m.at[j] = (double)at[j];
    m.far_mm = e.scale / (double)l.rho, m.sd_mm = e.scale * sqrt((double)l.var) / ((double)l.rho * (double)l.rho);
    a->marks.push_back(m);
  }
  for (const auto& [slot, k] : key_at) {
    const map::Key& key = e.key[slot];
    a->keys[(size_t)k].from = (int32_t)a->sights.size();
    const auto sight = [&](int of, bool his, float x, float y) {  // his: the slot is still the landmark's that was seen
      const auto m = mark_at.find(of);
      a->sights.push_back({k, -1, (double)x, (double)y});
      if (!his || m == mark_at.end()) return;
      const map::Landmark& l = e.landmark[of];
      float u, v;
      // (one that now lies behind a keyframe that saw it: that is no sight of where it is)
      if (!map::landing(body, camera(e.key[l.key]), camera(key), l.m, l.rho, &u, &v, nullptr, nullptr, nullptr)) return;
      a->sights.back().mark = m->second;
      kl_mark& mark = a->marks[(size_t)m->second];
      mark.seen++, mark.off_px += hypot((double)(u - x), (double)(v - y));
    };
    // those first seen from here (the landmark has where), then those he already followed
    for (int i = 0; i < map::kLandmarks; i++)
      if (e.landmark[i].used() && e.landmark[i].key == slot) sight(i, true, e.landmark[i].u, e.landmark[i].v);
    for (int j = 0; j < key.n; j++) {
      const map::Landmark& l = e.landmark[key.obs[j].slot];
      const bool his = l.used() && l.id == key.obs[j].id;
      if (!his || l.key != slot) sight(key.obs[j].slot, his, key.obs[j].u, key.obs[j].v);
    }
    a->keys[(size_t)k].n = (int32_t)a->sights.size() - a->keys[(size_t)k].from;
  }
  for (kl_mark& m : a->marks) m.off_px = m.seen != 0 ? m.off_px / m.seen : NAN;
}

}  // namespace

extern "C" {

void* kl_atlas_of(const void* recording, const uint8_t* file, int n) {
  const auto& r = *static_cast<const recording::Recording*>(recording);
  auto a = std::make_unique<Atlas>();
  auto over = std::make_unique<Replay>();
  auto mapped = std::make_unique<Mapped>(over->body());
  over->tells(mapped->worker());
  if (n > 0 && !mapped->begin_with(file, (uint32_t)n)) return nullptr;
  std::vector<recording::Item> items;  // as they were made; the pictures' bytes tell the estimator nothing
  for (const recording::Item& i : r.items())
    if (i.flags == 0 && i.kind != KILO_WALK_RECORD_REDUCED && i.kind != KILO_WALK_RECORD_HALF && i.kind != KILO_WALK_RECORD_RAW) items.push_back(i);
  std::sort(items.begin(), items.end(), [](const auto& x, const auto& y) { return x.at < y.at; });
  std::map<uint32_t, int64_t> came;                    // by frame
  std::map<uint32_t, kilo_rec_where_t> said, made;
  const auto take = [&]() {
    for (const stream::Note& note : mapped->made()) {
      kilo_rec_where_t w;
      if (note.kind != KILO_WALK_RECORD_WHERE || note.len < sizeof w) continue;
      memcpy(&w, note.data, sizeof w);
      made[w.frame] = w;
      const map::Estimate& e = mapped->estimator().estimate();
      const auto t = came.find(e.frame);
      if (t != came.end()) a->views.push_back(view_of(over->body(), e, t->second));
    }
  };
  for (const recording::Item& i : items) {
    const uint32_t head = i.kind == KILO_WALK_RECORD_RX || i.kind == KILO_WALK_RECORD_TX ? 2 : 0;  // a frame's type and number
    const uint8_t* p = r.payload(i);
    if (i.kind == KILO_WALK_RECORD_FRAME && i.len >= sizeof(kilo_rec_frame_t)) {
      kilo_rec_frame_t f;
      memcpy(&f, p, sizeof f);
      came[f.seq] = (int64_t)((uint64_t)f.t_us_hi << 32 | f.t_us_lo);
    } else if (i.kind == KILO_WALK_RECORD_WHERE && i.len >= sizeof(kilo_rec_where_t)) {
      kilo_rec_where_t w;
      memcpy(&w, p, sizeof w);
      said[w.frame] = w;
    } else if (i.kind == KILO_WALK_RECORD_MAP_FILE && i.len >= sizeof(kilo_rec_map_file_t)) {
      kilo_rec_map_file_t f;
      memcpy(&f, p, sizeof f);
      a->says.loaded |= f.event == KILO_MAP_FILE_EVENT_LOADED;
    }
    over->feed(i.kind, (uint64_t)i.t_us, p - head, i.len + head);
    mapped->feed(i.kind, (uint64_t)i.t_us, p - head, i.len + head);
    take();
  }
  over->finish();
  mapped->finish();
  take();
  const state::Body& body = over->body();
  const map::Estimate& e = mapped->estimator().estimate();
  hold(body, e, a.get());
  kl_atlas_says& s = a->says;
  for (const auto& [frame, w] : said) {
    const auto m = made.find(frame);
    s.said++, s.same += m != made.end() && memcmp(&m->second, &w, sizeof w) == 0;
  }
  s.views = (int32_t)a->views.size(), s.keys = (int32_t)a->keys.size(), s.marks = (int32_t)a->marks.size(), s.sights = (int32_t)a->sights.size();
  s.adrift = e.adrift;
  const auto& c = body.numbers.model.camera;
  s.width = vision::kWorkingW, s.height = vision::kWorkingH;
  s.focal = c.focal * s.width, s.centre[0] = c.centre[0] * s.width, s.centre[1] = c.centre[1] * s.height;
  s.bend[0] = c.distortion[0], s.bend[1] = c.distortion[1];
  return a.release();
}
void kl_atlas_say(const void* a, kl_atlas_says* o) { *o = static_cast<const Atlas*>(a)->says; }
const void* kl_atlas_views(const void* a) { return static_cast<const Atlas*>(a)->views.data(); }
const void* kl_atlas_keys(const void* a) { return static_cast<const Atlas*>(a)->keys.data(); }
const void* kl_atlas_marks(const void* a) { return static_cast<const Atlas*>(a)->marks.data(); }
const void* kl_atlas_sights(const void* a) { return static_cast<const Atlas*>(a)->sights.data(); }
void kl_atlas_close(void* a) { delete static_cast<Atlas*>(a); }

int kl_seen_at(const char* const* names, const double* values, int n, char why[160], const kl_stands* camera, const double at[3], double* x, double* y) {
  ModelNumbers numbers;
  if (!set_numbers(&numbers, names, values, n, *(char(*)[160])why)) return 0;
  const auto body = std::make_unique<state::Body>(power::spec_moves(), numbers);
  state::Frame3 f;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) f.R[i][j] = camera->R[3 * i + j];
  f.at = {camera->at[0], camera->at[1], camera->at[2]};
  double u, v;
  if (!state::seen_at(*body, f.in({at[0], at[1], at[2]}), &u, &v)) return 0;
  *x = u * vision::kWorkingW, *y = v * vision::kWorkingH;
  return 1;
}

}  // extern "C"
