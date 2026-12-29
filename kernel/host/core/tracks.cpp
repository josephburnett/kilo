// The library's call for the points he followed: tracks.h.
#include "tracks.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <map>
#include <memory>
#include <vector>
#include "made_recording.h"
#include "record/reader.h"
#include "vision/working.h"

using namespace kilo;

namespace {

constexpr double kStrayedPx = 2;  // a patch's match is good to a fraction of one: further off it is on something else

double part(std::vector<double>& v, double share) {
  if (v.empty()) return NAN;
  const size_t i = std::min(v.size() - 1, (size_t)(share * (double)v.size()));
  std::nth_element(v.begin(), v.begin() + (long)i, v.end());
  return v[i];
}

// The truth of a made recording, when it is one.
struct Truth {
  std::unique_ptr<state::Body> body;
  made::Made m;
  std::map<uint32_t, state::P3> points;  // by track
  std::map<uint32_t, bool> strayed;
  std::vector<double> off;
  int unseen = 0;

  void see(uint32_t seq, uint32_t id, double x, double y) {
    const double u = x / vision::kWorkingW, v = y / vision::kWorkingH;
    const auto p = points.find(id);
    if (p == points.end()) {
      const made::Hit h = m.scene->hit(seq, u, v);
      if (h.any) points[id] = h.at;
      return;
    }
    double u1, v1;
    if (m.scene->sees(seq, p->second, &u1, &v1) != made::Seen::YES) {
      unseen++;
      return;
    }
    const double d = hypot((u1 - u) * vision::kWorkingW, (v1 - v) * vision::kWorkingH);
    off.push_back(d);
    if (d > kStrayedPx) strayed[id] = true;
  }
};

}  // namespace

extern "C" {

int kl_tracks_of(const void* recording, kl_tracks* o) {
  const auto& r = *static_cast<const recording::Recording*>(recording);
  *o = {};
  Truth truth;
  std::map<uint32_t, int> lives;
  double tracks = 0, begun = 0, dropped = 0;
  int with = 0;
  for (const recording::Item& i : r.items()) {
    if (i.kind == KILO_WALK_RECORD_MARK) {
      made::Which which;
      if (!made::Which::of(std::string(r.chars(i)), &which)) continue;
      truth.body = std::make_unique<state::Body>(power::spec_moves());
      if (which.make(*truth.body, &truth.m)) snprintf(o->made, sizeof o->made, "%s", which.scene.c_str());
      continue;
    }
    if (i.kind != KILO_WALK_RECORD_TRACKS || i.len < sizeof(kilo_rec_tracks_t)) continue;
    kilo_rec_tracks_t t;
    memcpy(&t, r.payload(i), sizeof t);
    o->pictures++;
    o->blurred += t.say == KILO_TRACKS_SAY_BLURRED, o->dark += t.say == KILO_TRACKS_SAY_DARK;
    o->no_picture += t.say == KILO_TRACKS_SAY_NO_PICTURE;
    if (t.say != KILO_TRACKS_SAY_OK) continue;
    if (with++ == 0 || t.n < o->fewest) o->fewest = t.n;
    tracks += t.n, begun += t.begun, dropped += t.dropped;
    for (int k = 0; k < t.n; k++) {
      lives[t.id[k]]++;
      if (truth.m.scene != nullptr) truth.see(t.seq, t.id[k], t.x[k] / 16.0, t.y[k] / 16.0);
    }
  }
  if (o->pictures == 0) return 0;
  o->tracks = with ? tracks / with : NAN, o->begun = with ? begun / with : NAN, o->dropped = with ? dropped / with : NAN;
  std::vector<double> life;
  for (const auto& [id, n] : lives) life.push_back(n), o->longest = std::max(o->longest, n);
  o->lives = (int32_t)life.size();
  o->life = part(life, 0.5), o->life_long = part(life, 0.9);
  o->held = (int32_t)truth.off.size();
  o->off_px = part(truth.off, 0.5), o->off_most_px = part(truth.off, 0.95);
  o->strayed = (int32_t)truth.strayed.size(), o->strayed_px = kStrayedPx;
  o->unseen = truth.unseen;
  return 1;
}

}  // extern "C"
