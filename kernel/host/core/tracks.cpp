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

  // A MARK that says which made run this is, and its name into `name`.
  void told(const std::string& mark, char (&name)[24]) {
    made::Which which;
    if (!made::Which::of(mark, &which)) return;
    body = std::make_unique<state::Body>(power::spec_moves());
    if (which.make(*body, &m)) snprintf(name, sizeof name, "%s", which.scene.c_str());
  }
  // Where the run had him at the light of a picture; false: nothing says.
  bool stood(uint32_t frame, state::Where* w) const {
    if (m.scene == nullptr || frame == 0 || frame > m.scene->frames()) return false;
    *w = m.run->where(m.scene->light_us(frame));
    return true;
  }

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
  // (a number is a track's while follow has it, and comes round: a life is a stretch it is seen in without a longer gap)
  std::vector<int> lives;
  struct Life {
    uint32_t seq;
    size_t at;
  };
  std::map<uint32_t, Life> alive;
  const state::Body spec(power::spec_moves());
  const uint32_t holds = (uint32_t)spec.numbers.model.follow.lost_pictures;
  double tracks = 0, begun = 0, dropped = 0;
  int with = 0;
  for (const recording::Item& i : r.items()) {
    if (i.kind == KILO_WALK_RECORD_MARK) {
      truth.told(std::string(r.chars(i)), o->made);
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
      auto life = alive.find(t.id[k]);
      if (life == alive.end() || t.age[k] == 0 || t.seq - life->second.seq > holds) {
        lives.push_back(0);
        life = alive.insert_or_assign(t.id[k], Life{t.seq, lives.size() - 1}).first;
        truth.points.erase(t.id[k]);
      }
      life->second.seq = t.seq;
      lives[life->second.at]++;
      if (truth.m.scene != nullptr) truth.see(t.seq, t.id[k], t.x[k] / 16.0, t.y[k] / 16.0);
    }
  }
  if (o->pictures == 0) return 0;
  o->tracks = with ? tracks / with : NAN, o->begun = with ? begun / with : NAN, o->dropped = with ? dropped / with : NAN;
  o->used = with, o->tracks_all = tracks / o->pictures;
  std::vector<double> life;
  for (const int n : lives) life.push_back(n), o->longest = std::max(o->longest, n);
  o->lives = (int32_t)life.size();
  o->life = part(life, 0.5), o->life_long = part(life, 0.9);
  o->held = (int32_t)truth.off.size();
  o->off_px = part(truth.off, 0.5), o->off_most_px = part(truth.off, 0.95);
  o->strayed = (int32_t)truth.strayed.size(), o->strayed_px = kStrayedPx;
  o->unseen = truth.unseen;
  return 1;
}

int kl_where_truth_of(const void* recording, kl_where_truth* o) {
  const auto& r = *static_cast<const recording::Recording*>(recording);
  *o = {};
  Truth truth;
  double place = 0, heading = 0;
  int covered = 0, heading_covered = 0;
  for (const recording::Item& i : r.items()) {
    if (i.kind == KILO_WALK_RECORD_MARK) {
      truth.told(std::string(r.chars(i)), o->made);
      continue;
    }
    if (i.kind != KILO_WALK_RECORD_WHERE || i.len < sizeof(kilo_rec_where_t)) continue;
    kilo_rec_where_t w;
    memcpy(&w, r.payload(i), sizeof w);
    state::Where t;
    if ((w.flags & KILO_WHERE_FLAGS_LOST) != 0 || !truth.stood(w.frame, &t)) continue;
    const double ex = w.x / 10.0 - t.x, ey = w.y / 10.0 - t.y, far = hypot(ex, ey), eh = remainder(w.heading / 100.0 - t.heading, 360.0);
    o->held++;
    place += far * far, heading += eh * eh;
    o->place_most_mm = std::max(o->place_most_mm, far), o->heading_most_deg = std::max(o->heading_most_deg, fabs(eh));
    // (three deviations of two numbers together, and of one; half a mm and a twentieth of a degree are the record's rounding)
    const double sx = w.sd_x / 10.0 + 0.5, sy = w.sd_y / 10.0 + 0.5, c = w.corr / 127.0;
    const double a = sx * sx, b = c * sx * sy, d = sy * sy, det = a * d - b * b;
    covered += det > 0 && (d * ex * ex - 2 * b * ex * ey + a * ey * ey) / det <= 11.8;
    heading_covered += fabs(eh) <= 3 * (w.sd_heading / 100.0 + 0.05);
  }
  if (o->held == 0) return 0;
  o->place_mm = sqrt(place / o->held), o->heading_deg = sqrt(heading / o->held);
  o->place_covered = (double)covered / o->held, o->heading_covered = (double)heading_covered / o->held;
  return 1;
}

int kl_path_of(const void* recording, kl_stood* o, int cap) {
  const auto& r = *static_cast<const recording::Recording*>(recording);
  Truth truth;
  char name[24];
  std::map<uint32_t, int64_t> came;  // by frame
  int n = 0;
  for (const recording::Item& i : r.items()) {
    if (i.kind == KILO_WALK_RECORD_MARK) truth.told(std::string(r.chars(i)), name);
    if (i.kind == KILO_WALK_RECORD_FRAME && i.len >= sizeof(kilo_rec_frame_t)) {
      kilo_rec_frame_t f;
      memcpy(&f, r.payload(i), sizeof f);
      came[f.seq] = (int64_t)((uint64_t)f.t_us_hi << 32 | f.t_us_lo);
    }
    if (i.kind != KILO_WALK_RECORD_WHERE || i.len < sizeof(kilo_rec_where_t) || n++ >= cap) continue;
    kilo_rec_where_t w;
    memcpy(&w, r.payload(i), sizeof w);
    const auto t = came.find(w.frame);
    kl_stood& s = o[n - 1];
    s = {w.frame, (w.flags & KILO_WHERE_FLAGS_LOST) != 0, t != came.end() ? t->second : i.t_us, w.x / 10.0, w.y / 10.0, w.heading / 100.0, NAN, NAN, NAN};
    state::Where at;
    if (truth.stood(w.frame, &at)) s.true_x = at.x, s.true_y = at.y, s.true_heading = at.heading;
  }
  return n;
}

}  // extern "C"
