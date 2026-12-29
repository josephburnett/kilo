// The rig of the estimator's tests (test_map.cpp, bench_map.cpp): made rooms and paths (made_tracks.h), the
// estimator run over them as the stages run it, and what it said held against truth at every picture.
#ifndef KILO_HOST_TESTS_MAP_RIG_H
#define KILO_HOST_TESTS_MAP_RIG_H
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include "made_tracks.h"
#include "map/adjust.h"
#include "map/estimate.h"

namespace map_rig {

using namespace kilo;

// A room 4 m by 3 m, he begins near its middle looking along x: marks on the walls and the floor, four boxes.
inline made::Room room() {
  made::Room r;
  r.walls(-1500, 2500, -1500, 1500, 500, 260);
  r.floor(-1400, 2400, -1400, 1400, 420);
  r.box(900, 450, 200, 200, 250, 40);
  r.box(1400, -500, 250, 150, 180, 40);
  r.box(300, -700, 150, 300, 300, 40);
  r.box(-600, 600, 300, 200, 220, 40);
  return r;
}

// One run, and what it came to against truth.
struct Run {
  std::unique_ptr<map::Estimate> e{new map::Estimate};
  std::unique_ptr<map::Adjusted> adjusted{new map::Adjusted};
  std::unique_ptr<map::AdjustWork> work{new map::AdjustWork};
  int pictures = 0;
  double place_rms = 0, place_worst = 0, place_end = 0;      // mm
  double heading_rms = 0, heading_worst = 0, heading_end = 0;  // deg
  double place_covered = 0, heading_covered = 0;  // the share of pictures whose error lies within three of his own deviations
  double sd_end = 0;                              // mm: the larger of his two at the end
  int lost = 0, finds = 0, keys = 0, adjusts = 0;
  int placed = 0;                                 // landmarks placed at the end
  double landmark_med = 0, landmark_covered = 0;  // their distance's error as a share of it (median); the share within three deviations
  double share = 0, sd_share = 0, drift_dps = 0;
  double step_us = 0, step_worst_us = 0;          // the estimator's time a picture on this machine: mean, and the longest
  double adjust_us = 0, adjust_worst_us = 0;      // ... and the slow side's, each time it had work
  double seen_rms = 0;                            // px, mean of the pictures'
  std::vector<kilo_rec_where_t> where;
  std::vector<kilo_rec_seen_residual_t> seen;
  std::vector<kilo_rec_step_residual_t> steps;
  std::vector<kilo_rec_heading_residual_t> headings;
  std::vector<kilo_rec_range_map_residual_t> ranges;
  std::vector<kilo_rec_keyframe_t> keyframes;
  std::vector<kilo_rec_landmark_t> landmarks;
  std::vector<kilo_rec_found_t> found;
  std::vector<kilo_rec_moving_t> moving;
  std::vector<kilo_rec_map_adjusted_t> adjusted_records;
  std::vector<double> error_mm, error_deg;        // at each picture
  std::vector<double> step_times, adjust_times;   // us, each run
  // The middle one of a run's times, and the one only a twentieth are longer than: what the machine's other work adds
  // to a single run (whole milliseconds, now and then) is in neither.
  static double part(std::vector<double> v, double q) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[(size_t)(q * (v.size() - 1))];
  }
};

struct Ask {
  int pictures = 300;
  ModelNumbers numbers = ModelNumbers();  // as he has them: the made room's may be others (Maker::numbers)
  bool adjust = true;                   // the slow side runs
  bool print = false;
};

inline void run(made::Maker& mk, const Ask& ask, Run* r) {
  map::Estimate& e = *r->e;
  int covered = 0, heading_covered = 0, worked_n = 0;
  double seen_sum = 0;
  const auto truly = std::make_unique<state::Body>(power::spec_moves(), mk.numbers);
  const auto body = std::make_unique<state::Body>(power::spec_moves(), ask.numbers);
  for (int i = 0; i < ask.pictures; i++) {
    const map::Seen& s = mk.next(i, *truly, *body);
    const auto t0 = std::chrono::steady_clock::now();
    map::step(*body, s, *r->adjusted, &e);
    const auto t1 = std::chrono::steady_clock::now();
    const bool worked = ask.adjust && map::adjust(*body, e, r->work.get(), r->adjusted.get());
    const double took = std::chrono::duration<double, std::micro>(t1 - t0).count();
    const double slow = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t1).count();
    r->step_us += took / ask.pictures, r->step_worst_us = std::max(r->step_worst_us, took);
    r->step_times.push_back(took);
    if (worked) r->adjust_times.push_back(slow);
    if (worked) r->adjust_us += slow, r->adjust_worst_us = std::max(r->adjust_worst_us, slow), worked_n++;
    const auto& t = e.told;
    r->where.push_back(t.w);
    if (t.seen) r->seen.push_back(t.s), seen_sum += t.s.rms / 256.0;
    if (t.step) r->steps.push_back(t.st);
    if (t.heading) r->headings.push_back(t.h);
    if (t.range) r->ranges.push_back(t.r);
    if (t.found) r->found.push_back(t.f);
    for (int k = 0; k < t.movings; k++) r->moving.push_back(t.moving[k]);
    if (t.adjusted) r->adjusted_records.push_back(t.a), r->adjusts++;
    for (int k = 0; k < t.keys; k++) r->keyframes.push_back(t.key[k]);
    for (int k = 0; k < t.landmarks; k++) r->landmarks.push_back(t.landmark[k]);
    double x, y, cov[3][3];
    e.world(&x, &y, cov);
    const double ex = x - mk.truth.x, ey = y - mk.truth.y, eh = made::Maker::wrap(e.th - mk.truth.th) * 180 / M_PI;
    const double err = std::hypot(ex, ey);
    r->error_mm.push_back(err), r->error_deg.push_back(eh);
    r->place_rms += err * err, r->heading_rms += eh * eh;
    r->place_worst = std::max(r->place_worst, err), r->heading_worst = std::max(r->heading_worst, std::fabs(eh));
    // within three deviations: of two numbers together, and of one (he is allowed a mm and a twentieth of a degree of his own rounding)
    const double a = cov[0][0] + 0.25, b = cov[0][1], c = cov[1][1] + 0.25, det = a * c - b * b;
    const double far = det > 0 ? (c * ex * ex - 2 * b * ex * ey + a * ey * ey) / det : 1e9;
    covered += far <= 11.8;
    const double sdh = std::sqrt(cov[2][2]) * 180 / M_PI + 0.05;
    heading_covered += std::fabs(eh) <= 3 * sdh;
    r->lost += e.lost;
    if (ask.print && (i % (getenv("EVERY") ? atoi(getenv("EVERY")) : 15) == 0 || i == ask.pictures - 1))
      std::printf("  %4d at %7.1f %7.1f %6.1f  err %6.1f mm %5.2f deg  sd %6.1f %6.1f mm %5.2f deg  held %3d keys %2d%s scale %.3f +-%.3f drift %.3f +-%.3f placed %d\n", i,
                  x, y, e.th * 180 / M_PI, err, eh, std::sqrt(cov[0][0]), std::sqrt(cov[1][1]), std::sqrt(cov[2][2]) * 180 / M_PI,
                  t.w.held, (int)r->keyframes.size(), e.lost ? " LOST" : "", e.scale, std::sqrt(e.scale_var), e.drift * 180 / M_PI, std::sqrt(e.P[3][3]) * 180 / M_PI,
                  (int)std::count_if(e.landmark, e.landmark + map::kLandmarks, [](const map::Landmark& l) { return l.placed(); }));
    if (i == ask.pictures - 1) r->place_end = err, r->heading_end = eh, r->sd_end = std::sqrt(std::max(cov[0][0], cov[1][1]));
  }
  const int n = r->pictures = ask.pictures;
  if (worked_n > 0) r->adjust_us /= worked_n;
  r->place_rms = std::sqrt(r->place_rms / n), r->heading_rms = std::sqrt(r->heading_rms / n);
  r->place_covered = (double)covered / n, r->heading_covered = (double)heading_covered / n;
  r->finds = e.finds;
  r->share = map::model_share(ask.numbers) * e.scale, r->sd_share = map::model_share(ask.numbers) * std::sqrt(e.scale_var);
  r->drift_dps = e.drift * 180 / M_PI;
  r->seen_rms = r->seen.empty() ? 0 : seen_sum / r->seen.size();
  // the landmarks against the points they were begun on: along the ray from their keyframe
  std::vector<double> off;
  int within = 0;
  for (int i = 0; i < map::kLandmarks; i++) {
    const map::Landmark& l = e.landmark[i];
    if (!l.placed()) continue;
    float p[3];
    e.place(l, p);
    const made::Point& truth = mk.room.points[mk.point_of[l.first_track]];
    const map::Key& key = e.key[l.key];
    const map::Camera a = map::camera_at(key.x, key.y, key.th, key.view, e.scale);
    double far = 0, far_true = 0;
    for (int c = 0; c < 3; c++) far += std::pow(p[c] - a.t[c] * e.scale, 2), far_true += std::pow(truth.p[c] - a.t[c] * e.scale, 2);
    far = std::sqrt(far), far_true = std::sqrt(far_true);
    const double sd = std::sqrt(l.var) / l.rho * far + std::sqrt(e.scale_var) / e.scale * far;
    off.push_back(std::fabs(far - far_true) / far_true);
    within += std::fabs(far - far_true) <= 3 * sd + 0.02 * far_true;
  }
  for (int i = 0; i < map::kKeys; i++) r->keys += e.key[i].used;
  r->placed = (int)off.size();
  std::sort(off.begin(), off.end());
  r->landmark_med = off.empty() ? 0 : off[off.size() / 2];
  r->landmark_covered = off.empty() ? 1 : (double)within / off.size();
}

inline double wide_of(const Run& r) {  // SEEN_RESIDUAL's wide over a run, each picture by what it rests on
  double num = 0, den = 0;
  for (const auto& s : r.seen) num += s.wide / 1e4 * s.wide_px2, den += s.wide_px2;
  return den > 0 ? num / den : 0;
}
inline void print(const char* name, const Run& r) {
  std::printf("wide %+.4f moving %d ", wide_of(r), (int)r.moving.size());
  for (const auto& f : r.found) std::printf("[found at %u: %d alike %d held, %.0f %.0f %.1f -> %.0f %.0f %.1f lost %d] ", f.frame, f.alike, f.held, f.was_x / 10.0, f.was_y / 10.0, f.was_heading / 100.0, f.x / 10.0, f.y / 10.0, f.heading / 100.0, f.lost);
  std::printf("%-22s place rms %6.1f worst %6.1f end %6.1f mm (sd %6.1f) covered %3.0f%% | heading rms %5.2f worst %5.2f end %5.2f deg covered %3.0f%% | "
              "landmarks %3d off %4.1f%% covered %3.0f%% | keys %2d adjusts %2d lost %3d finds %d | share %.3f +-%.3f drift %+.3f | seen %.2f px | "
              "a picture %.0f us (19 in 20 under %.0f), the slow side %.0f us (19 in 20 under %.0f)\n",
              name, r.place_rms, r.place_worst, r.place_end, r.sd_end, r.place_covered * 100, r.heading_rms, r.heading_worst, r.heading_end,
              r.heading_covered * 100, r.placed, r.landmark_med * 100, r.landmark_covered * 100, r.keys, r.adjusts, r.lost, r.finds, r.share,
              r.sd_share, r.drift_dps, r.seen_rms, Run::part(r.step_times, 0.5), Run::part(r.step_times, 0.95), Run::part(r.adjust_times, 0.5),
              Run::part(r.adjust_times, 0.95));
}

}  // namespace map_rig

#endif
