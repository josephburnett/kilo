// Made tracks: what the front half of sight would hand the estimator (vision/tracks.h) in a room that is known
// exactly, seen from a path that is known exactly. Points are put in the world, he is moved along a path, and each
// picture's tracks are where the true lens puts the points, with what a real front half adds: noise, tracks that
// drop out and come back under a new number, tracks that sit on the wrong thing. Beside them what his body would
// say: his feet's push (of which he really goes a share), the gyro's turn (with a drift), his attitude, the head's
// joints, the distance sensor. No picture is drawn: the scenes that are (the renderer's) test the front half; these
// test the estimator alone, against truth, with what a drawn scene does not have: wrong matches, a wrong lens, things
// that move. Where the camera is and what its lens does is state/view.h's, with the true body's numbers.
#ifndef KILO_HOST_TESTS_MADE_TRACKS_H
#define KILO_HOST_TESTS_MADE_TRACKS_H
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <random>
#include <vector>

#include "map/estimate.h"

namespace made {

using namespace kilo;

struct Point {
  float p[3];
  float n[3];  // which way its face looks: it is seen from that side only
  bool gone = false;  // taken away
};

// Where he truly is at a picture, and how he holds himself.
struct Truth {
  double x = 0, y = 0, th = 0;         // mm, rad
  float pitch = 0, roll = 0;           // deg, as TELEMETRY
  float height = 95;                   // his shoulders' middle above the floor, mm
  float pan = 0, tilt = 0;             // deg
  bool dark = false;                   // a hand over the lens
};

struct Room {
  std::vector<Point> points;
  std::mt19937 rng{7};
  float uniform(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }
  // Marks on the floor, scattered.
  void floor(float x0, float x1, float y0, float y1, int count) {
    for (int i = 0; i < count; i++) points.push_back({{uniform(x0, x1), uniform(y0, y1), 0}, {0, 0, 1}});
  }
  // A box standing on the floor, marks on its four sides and its top.
  void box(float cx, float cy, float w, float d, float h, int count) {
    for (int i = 0; i < count; i++) {
      const int face = (int)uniform(0, 4.999f);
      const float a = uniform(-0.5f, 0.5f), z = uniform(0.05f * h, h);
      switch (face) {
        case 0: points.push_back({{cx - w / 2, cy + a * d, z}, {-1, 0, 0}}); break;
        case 1: points.push_back({{cx + w / 2, cy + a * d, z}, {1, 0, 0}}); break;
        case 2: points.push_back({{cx + a * w, cy - d / 2, z}, {0, -1, 0}}); break;
        case 3: points.push_back({{cx + a * w, cy + d / 2, z}, {0, 1, 0}}); break;
        default: points.push_back({{cx + a * w, cy + uniform(-0.5f, 0.5f) * d, h}, {0, 0, 1}}); break;
      }
    }
  }
  // The four walls of a room, marks on their inner sides up to a height.
  void walls(float x0, float x1, float y0, float y1, float h, int count) {
    for (int i = 0; i < count; i++) {
      const int face = (int)uniform(0, 3.999f);
      const float z = uniform(20, h);
      switch (face) {
        case 0: points.push_back({{x0, uniform(y0, y1), z}, {1, 0, 0}}); break;
        case 1: points.push_back({{x1, uniform(y0, y1), z}, {-1, 0, 0}}); break;
        case 2: points.push_back({{uniform(x0, x1), y0, z}, {0, 1, 0}}); break;
        default: points.push_back({{uniform(x0, x1), y1, z}, {0, -1, 0}}); break;
      }
    }
  }
};

// A room with things in it, seen at 15 pictures a second.
struct Maker {
  Room room;
  ModelNumbers numbers = ModelNumbers();  // the true body's: its lens, how its camera sits
  std::function<Truth(int)> path;
  std::function<void(int, Room&)> moved;  // what moves in the room before picture i, if anything does
  double hz = 15;
  double share = 0.75;          // of his feet's push he truly goes
  double slip = 0.03;           // each picture's push is off by this share of itself (one deviation)
  double drift_dps = 0;         // the gyro's
  double gyro_noise_dps = 0.05;
  double px = 0.4;              // a track's place is off by this (one deviation)
  double wrong = 0;             // the share of tracks that sit somewhere else in a picture ...
  double stuck = 0;             // ... and of tracks that go over to another thing for good, a picture
  double drop = 0;              // the share of tracks that drop out, a picture
  double attitude_noise_deg = 0.1;
  int look_noise_bits = 12;
  bool looks = true;
  std::mt19937 rng{11};

  // ---- what a picture gave ----
  vision::Tracks tracks;
  map::Look look[map::kSeen];
  map::Seen seen;
  Truth truth, before;
  std::map<uint16_t, int> point_of;  // which point a track was begun on

  double gauss(double sd) { return sd > 0 ? std::normal_distribution<double>(0, sd)(rng) : 0; }
  double chance() { return std::uniform_real_distribution<double>(0, 1)(rng); }

  static map::View view(const state::Body& body, const Truth& t, double pitch_off = 0, double roll_off = 0) {
    state::Where how;
    how.height = t.height, how.pitch = t.pitch + pitch_off, how.roll = t.roll + roll_off;
    return map::view_of(body, how, {t.pan, t.tilt});
  }

  // Picture i (0, 1, ...; in order). body: the true one, made of `numbers`; believed: the one the estimator has.
  const map::Seen& next(int i, const state::Body& body, const state::Body& believed) {
    before = truth;
    truth = path(i);
    if (moved) moved(i, room);
    const map::View true_view = view(body, truth);
    const map::Camera cam = map::camera_at(truth.x, truth.y, truth.th, true_view, 1);
    // which points are in the picture
    std::vector<std::pair<float, float>> at(room.points.size(), {-1, -1});
    std::vector<int> in_view;
    for (size_t k = 0; k < room.points.size() && !truth.dark; k++) {
      const Point& p = room.points[k];
      float rel[3], pc[3], u, v;
      float facing = 0;
      if (p.gone) continue;
      for (int c = 0; c < 3; c++) rel[c] = p.p[c] - cam.t[c], facing += rel[c] * p.n[c];
      map::mul_t(cam.R, rel, pc);
      if (facing >= 0 || pc[2] < 80 || !map::lands(body, pc, &u, &v)) continue;
      if (u < 4 || v < 4 || u > map::kWide - 4 || v > map::kHigh - 4) continue;
      at[k] = {u, v};
      in_view.push_back((int)k);
    }
    // the tracks that go on, less those that drop out; then new ones on what is not followed
    std::vector<Followed> keep;
    std::vector<bool> taken(room.points.size(), false);
    for (const Followed& f : followed_) {
      if (at[f.point].first < 0 || chance() < drop) continue;
      Followed g = f;
      if (chance() < stuck && !in_view.empty()) g.point = in_view[(size_t)(chance() * in_view.size()) % in_view.size()];
      if (taken[g.point]) continue;
      taken[g.point] = true;
      g.age = g.age < 255 ? g.age + 1 : 255;
      keep.push_back(g);
    }
    const int dropped = (int)followed_.size() - (int)keep.size();
    std::shuffle(in_view.begin(), in_view.end(), rng);
    int begun = 0;
    for (int k : in_view) {
      if (keep.size() >= vision::Tracks::kMost) break;
      if (taken[k]) continue;
      taken[k] = true;
      keep.push_back({next_id_++, k, 1});
      point_of[keep.back().id] = k;
      begun++;
    }
    followed_ = keep;
    tracks = {};
    tracks.frame = (uint32_t)i + 1;
    tracks.say = truth.dark ? vision::TracksSay::DARK : vision::TracksSay::OK;
    tracks.begun = (uint8_t)begun, tracks.dropped = (uint8_t)(dropped < 255 ? dropped : 255);
    for (const Followed& f : followed_) {
      double u = at[f.point].first + gauss(px), v = at[f.point].second + gauss(px);
      if (chance() < wrong) u += (chance() < 0.5 ? -1 : 1) * (6 + 30 * chance()), v += (chance() < 0.5 ? -1 : 1) * (6 + 30 * chance());
      u = std::min(std::max(u, 0.0), (double)map::kWide - 0.1), v = std::min(std::max(v, 0.0), (double)map::kHigh - 0.1);
      vision::Track& t = tracks.of[tracks.n];
      t.id = f.id, t.x = (uint16_t)std::lround(u * 16), t.y = (uint16_t)std::lround(v * 16), t.age = (uint8_t)f.age, t.match = 255;
      look[tracks.n] = look_of(f.point);
      tracks.n++;
    }
    // the body's word
    seen = {};
    seen.frame = tracks.frame, seen.tracks = &tracks, seen.looks = looks ? look : nullptr;
    seen.dt_s = i == 0 ? 0 : 1 / hz;
    seen.body = true;
    if (i > 0) {
      const double dx = truth.x - before.x, dy = truth.y - before.y, mid = before.th + wrap(truth.th - before.th) / 2;
      const double ahead = dx * std::cos(mid) + dy * std::sin(mid);
      seen.push_mm = ahead / share * (1 + gauss(slip));
      seen.turned_rad = wrap(truth.th - before.th) + (drift_dps + gauss(gyro_noise_dps)) * M_PI / 180 / hz;
      seen.rate_dps = std::fabs(wrap(truth.th - before.th)) * 180 / M_PI * hz + std::fabs(truth.roll - before.roll) * hz +
                      std::fabs(truth.pitch - before.pitch) * hz;
    }
    seen.level = true;
    seen.tilt_deg = (float)(std::acos(std::cos(truth.pitch * M_PI / 180) * std::cos(truth.roll * M_PI / 180)) * 180 / M_PI);
    seen.view = view(believed, truth, gauss(attitude_noise_deg), gauss(attitude_noise_deg));
    // the distance sensor: the nearest thing in its beam that stands (the floor's marks give no echo)
    double nearest = 0;
    const double cone = std::cos(numbers.model.sensor.ultrasonic_cone_deg * M_PI / 180);
    const double cs = std::cos(truth.th), sn = std::sin(truth.th);
    const double axis[3] = {cs * true_view.beam[0] - sn * true_view.beam[1], sn * true_view.beam[0] + cs * true_view.beam[1], true_view.beam[2]};
    const double from[3] = {truth.x + cs * true_view.beam_at[0] - sn * true_view.beam_at[1], truth.y + sn * true_view.beam_at[0] + cs * true_view.beam_at[1],
                            true_view.beam_at[2]};
    for (int k : in_view) {
      if (room.points[k].p[2] == 0) continue;
      double far = 0, along = 0;
      for (int c = 0; c < 3; c++) {
        const double d = room.points[k].p[c] - from[c];
        far += d * d, along += d * axis[c];
      }
      far = std::sqrt(far);
      if (along > cone * far && (nearest == 0 || far < nearest)) nearest = far;
    }
    seen.range = nearest > 0 && nearest < 3000;
    seen.range_mm = (float)(nearest + gauss(2));
    return seen;
  }

  map::Look look_of(int point) {
    std::mt19937 own((uint32_t)point * 2654435761u + 17);
    map::Look l;
    for (uint8_t& b : l.b) b = (uint8_t)own();
    for (int k = 0; k < look_noise_bits; k++) {
      const int bit = (int)(chance() * 256) % 256;
      l.b[bit / 8] ^= (uint8_t)(1 << (bit % 8));
    }
    return l;
  }
  static double wrap(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
  }

 private:
  struct Followed {
    uint16_t id;
    int point;
    int age;
  };
  std::vector<Followed> followed_;
  uint16_t next_id_ = 1;
};

}  // namespace made

#endif
