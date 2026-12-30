// The front half of sight on a made run (made_scene.h): every picture through reduce, self_motion, the working
// picture, points, follow and tracks_check, with what the body said up to then as the mind's replay has it; and each
// track held to the truth: the point of the made room it began on, and where each later picture has that point.
#ifndef KILO_HOST_TESTS_SIGHT_RIG_H
#define KILO_HOST_TESTS_SIGHT_RIG_H
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "core/replay.h"
#include "made_scene.h"
#include "tests/mind_rig.h"
#include "vision/follow.h"
#include "vision/light.h"
#include "vision/points.h"
#include "vision/stages.h"

namespace sight {

using namespace kilo;
using kilo::vision::Followed;
using kilo::vision::Points;
using kilo::vision::Working;

// The working picture of a frame.
inline void working_of(const state::Body& body, const camera::Frame& f, Working* out) { kilo::vision::half(body, f, out); }

// How the sensor exposes, as its registers have it, for so many ms of light.
inline camera::Exposure exposed(double ms) {
  camera::Exposure e;
  e.line_ns = 31749;
  e.gain_q4 = 16;
  e.lines_q4 = (uint32_t)(ms * 1e6 / e.line_ns * 16);
  e.frame_lines = 2099;
  return e;
}
// The light of one working picture by itself (vision/light.h), the sensor set so: what points is given of it.
inline kilo::vision::Light lit(const state::Body& body, const Working& w, const camera::Exposure& registers) {
  static const Working no_picture = {};
  kilo::vision::Light l;
  kilo::vision::light(body, w, no_picture, cross::Samples(), state::Sent(), registers, &l);
  return l;
}
inline kilo::vision::Light lit(const state::Body& body, const Working& w, double ms) { return lit(body, w, exposed(ms)); }

// What a track began on.
struct Born {
  made::P3 at;
  double far = 0;  // mm from the lens
  int thing = -1;
  uint32_t seq = 0, last = 0;
  bool marked = false, wrong = false;
  double worst = 0;  // px off the truth at worst
};

struct Told {
  long pictures = 0, tracks = 0;              // pictures; track-pictures (a track seen in a picture)
  long held = 0, half = 0, one = 0;           // track-pictures after the first that the truth can judge; within 0.5 px, 1 px
  long wrong = 0, hidden = 0;                 // ... more than 2 px off; on a point the picture no longer shows
  long begun = 0, dropped = 0;
  long marked = 0;                            // track-pictures marked as moving otherwise than the turn
  long by_gyro = 0, by_motion = 0, blurred = 0, dark = 0;  // pictures
  std::vector<double> off;                    // px: every judged track-picture's distance from the truth
  std::vector<kilo_rec_tracks_residual_t> residual;
  std::map<uint16_t, Born> born;
  double half_pct() const { return 100.0 * half / std::max(held, 1L); }
  double per_picture() const { return (double)tracks / std::max(pictures, 1L); }
  // How many pictures a track is seen in: the mean, and the share seen in at least n.
  double life() const {
    double sum = 0;
    for (const auto& b : born) sum += b.second.last - b.second.seq + 1;
    return born.empty() ? 0 : sum / born.size();
  }
  double lived(uint32_t n) const {
    long k = 0;
    for (const auto& b : born) k += b.second.last - b.second.seq + 1 >= n;
    return born.empty() ? 0 : 100.0 * k / born.size();
  }
  long wrong_tracks() const {
    long k = 0;
    for (const auto& b : born) k += b.second.wrong;
    return k;
  }
};

struct Front {
  const state::Body& body;
  made::Made m;
  std::unique_ptr<Replay> replay;
  double exposure_ms = 0;
  bool gyro = true;  // false: follow is told nothing of the body
  const state::Body* wrong = nullptr;  // the stages go by this model in place of the one the run was made with
  // After each picture: the working picture, its points and tracks.
  std::function<void(uint32_t seq, const Working&, const Points&, const Followed&)> each;
  Followed followed;
  Told told;

  Front(const state::Body& b, const char* name, uint32_t seed, const made::Seeing* seeing = nullptr, const made::Off* off = nullptr) : body(b) {
    made::named(name, seed, b, &m, off, seeing);
    replay = std::make_unique<Replay>(b.numbers, MindRig::kFreshPack);
    if (seeing != nullptr) exposure_ms = seeing->exposure_ms;
  }

  void run(uint32_t most = 0xFFFFFFFF) {
    static Working working;
    static kilo::vision::Reduced reduced[2];
    static kilo::vision::SelfMotionWork motion_work;
    static kilo::vision::SelfMotionResult motion;
    static kilo::vision::PointsWork points_work;
    static kilo::vision::FollowWork follow_work;
    static Points points;
    const cross::Samples none;
    const state::Sent unsent;
    uint32_t seq = 0;
    motion = {};
    const state::Body& body = wrong != nullptr ? *wrong : this->body;
    for (const made::Record& r : m.run->records()) {
      while (seq < m.scene->frames() && seq < most && (int64_t)m.scene->t_us(seq + 1) <= r.t_us) {
        seq++;
        const camera::Frame f = m.scene->frame(seq);
        kilo::vision::reduce(body, f, &reduced[seq % 2]);
        if (seq > 1) kilo::vision::self_motion(body, reduced[seq % 2], reduced[(seq + 1) % 2], motion_work, &motion);
        working_of(body, f, &working);
        const cross::Samples& s = gyro ? replay->samples() : none;
        kilo::vision::points(body, working, followed, s, gyro ? replay->sent() : unsent, lit(body, working, exposure_ms), points_work, &points);
        kilo::vision::follow(body, working, points, motion, s, replay->reading(), gyro ? replay->sent() : unsent, follow_work, &followed);
        kilo::vision::TracksOff off;
        kilo::vision::tracks_check(body, followed, motion, &off);
        if (off.any) told.residual.push_back(off.residual);
        judge(seq);
        if (each) each(seq, working, points, followed);
      }
      replay->feed(r.kind, (uint64_t)r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
    }
  }

  void judge(uint32_t seq) {
    const kilo::vision::Tracks& t = followed.tracks;
    told.pictures++;
    told.tracks += t.n;
    told.begun += t.begun;
    told.dropped += t.dropped;
    told.by_gyro += followed.turn_known;
    told.by_motion += followed.by_motion;
    told.blurred += t.say == kilo::vision::TracksSay::BLURRED;
    told.dark += t.say == kilo::vision::TracksSay::DARK;
    for (unsigned i = 0; i < t.n; i++) {
      const kilo::vision::Track& k = t.of[i];
      const double u = k.x / 16.0 / kilo::vision::kWorkingW, v = k.y / 16.0 / kilo::vision::kWorkingH;
      const bool marked = t.moved[i / 8] >> (i % 8) & 1;
      told.marked += marked;
      auto at = told.born.find(k.id);
      if (at == told.born.end()) {
        const made::Hit h = m.scene->hit(seq, u, v);
        Born b;
        b.at = h.at, b.far = h.far, b.thing = h.thing, b.seq = b.last = seq;
        told.born[k.id] = b;
        continue;
      }
      Born& b = at->second;
      b.last = seq;
      b.marked = b.marked || marked;
      double tu, tv;
      if (m.scene->sees(seq, b.at, &tu, &tv) != made::Seen::YES) {
        told.hidden++;
        continue;
      }
      const double off = std::hypot((tu - u) * kilo::vision::kWorkingW, (tv - v) * kilo::vision::kWorkingH);
      told.held++;
      told.half += off <= 0.5;
      told.one += off <= 1;
      told.wrong += off > 2;
      b.wrong = b.wrong || off > 2;
      b.worst = std::max(b.worst, off);
      told.off.push_back(off);
    }
  }
};

}  // namespace sight

#endif
