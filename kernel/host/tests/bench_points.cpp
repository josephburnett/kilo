// The cost of points and follow a picture on this machine (`make bench`), optimised as the kernel is, over a made walk
// past boxes as his own camera would see it. self_motion is timed on the same pictures: its time on Kilo (TIMING,
// `kilo.logs pictures`) over its time here is the factor from this machine to the Pi's sight core, for code of this kind.
#include <algorithm>
#include <chrono>
#include <cstdio>

#include "proto/kilo_streams.h"
#include "tests/sight_rig.h"

using namespace kilo;

namespace {

struct Times {
  std::vector<double> us;
  void add(double v) { us.push_back(v); }
  void say(const char* what, uint32_t budget_us, double factor) {
    std::sort(us.begin(), us.end());
    const double mean = [&] {
      double s = 0;
      for (double v : us) s += v;
      return s / us.size();
    }();
    std::printf("  %-12s mean %6.0f us, 99 in 100 within %6.0f, worst %6.0f; on the Pi x %.0f: %5.1f ms, %5.1f, %5.1f of %.1f\n", what, mean,
                us[us.size() * 99 / 100], us.back(), factor, mean * factor / 1000, us[us.size() * 99 / 100] * factor / 1000, us.back() * factor / 1000,
                budget_us / 1000.0);
  }
};

template <class F>
double timed(F f) {
  // the least of three: other work on this machine does not count
  double least = 1e12;
  for (int i = 0; i < 3; ++i) {
    const auto t = std::chrono::steady_clock::now();
    f();
    least = std::min(least, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count());
  }
  return least;
}

}  // namespace

int main(int argc, char** argv) {
  // self_motion's worst time on Kilo, us (boot 52: `kilo.logs pictures`); or as told
  const double on_kilo_us = argc > 1 ? atof(argv[1]) : 8984;
  ModelNumbers n;
  made::Seeing real;
  real.exposure_ms = 16, real.exposure_steps = 2, real.rows_ms = 15, real.noise = 6;
  n.sources.camera.lag_ms = 15.5;
  const state::Body body(MindRig::kFreshPack, n);
  made::Made m;
  made::named("walk", 3, body, &m, nullptr, &real);
  Replay replay(n, MindRig::kFreshPack);
  static vision::Working working;
  static vision::Reduced reduced[2];
  static vision::SelfMotionWork motion_work;
  static vision::SelfMotionResult motion;
  static vision::PointsWork points_work;
  static vision::FollowWork follow_work;
  static vision::Points points;
  static vision::Followed followed, before;
  Times t_motion, t_points, t_follow, t_half;
  uint32_t seq = 0;
  for (const made::Record& r : m.run->records()) {
    while (seq < m.scene->frames() && seq < 110 && (int64_t)m.scene->t_us(seq + 1) <= r.t_us) {
      seq++;
      const camera::Frame f = m.scene->frame(seq);
      vision::reduce(body, f, &reduced[seq % 2]);
      if (seq > 1) t_motion.add(timed([&] { vision::self_motion(body, reduced[seq % 2], reduced[(seq + 1) % 2], motion_work, &motion); }));
      t_half.add(timed([&] { vision::half(body, f, &working); }));
      t_points.add(timed([&] { vision::points(body, working, followed, replay.samples(), replay.sent(), sight::lit(body, working, 16), points_work, &points); }));
      before = followed;
      t_follow.add(timed([&] {
        followed = before;
        vision::follow(body, working, points, motion, replay.samples(), replay.reading(), replay.sent(), follow_work, &followed);
      }));
    }
    replay.feed(r.kind, (uint64_t)r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
  }
  std::sort(t_motion.us.begin(), t_motion.us.end());
  const double factor = on_kilo_us / t_motion.us.back();
  std::printf("points and follow bench (host): %u pictures of a made walk; self_motion's worst %.0f us here, %.0f on Kilo: x %.1f\n", seq, t_motion.us.back(),
              on_kilo_us, factor);
  t_motion.say("self_motion", streams::SelfMotion::kBudgetUs, factor);
  t_half.say("half", streams::Half::kBudgetUs, factor);
  t_points.say("points", streams::Points::kBudgetUs, factor);
  t_follow.say("follow", streams::Follow::kBudgetUs, factor);
  return 0;
}
