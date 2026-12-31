// The loop that sets the camera (vision/light.h, [loops.light]) against a sensor and a room made of numbers: a room of
// known light, a sensor that is as late as it is told to be and as noisy as the model has his, and a gyro that says how
// he turns. The stage is called as the worker calls it, a picture at a time, and what it asks is written to the made
// sensor's registers. Held to: long exposures when still and short ones when turning, the brightness through a change of
// light, no picture of a walk smeared past the bound, a wrong lag that makes it slow and not wild, the lag it measures
// itself, a sensor that does not answer its settings, and what it says of how fast he may turn.
#include <cmath>
#include <functional>
#include <vector>

#include "camera/sensor.h"
#include "made_pictures.h"
#include "state/view.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "vision/follow.h"
#include "vision/light.h"
#include "vision/points.h"

using namespace kilo;
using vision::kWorkingH;
using vision::kWorkingW;

namespace {

constexpr double kLit = 3e-3, kDim = 3.5e-5;  // grey levels a us of exposure at gain 1: a lit room; his dim one (b58: 8 levels at 14.76 ms, gain 15.5)

struct Shot {
  uint32_t seq;
  double t_s, exposed_us, gain;
  uint32_t frame_lines;
  vision::Light l;      // as the stage left it
  vision::Points p;
  double smeared_px;    // by the truth: how far his turn took the picture while the sensor gathered light
};

struct Eye {
  state::Body body{MindRig::kFreshPack, ModelNumbers()};
  // the room and him
  std::function<double(double t_s)> light = [](double) { return kLit; };
  std::function<double(double t_s)> yaw_dps = [](double) { return 0.0; };
  // the sensor
  uint32_t delay = 2;
  bool shows = true;  // its pictures go by its registers
  camera::Exposure registers;
  std::vector<camera::Exposure> pipe;
  // the mind's side
  vision::Light l;
  std::vector<vision::Working> pic = std::vector<vision::Working>(2);
  vision::PointsWork work;
  vision::Followed none;
  cross::Samples samples;
  state::Sent sent;
  uint32_t seq = 0, sample = 0;
  double t_us = 2e6;
  std::vector<Shot> shots;
  std::vector<float> room = std::vector<float>(kWorkingW * kWorkingH);
  uint32_t dice = 12345;

  Eye() {
    const auto& c = body.numbers.model.camera;
    registers.lines_q4 = 502 * 16, registers.gain_q4 = 248, registers.frame_lines = (uint16_t)c.frame_lines, registers.line_ns = vision::line_ns(body);
    for (int y = 0; y < kWorkingH; y++)  // a room: how much of the light each place throws back, about 1: patches, and finer ones on them
      for (int x = 0; x < kWorkingW; x++)
        room[y * kWorkingW + x] = (float)(0.45 + 0.8 * made::lattice(x / 16, y / 16, 7) + 0.3 * made::lattice(x / 5, y / 5, 8));
  }
  double line_us() const { return body.numbers.model.camera.line_us; }
  double bell() {  // twelve even numbers less six
    double g = -6;
    for (int k = 0; k < 12; k++) dice = dice * 1664525u + 1013904223u, g += (dice >> 8) / 16777216.0;
    return g;
  }
  void hear(double until_us) {
    for (; sample * (double)kTickUs / 2 <= until_us; sample++) {  // (two a tick, as the board's)
      cross::Sample s;
      s.tick = sample, s.at_us = (int64_t)(sample * (uint64_t)kTickUs / 2);
      s.rate[2] = yaw_dps(s.at_us / 1e6);
      samples.add(s);
    }
  }
  const Shot& picture() {
    while (pipe.size() < delay) pipe.push_back(registers);
    const camera::Exposure e = pipe.front();
    pipe.erase(pipe.begin());
    pipe.push_back(registers);
    seq++;
    t_us += e.frame_lines * line_us();
    hear(t_us + 25000);
    const double us = e.lines_q4 / 16.0 * line_us(), gain = e.gain_q4 / 16.0, black = body.numbers.model.camera.black_level;
    const double lit = shows ? light(t_us / 1e6) * us * gain : 40;
    vision::Working& w = pic[seq % 2];
    w.seq = seq, w.t_us = (uint64_t)t_us, w.width = kWorkingW, w.height = kWorkingH;
    for (int i = 0; i < kWorkingW * kWorkingH; i++) {
      const double level = black + room[i] * lit, v = level + vision::noise_at(body, gain, level < 255 ? level : 255) * bell();
      w.px[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : lround(v));
    }
    Shot s;
    s.seq = seq, s.t_s = t_us / 1e6, s.exposed_us = us, s.gain = gain, s.frame_lines = e.frame_lines;
    vision::light(body, w, seq > 1 ? pic[(seq + 1) % 2] : vision::Working(), samples, sent, registers, &l);
    vision::points(body, w, none, samples, sent, l, work, &s.p);
    s.l = l;
    // the truth of the smear: his fastest turn while the light was gathered
    double fastest = 0;
    for (double t = t_us - us; t <= t_us; t += 2000) fastest = std::max(fastest, fabs(yaw_dps(t / 1e6)));
    s.smeared_px = fastest * us / 1e6 * state::px_per_deg(body, kWorkingW);
    if (l.ask.lines_q4 != 0 && !camera::sensor::same(l.ask, registers)) {  // the worker's write, taken
      const camera::Setting t = camera::sensor::taken(l.ask);
      registers.lines_q4 = t.lines_q4, registers.gain_q4 = t.gain_q4, registers.frame_lines = t.frame_lines;
      registers.by_hand = camera::sensor::kExposureByHand | camera::sensor::kGainByHand;
    }
    shots.push_back(s);
    return shots.back();
  }
  void run(double seconds) {
    for (const double until = t_us + seconds * 1e6; t_us < until;) picture();
  }
  int asked(double from_s, double to_s) const {
    int n = 0;
    for (const Shot& s : shots) n += s.t_s >= from_s && s.t_s < to_s && s.l.asked;
    return n;
  }
  double blur_px() const { return body.numbers.model.follow.blur_px; }
  uint32_t frame0() const { return (uint32_t)body.numbers.model.camera.frame_lines; }
};

bool near_target(const Eye& e, const Shot& s) {
  const auto& set = e.body.numbers.loops.light;
  return fabs(s.l.level - set.level_target) <= set.level_target * (set.dead_pct + 3) / 100.0;
}

// A lit room, still: the target's brightness from a long exposure at no gain, the frame's own length, and then nothing more asked.
void test_lit_and_still() {
  Eye e;
  e.run(4);
  const Shot& s = e.shots.back();
  CHECKF(near_target(e, s) && s.gain == 1 && s.frame_lines == e.frame0() && s.exposed_us > 20000, "level %d, %.1f ms, gain %.2f, %u lines", s.l.level,
         s.exposed_us / 1000, s.gain, s.frame_lines);
  CHECKF(e.asked(4, 6.1) == 0 && e.asked(2, 3) <= 3, "%d asked late, %d early", e.asked(4, 6.1), e.asked(2, 3));
  CHECK((s.l.flags & KILO_LIGHT_FLAGS_STILL) && (s.l.flags & KILO_LIGHT_FLAGS_BY_HAND) && !(s.l.flags & KILO_LIGHT_FLAGS_WAITS));
  CHECK(s.p.say == vision::TracksSay::OK && s.p.n > 20);
}

// His dim room, still: all the gain, the frame's whole length for the exposure, and a frame twice as long: more than three
// times the light the sensor's automatics gave him there (14.76 ms).
void test_dim_and_still() {
  Eye e;
  e.light = [](double) { return kDim; };
  const int first = e.picture().l.level;
  e.run(6);
  const Shot& s = e.shots.back();
  const auto& set = e.body.numbers.loops.light;
  CHECKF(s.frame_lines == 2 * e.frame0() && s.gain == e.body.numbers.model.camera.gain_most && s.exposed_us > 2 * 61000, "%.1f ms, gain %.2f, %u lines",
         s.exposed_us / 1000, s.gain, s.frame_lines);
  CHECKF(first <= 12 && s.l.level >= 3 * first && s.l.level >= set.level_turn, "level %d, then %d", first, s.l.level);
  CHECK((s.l.flags & KILO_LIGHT_FLAGS_MOST) && e.asked(6, 8.1) == 0);
  CHECKF(s.p.say == vision::TracksSay::OK && s.p.n > 20, "say %d, %d points", (int)s.p.say, s.p.n);
  // ... and darker still: four times as long, a quarter of the pictures
  Eye d;
  d.light = [](double) { return kDim / 3; };
  d.run(8);
  CHECKF(d.shots.back().frame_lines == (uint32_t)set.slow_most * d.frame0(), "%u lines", d.shots.back().frame_lines);
}

// The light goes to a fifth and comes back: the brightness is at the target again within a second and a half each time, in a
// few steps, and a room suddenly far too bright is not left clipped.
void test_holds_through_a_change() {
  Eye e;
  e.light = [](double t) { return t < 6 ? kLit : t < 10 ? kLit / 5 : t < 14 ? kLit : 12 * kLit; };
  e.run(16);
  for (const Shot& s : e.shots) {
    const bool settled = (s.t_s > 4 && s.t_s < 6) || (s.t_s > 7.5 && s.t_s < 10) || (s.t_s > 11.5 && s.t_s < 14) || s.t_s > 16;
    if (settled) CHECKF(near_target(e, s) && s.l.clipped == 0, "at %.2f s: level %d, %d %% clipped", s.t_s, s.l.level, s.l.clipped);
  }
  CHECKF(e.asked(6, 7.5) <= 4 && e.asked(10, 11.5) <= 4 && e.asked(14, 16) <= 6, "%d, %d, %d settings asked", e.asked(6, 7.5), e.asked(10, 11.5),
         e.asked(14, 16));
  CHECK(e.asked(8, 10) == 0 && e.asked(12, 14) == 0);
}

// He turns his head or himself at 30 deg/s for three seconds: from half a second in, no picture is smeared past the bound
// follow takes ([model.follow] blur_px), the gain makes up the light, and the long exposure is back a second after he stops.
void test_short_when_turning() {
  for (double room : {kLit, kDim}) {
    Eye e;
    e.light = [room](double) { return room; };
    e.yaw_dps = [](double t) { return t > 6 && t < 9 ? 30.0 : 0.0; };
    e.run(10);
    double before = 0, during = 0;
    for (const Shot& s : e.shots) {
      if (s.t_s < 6) before = s.exposed_us;
      if (s.t_s > 6.5 && s.t_s < 9) {
        during = s.exposed_us;
        CHECKF(s.smeared_px <= e.blur_px() && s.p.blur != 0xFFFF && s.p.blur <= e.blur_px() * 16 && s.frame_lines == e.frame0(), "at %.2f s: %.1f px by the truth, %.1f by points, %.1f ms",
               s.t_s, s.smeared_px, s.p.blur / 16.0, s.exposed_us / 1000);
        // (with light to spare: bright as before, and sharp enough for new corners)
        if (room == kLit && s.t_s > 7.5)
          CHECKF(near_target(e, s) && s.smeared_px <= e.body.numbers.model.points.blur_px && s.p.say == vision::TracksSay::OK, "at %.2f s: level %d, %.1f px, say %d",
                 s.t_s, s.l.level, s.smeared_px, (int)s.p.say);
      }
      // (a picture smeared further is never one points are taken from)
      if (s.p.say == vision::TracksSay::OK) CHECKF(s.p.blur <= e.body.numbers.model.points.blur_px * 16, "at %.2f s: %.1f px", s.t_s, s.p.blur / 16.0);
    }
    CHECKF(during < before && during >= 10000, "%.1f ms before, %.1f while he turns", before / 1000, during / 1000);
    CHECKF(e.shots.back().exposed_us >= before * 0.95, "%.1f ms after", e.shots.back().exposed_us / 1000);
  }
}

// A walk: he rocks to and fro at up to 50 deg/s. The exposure goes by the fastest of it, so no picture from half a second in
// is smeared past the bound, and it does not go up and down with every step.
void test_a_walk() {
  Eye e;
  e.light = [](double) { return kDim; };
  e.yaw_dps = [](double t) { return t > 6 && t < 11 ? 50 * sin(2 * made::kPi * 2.5 * t) : 0.0; };
  e.run(12);
  for (const Shot& s : e.shots)
    if (s.t_s > 6.6 && s.t_s < 11) CHECKF(s.smeared_px <= e.blur_px() && s.frame_lines == e.frame0(), "at %.2f s: %.1f px, %.1f ms", s.t_s, s.smeared_px, s.exposed_us / 1000);
  CHECKF(e.asked(7, 11) <= 2, "%d settings asked while he walks", e.asked(7, 11));
}

// Still in the dim room with the frame twice as long, and he begins to move: between two pictures the frame's own length is
// asked for again, the exposure within it.
void test_moves_between_pictures() {
  Eye e;
  e.light = [](double) { return kDim; };
  e.run(6);
  CHECK(e.registers.frame_lines == 2 * e.frame0());
  CHECK(!vision::light_moves(e.body, e.samples, e.sent, e.registers, (uint64_t)e.t_us + 30000, &e.l));  // nothing moves
  e.yaw_dps = [](double) { return 20.0; };
  e.hear(e.t_us + 70000);
  CHECK(vision::light_moves(e.body, e.samples, e.sent, e.registers, (uint64_t)e.t_us + 70000, &e.l));
  CHECKF(e.l.ask.frame_lines == e.frame0() && e.l.ask.lines_q4 / 16 <= e.frame0() - camera::sensor::kFrameSpare && e.l.why == KILO_LIGHT_WHY_MOVES && e.l.asked,
         "%u lines a frame, %u exposed", e.l.ask.frame_lines, e.l.ask.lines_q4 / 16);
  CHECK(!vision::light_moves(e.body, e.samples, e.sent, e.registers, (uint64_t)e.t_us + 70000, &e.l));  // once
}

// The sensor's lag, as the loop finds it: whatever it really is (1 to 4 frames), each large step of the light shows after
// that many pictures (LIGHT_RESIDUAL lag), the brightness comes back, and a model that has the lag wrong makes the loop no wilder.
void test_lag_found() {
  for (uint32_t delay : {1u, 2u, 3u, 4u}) {
    Eye e;
    e.delay = delay;
    e.light = [](double t) { return t < 5 ? kLit : t < 9 ? kLit / 4 : kLit; };
    e.run(13);
    std::vector<int> lags;
    for (const Shot& s : e.shots)
      if (s.l.lag != 0xFF) lags.push_back(s.l.lag);
    size_t right = 0;
    for (int lag : lags) right += lag == (int)delay;
    CHECKF(lags.size() >= 2 && right + 1 >= lags.size(), "delay %u: %zu steps seen, %zu after that many pictures", delay, lags.size(), right);
    CHECKF(near_target(e, e.shots.back()) && e.asked(5, 9) <= 5 && e.asked(9, 13) <= 5 && e.shots.back().l.deaf == 0, "delay %u: level %d, %d and %d asked", delay,
           e.shots.back().l.level, e.asked(5, 9), e.asked(9, 13));
  }
  // the prediction itself, the lag right and the light steady: within two grey levels at every change of the setting
  Eye e;
  e.light = [](double) { return kLit / 12; };
  e.run(4);
  int worst = 0, steps = 0;
  for (const Shot& s : e.shots)
    if (s.l.expected) worst = std::max(worst, abs(s.l.off_q4 / 16)), steps += s.l.lag != 0xFF;
  CHECKF(worst <= 2 && steps >= 1, "worst %d off, %d steps", worst, steps);
}

// A sensor that takes the settings and whose pictures do not change with them: each step counts as not answered, and after
// [loops.light] deaf_changes of them the stage says so (the worker then gives the sensor back to its automatics).
void test_deaf() {
  Eye e;
  e.shows = false;
  e.run(8);
  CHECKF(e.l.deaf >= e.body.numbers.loops.light.deaf_changes, "%d unanswered", e.l.deaf);
  Eye ok;
  ok.light = [](double t) { return t < 5 ? kLit : kLit / 4; };
  ok.run(8);
  CHECK(ok.l.deaf == 0);
}

// The noise: measured between two still pictures as the made sensor has it (the model's), and not said while he turns.
void test_noise() {
  Eye e;
  e.light = [](double) { return kDim; };
  e.yaw_dps = [](double t) { return t > 9.5 ? 20.0 : 0.0; };
  e.run(7);
  const Shot& s = e.shots.back();
  CHECKF(s.l.noise_q4 != 0xFFFF && fabs(s.l.noise_q4 - s.l.noise_model_q4) <= 0.2 * s.l.noise_model_q4, "measured %.2f, the model %.2f", s.l.noise_q4 / 16.0,
         s.l.noise_model_q4 / 16.0);
  e.run(1);
  CHECK(e.shots.back().l.noise_q4 == 0xFFFF);
}

// What the eye says it can do: in the light a look may turn as fast as it did when the sensor's automatics had 14.76 ms; in
// the dim room it must go slower, by how much more light a picture needs.
void test_may_turn() {
  Eye lit, dim;
  dim.light = [](double) { return kDim; };
  lit.run(4), dim.run(6);
  const auto& set = lit.body.numbers.loops.light;
  CHECKF(lit.l.needs_us == (uint32_t)(set.turn_least_ms * 1000) && fabs(lit.l.may_dps - vision::follow_dps(lit.body, set.turn_least_ms * 1000)) <= 1, "%u us, %u deg/s",
         lit.l.needs_us, lit.l.may_dps);
  // (his dim room: 8 grey levels at 14.76 ms, so 28 need 3.5 times that)
  CHECKF(dim.l.needs_us > 45000 && dim.l.needs_us < 58000 && dim.l.may_dps >= 15 && dim.l.may_dps <= 20 && dim.l.may_dps < lit.l.may_dps / 3, "%u us, %u deg/s",
         dim.l.needs_us, dim.l.may_dps);
}

// A picture of nothing: black, or all noise. The loop steps up; points takes none from it.
void test_black() {
  Eye e;
  e.light = [](double) { return 0.0; };
  e.run(5);
  const Shot& s = e.shots.back();
  CHECKF(s.p.say == vision::TracksSay::DARK && s.p.n == 0 && s.gain == e.body.numbers.model.camera.gain_most && s.frame_lines > e.frame0(), "say %d, %d points, gain %.1f",
         (int)s.p.say, s.p.n, s.gain);
}

}  // namespace

int main() {
  return run_cases("light", {CASE(test_lit_and_still), CASE(test_dim_and_still), CASE(test_holds_through_a_change), CASE(test_short_when_turning), CASE(test_a_walk),
                             CASE(test_moves_between_pictures), CASE(test_lag_found), CASE(test_deaf), CASE(test_noise), CASE(test_may_turn), CASE(test_black)});
}
