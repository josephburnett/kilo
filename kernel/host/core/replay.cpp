// What the mind judges as it runs, asked again over a recording: the watch on a move (tricks/model.h GuardWatch),
// the walk's error (planner/errors.h), how he lies (intent/estimate.h),
// where the floor comes into the range (perception/range.h). A recording through the stages is replay.h's.
#include <stdio.h>
#include <memory>
#include <vector>
#include "core.h"
#include "engine/gait.h"
#include "perception/range.h"
#include "intent/estimate.h"
#include "planner/errors.h"
#include "tricks/model.h"

using namespace kilo;

namespace {
int16_t a16(float deg) { return (int16_t)planner::round_i(deg * 16); }

std::vector<planner::ErrorSample> samples(const kc_walk_reading* in, int n) {
  std::vector<planner::ErrorSample> s;
  for (int i = 0; i < n; i++)
    s.push_back({in[i].tick, in[i].pitch, in[i].roll, in[i].ref_pitch, in[i].ref_roll, in[i].corr_pitch,
                 in[i].corr_roll});
  return s;
}

int refuse(char* why, const char* said) {
  snprintf(why, 160, "%s", said);
  return 0;
}
}  // namespace

extern "C" {

int kc_watch(const kc_body* b, const kc_watch_frame* frames, int n, const kc_reading* in, int n_in, kc_watched* out,
             char why[160]) {
  if (n < 1 || n > kKcFrames) return refuse(why, "more frames than a move of the mind's holds");
  struct Watched {
    tricks::Keyframe kf[tricks::kMaxFrames];
    int16_t pitch[tricks::kMaxFrames], roll[tricks::kMaxFrames], knot_pitch[tricks::kMaxFrames],
        knot_roll[tricks::kMaxFrames], room[tricks::kMaxFrames][4];
    uint8_t knot_u[tricks::kMaxFrames], support[tricks::kMaxFrames];
    tricks::GuardWatch watch;
  };
  auto w = std::make_unique<Watched>();
  for (int i = 0; i < n; i++) {
    const kc_watch_frame& f = frames[i];
    if (f.dur < 1 || f.dur > 255 || f.hold < 0 || f.hold > 255) return refuse(why, "a frame longer than a move's can be");
    w->kf[i] = {};
    w->kf[i].dur = (uint8_t)f.dur;
    w->kf[i].hold = (uint8_t)f.hold;
    w->kf[i].flags = f.eased ? tricks::kCosine : tricks::kLinear;
    w->pitch[i] = a16(f.pitch);
    w->roll[i] = a16(f.roll);
    w->knot_u[i] = (uint8_t)planner::round_i(f.knot_u * 255);
    w->knot_pitch[i] = a16(f.knot_pitch);
    w->knot_roll[i] = a16(f.knot_roll);
    w->support[i] = (uint8_t)f.support;
    for (int k = 0; k < 4; k++) w->room[i][k] = a16(f.room[k]);
  }
  tricks::Trick t = {};
  t.name = "recorded";
  t.legacy = "";
  t.n_frames = (uint8_t)n;
  t.loop_start = t.loop_end = (uint8_t)(n - 1);
  t.repeats = 1;
  t.frames = w->kf;
  const tricks::Knots knots = {w->knot_u, w->knot_pitch, w->knot_roll};
  const tricks::Rooms rooms = {w->support, w->room};
  tricks::GuardWatch& g = w->watch;
  g.reset(*b, t, 64, w->pitch, w->roll, nullptr, &knots, &rooms);
  for (int i = 0; i < n_in; i++) {
    g.feed((uint64_t)(in[i].at > 0 ? in[i].at : 0) * KILO_TICK_MS * 1000u, (int16_t)in[i].pitch_a16,
           (int16_t)in[i].roll_a16);
    g.go_on();
    const tricks::GuardWatch::Sample& s = g.sample();
    out[i] = {in[i].tick, (int32_t)s.watch_ms, s.frame,    s.flags,    s.over,   s.nose_model,
              s.roll_model, s.ahead[0],        s.ahead[1], s.room[0], s.room[1]};
  }
  return 1;
}

void kc_acts(const kc_body* b, kc_acts_in* out) {
  *out = {(float)tricks::servo_us(*b) / 1e6f, (float)tricks::board_acts_us(*b) / 1e6f,
          (float)tricks::stop_acts_us(*b) / 1e6f};
}

int kc_walk_error(const kc_walk_reading* in, int n, kc_walk_error_says* out) {
  const std::vector<planner::ErrorSample> s = samples(in, n);
  planner::ErrorEstimate e = {};
  if (!planner::estimate({s.data(), n, 0, n}, &e)) return 0;
  *out = {(int32_t)e.samples, e.has_lag,   e.offset_pitch_deg, e.offset_roll_deg, e.lag_ms,
          e.lag_quality,      e.spike_deg, e.corr_pitch_deg,   e.corr_roll_deg};
  return 1;
}

int kc_walk_lag(const kc_walk_reading* in, int n, int max_ticks, int* ticks, float* quality) {
  const std::vector<planner::ErrorSample> s = samples(in, n);
  return planner::best_lag({s.data(), n, 0, n}, 0, max_ticks, ticks, quality);
}

const char* kc_lies(const kc_body* b, float pitch, float roll) {
  using intent::Cmd;
  const intent::Estimator est(*b, ModelNumbers());
  intent::State s;
  if (est.attitude_class(a16(pitch), a16(roll), &s)) return intent::state_name(s);
  constexpr Cmd kAsked[] = {Cmd::Stand, Cmd::Sit, Cmd::Rest};
  for (Cmd c : kAsked) {
    s = est.classify(a16(pitch), a16(roll), c, intent::State::Unknown).state;
    if (s != intent::State::Unknown) return intent::state_name(s);
  }
  return intent::state_name(intent::State::Unknown);
}

float kc_roll_to_go(float roll, int left) { return (float)tricks::roll_to_go_a16(a16(roll), left != 0) / 16; }

float kc_trot_tip(const kc_body* b, int swing_ticks, float speed_mm_s, float land_mm) {
  return engine::pendulum_tip_deg(*b, engine::trot_pendulum(*b, engine::kGaitTable[kc_find_gait("trot")]), swing_ticks,
                                  speed_mm_s, land_mm);
}

float kc_eased(float u) { return tricks::eased(u); }

int kc_phase_ticks(int n, int speed_q6) { return (int)tricks::phase_ticks((uint32_t)n, (uint8_t)speed_q6); }

float kc_floor_mm(float tilt_down_deg) { return (float)perception::Range(ModelNumbers()).floor_from(tilt_down_deg); }
}  // extern "C"
