// What the mind judges as it runs, asked again over a recording: the walk's error (planner/errors.h), how he lies
// (intent/estimate.h), where the floor comes into the range (perception/range.h). A recording through the stages
// is replay.h's, the watch on a move watch.cpp's.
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
}  // namespace

extern "C" {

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
