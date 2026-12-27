// The watch (kernel/mind/watch/stages.h) run again over a recorded move: the same path builder (tricks/path.h) and
// the same three stages the mind runs, on the keys as they went out and the readings as they came.
#include <stdio.h>
#include <memory>
#include "core.h"
#include "state/kilo.h"
#include "tricks/path.h"

using namespace kilo;

namespace {
int16_t a16(float deg) { return (int16_t)planner::round_i(deg * 16); }

int refuse(char* why, const char* said) {
  snprintf(why, 160, "%s", said);
  return 0;
}
}  // namespace

extern "C" {

int kc_watch(const kc_body* b, const kc_watch_frame* frames, int n, int move, const kc_reading* in, int n_in,
             kc_watched* out, char why[160]) {
  if (n < 1 || n > kKcFrames) return refuse(why, "more frames than a move of the mind's holds");
  struct Watched {
    state::Body body{power::MoveTable{nullptr, 0, 0}};
    tricks::Keyframe kf[tricks::kMaxFrames] = {};
    uint8_t land[tricks::kMaxFrames] = {};
    engine::Prediction pred;
    watch::Path path;
  };
  auto w = std::make_unique<Watched>();
  static_cast<planner::BodyModel&>(w->body) = *b;
  w->pred.n = (uint8_t)n;
  for (int i = 0; i < n; i++) {
    const kc_watch_frame& f = frames[i];
    if (f.dur < 1 || f.dur > 255 || f.hold < 0 || f.hold > 255) return refuse(why, "a frame longer than a move's can be");
    w->kf[i].dur = (uint8_t)f.dur;
    w->kf[i].hold = (uint8_t)f.hold;
    w->kf[i].flags = f.eased ? tricks::kCosine : tricks::kLinear;
    w->land[i] = f.down ? (uint8_t)i : (uint8_t)0xFF;
    w->pred.pitch[i] = a16(f.pitch);
    w->pred.roll[i] = a16(f.roll);
    w->pred.wide[i] = a16(f.wide);
    w->pred.knot_u[i] = (uint8_t)planner::round_i(f.knot_u * 255);
    w->pred.knot_pitch[i] = a16(f.knot_pitch);
    w->pred.knot_roll[i] = a16(f.knot_roll);
    w->pred.support[i] = (uint8_t)f.support;
    for (int k = 0; k < 4; k++) w->pred.room[i][k] = a16(f.room[k]);
  }
  tricks::Trick t = {};
  t.name = "recorded";
  t.legacy = "";
  t.n_frames = (uint8_t)n;
  t.loop_start = t.loop_end = (uint8_t)(n - 1);
  t.repeats = 1;
  t.frames = w->kf;
  t.land_to = w->land;
  tricks::play_path(w->body, t, tricks::kSpeedUnity, false, &w->pred, &w->path);
  w->path.move = (uint8_t)move;
  w->path.may_hold = false;  // the keys are the recording's: its holds are in their times
  watch::Expected e;
  watch::Residual r;
  watch::Judged j;
  for (int i = 0; i < n_in; i++) {
    watch::At at;
    at.tick = (uint16_t)in[i].tick;
    at.us = at.play_us = (uint32_t)(in[i].at > 0 ? in[i].at : 0) * KILO_TICK_MS * 1000u;
    const int16_t roll = (int16_t)in[i].roll_a16, pitch = (int16_t)in[i].pitch_a16;
    const watch::Expected e0 = e;
    const watch::Residual r0 = r;
    const watch::Judged j0 = j;
    watch::expect(w->body, w->path, at, roll, pitch, e0, &e);
    watch::residual(w->body, at, roll, pitch, e, r0, &r);
    watch::judge(w->body, w->path, at, roll, pitch, e, r, j0, &j);
    kc_watched& o = out[i];
    o = {};
    o.tick = in[i].tick;
    o.at_ms = (int32_t)(at.us / 1000u);
    o.frame = w->path.seg[e.seg].frame;
    o.action = j.action;
    o.rule = j.rule;
    o.flags = j.flags;
    o.over = j.over;
    for (int a = 0; a < 2; a++) {
      o.expected[a] = (float)e.at[a] / 16;
      o.off[a] = (float)r.off[a] / 16;
      o.rate[a] = (float)r.rate[a] / 16;
      o.growing_ms[a] = (int32_t)(r.growing_us[a] / 1000u);
      o.ahead[a] = (float)j.ahead[a] / 16;
      o.room[a] = (float)j.room[a] / 16;
    }
  }
  return 1;
}

}  // extern "C"
