// The watch (kernel/mind/watch/stages.h) run again over a recorded move: the three stages the mind runs, on a path
// laid as the mind lays one (tricks/path.h), of the keys as they went out and the readings as they came.
#include <memory>
#include "core.h"
#include "state/kilo.h"
#include "tricks/path.h"

using namespace kilo;

namespace {
int16_t a16(float deg) { return (int16_t)planner::round_i(deg * 16); }

struct Watched {
  state::Body body{power::MoveTable{nullptr, 0, 0}};
  watch::Path path;
  watch::Expected e;
  watch::Residual r;
  watch::Judged j;
};
}  // namespace

extern "C" {

void kc_watch(const kc_body* b, const kc_watch_frame* frames, int n, int move, const kc_reading* in, int n_in,
              kc_watched* out) {
  auto w = std::make_unique<Watched>();
  static_cast<planner::BodyModel&>(w->body) = *b;
  watch::Path& p = w->path;
  p.move = (uint8_t)move;
  p.predicted[watch::kRoll] = p.predicted[watch::kPitch] = p.rooms = true;
  // (may_hold stays off: the keys are the recording's, its holds are in their times)
  uint32_t acc = 0;
  for (int i = 0; i < n; i++) {
    const kc_watch_frame& f = frames[i];
    watch::Segment s;
    s.frame = (uint8_t)i;
    s.eased = f.eased != 0;
    s.down = f.down != 0;
    s.support = (uint8_t)f.support;
    s.at[watch::kRoll] = a16(f.roll);
    s.at[watch::kPitch] = a16(f.pitch);
    s.knot_u[watch::kRoll] = s.knot_u[watch::kPitch] = (uint8_t)planner::round_i(f.knot_u * 255);
    s.knot[watch::kRoll] = a16(f.knot_roll);
    s.knot[watch::kPitch] = a16(f.knot_pitch);
    for (int k = 0; k < 4; k++) s.room[k / 2][k % 2] = a16(f.room[k]);
    tricks::lay(w->body, s, a16(f.wide), (uint32_t)f.dur, (uint32_t)f.hold, &acc, &p);
  }
  for (int i = 0; i < n_in; i++) {
    watch::At at;
    at.tick = (uint16_t)in[i].tick;
    at.us = at.play_us = (uint32_t)(in[i].at > 0 ? in[i].at : 0) * KILO_TICK_MS * 1000u;
    state::Reading reading;
    reading.count = (uint32_t)i + 1;
    reading.t.roll = (int16_t)in[i].roll_a16;
    reading.t.pitch = (int16_t)in[i].pitch_a16;
    reading.t.rate_roll = (int16_t)in[i].rate_roll_a16;
    reading.t.rate_pitch = (int16_t)in[i].rate_pitch_a16;
    reading.t.rate_yaw = (int16_t)in[i].rate_yaw_a16;
    const watch::Expected e0 = w->e;
    const watch::Residual r0 = w->r;
    const watch::Judged j0 = w->j;
    watch::expect(w->body, p, at, reading, e0, &w->e);
    watch::residual(w->body, at, reading, w->e, r0, &w->r);
    watch::judge(w->body, p, at, reading, w->e, w->r, j0, &w->j);
    const watch::Judged& j = w->j;
    kc_watched& o = out[i];
    o = {};
    o.tick = in[i].tick;
    o.at_ms = (int32_t)(at.us / 1000u);
    o.frame = w->e.any ? p.seg[w->e.seg].frame : -1;
    o.action = j.action;
    o.rule = j.rule;
    o.axis = j.axis;
    o.flags = j.flags;
    o.over = j.over;
    for (int a = 0; a < 2; a++) {
      o.expected[a] = (float)w->e.at[a] / 16;
      o.off[a] = (float)w->r.off[a] / 16;
      o.rate[a] = (float)w->r.rate[a] / 16;
      o.growing_ms[a] = (int32_t)(w->r.growing_us[a] / 1000u);
      o.lead_ms[a] = (int32_t)(j.lead_us[a] / 1000u);
      o.ahead[a] = (float)j.ahead[a] / 16;
      o.room[a] = (float)j.room[a] / 16;
    }
  }
}

float kc_servo_s(const kc_body* b) { return (float)watch::servo_us(*b) / 1e6f; }

}  // extern "C"
