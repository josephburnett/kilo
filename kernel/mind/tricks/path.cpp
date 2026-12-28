#include "tricks/path.h"

namespace kilo {
namespace tricks {

namespace {

using watch::kPitch;
using watch::kRoll;

uint32_t us(uint32_t ticks) { return ticks * KILO_TICK_MS * 1000u; }

// One frame more on a path: its way `dur` ticks and its stay `hold` from tick *acc on. A path that is full is cut
// there.
void lay(watch::Segment s, uint32_t dur, uint32_t hold, uint32_t* acc, watch::Path* out) {
  if (out->n >= watch::kMaxSegments) {
    out->cut = true;
    return;
  }
  s.from_us = us(*acc);
  s.to_us = us(*acc += dur);
  s.end_us = us(*acc += hold);
  out->seg[out->n++] = s;
}

// The frames of a trick laid one after another from tick `acc` on.
struct Layer {
  const Trick& t;
  uint8_t speed;
  const engine::Prediction& p;
  uint32_t acc;
  int before;  // the frame before (-1: from where he started, -2: a frame the prediction has no way from)
  watch::Path* out;
  uint8_t on = 0;  // its frames are numbered from here

  void begin(uint8_t move) {
    *out = watch::Path();
    out->move = move;
    out->predicted[kPitch] = out->predicted[kRoll] = p.n == t.n_frames;
    out->own_band = p.band;
    out->rooms = p.n == t.n_frames && p.band == 0;
    // the rear-up is not held: it stands there on its hind feet
    out->may_hold = out->rooms && t.checks != Checks::Own && move == KILO_WATCH_MOVE_PLAY;
  }

  void add(uint8_t f) {
    watch::Segment s;
    static_cast<state::Moment&>(s) = p.at[f];
    s.frame = (uint8_t)(on + f);
    s.eased = (t.frames[f].flags & kEasingMask) == kCosine;
    s.down = t.land_to != nullptr && t.land_to[f] == f;
    if (before == (int)f - 1) {  // the bend is on the way from the frame before
      s.knot_u[kPitch] = s.knot_u[kRoll] = p.knot_u[f];
      s.knot[kPitch] = p.knot_pitch[f];
      s.knot[kRoll] = p.knot_roll[f];
    }
    s.wide = p.wide[f];
    lay(s, phase_ticks(t.frames[f].dur, speed), phase_ticks(t.frames[f].hold, speed), &acc, out);
    before = f;
  }
};

}  // namespace

void play_path(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, watch::Path* out) {
  Layer l = {t, speed_q6, p, 0, -1, out};
  l.begin(KILO_WATCH_MOVE_PLAY);
  if (!out->predicted[kPitch]) return;  // nothing to compare with
  uint32_t plays = t.repeats == kRepeatForever ? watch::kMaxSegments + 1u : (t.repeats > 1 ? t.repeats : 1u);
  for (uint8_t f = 0; f <= t.loop_end && f < t.n_frames; f++) l.add(f);
  for (uint32_t k = 1; k < plays && !out->cut; k++)
    for (uint8_t f = t.loop_start; f <= t.loop_end; f++) l.add(f);
  for (uint32_t f = t.loop_end + 1u; f < t.n_frames; f++) l.add((uint8_t)f);
  auto first = [&](uint8_t f) {
    for (uint8_t i = 0; i < out->n; i++)
      if (out->seg[i].frame == f) return out->seg[i].from_us;
    return out->seg[out->n - 1].end_us;
  };
  out->watch_from_us = first(t.watch_from < t.n_frames ? t.watch_from : (uint8_t)(t.n_frames - 1));
  if (t.watch_until != 0 && t.watch_until < t.n_frames) out->watch_until_us = first(t.watch_until);
}

void play_on(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, watch::Path* out) {
  if (out->n == 0) return;
  const watch::Segment& last = out->seg[out->n - 1];
  Layer l = {t, speed_q6, p, last.end_us / us(1), -1, out, (uint8_t)(last.frame + 1)};
  for (uint8_t f = 0; f < t.n_frames; f++) l.add(f);
}

void landing_path(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, uint8_t first, uint32_t at_us,
                  watch::Path* out) {
  Layer l = {t, speed_q6, p, at_us / us(1), -2, out};
  l.begin(KILO_WATCH_MOVE_LANDING);
  if (!out->predicted[kPitch]) return;
  for (uint32_t f = first; f < t.n_frames; f++) l.add((uint8_t)f);
}

void way_back_path(const state::Moment& to, uint32_t ticks, uint8_t frame, uint32_t at_us, watch::Path* out) {
  *out = watch::Path();
  out->move = KILO_WATCH_MOVE_WAY_BACK;
  out->predicted[kRoll] = out->predicted[kPitch] = true;
  out->n = 1;
  watch::Segment& s = out->seg[0];
  s = watch::Segment();
  static_cast<state::Moment&>(s) = to;
  s.frame = frame;
  s.eased = true;
  s.from_us = at_us;
  s.to_us = s.end_us = at_us + us(ticks);
}

}  // namespace tricks
}  // namespace kilo
