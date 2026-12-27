#include "watch/records.h"
#include "planner/fmath.h"

namespace kilo {
namespace watch {

namespace {
uint8_t bits(bool a, uint8_t x, bool b, uint8_t y) { return (uint8_t)((a ? x : 0) | (b ? y : 0)); }
}  // namespace

kilo_rec_path_t path_record(const Path& p, bool fresh) {
  kilo_rec_path_t r = {};
  r.move = p.move;
  r.n = p.n;
  r.flags = (uint8_t)(bits(p.predicted[kRoll], KILO_PATH_FLAGS_ROLL, p.predicted[kPitch], KILO_PATH_FLAGS_PITCH) |
                      bits(p.rooms, KILO_PATH_FLAGS_ROOMS, p.may_hold, KILO_PATH_FLAGS_MAY_HOLD) |
                      bits(p.cut, KILO_PATH_FLAGS_CUT, fresh, KILO_PATH_FLAGS_FRESH));
  r.own_band = p.own_band;
  r.watch_from_ms = p.watch_from_us / 1000u;
  r.watch_until_ms = p.watch_until_us / 1000u;
  return r;
}

kilo_rec_way_t way_record(const Path& p, uint8_t i) {
  const Segment& s = p.seg[i];
  kilo_rec_way_t r = {};
  r.i = i;
  r.frame = s.frame;
  r.flags = bits(s.eased, KILO_WAY_FLAGS_EASED, s.down, KILO_WAY_FLAGS_DOWN);
  r.support = s.support;
  r.from_ms = s.from_us / 1000u;
  r.way_ms = (uint16_t)((s.to_us - s.from_us) / 1000u);
  r.stay_ms = (uint16_t)((s.end_us - s.to_us) / 1000u);
  r.roll = s.at[kRoll];
  r.pitch = s.at[kPitch];
  r.knot_u_roll = s.knot_u[kRoll];
  r.knot_u_pitch = s.knot_u[kPitch];
  r.knot_roll = s.knot[kRoll];
  r.knot_pitch = s.knot[kPitch];
  for (int k = 0; k < 4; k++) r.room[k] = s.room[k / 2][k % 2];
  r.wide = s.wide;
  return r;
}

void begin_path(const kilo_rec_path_t& r, Path* out) {
  *out = Path();
  out->move = r.move;
  out->predicted[kRoll] = (r.flags & KILO_PATH_FLAGS_ROLL) != 0;
  out->predicted[kPitch] = (r.flags & KILO_PATH_FLAGS_PITCH) != 0;
  out->rooms = (r.flags & KILO_PATH_FLAGS_ROOMS) != 0;
  out->may_hold = (r.flags & KILO_PATH_FLAGS_MAY_HOLD) != 0;
  out->cut = (r.flags & KILO_PATH_FLAGS_CUT) != 0;
  out->own_band = r.own_band;
  out->watch_from_us = r.watch_from_ms * 1000u;
  out->watch_until_us = r.watch_until_ms * 1000u;
}

bool add_way(const kilo_rec_way_t& r, Path* out) {
  if (out->move == KILO_WATCH_MOVE_NONE || r.i != out->n || out->n >= kMaxSegments) return false;
  Segment& s = out->seg[out->n++];
  s = Segment();
  s.frame = r.frame;
  s.eased = (r.flags & KILO_WAY_FLAGS_EASED) != 0;
  s.down = (r.flags & KILO_WAY_FLAGS_DOWN) != 0;
  s.support = r.support;
  s.from_us = r.from_ms * 1000u;
  s.to_us = s.from_us + r.way_ms * 1000u;
  s.end_us = s.to_us + r.stay_ms * 1000u;
  s.at[kRoll] = r.roll;
  s.at[kPitch] = r.pitch;
  s.knot_u[kRoll] = r.knot_u_roll;
  s.knot_u[kPitch] = r.knot_u_pitch;
  s.knot[kRoll] = r.knot_roll;
  s.knot[kPitch] = r.knot_pitch;
  for (int k = 0; k < 4; k++) s.room[k / 2][k % 2] = r.room[k];
  s.wide = r.wide;
  return true;
}

kilo_rec_expected_t expected_record(const Path& p, const At& at, const Expected& e) {
  kilo_rec_expected_t r = {};
  r.tick = at.tick;
  r.at_ms = at.ms;
  r.held_ms = at.held_ms;
  r.move = p.move;
  r.frame = p.seg[e.seg].frame;
  r.flags = (uint8_t)(bits(e.predicted[kRoll], KILO_EXPECTED_FLAGS_ROLL, e.predicted[kPitch], KILO_EXPECTED_FLAGS_PITCH) |
                      (at.keys_left ? KILO_EXPECTED_FLAGS_KEYS_LEFT : 0));
  r.roll = e.at[kRoll];
  r.pitch = e.at[kPitch];
  return r;
}

At at_of(const kilo_rec_expected_t& r) {
  At at;
  at.tick = r.tick;
  at.ms = r.at_ms;
  at.held_ms = r.held_ms;
  at.keys_left = (r.flags & KILO_EXPECTED_FLAGS_KEYS_LEFT) != 0;
  return at;
}

kilo_rec_residual_t residual_record(const At& at, const Residual& r) {
  auto rate = [](real v) { return (int16_t)(v > 32767 ? 32767 : v < -32767 ? -32767 : planner::round_i(v)); };
  return kilo_rec_residual_t{at.tick, r.off[kRoll], r.off[kPitch], rate(r.rate[kRoll]), rate(r.rate[kPitch]),
                             r.grown[kRoll], r.grown[kPitch]};
}

kilo_rec_judged_t judged_record(const At& at, const Judged& j) {
  kilo_rec_judged_t r = {};
  r.tick = at.tick;
  r.action = j.action;
  r.rule = j.rule;
  r.axis = j.axis;
  r.flags = j.flags;
  r.over = j.over;
  r.ahead_roll = j.ahead[kRoll];
  r.ahead_pitch = j.ahead[kPitch];
  r.room_roll = j.room[kRoll];
  r.room_pitch = j.room[kPitch];
  return r;
}

uint16_t plan_tick(const BodyModel& m, uint16_t reading_tick) {
  return (uint16_t)(reading_tick - servo_dead_us(m) / (KILO_TICK_MS * 1000u));
}
int16_t walk_pitch(const BodyModel& m, int16_t plan_a16) { return (int16_t)(plan_a16 + planner::round_i(m.imu_pitch_deg * 16)); }

}  // namespace watch
}  // namespace kilo
