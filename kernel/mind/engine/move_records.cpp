#include "engine/move_records.h"
#include "planner/fmath.h"

namespace kilo {
namespace engine {

using planner::round_i;

namespace {
int16_t i16(real v) { return (int16_t)round_i(planner::clamp(v, -32767, 32767)); }
uint16_t u16(real v) { return (uint16_t)round_i(planner::clamp(v, 0, 65535)); }
uint8_t frame(int f) { return f < 0 ? (uint8_t)255 : (uint8_t)f; }
}  // namespace

kilo_rec_foresee_t foresee_record(uint32_t run, const Foresee& a, uint8_t speed_q6, bool kept) {
  kilo_rec_foresee_t r = {};
  r.run = run;
  r.speed = speed_q6;
  r.flags = (uint8_t)((a.known ? KILO_FORESEE_FLAGS_KNOWN : 0) | (a.mirror ? KILO_FORESEE_FLAGS_MIRROR : 0) |
                      (a.corners ? KILO_FORESEE_FLAGS_CORNERS : 0) | (kept ? KILO_FORESEE_FLAGS_KEPT : 0));
  for (int k = 0; k < kJoints; k++) r.joint[k] = a.from.joint[k];
  r.roll = a.from.at[state::kRoll];
  r.pitch = a.from.at[state::kPitch];
  return r;
}

Foresee foresee_of(const kilo_rec_foresee_t& r) {
  Foresee a;
  a.known = (r.flags & KILO_FORESEE_FLAGS_KNOWN) != 0;
  a.mirror = (r.flags & KILO_FORESEE_FLAGS_MIRROR) != 0;
  a.corners = (r.flags & KILO_FORESEE_FLAGS_CORNERS) != 0;
  for (int k = 0; k < kJoints; k++) a.from.joint[k] = r.joint[k];
  a.from.at[state::kRoll] = r.roll;
  a.from.at[state::kPitch] = r.pitch;
  return a;
}

kilo_rec_foreseen_t foreseen_record(uint32_t run, const Predictor& of) {
  const Prediction& p = of.result();
  kilo_rec_foreseen_t r = {};
  r.run = run;
  r.frames = p.n;
  r.found = (uint8_t)((p.tips ? KILO_MOVE_FOUND_TIPS : 0) | (p.tips && p.tip.model > 0 ? KILO_MOVE_FOUND_CORNER : 0) |
                      (p.rocks ? KILO_MOVE_FOUND_ROCKS : 0));
  if (p.tips) r.tip_frame = frame(p.tip.frame), r.tip_point = (uint8_t)p.tip.point, r.tip_shift = (uint8_t)p.tip.model;
  r.load_frame = (uint8_t)p.load_frame;
  r.load = u16(p.load_kgcm * 100);
  r.margin = i16(p.margin * 10);
  r.edge = i16(p.edge * 10);
  r.spread = i16(p.spread * 16);
  r.steps = of.steps();
  r.passes = of.slices();
  return r;
}

kilo_rec_check_t check_record(uint32_t run, const Checked& c) {
  kilo_rec_check_t r = {};
  r.run = run;
  r.refused = c.refused;
  r.found = c.found;
  r.balance = c.balance.says;
  r.load = c.load.says;
  r.group = c.load.group;
  r.over = c.over() ? 1 : 0;
  r.held = c.load.held;
  r.gave = c.load.gave;
  return r;
}

kilo_rec_stop_ways_t stop_ways_record(uint32_t run, const StopFound& s) {
  kilo_rec_stop_ways_t r = {};
  r.run = run;
  r.ways = s.ways;
  r.tips = s.tips;
  r.nominal = s.nominal;
  r.landing = s.landing ? 1 : 0;
  r.frame = frame(s.frame);
  if (s.tips > 0) r.tip_point = (uint8_t)s.tip.point, r.tip_shift = (uint8_t)s.tip.model;
  r.edge_frame = frame(s.edge_frame);
  r.edge = i16(s.edge * 10);
  r.load = u16(s.load_kgcm * 100);
  r.load_frame = frame(s.load_frame);
  r.limit = s.limit.says;
  r.limit_group = s.limit.group;
  r.limit_frame = frame(s.limit_frame);
  r.limit_level = u16(s.limit.kgcm * 100);
  r.limit_asks = u16(s.limit.asks_s * 100);
  return r;
}

}  // namespace engine
}  // namespace kilo
