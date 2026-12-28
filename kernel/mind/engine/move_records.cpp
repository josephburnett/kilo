#include "engine/move_records.h"
#include "planner/fmath.h"

namespace kilo {
namespace engine {

using planner::round_i;

namespace {
int16_t i16(real v) { return (int16_t)round_i(planner::clamp(v, -32767, 32767)); }
uint16_t u16(real v) { return (uint16_t)round_i(planner::clamp(v, 0, 65535)); }
constexpr float kQ24 = 16777216;
int32_t q24(real v) { return (int32_t)((float)v * kQ24); }
real of_q24(int32_t v) { return (real)((float)v / kQ24); }
uint8_t frame(int f) { return f < 0 ? (uint8_t)255 : (uint8_t)f; }
}  // namespace

kilo_rec_make_t make_record(const MakeAsk& a) {
  kilo_rec_make_t r = {};
  r.id = a.id;
  r.maker = a.maker;
  r.asker = a.asker;
  r.posture = a.from.posture;
  r.to = a.to;
  r.flags = (uint8_t)((a.from.known ? KILO_MAKE_FLAGS_KNOWN : 0) | (a.left ? KILO_MAKE_FLAGS_LEFT : 0));
  r.count = (uint8_t)a.count;
  r.roll = a.from.at.at[state::kRoll];
  r.pitch = a.from.at.at[state::kPitch];
  for (int k = 0; k < kJoints; k++) r.joint[k] = a.from.at.joint[k];
  r.tempo = q24(a.tempo);
  r.share = q24(a.share);
  r.seed_lo = (uint32_t)a.seed;
  r.seed_hi = (uint32_t)(a.seed >> 32);
  return r;
}

MakeAsk make_of(const kilo_rec_make_t& r, const char* name) {
  MakeAsk a;
  a.id = r.id;
  a.maker = r.maker;
  a.asker = r.asker;
  a.name = name;
  a.from.posture = r.posture;
  a.from.known = (r.flags & KILO_MAKE_FLAGS_KNOWN) != 0;
  a.from.at = state::Moment();
  a.from.at.at[state::kRoll] = r.roll;
  a.from.at.at[state::kPitch] = r.pitch;
  for (int k = 0; k < kJoints; k++) a.from.at.joint[k] = r.joint[k];
  a.to = r.to;
  a.tempo = of_q24(r.tempo);
  a.count = r.count;
  a.share = of_q24(r.share);
  a.left = (r.flags & KILO_MAKE_FLAGS_LEFT) != 0;
  a.seed = (uint64_t)r.seed_hi << 32 | r.seed_lo;
  return a;
}

kilo_rec_made_t made_record(uint32_t id, const Making& m) {
  kilo_rec_made_t r = {};
  r.id = id;
  r.steps = m.steps();
  r.passes = m.passes();
  const tricks::Trick* t = m.trick();
  if (t == nullptr) {
    r.why_not = m.not_made().why;
    r.value = m.not_made().value;
    return r;
  }
  r.ready = 1;
  r.frames = t->n_frames;
  r.crc = tricks::trick_crc16(*t);
  r.design = t->design;
  r.end = t->end_posture;
  r.mirror = m.mirror() ? 1 : 0;
  return r;
}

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
