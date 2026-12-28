#include "engine/walk_records.h"
#include "planner/fmath.h"

namespace kilo {
namespace engine {

using planner::m_fabs;
using planner::m_inf;
using planner::round_i;

namespace {
constexpr real kSpeedUnit = (real)(1 << 18), kShareUnit = (real)(1 << 24);
int16_t i16(real v) { return (int16_t)round_i(planner::clamp(v, -32767, 32767)); }
uint8_t u8(real v) { return (uint8_t)round_i(planner::clamp(v, 0, 255)); }
int32_t exact(real v, real unit) { return (int32_t)(v * unit); }  // (whole already: see the units)
}  // namespace

kilo_walk_plan_t plan_record(const TickPlan& p, bool sent) {
  kilo_walk_plan_t r = {};
  r.tick = p.tick;
  r.sent = sent ? 1 : 0;
  r.lifting = p.lifting;
  r.support = p.support;
  r.margin = m_fabs(p.margin) < m_inf() ? i16(p.margin * 10) : INT16_MIN;
  r.plan_pitch = i16(to_a16(p.plan_pitch));
  r.plan_roll = i16(to_a16(p.plan_roll));
  r.pitch = i16(to_a16(p.pitch));
  r.roll = i16(to_a16(p.roll));
  return r;
}

kilo_rec_walk_ask_t ask_record(uint32_t tick, const Asked& a, bool begins) {
  kilo_rec_walk_ask_t r = {};
  r.tick = tick;
  r.gait = (uint8_t)gait_index(*a.gait);
  r.direction = (uint8_t)a.direction;
  r.flags = (uint8_t)((begins ? KILO_WALK_ASK_FLAGS_BEGINS : 0) | (a.stop ? KILO_WALK_ASK_FLAGS_STOP : 0) |
                      (a.halt ? KILO_WALK_ASK_FLAGS_HALT : 0));
  r.speed = exact(a.speed_mm_s, kSpeedUnit);
  r.steer = exact(a.steer, kShareUnit);
  r.cadence = exact(a.cadence, kShareUnit);
  return r;
}

Asked asked_of(const kilo_rec_walk_ask_t& r) {
  Asked a;
  a.gait = &kGaitTable[r.gait < kGaits ? r.gait : 0];
  a.direction = (Direction)r.direction;
  a.speed_mm_s = (real)r.speed / kSpeedUnit;
  a.steer = (real)r.steer / kShareUnit;
  a.cadence = (real)r.cadence / kShareUnit;
  a.stop = (r.flags & KILO_WALK_ASK_FLAGS_STOP) != 0;
  a.halt = (r.flags & KILO_WALK_ASK_FLAGS_HALT) != 0;
  return a;
}

kilo_rec_sway_t sway_record(const Sway& s) {
  kilo_rec_sway_t r = {};
  r.tick = s.tick;
  r.roll = s.at[kRollAxis];
  r.pitch = s.at[kPitchAxis];
  r.swing_roll = i16(to_a16(s.swing_deg(kRollAxis)));
  r.swing_pitch = i16(to_a16(s.swing_deg(kPitchAxis)));
  r.turn = i16(to_a16(s.turn_dps));
  r.push = i16(s.push_mm * 100);
  r.travel = i16(s.travel_mm * 100);
  r.support = s.carries;
  r.roll_room = u8(s.room_deg[kRollAxis]);
  r.pitch_room = u8(s.room_deg[kPitchAxis]);
  return r;
}

kilo_rec_lean_t lean_record(const Lean& l) {
  return kilo_rec_lean_t{l.tick, i16(l.err[kRollAxis] * 100), i16(l.err[kPitchAxis] * 100), i16(l.offset[kRollAxis] * 100),
                         i16(l.offset[kPitchAxis] * 100)};
}

kilo_rec_heading_t heading_record(const HeadingHold& h) {
  kilo_rec_heading_t r = {};
  r.tick = h.tick();
  r.flags = (uint8_t)((h.holding() ? KILO_HEADING_FLAGS_HOLDING : 0) | (h.motion() == Motion::Turn ? KILO_HEADING_FLAGS_TURN : 0) |
                      (h.at_bound() ? KILO_HEADING_FLAGS_AT_BOUND : 0) | (h.read() ? KILO_HEADING_FLAGS_READ : 0));
  r.expected = i16(to_a16(h.expected_dps()));
  r.off = i16(to_a16(h.off_dps()));
  r.error = round_i(h.error() * 1000);
  r.own = round_i(h.learned() * 1000);
  r.trim = round_i(h.trim() * 1000000);
  r.gain = round_i(h.gain_dps() * 1000);
  return r;
}

kilo_rec_gyro_offset_t gyro_offset_record(uint16_t tick, const GyroBias& b) {
  return kilo_rec_gyro_offset_t{tick, (uint8_t)(b.known() ? 1 : 0), i16(b.bias() * 1000), (uint16_t)b.reseeds()};
}

bool says_else(const kilo_rec_gyro_offset_t& now, const kilo_rec_gyro_offset_t& said) {
  const int moved = now.offset - said.offset;
  return now.known != said.known || now.reseeds != said.reseeds || moved > 62 || moved < -62;  // a16/s: TELEMETRY's own step
}

}  // namespace engine
}  // namespace kilo
