#include "engine/sway.h"
#include "engine/heading.h"
#include "state/kilo.h"
#include "watch/stages.h"

namespace kilo {
namespace engine {

using planner::m_max;
using planner::m_min;
using planner::round_i;
using planner::V2;
using planner::V3;

static_assert(kRollAxis == watch::kRoll && kPitchAxis == watch::kPitch, "the axes are the watch's");

namespace {
constexpr int kSteps = 10;  // of a tick: 2 ms, a tenth of the shortest time in the legs' answer
int16_t a16(real deg) { return (int16_t)round_i(planner::clamp(deg, -180, 180) * 16); }
}  // namespace

Push push_of(const int16_t before_xq[kLegs], uint8_t before_support, const int16_t xq[kLegs], uint8_t support) {
  Push p;
  real sum[2] = {};
  int n[2] = {};
  for (int leg = 0; leg < kLegs; leg++) {
    if (!(before_support & support & (1u << leg))) continue;
    const int side = planner::kLeft[leg] ? 0 : 1;
    sum[side] += (real)(before_xq[leg] - xq[leg]) / 4;
    n[side]++;
  }
  p.any = n[0] + n[1] > 0;
  p.both = n[0] > 0 && n[1] > 0;
  if (p.any) p.mean = (sum[0] + sum[1]) / (real)(n[0] + n[1]);
  for (int s = 0; s < 2; s++)
    if (n[s] > 0) p.side[s] = sum[s] / (real)n[s];
  return p;
}

void sway(const state::Body& body, const TickPlan& plan, int gait, bool turning, const Sway& before, Sway* out) {
  const planner::BodyModel& m = body;
  const auto& legs = body.numbers.model.sway;
  Sway& o = *out;
  o = before;
  o.tick = plan.tick;
  o.plane = {plan.pitch, plan.roll};

  // the push of this tick, and what it turns
  Push push;
  if (before.any && before.tick + 1 == plan.tick) push = push_of(before.xq, before.support, plan.xq, plan.support);
  o.push_mm = push.mean;
  o.travel_mm = push.mean * m.ground_frac[gait];
  const Motion mo = turning ? Motion::Turn : Motion::Straight;
  const real asked = push.both ? model_wheel_share(m, gait, mo) * wheels_dps(m, (push.side[1] - push.side[0]) / 2 / kTickS)
                               : before.wheels[0];
  for (int leg = 0; leg < kLegs; leg++) o.xq[leg] = plan.xq[leg];
  o.support = plan.support;

  // what was sent, and where the servos have it at the tick's end
  for (int k = Sway::kSent - 1; k >= 0; k--)
    for (int leg = 0; leg < kLegs; leg++) {
      o.sent_x[k][leg] = k == 0 || !before.any ? (real)plan.xq[leg] / 4 : before.sent_x[k - 1][leg];
      o.sent_z[k][leg] = k == 0 || !before.any ? (real)plan.zq[leg] / 4 : before.sent_z[k - 1][leg];
    }
  for (int k = Sway::kSent - 1; k > 0; k--) o.wheels[k] = before.wheels[k - 1];
  o.wheels[0] = asked;
  const real lag = m_min(m.lag_ticks(kTickMs), (real)(Sway::kSent - 1) - (real)0.01), alpha = m.response_alpha(kTickMs);
  const int i = (int)lag;
  const real f = lag - (real)i;
  auto late = [&](real a, real b) { return a + (b - a) * f; };
  if (!before.any)
    for (int leg = 0; leg < kLegs; leg++) o.x[leg] = o.sent_x[0][leg], o.z[leg] = o.sent_z[0][leg];
  real x1[kLegs], z1[kLegs];
  for (int leg = 0; leg < kLegs; leg++) {
    x1[leg] = o.x[leg] + (late(o.sent_x[i][leg], o.sent_x[i + 1][leg]) - o.x[leg]) * alpha;
    z1[leg] = o.z[leg] + (late(o.sent_z[i][leg], o.sent_z[i + 1][leg]) - o.z[leg]) * alpha;
  }
  o.answered_dps += (late(o.wheels[i], o.wheels[i + 1]) - o.answered_dps) * alpha;
  o.turn_dps = o.answered_dps;

  // the body on its legs, through the tick
  const V3 com = m.com(x1, z1);
  const real mass = m.total_g(), k = (real)legs.leg_stiffness_g_s2, c = (real)legs.leg_damping_g_s;
  real longest = 0;
  for (int leg = 0; leg < kLegs; leg++) longest = m_max(longest, z1[leg]);
  const real high = longest + m.foot_r_mm + com.z;
  const real* box = m.frame_box_mm;
  const real spin[2] = {mass * (high * high + (box[1] * box[1] + box[2] * box[2]) / 12),
                        mass * (high * high + (box[0] * box[0] + box[2] * box[2]) / 12)};
  real arm[kLegs][2], x0[kLegs], z0[kLegs];  // each foot from the centre of mass: to his left, ahead
  for (int leg = 0; leg < kLegs; leg++) x0[leg] = o.x[leg], z0[leg] = o.z[leg];
  const real standing = longest + m.foot_r_mm - mass * planner::kGmmS2 / (4 * k);
  if (!before.any) o.h = standing;
  const real dt = kTickS / (real)kSteps;
  for (int s = 1; s <= kSteps; s++) {
    const real u = (real)s / (real)kSteps;
    real up = 0, turn[2] = {};
    o.carries = 0;
    for (int leg = 0; leg < kLegs; leg++) {
      const V2 hip = m.hip(leg);
      arm[leg][kRollAxis] = hip.y - com.y;
      arm[leg][kPitchAxis] = hip.x + x0[leg] + (x1[leg] - x0[leg]) * u - com.x;
      const real z = z0[leg] + (z1[leg] - z0[leg]) * u, vz = (z1[leg] - z0[leg]) / kTickS;
      // how far the leg is pressed in: its length less the hips' height over the floor there
      const real in = z + m.foot_r_mm - o.h + o.tilt[0] * arm[leg][0] + o.tilt[1] * arm[leg][1];
      if (in <= 0) continue;
      const real force = k * in + c * (vz - o.vh + o.vt[0] * arm[leg][0] + o.vt[1] * arm[leg][1]);
      if (force <= 0) continue;
      o.carries |= (uint8_t)(1u << leg);
      up += force;
      for (int w = 0; w < 2; w++) turn[w] -= force * arm[leg][w];
    }
    o.vh += (up / mass - planner::kGmmS2) * dt;
    o.h += o.vh * dt;
    for (int w = 0; w < 2; w++) {
      o.vt[w] += (turn[w] + up * high * o.tilt[w]) / spin[w] * dt;
      o.tilt[w] += o.vt[w] * dt;
    }
  }
  for (int leg = 0; leg < kLegs; leg++) o.x[leg] = x1[leg], o.z[leg] = z1[leg];
  Attitude at = planner::attitude_of(o.tilt[kPitchAxis], o.tilt[kRollAxis]);
  if (m_max(planner::m_fabs(at.pitch), planner::m_fabs(at.roll)) > kAttMaxDeg) {  // the model has him over: from standing again
    o.h = standing;
    o.vh = 0;
    for (int w = 0; w < 2; w++) o.tilt[w] = o.vt[w] = 0;
    at = {0, 0};
    o.overs++;
  }
  o.level[kRollAxis] = m.imu_roll_deg;
  o.level[kPitchAxis] = m.imu_pitch_deg;
  o.at[kRollAxis] = a16(at.roll + m.imu_roll_deg);
  o.at[kPitchAxis] = a16(at.pitch + m.imu_pitch_deg);

  // the nearer edge of the four feet, to a side and to an end
  real side[2] = {1000, 1000}, end[2] = {1000, 1000};
  for (int leg = 0; leg < kLegs; leg++) {
    real& s = side[planner::kLeft[leg] ? 0 : 1];
    real& e = end[planner::kFront[leg] ? 0 : 1];
    s = m_min(s, planner::kLeft[leg] ? arm[leg][0] : -arm[leg][0]);
    e = m_min(e, planner::kFront[leg] ? arm[leg][1] : -arm[leg][1]);
  }
  o.room_deg[kRollAxis] = planner::degrees(planner::m_atan2(m_max(m_min(side[0], side[1]), 0), high));
  o.room_deg[kPitchAxis] = planner::degrees(planner::m_atan2(m_max(m_min(end[0], end[1]), 0), high));
  o.any = true;
}

void walk_sway(const state::Body& body, const Solver& plan, const Sway& before, Sway* out) {
  sway(body, plan.last(), gait_index(plan.gait()), motion_of(plan.direction()) == Motion::Turn, before, out);
}

void walk_path(watch::Path* path) {
  *path = watch::Path();
  path->move = KILO_WATCH_MOVE_WALK;
  path->predicted[watch::kRoll] = path->predicted[watch::kPitch] = true;
  path->rooms = path->answered = true;
  path->n = 1;
}

void walk_on(const Sway& s, watch::Path* path) {
  watch::Segment& g = path->seg[0];
  g.support = s.carries;
  for (int w = 0; w < 2; w++) {
    g.at[w] = s.at[w];
    g.room[w][0] = g.room[w][1] = a16(s.room_deg[w]);
  }
}

void walk_lean(const state::Body& body, const state::Reading& reading, const Sway& sway, const Lean& before, Lean* out) {
  *out = before;
  if (!sway.any) return;
  out->tick = (uint16_t)sway.tick;
  if (reading.failed()) {  // (it stands still: no lean of his is in it)
    out->err[0] = out->err[1] = 0;
    return;
  }
  const int16_t reads[2] = {reading.t.roll, reading.t.pitch};
  out->n++;
  const real least = kTickS / body.walk.error_offset_s, a = m_max(least, (real)1 / (real)out->n);
  for (int w = 0; w < 2; w++) {
    const real e = from_a16((real)wrap_a16(reads[w] - sway.at[w])) + sway.swing_deg(w);  // off the sway, and the sway off the feet
    out->offset[w] += (e - out->offset[w]) * a;
    out->err[w] = e - out->offset[w];
  }
}

}  // namespace engine
}  // namespace kilo
