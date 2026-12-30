#include "cross/checks.h"
#include "engine/posture.h"
#include "engine/rest.h"
#include "planner/fmath.h"
#include "state/kilo.h"
#include "state/view.h"
#include "tricks/model.h"
#include "util/dmath.h"

namespace kilo {
namespace cross {

namespace {
constexpr uint64_t kSayUs = 1000000;       // BOARD_CLOCK
constexpr uint64_t kTogetherUs = kTickUs / 2;  // two of the board's readings are a tick apart at least

int16_t whole(double v) { return (int16_t)d_iround(d_clamp(v, -32767, 32767)); }
int16_t q8(double v) { return whole(v * 256); }
double gap_us(const state::Body& body) { return body.numbers.loops.cross.gap_ms * 1000.0; }
}  // namespace

// ---- the board's clock ---------------------------------------------------------------------

void board_clock(const state::Body& body, const state::Reading& r, BoardClock* c) {
  if (c->due || c->said_us == 0) {
    c->readings = c->together = 0;
    c->late_max_us = 0;
    c->late_sum_us = 0;
    c->said_us = r.heard_us;
    c->due = false;
  }
  if (r.count > 1 && r.heard_us - c->heard_us < kTogetherUs) c->together++;
  c->clock.add(r.t.tick, r.heard_us, body.feed);
  const uint64_t late = (uint64_t)d_max(0, (double)c->clock.late_us(r.heard_us));
  c->heard_us = r.heard_us;
  c->taken_us = (int64_t)r.heard_us - (int64_t)late;
  c->readings++;
  c->late_sum_us += late;
  if (late > c->late_max_us) c->late_max_us = (uint32_t)d_min((double)late, 4e9);
  c->due = r.heard_us - c->said_us >= kSayUs;
}

void time_reading(const BoardClock& clock, state::Reading* r) { r->at_us = (uint64_t)clock.taken_us; }

kilo_rec_board_clock_t BoardClock::record() const {
  return {(uint16_t)clock.tick(), (uint32_t)taken_us, (uint32_t)((uint64_t)taken_us >> 32), readings, together,
          readings == 0 ? 0u : (uint32_t)(late_sum_us / readings), late_max_us};
}

// ---- the attitude against the gyro and the accelerometer ----------------------------------------

void tilt_check(const state::Body& body, const state::Reading& r, const Samples& raw, const BoardClock& clock, Tilt* s) {
  const auto& n = body.numbers.loops.cross;
  const auto& gyro = body.numbers.sources.gyro;
  s->gyro = s->gravity = false;
  if (r.failed()) {  // (it stands still: nothing to hold against anything)
    s->from_any = false;
    return;
  }
  const int64_t now = clock.taken_us, over_us = now - s->from_us;
  const auto begin = [&] {
    s->from_any = true;
    s->from_us = now;
    s->from_pitch = r.t.pitch;
    s->from_roll = r.t.roll;
    s->unlike = raw.unlike();
  };
  if (!s->from_any || over_us < 0 || over_us > 2 * n.window_ms * 1000) return begin();
  if (over_us < n.window_ms * 1000) return;

  const Up read = up_of(from_a16((double)r.t.pitch), from_a16((double)r.t.roll));
  s->residual = {};
  s->residual.tick = s->expected.tick = r.t.tick;
  s->residual.over_ms = s->expected.over_ms = (uint16_t)(over_us / 1000);
  // the attitude is that much later than the gyro: what it says now is what the gyro had by then
  Up u = up_of(from_a16((double)s->from_pitch), from_a16((double)s->from_roll));
  const double early = gyro.lag_ms * 1000;
  if (carry(raw, (double)s->from_us + early, (double)now + early, gap_us(body), &u)) {
    s->gyro = true;
    double pitch, roll;
    attitude_of(u, &pitch, &roll);
    s->expected.pitch = whole(to_a16(pitch)), s->expected.roll = whole(to_a16(roll));
    apart(read, u, &pitch, &roll);
    s->residual.pitch = q8(pitch), s->residual.roll = q8(roll);
    s->residual.flags |= KILO_TILT_FLAGS_GYRO;
  }
  // still: the accelerometer has gravity alone
  double sum[3] = {0, 0, 0};
  int found = 0;
  bool still = true;
  for (int i = raw.size() - 1; i >= 0 && raw[i].at_us >= s->from_us && still; i--) {
    for (int k = 0; k < 3; k++) still = still && d_fabs(raw[i].rate[k]) < body.numbers.loops.still.level_dps;
    if (!raw[i].raw) continue;
    for (int k = 0; k < 3; k++) sum[k] += raw[i].accel[k];
    found++;
  }
  if (still && found > 0) {
    const double g = d_sqrt(sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]) / found;
    if (g > n.gravity_from && g < n.gravity_to) {
      s->gravity = true;
      double pitch, roll;
      apart({sum[0] / found / g, sum[1] / found / g, sum[2] / found / g}, read, &pitch, &roll);
      s->residual.gravity_pitch = q8(pitch), s->residual.gravity_roll = q8(roll);
      s->residual.gravity = (uint16_t)d_iround(g * 1000);
      s->residual.flags |= KILO_TILT_FLAGS_GRAVITY;
    }
  }
  if (raw.unlike() != s->unlike) s->residual.flags |= KILO_TILT_FLAGS_UNLIKE;
  begin();
}

// ---- the joints against the keys -----------------------------------------------------------------

bool joints_by_keys(const state::Body& body, const state::Sent& sent, uint16_t tick, bool streams, double angle[kDriven]) {
  using state::Sent;
  for (int j = 0; j < kDriven; j++) angle[j] = kNoKey;
  const Sent::Own own = sent.at(tick);
  for (int k = 0; k < Sent::kHead; k++)
    if (own.given >> k & 1) angle[k] = to_a16(own.head[k]);
  const Sent::Way *a, *b;
  double u;
  if (!streams || !sent.between(tick, &a, &b, &u) || !a->legs || !b->legs) return own.given != 0;
  if (b->flags & KILO_POSE_FLAGS_EASE) u = (double)tricks::eased((planner::real)u);
  const auto between = [u](double x, double y) { return x + u * (y - x); };
  for (int leg = 0; leg < planner::kLegs; leg++) {
    double v[2][2];  // each way's shoulder and knee
    const uint8_t joint = (uint8_t)(1u << leg);  // KILO_POSE_FLAGS_JOINT_*
    const bool feet = !((a->flags | b->flags) & joint);
    const auto joints = [&](const Sent::Way& w, double x, double z, double out[2]) {
      if (w.flags & joint) {
        out[0] = x, out[1] = z;
        return;
      }
      planner::real sh, kn;
      engine::leg_joints(body, leg, (planner::real)(x / 4), (planner::real)(z / 4), &sh, &kn);
      out[0] = to_a16((double)sh), out[1] = to_a16((double)kn);
    };
    if (feet) {
      joints(*a, between(a->leg[2 * leg], b->leg[2 * leg]), between(a->leg[2 * leg + 1], b->leg[2 * leg + 1]), v[0]);
      angle[3 + leg] = v[0][0], angle[7 + leg] = v[0][1];
      continue;
    }
    joints(*a, a->leg[2 * leg], a->leg[2 * leg + 1], v[0]);  // (a leg that changes between a foot and joints goes in joint space)
    joints(*b, b->leg[2 * leg], b->leg[2 * leg + 1], v[1]);
    angle[3 + leg] = between(v[0][0], v[1][0]), angle[7 + leg] = between(v[0][1], v[1][1]);
  }
  return true;
}

void joints_check(const state::Body& body, const Joints& joints, const state::Reading& r, const state::Sent& sent, JointsOff* o) {
  double angle[kDriven];
  o->any = r.count > 0 && r.t.tick == joints.m.tick && joints_by_keys(body, sent, joints.m.tick, state::streams(r.t), angle);
  if (!o->any) return;
  o->expected.tick = o->residual.tick = joints.m.tick;
  for (int j = 0; j < kDriven; j++) {
    const bool both = angle[j] != kNoKey && joints.m.angle[j] != kNoKey;
    o->expected.angle[j] = angle[j] == kNoKey ? kNoKey : whole(angle[j]);
    o->residual.off[j] = both ? whole(joints.m.angle[j] - angle[j]) : kNoKey;
  }
}

double height_at(const state::Body& body, const state::Sent& sent, const state::Reading& r, uint16_t tick, double pitch, double roll) {
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  double angle[kDriven];
  if (r.any() && joints_by_keys(body, sent, tick, state::streams(r.t), angle))
    for (int j = 3; j < kDriven; j++)
      if (angle[j] != kNoKey) m.joint[j] = (int16_t)d_iround(angle[j]);
  return state::height_of(body, m, pitch, roll);
}


// ---- the picture against the gyro and the head -----------------------------------------------------

bool head_turned(const state::Body& body, const state::Sent& sent, double tick0, double tick1, double pan[2], double tilt[2]) {
  return head_turned(body, sent, tick0, tick1, pan, tilt, body.numbers.model.head.late_ms);
}

bool head_turned(const state::Body& body, const state::Sent& sent, double tick0, double tick1, double pan[2], double tilt[2], double late_ms) {
  // as far behind its keys as a servo follows a way (the dead time and the response's), and the head's own way of it
  const double behind = (body.servo_lag_ms + body.servo_tau_ms + late_ms) / KILO_TICK_MS;
  const double at[2] = {tick0 - behind, tick1 - behind};
  for (int i = 0; i < 2; i++) {
    const int64_t t = (int64_t)at[i] - (at[i] < 0);
    const state::Sent::Own a = sent.at((uint16_t)t), b = sent.at((uint16_t)(t + 1));
    const double u = at[i] - (double)t;
    pan[i] = body.head.pan_sign * (a.pan() + u * (b.pan() - a.pan()));
    tilt[i] = a.tilt() + u * (b.tilt() - a.tilt());
  }
  return body.head.pan_sign != 0 || pan[0] == pan[1];
}

bool picture_turned(const state::Body& body, const Samples& raw, const state::Sent& sent, double from_us, double to_us,
                    double hold_us, double way[3]) {
  if (raw.size() == 0 || !(to_us > from_us)) return false;
  const double early = body.numbers.sources.camera.lag_ms * 1000, from = from_us - early, to = to_us - early;
  const double heard = d_min(to, (double)raw.last().at_us), held = to - heard;
  double turned[3] = {0, 0, 0}, pan[2], tilt[2];
  if (held > hold_us || !over(raw, from, heard, gap_us(body), [&](double dt, const double* rate) {
        for (int k = 0; k < 3; k++) turned[k] += rate[k] * dt;
      }))
    return false;
  for (int k = 0; k < 3; k++) turned[k] += raw.last().rate[k] * held / 1e6;
  if (!head_turned(body, sent, raw.tick_at(from), raw.tick_at(to), pan, tilt)) return false;
  picture_turn(body, turned, {pan[0], tilt[0]}, {pan[1], tilt[1]}, way);
  return true;
}

void sight_check(const state::Body& body, const vision::SelfMotionResult& m, const Samples& raw, const state::Sent& sent, Sight* o) {
  o->any = o->seen = false;
  double way[3];
  if (m.before_us == 0 || !picture_turned(body, raw, sent, (double)m.before_us, (double)m.t_us, 0, way)) return;
  o->any = true;
  o->expected = {m.motion.seq, m.motion.before, q8(way[0]), q8(way[1]), q8(way[2])};
  if (m.motion.quality == 0) return;
  o->seen = true;
  o->residual = {};
  o->residual.seq = m.motion.seq;
  o->residual.roll = whole(m.motion.roll - way[2] * 256);
  const double px = state::px_per_deg(body, (int)camera::kWidth / body.numbers.loops.sight.picture_bin);
  o->residual.x = whole(m.motion.shift_x - way[0] * px * 256);
  o->residual.y = whole(m.motion.shift_y - way[1] * px * 256);
  o->residual.flags = KILO_SIGHT_FLAGS_SCALE;
}

}  // namespace cross
}  // namespace kilo
