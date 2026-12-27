#include "sim/dynamics.h"
#include <math.h>
#include <string.h>
#include "perception/stillness.h"
#include "tricks/gate.h"
#include "tricks/model.h"

namespace kilo {
namespace sim {

using engine::Joints;
using engine::Lump;
using engine::Servos;
using planner::degrees;
using planner::kLegs;
using planner::kPi;
using planner::radians;

namespace {

constexpr real kG = 9810;                          // mm/s^2
constexpr real kGmmPerKgCm = (real)(9810.0 * 1e4);  // g mm^2/s^2 in a torque of 1 kg cm
constexpr double kTick = KILO_TICK_MS / 1000.0;
constexpr double kDt = 1e-3;
constexpr int kKinEvery = 2;                // steps per update of the kinematics (between: along its velocity)
constexpr double kSample = 0.02;
constexpr double kTelemetry = KILO_TELEMETRY_DEFAULT_DIV * kTick;  // the board's, which the gates read
constexpr real kCarriesG = 5;               // a point with less on it does not count as carrying him
constexpr real kLoadOver = (real)0.1;       // s: a servo's load is its mean over this, not an impact's peak
constexpr real kMostGive = 25;              // deg a joint gives at most
constexpr uint64_t kHips = (uint64_t)0xF << engine::kHipLF;
constexpr uint64_t kNoses = ((uint64_t)1 << engine::kNoseL) | ((uint64_t)1 << engine::kNoseR);
constexpr uint64_t kHeadPoints = (((uint64_t)1 << (kSimPoints - engine::kPoints)) - 1) << engine::kPoints;
constexpr uint64_t kBody = ((uint64_t)1 << engine::kPoints) - 1;
constexpr int kAllLumps = engine::kLumps + 1;  // ...and the head's moving part (0 g standing: in the frame's lump)

const char* const kHeadNames[] = {"ear_l", "ear_r", "cheek_l", "cheek_r", "muzzle_l", "muzzle_r", "chin_l", "chin_r"};

V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, real k) { return {a.x * k, a.y * k, a.z * k}; }
real dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
struct M3 {
  real m[3][3];
};
V3 operator*(const M3& a, V3 v) {
  return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z, a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
          a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}
V3 tmul(const M3& a, V3 v) {  // a's transpose times v
  return {a.m[0][0] * v.x + a.m[1][0] * v.y + a.m[2][0] * v.z, a.m[0][1] * v.x + a.m[1][1] * v.y + a.m[2][1] * v.z,
          a.m[0][2] * v.x + a.m[1][2] * v.y + a.m[2][2] * v.z};
}
M3 operator*(const M3& a, const M3& b) {
  M3 c;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) c.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
  return c;
}
M3 transposed(const M3& a) {
  M3 c;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) c.m[i][j] = a.m[j][i];
  return c;
}
constexpr M3 kEye = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};

// A turn at rate w for dt.
M3 turned(V3 w, real dt) {
  real n = sqrt(dot(w, w));
  real th = n * dt;
  if (th < 1e-12) return kEye;
  V3 a = w * (1 / n);
  const M3 K = {{{0, -a.z, a.y}, {a.z, 0, -a.x}, {-a.y, a.x, 0}}};
  M3 K2 = K * K, R = kEye;
  real s = sin(th), c = 1 - cos(th);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) R.m[i][j] += s * K.m[i][j] + c * K2.m[i][j];
  return R;
}

// The rotation nearest to R, which has drifted from one by rounding: each pass the mean of R and its inverse
// transposed (for a matrix near a rotation: 1.5 R - 0.5 R R^T R, to the drift's square).
M3 squared_up(const M3& R) {
  M3 o = R;
  for (int pass = 0; pass < 2; pass++) {
    M3 c = o * (transposed(o) * o);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) o.m[i][j] = (real)1.5 * o.m[i][j] - (real)0.5 * c.m[i][j];
  }
  return o;
}

// Nose up and left side down, degrees (engine/rest.h's attitude).
void attitude(const M3& R, real* pitch, real* roll) {
  real s = R.m[2][0] > 1 ? 1 : R.m[2][0] < -1 ? -1 : R.m[2][0];
  *pitch = degrees(asin(s));
  *roll = degrees(atan2(-R.m[2][1], R.m[2][2]));
}

real eased(int kind, real s) {
  return kind == tricks::kLinear ? s : kind == tricks::kCosine ? (1 - cos(kPi * s)) / 2 : 1;
}

// The shape, and the lumps it is made of (l[kAllLumps]).
void shape_of(const Params& p, const real q[kJoints], Shape* o, Lump l[kAllLumps]) {
  const BodyModel& m = p.m;
  Joints j;
  memcpy(j.a, q, sizeof j.a);
  engine::body_points(m, Servos::Raw, j, o->p, o->r);
  engine::lumps(m, Servos::Raw, j, l);
  real frame_g = l[engine::kLumpFrame].g;
  Lump& head = l[engine::kLumps];
  head = {0, {0, 0, 0}};
  o->on = kBody & ~(p.lying ? kNoses : kHips);
  if (p.lying) {
    const BodyModel::Head& h = m.head;
    real a = radians((h.pan_sign == 0 ? 1 : h.pan_sign) * q[engine::kPan]), b = radians(q[engine::kTilt]);
    const M3 Rz = {{{cos(a), -sin(a), 0}, {sin(a), cos(a), 0}, {0, 0, 1}}};
    const M3 Ry = {{{cos(b), 0, -sin(b)}, {0, 1, 0}, {sin(b), 0, cos(b)}}};
    const M3 Rh = Rz * Ry;
    const V3 neck = {h.neck_x_mm, 0, h.neck_z_mm};
    real w = h.half_width_mm, L = h.len_mm;
    const V3 at[] = {{h.ear_x_mm, w * (real)0.8, h.ear_z_mm}, {L * (real)0.4, w, 8}, {L, w * (real)0.6, 0},
                     {L * (real)0.8, w * (real)0.6, h.chin_z_mm}};
    for (int i = 0; i < 4; i++)
      for (int side = 0; side < 2; side++) {
        o->p[engine::kPoints + 2 * i + side] = neck + Rh * V3{at[i].x, side == 0 ? at[i].y : -at[i].y, at[i].z};
        o->r[engine::kPoints + 2 * i + side] = 0;
      }
    o->on |= kHeadPoints;
    // the head's moving part out of the frame's lump, where it sits at pan 0 and tilt 0
    const V3 c = {h.com_x_mm, 0, h.com_z_mm};
    Lump& f = l[engine::kLumpFrame];
    f.at = (f.at * f.g - (neck + c) * h.g) * (1 / (f.g - h.g));
    f.g -= h.g;
    head = {h.g, neck + Rh * c};
  } else {
    for (int i = engine::kPoints; i < kSimPoints; i++) {
      o->p[i] = {0, 0, 0};
      o->r[i] = 0;
    }
  }
  V3 sum = {0, 0, 0};
  real g = 0;
  for (int i = 0; i < kAllLumps; i++) {
    sum = sum + l[i].at * l[i].g;
    g += l[i].g;
  }
  o->c = sum * (1 / g);
  // the frame's lump as a box, the rest as points
  real bx = m.frame_box_mm[0], by = m.frame_box_mm[1], bz = m.frame_box_mm[2];
  memset(o->I, 0, sizeof o->I);
  o->I[0][0] = frame_g / 12 * (by * by + bz * bz);
  o->I[1][1] = frame_g / 12 * (bx * bx + bz * bz);
  o->I[2][2] = frame_g / 12 * (bx * bx + by * by);
  for (int i = 0; i < kAllLumps; i++) {
    V3 d = l[i].at - o->c;
    const real v[3] = {d.x, d.y, d.z};
    real dd = dot(d, d);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) o->I[a][b] += l[i].g * ((a == b ? dd : 0) - v[a] * v[b]);
  }
}

struct Row {
  real a[kJoints];
};

// The commands: what each tick asks of the joints, and the frame it belongs to.
struct Schedule {
  std::vector<Row> rows;
  std::vector<int> frame;
  std::vector<int> frame_end, hold_from;  // each frame's last tick (past it), its hold's first
};

Schedule commands(const Ask& ask) {
  Schedule s;
  Row cur;
  memcpy(cur.a, ask.start, sizeof cur.a);
  int at = 0;
  for (size_t f = 0; f < ask.frames.size(); f++) {
    const Frame& fr = ask.frames[f];
    Row to;
    for (int k = 0; k < kJoints; k++) to.a[k] = isnan(fr.ang[k]) ? cur.a[k] : fr.ang[k];
    for (int t = 1; t <= fr.dur + fr.hold; t++) {
      Row r = to;
      if (t <= fr.dur) {
        real e = eased(fr.easing, (real)t / fr.dur);
        for (int k = 0; k < kJoints; k++) r.a[k] = cur.a[k] + (to.a[k] - cur.a[k]) * e;
      }
      s.rows.push_back(r);
      s.frame.push_back((int)f);
    }
    at += fr.dur + fr.hold;
    s.frame_end.push_back(at);
    s.hold_from.push_back(at - fr.hold);
    cur = to;
  }
  if (ask.stop_tick >= 0 && ask.stop_tick < (int)s.rows.size()) {
    s.rows.resize(ask.stop_tick);
    s.frame.resize(ask.stop_tick);
    Row a;
    memcpy(a.a, ask.start, sizeof a.a);
    if (!s.rows.empty()) a = s.rows.back();
    for (int t = 1; t <= ask.stop_ticks; t++) {
      Row r;
      for (int k = 0; k < kJoints; k++) r.a[k] = a.a[k] + (ask.end[k] - a.a[k]) * t / ask.stop_ticks;
      s.rows.push_back(r);
      s.frame.push_back(-2);
    }
  }
  Row last = s.rows.empty() ? cur : s.rows.back();
  s.rows.insert(s.rows.end(), ask.after_ticks, last);
  s.frame.insert(s.frame.end(), ask.after_ticks, -2);
  return s;
}

void to_reach(const BodyModel& m, Row* r) {
  for (int k = 0; k < kJoints; k++) r->a[k] = engine::applied(m, Servos::Reseated, k, r->a[k]);
}

// What the IMU reads: TELEMETRY's attitude and rates.
struct Imu {
  real nose_up, roll;                    // degrees; TELEMETRY's pitch is -nose_up
  real rate_pitch, rate_roll, rate_yaw;  // deg/s
};
Imu imu_of(const BodyModel& m, const M3& R, V3 w) {
  Imu i;
  attitude(R, &i.nose_up, &i.roll);
  i.nose_up -= m.imu_pitch_deg;
  i.roll += m.imu_roll_deg;
  const V3 b = tmul(R, w);  // body x forward, y left, z up
  i.rate_pitch = degrees(b.y);
  i.rate_roll = -degrees(b.x);
  i.rate_yaw = degrees(b.z);
  return i;
}
int16_t a16(real deg) {
  const real v = deg * 16;
  return (int16_t)lrint(v < -32767 ? (real)-32767 : v > 32767 ? (real)32767 : v);
}

// A play's gates on the model's own TELEMETRY: when each opens, and the schedule held while it does not.
struct Gates {
  const Ask& ask;
  perception::Stillness still;
  tricks::GateWait wait;
  size_t next = 0;
  int waited = 0, tick = -1;
  double next_telemetry = 0;

  Gates(const Ask& a, const BodyModel& m) : ask(a), still(numbers_of(m)) {}
  // The model's numbers, the body's own bound of being at rest in them (a body given may have another).
  static ModelNumbers numbers_of(const BodyModel& m) {
    ModelNumbers n;
    n.fall.still_dps = m.fall.still_dps;
    return n;
  }

  void telemetry(double t, int tick_now, const Schedule& s, const Imu& imu) {
    if (t < next_telemetry) return;
    next_telemetry = t + kTelemetry;
    kilo_telemetry_t tm = {};
    tm.pitch = a16(-imu.nose_up);
    tm.roll = a16(imu.roll);
    tm.rate_pitch = a16(imu.rate_pitch);
    tm.rate_roll = a16(imu.rate_roll);
    tm.rate_yaw = a16(imu.rate_yaw);
    still.on_telemetry((uint64_t)llrint(t * 1e6), tm);
    const tricks::TrickGate& g = ask.gates[next];
    const Frame& f = ask.frames[g.frame];
    if (tick_now < s.frame_end[g.frame] - (f.dur + f.hold)) return;  // its frame's move has not begun
    wait.feed(g, tm, ask.gate_mirror, still);
  }

  // A new tick: the gate opens, or holds its frame's pose a tick more (everything after it a tick later).
  void step(double t, int tick_now, Schedule* s, std::vector<Event>* events) {
    if (tick_now == tick) return;
    tick = tick_now;
    const tricks::TrickGate& g = ask.gates[next];
    int end = s->frame_end[g.frame];
    bool waiting = tick_now >= end;
    int how = wait.how(g, still, waiting ? waited : -1);
    if (how != tricks::kGateNotYet) {
      events->push_back({t, kGate, (int)next, how, waited, 0, 0});
      next++;
      wait.reset();
      waited = 0;
    } else if (waiting) {
      Row held = s->rows[end - 1];
      s->rows.insert(s->rows.begin() + end, held);
      s->frame.insert(s->frame.begin() + end, g.frame);
      for (size_t k = g.frame; k < s->frame_end.size(); k++) s->frame_end[k]++;
      waited++;
    }
  }
};

// How a leg's foot and knee move with its joints, per degree (body frame).
void foot_moves(const BodyModel& m, const real q[kJoints], int leg, V3* foot_sh, V3* foot_kn, V3* knee_sh) {
  constexpr real e = (real)0.5;
  Joints j;
  memcpy(j.a, q, sizeof j.a);
  V3 h, k0, f0, k1, f1, k2, f2;
  engine::leg_at(m, Servos::Raw, j, leg, &h, &k0, &f0);
  j.a[engine::shoulder(leg)] += e;
  engine::leg_at(m, Servos::Raw, j, leg, &h, &k1, &f1);
  j.a[engine::shoulder(leg)] = q[engine::shoulder(leg)];
  j.a[engine::knee(leg)] += e;
  engine::leg_at(m, Servos::Raw, j, leg, &h, &k2, &f2);
  *foot_sh = (f1 - f0) * (1 / e);
  *foot_kn = (f2 - f0) * (1 / e);
  *knee_sh = (k1 - k0) * (1 / e);
}

}  // namespace

const char* point_name(int p) {
  if (p < 0 || p >= kSimPoints) return nullptr;
  return p < engine::kPoints ? engine::point_name(p) : kHeadNames[p - engine::kPoints];
}

Params::Params(const BodyModel& body, bool lying_) : m(body), lying(lying_) {
  for (real& v : mu) v = body.contact.foot_mu;
}

void shape(const Params& p, const real q[kJoints], Shape* out) {
  Lump l[kAllLumps];
  shape_of(p, q, out, l);
}

Played play(const Params& p, const Ask& ask) {
  const BodyModel& m = p.m;
  Played out;
  Schedule sch = commands(ask);
  std::vector<Row>& sent = sch.rows;
  Row start;
  memcpy(start.a, ask.start, sizeof start.a);
  to_reach(m, &start);
  {  // the end of each servo's travel and the board's safety slew
    Row prev = start;
    for (Row& r : sent) {
      to_reach(m, &r);
      for (int k = 0; k < kJoints; k++) {
        real d = r.a[k] - prev.a[k];
        r.a[k] = prev.a[k] + (d < -m.slew_deg_per_tick ? -m.slew_deg_per_tick : d > m.slew_deg_per_tick ? m.slew_deg_per_tick : d);
      }
      prev = r;
    }
  }
  real lag[kJoints], tau[kJoints], sag[kJoints];
  for (int k = 0; k < kJoints; k++) {
    int id = tricks::kCanonical[k];
    real l = m.servo_lag_ms / 1000 + m.servo_lag_d_ms[id] / 1000;
    lag[k] = l > 0 ? l : 0;
    real base = m.servo_tau_ms / 1000 > (real)1e-4 ? m.servo_tau_ms / 1000 : (real)1e-4;
    real t = base + m.servo_tau_d_ms[id] / 1000;
    tau[k] = t > (real)1e-4 ? t : (real)1e-4;
    sag[k] = k >= engine::shoulder(0) ? m.sag_deg_per_kgcm * m.servo_give[id] : 0;
  }
  const real k_n = m.contact.stiffness_g_s2, c_n = m.contact.damping_g_s;
  const real grams = m.total_g();

  real q[kJoints], qd[kJoints], defl[kJoints] = {}, load_avg[kJoints] = {};
  for (int k = 0; k < kJoints; k++) {
    q[k] = start.a[k];
    qd[k] = q[k] + p.offset_deg[k];
  }
  // in the attitude he starts in, his lowest point just touching
  Shape now, asked_shape;
  Lump lump[kAllLumps];
  shape_of(p, qd, &now, lump);
  M3 R = kEye;
  if (ask.R0 != nullptr) memcpy(R.m, ask.R0, sizeof R.m);
  V3 x;
  {
    real low = (real)1e18;
    for (int i = 0; i < kSimPoints; i++)
      if (now.on >> i & 1) low = fmin(low, (R * (now.p[i] - now.c)).z - now.r[i]);
    x = {ask.R0 != nullptr ? 0 : now.c.x, ask.R0 != nullptr ? 0 : now.c.y, -low};
  }
  V3 v = {0, 0, 0}, w = {0, 0, 0};
  bool held[kSimPoints] = {};
  real ax[kSimPoints] = {}, ay[kSimPoints] = {};  // each contact's anchor on the floor
  // the points' and the centre of mass's velocity in the body frame, from the commanded joints
  bool have_prev = false, have_h = false;
  V3 p_prev[kSimPoints], c_prev = {0, 0, 0}, pdot[kSimPoints] = {}, cdot = {0, 0, 0};
  V3 lump_prev[kAllLumps], h_prev = {0, 0, 0}, inner = {0, 0, 0};
  bool have_lumps = false;
  V3 P[kSimPoints], c = now.c;

  const double t0 = -(double)ask.settle_s;
  const double t_end = ask.t_end < 0 ? (double)sent.size() * kTick : (double)ask.t_end;
  const long steps = lrint((t_end - t0) / kDt);
  double next_sample = t0, over_since = -1;
  uint64_t was_on = 0;
  Gates gates(ask, m);
  int board_tick = -1, board_tripod = 0;
  real board_prev[2] = {};
  for (long step = 0; step < steps; step++) {
    const double t = t0 + step * kDt;
    if (ask.board != nullptr && t >= -1e-9) {
      int tk = (int)floor(t / kTick + 1e-9);
      if (tk != board_tick) {  // the IMU's reading now, the joints the board sends from it
        const Imu reads = imu_of(m, R, w);
        real imu[4] = {-reads.nose_up, reads.roll, 0, 0};
        if (board_tick >= 0) {
          imu[2] = (imu[0] - board_prev[0]) / (real)kTick;
          imu[3] = (imu[1] - board_prev[1]) / (real)kTick;
        }
        board_tick = tk;
        board_prev[0] = imu[0];
        board_prev[1] = imu[1];
        Row r = {};
        ask.board(ask.board_ctx, tk, imu, r.a, &board_tripod);
        to_reach(m, &r);
        while (tk >= (int)sent.size()) {
          Row last = sent.back();
          sent.push_back(last);
          sch.frame.push_back(-2);
        }
        sent[tk] = r;
      }
    }
    if (gates.next < ask.gates.size() && t >= 0) {
      int tk = (int)floor(t / kTick);
      gates.telemetry(t, tk, sch, imu_of(m, R, w));
      gates.step(t, tk, &sch, &out.events);
    }
    // each servo: the command its dead time ago, through its first-order response
    for (int k = 0; k < kJoints; k++) {
      int tk = (int)floor((t - (double)lag[k]) / kTick);
      real u = tk < 0 ? start.a[k] : sent[tk < (int)sent.size() ? tk : (int)sent.size() - 1].a[k];
      q[k] += (u - q[k]) * ((real)kDt / tau[k]);
    }
    const int phase = (int)(step % kKinEvery);
    if (phase == 0) {
      real qc[kJoints];
      for (int k = 0; k < kJoints; k++) {
        qc[k] = q[k] + p.offset_deg[k];
        qd[k] = q[k] + defl[k] + p.offset_deg[k];
      }
      shape_of(p, qd, &now, lump);
      shape_of(p, qc, &asked_shape, lump);
      constexpr real per = (real)(1 / (kDt * kKinEvery));
      if (have_prev) {
        for (int i = 0; i < kSimPoints; i++) pdot[i] = (asked_shape.p[i] - p_prev[i]) * per;
        cdot = (asked_shape.c - c_prev) * per;
      }
      if (p.lying) {  // what the frame turns by to keep the whole robot's when a leg, the head or the tail swings
        if (have_lumps) {
          V3 h = {0, 0, 0};
          for (int i = 0; i < kAllLumps; i++)
            h = h + cross(lump[i].at - asked_shape.c, (lump[i].at - lump_prev[i]) * per - cdot) * lump[i].g;
          if (have_h) inner = (h - h_prev) * -per;
          h_prev = h;
          have_h = true;
        }
        for (int i = 0; i < kAllLumps; i++) lump_prev[i] = lump[i].at;
        have_lumps = true;
      }
      memcpy(p_prev, asked_shape.p, sizeof p_prev);
      c_prev = asked_shape.c;
      have_prev = true;
    }
    const real along = phase * (real)kDt;
    for (int i = 0; i < kSimPoints; i++) P[i] = now.p[i] + pdot[i] * along;
    c = now.c + cdot * along;

    // the floor's push on each point
    V3 F[kSimPoints], total = {0, 0, 0}, torque = {0, 0, 0};
    real z[kSimPoints], asked[kSimPoints];
    for (int i = 0; i < kSimPoints; i++) {
      F[i] = {0, 0, 0};
      asked[i] = z[i] = 0;
      if (!(now.on >> i & 1) && i >= engine::kPoints) continue;
      V3 rel = R * (P[i] - c);
      V3 at = x + rel;
      z[i] = at.z - now.r[i];
      if (!(now.on >> i & 1)) continue;
      if (z[i] >= 0) {
        held[i] = false;
        continue;
      }
      V3 vel = v + cross(w, rel) + R * (pdot[i] - cdot);
      real N = -k_n * z[i] - c_n * vel.z;
      if (N <= 0) {
        held[i] = false;
        continue;
      }
      if (!held[i]) {
        held[i] = true;
        ax[i] = at.x;
        ay[i] = at.y;
      }
      real fx = -k_n * (at.x - ax[i]) - c_n * vel.x, fy = -k_n * (at.y - ay[i]) - c_n * vel.y;
      real f = hypot(fx, fy), most = p.mu[i] * N;
      asked[i] = f / N;
      if (f > most) {
        fx *= most / f;
        fy *= most / f;
        real nx = at.x + fx / k_n, ny = at.y + fy / k_n;
        out.slid[i] += hypot(nx - ax[i], ny - ay[i]);
        ax[i] = nx;
        ay[i] = ny;
      }
      F[i] = {fx, fy, N};
      total = total + F[i];
      torque = torque + cross(rel, F[i]);
    }

    M3 I;
    memcpy(I.m, now.I, sizeof I.m);
    M3 Iw = R * I * transposed(R);
    V3 rhs = torque - cross(w, Iw * w) + R * inner;
    double A[3][3], b[3] = {rhs.x, rhs.y, rhs.z}, al[3] = {0, 0, 0};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) A[i][j] = Iw.m[i][j];
    planner::solve3(A, b, al);
    v = v + (total * (1 / grams) + V3{0, 0, -kG}) * (real)kDt;
    w = w + V3{(real)al[0], (real)al[1], (real)al[2]} * (real)kDt;
    x = x + v * (real)kDt;
    R = turned(w, (real)kDt) * R;
    if (step % 200 == 0) R = squared_up(R);

    // the load on each leg servo from its leg's contacts (the virtual work), and what the joint gives under it
    if (phase == 0) {
      real load[kJoints] = {};
      for (int leg = 0; leg < kLegs; leg++) {
        const V3 &ff = F[engine::kFootLF + leg], &fk = F[engine::kKneeLF + leg];
        if (ff.z == 0 && fk.z == 0) continue;
        V3 foot_sh, foot_kn, knee_sh;
        foot_moves(m, qd, leg, &foot_sh, &foot_kn, &knee_sh);
        V3 bf = tmul(R, ff), bk = tmul(R, fk);
        load[engine::shoulder(leg)] = degrees(dot(bf, foot_sh) + dot(bk, knee_sh)) / kGmmPerKgCm;
        load[engine::knee(leg)] = degrees(dot(bf, foot_kn)) / kGmmPerKgCm;
      }
      constexpr real dt2 = (real)(kDt * kKinEvery);
      for (int k = 0; k < kJoints; k++) {
        if (t >= 0) {
          load_avg[k] += (load[k] - load_avg[k]) * (dt2 / kLoadOver);
          if (fabs(load_avg[k]) > out.torque[k]) {
            out.torque[k] = fabs(load_avg[k]);
            out.torque_t[k] = t;
          }
        }
        real give = load[k] * sag[k];
        give = give < -kMostGive ? -kMostGive : give > kMostGive ? kMostGive : give;
        defl[k] += (give - defl[k]) * (dt2 / tau[k]);
      }
    }
    if (t < next_sample - 1e-9) continue;
    next_sample += kSample;
    if (t < 0) continue;

    real pitch, roll;
    attitude(R, &pitch, &roll);
    int tk = (int)floor(t / kTick);
    int f = tk < (int)sch.frame.size() ? sch.frame[tk] : -2;
    uint64_t on = 0;
    for (int i = 0; i < kSimPoints; i++)
      if (F[i].z > kCarriesG * kG) on |= (uint64_t)1 << i;
    out.t.push_back(t);
    const Imu imu = imu_of(m, R, w);
    out.nose_up.push_back(imu.nose_up);
    out.roll.push_back(imu.roll);
    out.frame.push_back(f);
    out.contacts.push_back(on);
    out.up.insert(out.up.end(), {R.m[2][0], R.m[2][1], R.m[2][2]});
    out.gyro.insert(out.gyro.end(), {imu.rate_pitch, imu.rate_roll, imu.rate_yaw});
    for (int k = 0; k < kJoints; k++) out.servo.push_back(fabs(load_avg[k]));
    for (int i = 0; i < kSimPoints; i++) {
      out.load.push_back(F[i].z / kG);
      out.grip.push_back(asked[i]);
      out.clear.push_back(z[i]);
    }
    if (on != was_on) out.events.push_back({t, kContact, 0, 0, 0, was_on & ~on, on & ~was_on});
    was_on = on;
    bool tripod = board_tripod != 0;
    if (ask.board == nullptr)
      tripod = f >= 0 && (ask.tripod >> f & 1) && (tk >= sch.hold_from[f] || (f > 0 && (ask.tripod >> (f - 1) & 1)));
    if (fabs(pitch) > (tripod ? m.fall.tripod_pitch_deg : m.fall.deg) || fabs(roll) > m.fall.deg) {
      if (over_since < 0) over_since = t;
      if (out.fell_t < 0 && t - over_since >= m.fall.after_s) {
        out.fell_t = t;
        out.events.push_back({t, kFell, 0, 0, 0, 0, 0});
      }
    } else {
      over_since = -1;
    }
    if (out.over_t < 0) {
      uint64_t bad = on & ~(uint64_t)engine::kNotOver;
      for (int leg = 0; leg < 2; leg++)
        if (z[engine::kHipLF + leg] < 0) bad |= (uint64_t)1 << (engine::kHipLF + leg);
      if (bad != 0 || out.fell_t >= 0) {
        out.over_t = t;
        out.over_what = bad != 0 ? __builtin_ctzll(bad) : -1;
      }
    }
  }
  return out;
}

}  // namespace sim
}  // namespace kilo
