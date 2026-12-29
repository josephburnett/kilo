#include "planner/model.h"

namespace kilo {
namespace planner {

// Every field from the numbers: the one place that says which is which.
template <int N, class T>
static void copy(real (&to)[N], const T (&from)[N]) {
  for (int i = 0; i < N; i++) to[i] = (real)from[i];
}
BodyModel::BodyModel(const ModelNumbers& n) {
  l1_mm = (real)n.params.leg_l1_mm;
  l2_mm = (real)n.params.leg_l2_mm;
  foot_r_mm = (real)n.model.foot_r_mm;
  length_mm = (real)n.params.leg_lb_mm;
  track_mm = (real)n.params.leg_w_mm;
  stand_com_x_mm = (real)n.model.stand_com_x_mm;
  body = {(real)n.model.body_mass[0], (real)n.model.body_mass[1], (real)n.model.body_mass[2], (real)n.model.body_mass[3]};
  battery = {(real)n.model.battery_mass[0], (real)n.model.battery_mass[1], (real)n.model.battery_mass[2], (real)n.model.battery_mass[3]};
  pi = {(real)n.model.pi_mass[0], (real)n.model.pi_mass[1], (real)n.model.pi_mass[2], (real)n.model.pi_mass[3]};
  upper_leg_g = (real)n.model.upper_leg_g;
  upper_leg_at = (real)n.model.upper_leg_at;
  lower_leg_g = (real)n.model.lower_leg_g;
  lower_leg_at = (real)n.model.lower_leg_at;
  servo_lag_ms = (real)n.model.servo_lag_ms;
  servo_tau_ms = (real)n.model.servo_tau_ms;
  slew_deg_per_tick = (real)n.params.slew_max_a16 / 16;
  reach_frac = (real)n.model.reach_frac;
  knee_max_deg = (real)n.model.knee_max_deg;
  com_dx_mm = (real)n.model.correction.com_dx_mm;
  com_dy_mm = (real)n.model.correction.com_dy_mm;
  com_dz_mm = (real)n.model.correction.com_dz_mm;
  imu_pitch_deg = (real)n.model.correction.imu_pitch_deg;
  imu_roll_deg = (real)n.model.correction.imu_roll_deg;
  tripod_lean_deg = (real)n.model.correction.tripod_lean_deg;
  copy(leg_dz_mm, n.model.correction.leg_dz_mm);
  tail.pivot_x = (real)n.model.tail.pivot_x_mm;
  tail.pivot_z = (real)n.model.tail.pivot_z_mm;
  tail.len = (real)n.model.tail.len_mm;
  tail.droop_deg = (real)n.model.tail.droop_deg;
  tail.axis_deg = (real)n.model.tail.axis_deg;
  tail.sign = (real)n.model.tail.sign;
  tail.g = (real)n.model.tail.g;
  tail.com_frac = (real)n.model.tail.com_frac;
  tail.servo_kgcm = (real)n.model.tail.servo_kgcm;
  tail.mu = (real)n.model.tail.mu;
  outline.rear_x = (real)n.model.outline.rear_x_mm;
  outline.belly_z = (real)n.model.outline.belly_z_mm;
  outline.haunch_z = (real)n.model.outline.haunch_z_mm;
  outline.back_z = (real)n.model.outline.back_z_mm;
  outline.pi_rear_x = (real)n.model.outline.pi_rear_x_mm;
  outline.pi_top_z = (real)n.model.outline.pi_top_z_mm;
  outline.nose_x = (real)n.model.outline.nose_x_mm;
  outline.nose_z = (real)n.model.outline.nose_z_mm;
  outline.half_width = (real)n.model.outline.half_width_mm;
  outline.hip_r = (real)n.model.outline.hip_r_mm;
  outline.knee_r = (real)n.model.outline.knee_r_mm;
  outline.top_half_width = (real)n.model.outline.top_half_width_mm;
  outline.floor_mu = (real)n.model.outline.floor_mu;
  copy(frame_box_mm, n.model.inertia.frame_box_mm);
  contact.foot_mu = (real)n.model.contact.foot_mu;
  contact.stiffness_g_s2 = (real)n.model.contact.stiffness_g_s2;
  contact.damping_g_s = (real)n.model.contact.damping_g_s;
  head.neck_x_mm = (real)n.model.head.neck_x_mm;
  head.neck_z_mm = (real)n.model.head.neck_z_mm;
  head.len_mm = (real)n.model.head.len_mm;
  head.half_width_mm = (real)n.model.head.half_width_mm;
  head.pan_sign = (real)n.model.head.pan_sign;
  head.ear_x_mm = (real)n.model.head.ear_x_mm;
  head.ear_z_mm = (real)n.model.head.ear_z_mm;
  head.chin_z_mm = (real)n.model.head.chin_z_mm;
  head.g = (real)n.model.head.g;
  head.com_x_mm = (real)n.model.head.com_x_mm;
  head.com_z_mm = (real)n.model.head.com_z_mm;
  copy(czp, n.model.servo.czp);
  copy(servo_dir, n.model.servo.dir);
  a2p_x1000 = (real)n.model.servo.a2p_x1000;
  b_us = (real)n.model.servo.b_us;
  copy(pulse_us, n.model.servo.pulse_us);
  hold_kgcm = (real)n.model.servo.hold_kgcm;
  probe_step_s = (real)n.model.servo.probe_step_s;
  copy(servo_lag_d_ms, n.model.correction.servo_lag_d_ms);
  copy(servo_tau_d_ms, n.model.correction.servo_tau_d_ms);
  copy(servo_give, n.model.correction.servo_give);
  steer_frac[0] = (real)n.model.travel.walk_steer_frac;
  steer_frac[1] = (real)n.model.travel.trot_steer_frac;
  steer_frac[2] = (real)n.model.travel.crawl_steer_frac;
  turn_frac[0] = (real)n.model.travel.walk_turn_frac;
  turn_frac[1] = (real)n.model.travel.trot_turn_frac;
  turn_frac[2] = (real)n.model.travel.crawl_turn_frac;
  yaw_dps[0] = (real)n.model.travel.walk_yaw_dps;
  yaw_dps[1] = (real)n.model.travel.trot_yaw_dps;
  yaw_dps[2] = (real)n.model.travel.crawl_yaw_dps;
  turn_yaw_dps[0] = (real)n.model.travel.walk_turn_yaw_dps;
  turn_yaw_dps[1] = (real)n.model.travel.trot_turn_yaw_dps;
  turn_yaw_dps[2] = (real)n.model.travel.crawl_turn_yaw_dps;
  ground_frac[0] = (real)n.model.travel.walk_ground_frac;
  ground_frac[1] = (real)n.model.travel.trot_ground_frac;
  ground_frac[2] = (real)n.model.travel.crawl_ground_frac;
  leg_stiffness_g_s2 = (real)n.model.sway.leg_stiffness_g_s2;
  leg_damping_g_s = (real)n.model.sway.leg_damping_g_s;
  stop.walk_decel_mm_s2 = (double)n.model.travel.walk_stop_decel_mm_s2;
  stop.trot_decel_mm_s2 = (double)n.model.travel.trot_stop_decel_mm_s2;
  stop.slack_mm = (double)n.model.travel.stop_slack_mm;
  stop.crawl_mm = (double)n.model.travel.crawl_stop_mm;
  balance.kp_q8 = (uint8_t)n.balance.kp_q8;
  balance.kd_ms = (uint8_t)n.balance.kd_ms;
  balance.deadband_deg = (uint8_t)n.balance.deadband_deg;
  balance.max_corr_deg = (uint8_t)n.balance.max_corr_deg;
  balance.slew_deg_per_tick = (int)n.balance.slew_deg_per_tick;
  balance.lowpass_shift = (int)n.balance.lowpass_shift;
  fall.deg = (int)n.fall.deg;
  fall.tripod_pitch_deg = (int)n.fall.tripod_pitch_deg;
  fall.still_dps = (int)n.fall.still_dps;
  fall.after_s = n.fall.samples * KILO_TICK_MS / 1000.0;
  on_back_pitch_deg = (real)n.model.lying.on_back_pitch_deg;
  on_back_roll_deg = (real)n.model.lying.on_back_roll_deg;
  link_ms = (int)n.model.servo.link_ms;
  leg_clear_mm = (real)n.model.outline.leg_clear_mm;
  rear_shank_mm = (real)n.model.moves.rear_shank_mm;
  sag_deg_per_kgcm = (real)n.model.correction.sag_deg_per_kg_cm;
  stance_h_256 = (int)n.gait.stance_h_256;
  xfade_ticks = (uint8_t)n.params.xfade_ticks;
  gaits.fill(n.loops.gaits);
  walk.fill(n.loops.walk);
  heading.fill(n.loops.heading);
  righting.fill(n.loops.righting);
  feed.fill(n.loops.feed);
  posture_ticks = (int)n.params.posture_ticks;
  watch.fill(n.loops.watch);
  rear_up.fill(n.loops.rear_up);
  wash_face.fill(n.loops.wash_face);
  pee.fill(n.loops.pee);
  stretch.fill(n.loops.stretch);
  change.fill(n.loops.change);
  foresee.fill(n.loops.foresee);
  tricks.fill(n.loops.tricks);
  sim.fill(n.loops.sim);
  measure.fill(n.loops.measure);
}

real BodyModel::total_g() const {
  return body.grams + battery.grams + pi.grams + 4 * (upper_leg_g + lower_leg_g);
}

V2 BodyModel::hip(int leg) const {
  return {kFront[leg] ? length_mm / 2 : -length_mm / 2, kLeft[leg] ? track_mm / 2 : -track_mm / 2};
}

void BodyModel::reach(int id, real zero, real lo_limit, real hi_limit, real* lo, real* hi) const {
  *lo = lo_limit;
  *hi = hi_limit;
  real d = servo_dir[id & 15];
  if (d == 0 || a2p_x1000 <= 0) return;
  // the joint angles at the pulse range's ends (calibration.angle_window)
  real s_lo = (pulse_us[0] - b_us) * 1000 / a2p_x1000, s_hi = (pulse_us[1] - b_us) * 1000 / a2p_x1000;
  real a = (s_lo - zero) * d, b = (s_hi - zero) * d;
  *lo = m_max(*lo, m_min(a, b));
  *hi = m_min(*hi, m_max(a, b));
}

real BodyModel::min_reach_mm() const {
  real c = m_cos(radians(knee_max_deg));
  return m_sqrt(l1_mm * l1_mm + l2_mm * l2_mm + 2 * l1_mm * l2_mm * c);
}

bool BodyModel::reachable(real x, real z) const {
  real d = m_sqrt(x * x + z * z);
  return min_reach_mm() - (real)1e-6 <= d && d <= reach_mm() + (real)1e-6 && z > 0;
}

void BodyModel::ik(int leg, real x, real z, real* t1, real* t2) const {
  real l1 = l1_mm, l2 = l2_mm;
  real d = m_sqrt(x * x + z * z);
  d = m_min(m_max(d, min_reach_mm()), reach_mm());
  real c = (d * d - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  c = m_min((real)1.0, m_max((real)-1.0, c));
  real s = m_sqrt((real)1.0 - c * c) * (kFront[leg] ? (real)1.0 : (real)-1.0);
  *t2 = m_atan2(s, c);
  *t1 = m_atan2(x, z) - m_atan2(l2 * s, l1 + l2 * c);
}

void BodyModel::fk(real t1, real t2, real* x, real* z) const {
  *x = l1_mm * m_sin(t1) + l2_mm * m_sin(t1 + t2);
  *z = l1_mm * m_cos(t1) + l2_mm * m_cos(t1 + t2);
}

V3 BodyModel::com(const real xs[kLegs], const real zs[kLegs]) const {
  real m = body.grams + battery.grams + pi.grams;
  real sx = body.grams * body.x + battery.grams * battery.x + pi.grams * pi.x;
  real sy = body.grams * body.y + battery.grams * battery.y + pi.grams * pi.y;
  real sz = body.grams * body.z + battery.grams * battery.z + pi.grams * pi.z;
  real mu = upper_leg_g, ml = lower_leg_g;
  for (int leg = 0; leg < kLegs; leg++) {
    V2 h = hip(leg);
    real t1, t2;
    ik(leg, xs[leg], zs[leg], &t1, &t2);
    real kx = l1_mm * m_sin(t1), kz = l1_mm * m_cos(t1);  // knee, z down
    real fx = xs[leg], fz = zs[leg];
    real ux = kx * upper_leg_at, uz = kz * upper_leg_at;
    real lx = kx + (fx - kx) * lower_leg_at, lz = kz + (fz - kz) * lower_leg_at;
    sx += mu * (h.x + ux) + ml * (h.x + lx);
    sy += (mu + ml) * h.y;
    sz -= mu * uz + ml * lz;
    m += mu + ml;
  }
  return {sx / m + com_dx_mm, sy / m + com_dy_mm, sz / m + com_dz_mm};
}

V3 BodyModel::stance_com(int h_256) const {
  const real xs[kLegs] = {0, 0, 0, 0};
  const real z = stance_height(h_256);
  const real zs[kLegs] = {z, z, z, z};
  V3 c = com(xs, zs);
  return {c.x, c.y, z + foot_r_mm + c.z};
}

void plane_coeffs(real pitch_deg, real roll_deg, real* a, real* b) {
  real p = radians(pitch_deg), r = radians(roll_deg);
  *a = m_tan(p) / m_cos(r);
  *b = m_tan(r);
}

Attitude attitude_of(real a, real b) {
  real roll = m_atan(b);
  return {degrees(m_atan(a * m_cos(roll))), degrees(roll)};
}

void leg_lengths(const BodyModel& m, const real xs[kLegs], real height, real pitch_deg, real roll_deg,
                 real zs[kLegs]) {
  real a, b;
  plane_coeffs(pitch_deg, roll_deg, &a, &b);
  real tot = 0;
  for (int leg = 0; leg < kLegs; leg++) {
    V2 h = m.hip(leg);
    zs[leg] = -a * (h.x + xs[leg]) - b * h.y;
    tot += zs[leg];
  }
  real off = height - tot / 4;
  for (int leg = 0; leg < kLegs; leg++) zs[leg] += off;
}

bool solve3(const double m[3][3], const double v[3], double x[3]) {
  double a = m[0][0], b = m[0][1], c = m[0][2];
  double d = m[1][0], e = m[1][1], f = m[1][2];
  double g = m[2][0], h = m[2][1], i = m[2][2];
  double det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (d_fabs(det) < 1e-12) return false;
  x[0] = (v[0] * (e * i - f * h) - b * (v[1] * i - f * v[2]) + c * (v[1] * h - e * v[2])) / det;
  x[1] = (a * (v[1] * i - f * v[2]) - v[0] * (d * i - f * g) + c * (d * v[2] - v[1] * g)) / det;
  x[2] = (a * (e * v[2] - v[1] * h) - b * (d * v[2] - v[1] * g) + v[0] * (d * h - e * g)) / det;
  return true;
}

Attitude fit_attitude(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], uint8_t support,
                      Attitude prev, double reg) {
  real a0r, b0r;
  plane_coeffs(prev.pitch, prev.roll, &a0r, &b0r);
  double a0 = a0r, b0 = b0r;
  // unknowns (a, b, H): a X + b Y - H = -(z + r); normal equations + reg on a, b
  double saa = 0, sab = 0, sah = 0, sbb = 0, sbh = 0, shh = 0;
  double ra = 0, rb = 0, rh = 0;
  double r = m.foot_r_mm;
  for (int leg = 0; leg < kLegs; leg++) {
    if (!(support >> leg & 1)) continue;
    V2 h = m.hip(leg);
    double X = (double)h.x + (double)xs[leg], Y = h.y;
    double t = -((double)zs[leg] + r);
    saa += X * X;
    sab += X * Y;
    sah -= X;
    sbb += Y * Y;
    sbh -= Y;
    shh += 1.0;
    ra += X * t;
    rb += Y * t;
    rh -= t;
  }
  saa += reg;
  sbb += reg;
  ra += reg * a0;
  rb += reg * b0;
  if (shh == 0) return prev;
  const double mat[3][3] = {{saa, sab, sah}, {sab, sbb, sbh}, {sah, sbh, shh}};
  const double v[3] = {ra, rb, rh};
  double sol[3];
  if (!solve3(mat, v, sol)) return prev;
  return attitude_of((real)sol[0], (real)sol[1]);
}

void rotation(real pitch_deg, real roll_deg, real R[3][3]) {
  real t = radians(pitch_deg), f = radians(roll_deg);
  real ct = m_cos(t), st = m_sin(t), cf = m_cos(f), sf = m_sin(f);
  R[0][0] = ct;
  R[0][1] = -st * sf;
  R[0][2] = st * cf;
  R[1][0] = 0;
  R[1][1] = cf;
  R[1][2] = sf;
  R[2][0] = -st;
  R[2][1] = -ct * sf;
  R[2][2] = ct * cf;
}

static V3 rot(const real R[3][3], real x, real y, real z) {
  return {R[0][0] * x + R[0][1] * y + R[0][2] * z, R[1][0] * x + R[1][1] * y + R[1][2] * z,
          R[2][0] * x + R[2][1] * y + R[2][2] * z};
}

void world_points(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], real pitch_deg, real roll_deg,
                  V3* com, V3 feet[kLegs]) {
  real R[3][3];
  rotation(pitch_deg, roll_deg, R);
  V3 c = m.com(xs, zs);
  *com = rot(R, c.x, c.y, c.z);
  for (int leg = 0; leg < kLegs; leg++) {
    V2 h = m.hip(leg);
    feet[leg] = rot(R, h.x + xs[leg], h.y, -(zs[leg] + m.foot_r_mm));
  }
}

// To 6 decimals, for the hull's de-duplication.
static real round6(real v) {
  double s = (double)v * 1e6;
  int64_t i = (int64_t)s;
  if ((double)i > s) i--;
  double d = s - (double)i;
  if (d > 0.5 || (d == 0.5 && (i & 1))) i++;
  return (real)((double)i / 1e6);
}

static real cross(V2 o, V2 a, V2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }

int hull(const V2* in, int n, V2 out[kLegs]) {
  // sorted(set(rounded points))
  V2 pts[kLegs];
  int np = 0;
  for (int i = 0; i < n && np < kLegs; i++) {
    V2 p = {round6(in[i].x), round6(in[i].y)};
    bool dup = false;
    for (int j = 0; j < np; j++) dup = dup || (pts[j].x == p.x && pts[j].y == p.y);
    if (!dup) pts[np++] = p;
  }
  for (int i = 1; i < np; i++)  // insertion sort by (x, y)
    for (int j = i; j > 0 && (pts[j].x < pts[j - 1].x || (pts[j].x == pts[j - 1].x && pts[j].y < pts[j - 1].y));
         j--) {
      V2 t = pts[j];
      pts[j] = pts[j - 1];
      pts[j - 1] = t;
    }
  if (np <= 2) {
    for (int i = 0; i < np; i++) out[i] = pts[i];
    return np;
  }
  V2 lower[kLegs + 1], upper[kLegs + 1];
  int nl = 0, nu = 0;
  for (int i = 0; i < np; i++) {
    while (nl >= 2 && cross(lower[nl - 2], lower[nl - 1], pts[i]) <= (real)1e-9) nl--;
    lower[nl++] = pts[i];
  }
  for (int i = np - 1; i >= 0; i--) {
    while (nu >= 2 && cross(upper[nu - 2], upper[nu - 1], pts[i]) <= (real)1e-9) nu--;
    upper[nu++] = pts[i];
  }
  int k = 0;
  for (int i = 0; i < nl - 1; i++) out[k++] = lower[i];
  for (int i = 0; i < nu - 1 && k < kLegs; i++) out[k++] = upper[i];
  return k;
}

static real seg_dist(V2 p, V2 a, V2 b) {
  real dx = b.x - a.x, dy = b.y - a.y;
  real L2 = dx * dx + dy * dy;
  real t = L2 == 0 ? (real)0.0 : m_max((real)0.0, m_min((real)1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / L2));
  real ex = p.x - a.x - t * dx, ey = p.y - a.y - t * dy;
  return m_sqrt(ex * ex + ey * ey);
}

real margin(V2 p, const V2* poly, int n) {
  if (n == 0) return -m_inf();
  if (n == 1) {
    real dx = p.x - poly[0].x, dy = p.y - poly[0].y;
    return -m_sqrt(dx * dx + dy * dy);
  }
  if (n == 2) return -seg_dist(p, poly[0], poly[1]);
  bool inside = true;
  real best = m_inf();
  for (int i = 0; i < n; i++) {
    V2 a = poly[i], b = poly[(i + 1) % n];
    real ex = b.x - a.x, ey = b.y - a.y;
    real L = m_sqrt(ex * ex + ey * ey);
    real d = (ex * (p.y - a.y) - ey * (p.x - a.x)) / L;  // left of a->b (inside for CCW) is +
    if (d < 0) inside = false;
    best = m_min(best, d);
  }
  if (inside) return best;
  real near = m_inf();
  for (int i = 0; i < n; i++) near = m_min(near, seg_dist(p, poly[i], poly[(i + 1) % n]));
  return -near;
}

real stability(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], uint8_t support, real pitch_deg,
               real roll_deg) {
  V3 com, feet[kLegs];
  world_points(m, xs, zs, pitch_deg, roll_deg, &com, feet);
  V2 pts[kLegs], poly[kLegs];
  int n = 0;
  for (int leg = 0; leg < kLegs; leg++)
    if (support >> leg & 1) pts[n++] = {feet[leg].x, feet[leg].y};
  int k = hull(pts, n, poly);
  return margin({com.x, com.y}, poly, k);
}

}  // namespace planner
}  // namespace kilo
