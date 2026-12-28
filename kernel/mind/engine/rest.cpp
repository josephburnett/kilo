#include "engine/rest.h"
#include "tricks/model.h"
#include "engine/work.h"

namespace kilo {
namespace engine {

using planner::degrees;
using planner::kFront;
using planner::kLeft;
using planner::kLegs;
using planner::kPi;
using planner::m_atan2;
using planner::m_cos;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::m_sin;
using planner::m_sqrt;
using planner::radians;

namespace {

const int8_t kLimits[16][2] = KILO_JOINT_LIMITS_INIT;
constexpr real kTouchMm = kBuilt.loops.foresee.touch_mm;  // a point this close to the floor touches it
constexpr int kMaxTopples = 40;

const char* const kNames[kPoints] = {
    "lf_foot", "rf_foot", "rb_foot", "lb_foot", "lf_knee", "rf_knee", "rb_knee", "lb_knee", "lf_hip", "rf_hip",
    "rb_hip",  "lb_hip",  "tail",    "haunch_l", "haunch_r", "belly_l", "belly_r", "back_l", "back_r", "pi_l",
    "pi_r",    "nose_l",  "nose_r",  "top_l",   "top_r"};

real asin_(real x) {
  x = m_max((real)-1, m_min((real)1, x));
  return m_atan2(x, m_sqrt(m_max((real)0, 1 - x * x)));
}
real acos_(real x) {
  x = m_max((real)-1, m_min((real)1, x));
  return m_atan2(m_sqrt(m_max((real)0, 1 - x * x)), x);
}

V3 mul(const real R[3][3], V3 p) {
  return {R[0][0] * p.x + R[0][1] * p.y + R[0][2] * p.z, R[1][0] * p.x + R[1][1] * p.y + R[1][2] * p.z,
          R[2][0] * p.x + R[2][1] * p.y + R[2][2] * p.z};
}

void matmul(const real A[3][3], const real B[3][3], real C[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}

// Body -> world for a nose-up pitch and a left-down roll (Rx(roll) Ry(pitch)).
void rot(real pitch, real roll, real R[3][3]) {
  real p = radians(pitch), r = radians(roll);
  real cp = m_cos(p), sp = m_sin(p), cr = m_cos(r), sr = m_sin(r);
  const real Ry[3][3] = {{cp, 0, -sp}, {0, 1, 0}, {sp, 0, cp}};
  const real Rx[3][3] = {{1, 0, 0}, {0, cr, sr}, {0, -sr, cr}};
  matmul(Rx, Ry, R);
}

// Rodrigues: a turn of ang about the unit axis a.
void axis_rot(V3 a, real ang, real R[3][3]) {
  real s = m_sin(ang), c = 1 - m_cos(ang);
  const real K[3][3] = {{0, -a.z, a.y}, {a.z, 0, -a.x}, {-a.y, a.x, 0}};
  real K2[3][3];
  matmul(K, K, K2);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) R[i][j] = (i == j ? (real)1 : (real)0) + s * K[i][j] + c * K2[i][j];
}

// The tail's point frac of the way from its pivot to its tip at servo angle tail.
V3 tail_point(const BodyModel& m, real tail, real frac) {
  const BodyModel::Tail& t = m.tail;
  real ax = -m_cos(radians(t.axis_deg)), az = m_sin(radians(t.axis_deg));
  real dx = -m_cos(radians(t.droop_deg)), dz = -m_sin(radians(t.droop_deg));
  real ca = ax * dx + az * dz;
  real sa = m_sqrt(m_max((real)0, 1 - ca * ca));
  real ux = (dx - ca * ax) / sa, uz = (dz - ca * az) / sa;
  real s = radians(t.sign * tail);
  real r = t.len * frac, c = r * ca, w = r * sa;
  return {t.pivot_x + c * ax + w * m_cos(s) * ux, w * m_sin(s), t.pivot_z + c * az + w * m_cos(s) * uz};
}

// A leg's shoulder axle, knee and foot centre (each leg at its own side).
void leg_points(const BodyModel& m, Servos s, const Joints& j, int leg, V3* h, V3* k, V3* f) {
  real sh = applied(m, s, shoulder(leg), j.a[shoulder(leg)]);
  real kn = applied(m, s, knee(leg), j.a[knee(leg)]);
  real hx = kFront[leg] ? m.length_mm / 2 : -m.length_mm / 2;
  real y = kLeft[leg] ? m.track_mm / 2 : -m.track_mm / 2;
  real t1 = radians(-sh);
  real t2 = kFront[leg] ? radians(90 - kn) : radians(-kn - 90);
  real kx = hx + m.l1_mm * m_sin(t1), kz = -m.l1_mm * m_cos(t1);
  *h = {hx, y, 0};
  *k = {kx, y, kz};
  *f = {kx + m.l2_mm * m_sin(t1 + t2), y, kz - m.l2_mm * m_cos(t1 + t2)};
}

}  // namespace

void body_points(const BodyModel& m, Servos s, const Joints& j, V3 p[kPoints], real r[kPoints]) {
  for (int leg = 0; leg < kLegs; leg++) {
    leg_points(m, s, j, leg, &p[kHipLF + leg], &p[kKneeLF + leg], &p[kFootLF + leg]);
    r[kFootLF + leg] = m.foot_r_mm;
    r[kKneeLF + leg] = m.outline.knee_r;
    r[kHipLF + leg] = m.outline.hip_r;
  }
  p[kTailTip] = tail_point(m, applied(m, s, kTailJ, j.a[kTailJ]), 1);
  r[kTailTip] = 0;
  const BodyModel::Outline& o = m.outline;
  real w = o.half_width;
  for (int side = 0; side < 2; side++) {
    real y = side == 0 ? w : -w;
    real yt = side == 0 ? o.top_half_width : -o.top_half_width;  // the top edges he rolls over
    p[kHaunchL + side] = {o.rear_x, y, o.haunch_z};
    p[kBellyL + side] = {m.length_mm / 2, y, o.belly_z};
    p[kBackL + side] = {o.rear_x, y, o.back_z};
    p[kPiL + side] = {o.pi_rear_x, yt, o.pi_top_z};
    p[kNoseL + side] = {o.nose_x, y * (real)0.5, o.nose_z};
    p[kTopL + side] = {m.length_mm / 2, yt, o.pi_top_z};
  }
  for (int i = kHaunchL; i < kPoints; i++) r[i] = 0;
}

namespace {

struct HullPt {
  real x, y;
  int8_t i;  // the point
};

real cross(const HullPt& o, const HullPt& a, const HullPt& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

// The 2-D convex hull (counter-clockwise; collinear points dropped).
int hull(HullPt* pts, int n, HullPt* out) {
  for (int a = 1; a < n; a++)  // sort by (x, y)
    for (int b = a; b > 0 && (pts[b].x < pts[b - 1].x || (pts[b].x == pts[b - 1].x && pts[b].y < pts[b - 1].y));
         b--) {
      HullPt t = pts[b];
      pts[b] = pts[b - 1];
      pts[b - 1] = t;
    }
  if (n <= 2) {
    for (int a = 0; a < n; a++) out[a] = pts[a];
    return n;
  }
  HullPt lo[kPoints + 1], up[kPoints + 1];
  int nl = 0, nu = 0;
  for (int a = 0; a < n; a++) {
    while (nl >= 2 && cross(lo[nl - 2], lo[nl - 1], pts[a]) <= (real)1e-9) nl--;
    lo[nl++] = pts[a];
  }
  for (int a = n - 1; a >= 0; a--) {
    while (nu >= 2 && cross(up[nu - 2], up[nu - 1], pts[a]) <= (real)1e-9) nu--;
    up[nu++] = pts[a];
  }
  int k = 0;
  for (int a = 0; a < nl - 1; a++) out[k++] = lo[a];
  for (int a = 0; a < nu - 1; a++) out[k++] = up[a];
  return k;
}

// The signed distance of c from the polygon's boundary (+ inside; a point or a segment has no inside) and
// the nearest feature: an edge (a, b) or a point (a, b = -1).
real poly_margin(const HullPt* poly, int n, real cx, real cy, int* fa, int* fb) {
  if (n == 1) {
    *fa = 0;
    *fb = -1;
    real dx = cx - poly[0].x, dy = cy - poly[0].y;
    return -m_sqrt(dx * dx + dy * dy);
  }
  int ne = n > 2 ? n : 1;
  real best_out = (real)1e18, best_in = (real)1e18;
  int oa = 0, ob = -1, ia = 0, ib = 1;
  bool inside = n > 2;
  for (int e = 0; e < ne; e++) {
    const HullPt& a = poly[e];
    const HullPt& b = poly[(e + 1) % n];
    real ex = b.x - a.x, ey = b.y - a.y;
    real L2 = ex * ex + ey * ey;
    if (L2 < (real)1e-12) L2 = (real)1e-12;  // (two points on one spot: the edge is a point)
    real t =((cx - a.x) * ex + (cy - a.y) * ey) / L2;
    real dist;
    int fa_ = e, fb_ = -1;
    if (t <= 0) {
      dist = m_sqrt((cx - a.x) * (cx - a.x) + (cy - a.y) * (cy - a.y));
    } else if (t >= 1) {
      dist = m_sqrt((cx - b.x) * (cx - b.x) + (cy - b.y) * (cy - b.y));
      fa_ = (e + 1) % n;
    } else {
      real qx = cx - a.x - t * ex, qy = cy - a.y - t * ey;
      dist = m_sqrt(qx * qx + qy * qy);
      fb_ = (e + 1) % n;
    }
    if (dist < best_out) {
      best_out = dist;
      oa = fa_;
      ob = fb_;
    }
    if (n > 2) {
      real d = (ex * (cy - a.y) - ey * (cx - a.x)) / m_sqrt(L2);
      if (d < 0) inside = false;
      if (d < best_in) {
        best_in = d;
        ia = e;
        ib = (e + 1) % n;
      }
    }
  }
  if (inside) {
    *fa = ia;
    *fb = ib;
    return best_in;
  }
  *fa = oa;
  *fb = ob;
  return -best_out;
}

}  // namespace

Joints joints_of(const state::Moment& m) {
  Joints j;
  for (int k = 0; k < kJoints; k++) j.a[k] = m.joint[k] == (int16_t)KILO_HEAD_NOT_HELD ? (real)0 : (real)m.joint[k] / 16;
  return j;
}

void set_joints(const Joints& j, state::Moment* m) {
  for (int k = 0; k < kJoints; k++) m->joint[k] = (int16_t)planner::round_i(j.a[k] * 16);
}

state::Moment mirrored(const state::Moment& m) {
  state::Moment o = m;
  for (int k = 0; k < kJoints; k++) {
    const int16_t v = m.joint[tricks::kMirror[k]];
    o.joint[k] = (k == kPan || k == kTailJ) && v != (int16_t)KILO_HEAD_NOT_HELD ? (int16_t)-v : v;
  }
  o.at[state::kRoll] = (int16_t)-m.at[state::kRoll];
  o.support = mirror_support(m.support);
  o.room[state::kRoll][0] = m.room[state::kRoll][1];
  o.room[state::kRoll][1] = m.room[state::kRoll][0];
  return o;
}

const char* point_name(int p) { return p >= 0 && p < kPoints ? kNames[p] : "?"; }

V3 tail_at(const BodyModel& m, real tail_deg, real frac) { return tail_point(m, tail_deg, frac); }
void leg_at(const BodyModel& m, Servos s, const Joints& j, int leg, V3* hip, V3* knee, V3* foot) {
  leg_points(m, s, j, leg, hip, knee, foot);
}

real applied(const BodyModel& m, Servos s, int k, real a) {
  if (s == Servos::Raw) return a;
  int id = tricks::kCanonical[k];
  real lo = kLimits[id][0], hi = kLimits[id][1];
  if (s != Servos::Asked) m.reach(id, m.czp[id], lo, hi, &lo, &hi);
  return m_min(hi, m_max(lo, a));
}

real applied_played(const BodyModel& m, Servos s, int k, real a, bool mirror) {
  if (!mirror) return applied(m, s, k, a);
  real sign = k == kPan || k == kTailJ ? (real)-1 : (real)1;
  return sign * applied(m, s, tricks::kMirror[k], sign * a);
}

TravelCut travel_cut(const BodyModel& m, Servos s, const tricks::Trick& t, bool mirror) {
  TravelCut c;
  real worst = kTravelSlackDeg;
  for (int f = 0; f < t.n_frames; f++) {
    for (int k = 0; k < kJoints; k++) {
      int8_t v = t.frames[f].ang[k];
      if (v == tricks::kAngleUnchanged) continue;
      real r = applied_played(m, s, k, (real)v, mirror);
      real d = m_fabs((real)v - r);
      if (d > worst) {
        worst = d;
        real sign = mirror && (k == kPan || k == kTailJ) ? (real)-1 : (real)1;
        c.frame = f;
        c.k = mirror ? tricks::kMirror[k] : k;
        c.asked = sign * (real)v;
        c.reached = sign * r;
      }
    }
  }
  return c;
}

void lumps(const BodyModel& m, Servos s, const Joints& j, Lump out[kLumps]) {
  // the frame's lump is the body lump less the tail at servo 0
  real total = m.total_g();
  real frame_g = m.body.grams - m.tail.g;
  V3 t0 = tail_point(m, 0, m.tail.com_frac);
  real fx = (m.body.grams * m.body.x - m.tail.g * t0.x) / frame_g;
  real fz = (m.body.grams * m.body.z - m.tail.g * t0.z) / frame_g;
  out[kLumpFrame] = {frame_g, {fx + m.com_dx_mm * total / frame_g, m.com_dy_mm * total / frame_g,
                               fz + m.com_dz_mm * total / frame_g}};
  out[1] = {m.battery.grams, {m.battery.x, 0, m.battery.z}};
  out[2] = {m.pi.grams, {m.pi.x, 0, m.pi.z}};
  for (int leg = 0; leg < kLegs; leg++) {
    V3 h, k, f;
    leg_points(m, s, j, leg, &h, &k, &f);
    out[kLumpLeg + 2 * leg] = {m.upper_leg_g, {h.x + (k.x - h.x) * m.upper_leg_at, h.y,
                                               h.z + (k.z - h.z) * m.upper_leg_at}};
    out[kLumpLeg + 2 * leg + 1] = {m.lower_leg_g, {k.x + (f.x - k.x) * m.lower_leg_at, h.y,
                                                   k.z + (f.z - k.z) * m.lower_leg_at}};
  }
  out[kLumpTail] = {m.tail.g, tail_point(m, applied(m, s, kTailJ, j.a[kTailJ]), m.tail.com_frac)};
}

V3 com(const BodyModel& m, Servos s, const Joints& j) {
  Lump l[kLumps];
  lumps(m, s, j, l);
  real g = l[0].g, sx = l[0].g * l[0].at.x, sy = l[0].g * l[0].at.y, sz = l[0].g * l[0].at.z;
  for (int i = 1; i < kLumpLeg; i++) {
    sx += l[i].g * l[i].at.x;
    sz += l[i].g * l[i].at.z;
  }
  g += l[1].g + l[2].g;
  for (int leg = 0; leg < kLegs; leg++) {
    const Lump &u = l[kLumpLeg + 2 * leg], &w = l[kLumpLeg + 2 * leg + 1];
    sx += u.g * u.at.x + w.g * w.at.x;
    sy += (u.g + w.g) * u.at.y;
    sz += u.g * u.at.z + w.g * w.at.z;
    g += u.g + w.g;
  }
  const Lump& t = l[kLumpTail];
  sx += t.g * t.at.x;
  sy += t.g * t.at.y;
  sz += t.g * t.at.z;
  g += t.g;
  return {sx / g, sy / g, sz / g};
}

Rest rest(const BodyModel& m, Servos s, const Joints& j, const Rest* from) {
  V3 P[kPoints];
  real rad[kPoints];
  body_points(m, s, j, P, rad);
  V3 cb = com(m, s, j);
  Rest out = {};
  if (from != nullptr) {
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) out.R[a][b] = from->R[a][b];
  } else {
    rot(0, 0, out.R);
  }
  V3 W[kPoints];
  real cx = 0, cy = 0, cz = 0, m0 = 0;
  uint32_t touch = 0;
  for (;;) {
    work().rest_steps++;
    real floor = (real)1e18;
    for (int i = 0; i < kPoints; i++) {
      W[i] = mul(out.R, P[i]);
      floor = m_min(floor, W[i].z - rad[i]);
    }
    for (int i = 0; i < kPoints; i++) W[i].z -= floor;
    V3 c = mul(out.R, cb);
    cx = c.x;
    cy = c.y;
    cz = c.z - floor;
    HullPt pts[kPoints], poly[kPoints];
    int n = 0;
    touch = 0;
    for (int i = 0; i < kPoints; i++)
      if (W[i].z - rad[i] <= kTouchMm) {
        touch |= 1u << i;
        // (two body points never coincide on the floor)
        pts[n++] = {W[i].x, W[i].y, (int8_t)i};
      }
    int np = hull(pts, n, poly);
    int fa = 0, fb = -1;
    m0 = poly_margin(poly, np, cx, cy, &fa, &fb);
    if (m0 >= 0 || out.topples >= kMaxTopples) break;
    // topple about the nearest support edge (or point), toward the centre of mass
    V3 p0 = {poly[fa].x, poly[fa].y, 0};
    V3 axis;
    if (fb >= 0) {
      axis = {poly[fb].x - poly[fa].x, poly[fb].y - poly[fa].y, 0};
    } else {
      real dx = cx - p0.x, dy = cy - p0.y;
      axis = {-dy, dx, 0};
    }
    real L = m_sqrt(axis.x * axis.x + axis.y * axis.y);
    if (L < (real)1e-9) break;
    axis = {axis.x / L, axis.y / L, 0};
    V3 u1 = {-axis.y, axis.x, 0};  // up x axis: horizontal, perpendicular to the axis
    if (u1.x * (cx - p0.x) + u1.y * (cy - p0.y) < 0) {
      axis = {-axis.x, -axis.y, 0};
      u1 = {-u1.x, -u1.y, 0};
    }
    // the smallest turn that brings another point down onto the floor
    real best = kPi / 2, best_drop = 0;
    for (int i = 0; i < kPoints; i++) {
      real alpha = (W[i].x - p0.x) * u1.x + (W[i].y - p0.y) * u1.y;
      real beta = W[i].z;
      real rho = m_sqrt(alpha * alpha + beta * beta);
      real th = kPi / 2;
      if (alpha > (real)1e-6 && rho > rad[i]) th = acos_(m_min((real)1, rad[i] / rho)) - m_atan2(alpha, beta);
      if (th < (real)1e-7) th = kPi / 2;
      if (th < best) {
        best = th;
        best_drop = beta - rad[i];
      }
    }
    real Rt[3][3];
    axis_rot(axis, best, Rt);
    if (mul(Rt, u1).z > 0) axis_rot(axis, -best, Rt);
    real Rn[3][3];
    matmul(Rt, out.R, Rn);
    for (int a = 0; a < 3; a++)
      for (int b = 0; b < 3; b++) out.R[a][b] = Rn[a][b];
    out.topples++;
    out.drop = m_max(out.drop, best_drop);
  }
  out.margin = m0;
  out.contacts = touch;
  out.com_h = cz;
  // attitude: the pitch from the body's x axis, the roll from its y axis
  out.pitch = degrees(asin_(out.R[2][0]));
  out.roll = degrees(m_atan2(-out.R[2][1], out.R[2][2]));
  return out;
}

namespace {
// The floor's push on each of a pair's feet (legs a and b, into foot_g[0] and [1]) with his centre of mass
// over (cx, cy) of the floor, the points `near` sharing his weight (leg_load). Every contact a spring of the
// same stiffness under a rigid body (the tail tip half as stiff: a thin stick): the push at (x, y) is
// w (A + B x + C y), A, B and C such that the pushes carry his weight at the centre of mass, along the body
// and across it; a contact that would have to pull lifts off, and the rest share again. Points all on one
// line: across that line they cannot tell, so only along it (and all at one point: they share alike).
void share(const BodyModel& m, const V3 P[kPoints], const Rest& r, uint32_t near, real cx, real cy, int a, int b,
           real foot_g[2]) {
  real X[kPoints], Y[kPoints], w[kPoints];
  int n = 0;
  int idx[kPoints];
  for (int i = 0; i < kPoints; i++) {
    if (!(near >> i & 1)) continue;
    V3 q = mul(r.R, P[i]);
    X[n] = q.x;
    Y[n] = q.y;
    w[n] = i == kTailTip ? (real)0.5 : (real)1;
    idx[n++] = i;
  }
  real W = m.total_g(), A = 0, B = 0, C = 0;
  for (int pass = 0; pass < kPoints && n > 0; pass++) {
    real s0 = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    for (int i = 0; i < n; i++) {
      s0 += w[i];
      sx += w[i] * X[i];
      sy += w[i] * Y[i];
      sxx += w[i] * X[i] * X[i];
      sxy += w[i] * X[i] * Y[i];
      syy += w[i] * Y[i] * Y[i];
    }
    // about the contacts' own centre
    real mx = sx / s0, my = sy / s0;
    real vxx = sxx - s0 * mx * mx, vxy = sxy - s0 * mx * my, vyy = syy - s0 * my * my;
    real dx = cx - mx, dy = cy - my, det = vxx * vyy - vxy * vxy;
    B = C = 0;
    if (det > (real)1e-3 * (vxx + vyy) * (vxx + vyy) && det > (real)1e-6) {
      B = W * (dx * vyy - dy * vxy) / det;
      C = W * (dy * vxx - dx * vxy) / det;
    } else if (vxx + vyy > (real)1e-6) {  // on one line: along it (its direction e, the spread's own)
      real ex = vxx >= vyy ? vxx : vxy, ey = vxx >= vyy ? vxy : vyy, L = m_sqrt(ex * ex + ey * ey);
      ex /= L;
      ey /= L;
      real v = ex * ex * vxx + 2 * ex * ey * vxy + ey * ey * vyy, dd = ex * dx + ey * dy;
      B = ex * W * dd / v;
      C = ey * W * dd / v;
    }
    A = W / s0 - B * mx - C * my;
    int worst = -1;
    real low = 0;
    for (int i = 0; i < n; i++)
      if (A + B * X[i] + C * Y[i] < low) {
        low = A + B * X[i] + C * Y[i];
        worst = i;
      }
    if (worst < 0) break;
    X[worst] = X[n - 1];
    Y[worst] = Y[n - 1];
    w[worst] = w[n - 1];
    idx[worst] = idx[n - 1];
    n--;
  }
  foot_g[0] = foot_g[1] = 0;
  for (int i = 0; i < n; i++) {
    int leg = idx[i] - kFootLF;
    if (leg == a) foot_g[0] = w[i] * (A + B * X[i] + C * Y[i]);
    else if (leg == b) foot_g[1] = w[i] * (A + B * X[i] + C * Y[i]);
  }
}
}  // namespace

LegLoad leg_load(const BodyModel& m, Servos s, const Joints& j, const Rest& r, bool front) {
  LegLoad out;
  V3 P[kPoints];
  real rad[kPoints];
  body_points(m, s, j, P, rad);
  int a = front ? 0 : 2, b = front ? 1 : 3;  // (LF RF) or (RB LB)
  real floor = (real)1e18;
  for (int i = 0; i < kPoints; i++) floor = m_min(floor, mul(r.R, P[i]).z - rad[i]);
  out.clear_mm = (real)1e9;
  for (int leg = a; leg <= b; leg += b - a) {
    out.clear_mm = m_min(out.clear_mm, mul(r.R, P[kFootLF + leg]).z - rad[kFootLF + leg] - floor);
    out.clear_mm = m_min(out.clear_mm, mul(r.R, P[kKneeLF + leg]).z - rad[kKneeLF + leg] - floor);
  }
  // what shares his weight: the points on the floor, and those within kShareMm of it (the legs give that
  // much under load, so a foot the rigid rest finder has a hair off the floor still carries)
  uint32_t near = r.contacts;
  for (int i = 0; i < kPoints; i++)
    if ((kMayCarry >> i & 1) && mul(r.R, P[i]).z - rad[i] - floor <= kShareMm) near |= 1u << i;
  uint32_t mine = (1u << (kFootLF + a)) | (1u << (kFootLF + b));
  if ((near & mine) == 0) return out;
  V3 c = mul(r.R, com(m, s, j));
  share(m, P, r, near, c.x, c.y, a, b, out.foot_g);
  out.feet_g = out.foot_g[0] + out.foot_g[1];
  // on the hind feet and the tail tip alone he stands leaned up to [model.correction] tripod_lean_deg off the
  // rigid model's level, to either side: each foot (and its servos) carries the most it does with his centre
  // of mass that far across toward it (its height above the floor times the lean's tangent); the two
  // together still carry what they do level (feet_g)
  if (!front && near == kHindTripod && m.tripod_lean_deg > 0) {
    real ux = r.R[0][1], uy = r.R[1][1], L = m_sqrt(ux * ux + uy * uy);  // the body's left, along the floor
    if (L > (real)1e-6) {
      real lean = radians(m.tripod_lean_deg), d = (c.z - floor) * m_sin(lean) / m_cos(lean);
      for (int sgn = -1; sgn <= 1; sgn += 2) {
        real g[2] = {};
        share(m, P, r, near, c.x + (real)sgn * d * ux / L, c.y + (real)sgn * d * uy / L, a, b, g);
        for (int side = 0; side < 2; side++) out.foot_g[side] = m_max(out.foot_g[side], g[side]);
      }
    }
  }
  // each servo carries its own foot's push times the foot's distance along the floor from its joint
  for (int side = 0; side < 2; side++) {
    V3 h, k, f;
    leg_points(m, s, j, side == 0 ? a : b, &h, &k, &f);
    real hx = mul(r.R, h).x, kx = mul(r.R, k).x, fx = mul(r.R, f).x;
    out.sh[side] = out.foot_g[side] * m_fabs(fx - hx) / 10000;
    out.kn[side] = out.foot_g[side] * m_fabs(fx - kx) / 10000;
  }
  // the larger, the right leg's when the two are alike (as named in the log)
  int right = front ? 1 : 0;  // RF is the front pair's second, RB the hind pair's first
  int left = 1 - right;
  constexpr real kAlike = (real)1e-4;
  int s_sh = out.sh[left] > out.sh[right] + kAlike ? left : right;
  int s_kn = out.kn[left] > out.kn[right] + kAlike ? left : right;
  out.sh_kgcm = out.sh[s_sh];
  out.sh_leg = s_sh == 0 ? a : b;
  out.kn_kgcm = out.kn[s_kn];
  out.kn_leg = s_kn == 0 ? a : b;
  return out;
}

real support_margin(const BodyModel& m, Servos s, const Joints& j, const Rest& r) {
  V3 P[kPoints];
  real rad[kPoints];
  body_points(m, s, j, P, rad);
  V3 W[kPoints];
  real floor = (real)1e18;
  for (int i = 0; i < kPoints; i++) {
    W[i] = mul(r.R, P[i]);
    floor = m_min(floor, W[i].z - rad[i]);
  }
  HullPt pts[kPoints], poly[kPoints];
  int n = 0;
  for (int i = 0; i < kPoints; i++)
    if ((r.contacts >> i & 1) || ((kMayCarry >> i & 1) && W[i].z - rad[i] - floor <= kShareMm))
      pts[n++] = {W[i].x, W[i].y, (int8_t)i};
  V3 c = mul(r.R, com(m, s, j));
  int np = hull(pts, n, poly);
  int fa = 0, fb = -1;
  return poly_margin(poly, np, c.x, c.y, &fa, &fb);
}

namespace {
// The distance from (cx, cy) along the unit direction (ux, uy) to the boundary of the convex polygon (counter-
// clockwise), the point inside, and the edge it leaves through (*edge: from poly[*edge] to the next); -1 when
// the ray leaves through no edge.
real ray_to_edge(const HullPt* poly, int n, real cx, real cy, real ux, real uy, int* edge) {
  real best = -1;
  for (int e = 0; e < n; e++) {
    const HullPt& a = poly[e];
    const HullPt& b = poly[(e + 1) % n];
    real ex = b.x - a.x, ey = b.y - a.y;
    real den = ux * ey - uy * ex;
    if (m_fabs(den) < (real)1e-12) continue;
    real t = ((a.x - cx) * ey - (a.y - cy) * ex) / den;  // along the ray
    real s = ((a.x - cx) * uy - (a.y - cy) * ux) / den;  // along the edge
    if (t >= 0 && s >= -(real)1e-9 && s <= 1 + (real)1e-9 && (best < 0 || t < best)) {
      best = t;
      *edge = e;
    }
  }
  return best;
}
}  // namespace

namespace {
// The turn about the floor's axes (rest's rot(): a left-down roll and a nose-up pitch are + about x and y) that
// tips him `deg` the way `way` (Room's order).
void tip_turn(int way, real deg, real T[3][3]) {
  rot(way == 2 ? -deg : way == 3 ? deg : 0, way == 0 ? deg : way == 1 ? -deg : 0, T);
}
}  // namespace

Room tilt_room(const BodyModel& m, Servos s, const Joints& j, const Rest& r) {
  Room out;
  work().rest_steps++;  // (about a rest step's work: the planners' budget counts it)
  V3 P[kPoints];
  real rad[kPoints];
  body_points(m, s, j, P, rad);
  V3 W[kPoints];
  real floor = (real)1e18;
  for (int i = 0; i < kPoints; i++) {
    W[i] = mul(r.R, P[i]);
    floor = m_min(floor, W[i].z - rad[i]);
  }
  HullPt pts[kPoints], poly[kPoints];
  int n = 0;
  for (int i = 0; i < kPoints; i++)
    if ((r.contacts >> i & 1) || ((kMayCarry >> i & 1) && W[i].z - rad[i] - floor <= kShareMm))
      pts[n++] = {W[i].x, W[i].y, (int8_t)i};
  V3 c = mul(r.R, com(m, s, j));
  int np = hull(pts, n, poly);
  int fa = 0, fb = -1;
  real h = c.z - floor;
  if (np < 3 || h <= 0 || poly_margin(poly, np, c.x, c.y, &fa, &fb) <= 0) return out;
  real p0 = 0, r0 = 0;
  telemetry_any(m, r, &p0, &r0);
  // each way, the floor's direction the centre of mass moves
  const real dir[4][2] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
  for (int w = 0; w < 4; w++) {
    int e = 0;
    real d = ray_to_edge(poly, np, c.x, c.y, dir[w][0], dir[w][1], &e);
    if (d <= 0) continue;
    out.tip[w] = degrees(m_atan2(d, h));
    real T[3][3];
    tip_turn(w, out.tip[w], T);
    Rest t = r;
    matmul(T, r.R, t.R);
    real p1 = 0, r1 = 0;
    telemetry_any(m, t, &p1, &r1);
    real dv = w < 2 ? r1 - r0 : p1 - p0;
    while (dv > 180) dv -= 360;
    while (dv <= -180) dv += 360;
    out.deg[w] = m_fabs(dv);
  }
  return out;
}

real landed_room(const BodyModel& m, Servos s, const Joints& j, const Rest& r, const Room& room, int way) {
  if (room.tip[way] <= 0) return -1;
  real T[3][3];
  tip_turn(way, room.tip[way] + kTipPastDeg, T);
  Rest t = r;
  matmul(T, r.R, t.R);
  Rest end = rest(m, s, j, &t);
  if (end.margin < 0 || (end.contacts & ~kNotOver) != 0) return -1;
  // how far that way the landing turns him (TELEMETRY's), and the landing's own room on
  real p0 = 0, r0 = 0, p1 = 0, r1 = 0;
  telemetry_any(m, r, &p0, &r0);
  telemetry_any(m, end, &p1, &r1);
  real dv = way < 2 ? r1 - r0 : p1 - p0;
  while (dv > 180) dv -= 360;
  while (dv <= -180) dv += 360;
  Room on = tilt_room(m, s, j, end);
  return m_fabs(dv) + on.deg[way];
}

WorstLoad worst_load(const BodyModel& m, Servos s, const Joints& j, const Rest& r) {
  WorstLoad w;
  for (int f = 0; f < 2; f++) {
    LegLoad l = leg_load(m, s, j, r, f == 1);
    if (l.sh_kgcm > w.kgcm) w.kgcm = l.sh_kgcm, w.joint = shoulder(l.sh_leg);
    if (l.kn_kgcm > w.kgcm) w.kgcm = l.kn_kgcm, w.joint = knee(l.kn_leg);
    w.of[f == 1 ? KILO_SERVO_GROUP_FRONT_SHOULDER : KILO_SERVO_GROUP_HIND_SHOULDER] = l.sh_kgcm;
    w.of[f == 1 ? KILO_SERVO_GROUP_FRONT_KNEE : KILO_SERVO_GROUP_HIND_KNEE] = l.kn_kgcm;
  }
  return w;
}

namespace {
real knee_side(int leg) { return planner::kFront[leg] ? (real)1 : (real)-1; }  // which way the knee points
}  // namespace

void leg_foot(const BodyModel& m, int leg, real sh, real kn, real* x, real* z) {
  m.fk(planner::radians(-sh), planner::radians(knee_side(leg) * 90 - kn), x, z);
}

bool leg_degrees(const BodyModel& m, int leg, real x, real z, int* sh, int* kn) {
  real s, k;
  leg_joints(m, leg, x, z, &s, &k);
  *sh = planner::round_i(s);
  *kn = planner::round_i(k);
  return m.reachable(x, z);
}

void leg_joints(const BodyModel& m, int leg, real x, real z, real* sh, real* kn) {
  real t1 = 0, t2 = 0;
  m.ik(leg, x, z, &t1, &t2);
  *sh = -planner::degrees(t1);
  *kn = -(planner::degrees(t2) - knee_side(leg) * 90);
}

Joints stance_joints(const BodyModel& m, real h) {
  Joints j = {};
  for (int leg = 0; leg < planner::kLegs; leg++) leg_joints(m, leg, 0, h, &j.a[3 + leg], &j.a[7 + leg]);
  return j;
}

WorstLoad stance_load(const BodyModel& m, real h) {
  Joints j = stance_joints(m, h);
  Rest r = rest(m, Servos::Calibrated, j);
  return worst_load(m, Servos::Calibrated, j, r);
}

void Along::add_load(const WorstLoad& w) {
  samples++;
  load.add(w, 1);
  if (w.kgcm > load_hi) {
    load_hi = w.kgcm;
    load_joint = w.joint;
  }
}

real telemetry_pitch(const BodyModel& m, const Rest& r) { return -r.pitch + m.imu_pitch_deg; }
real telemetry_roll(const BodyModel& m, const Rest& r) { return r.roll + m.imu_roll_deg; }

namespace {
real wrap180(real a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}
}  // namespace

void telemetry_any(const BodyModel& m, const Rest& r, real* pitch, real* roll) {
  // the world's up in the body frame: the third row of body -> world
  real ux = r.R[2][0], uy = r.R[2][1], uz = r.R[2][2];
  real p = degrees(m_atan2(-ux, m_sqrt(uy * uy + uz * uz))) + m.imu_pitch_deg;
  *roll = wrap180(degrees(m_atan2(-uy, uz)) + m.imu_roll_deg);
  if (uz < 0) p = p > 0 ? 180 - p : -180 - p;  // attitude.cpp's reflection upside down
  *pitch = p;
}

uint8_t support_at(const BodyModel& m, const Rest& r) {
  real p = 0, q = 0;
  telemetry_any(m, r, &p, &q);
  int pa = planner::round_i(p * 16), ra = planner::round_i(q * 16);
  bool carried = pa >= KILO_POSE_PITCH_MIN && pa <= KILO_POSE_PITCH_MAX && ra >= KILO_POSE_ROLL_MIN && ra <= KILO_POSE_ROLL_MAX;
  return carried ? support_bits(r.contacts) : kNothingPushes;
}

void orientation_of(real pitch, real roll, Rest* out) {
  real rr = radians(roll), p = pitch;
  // undo the reflection (a reflected pitch is past +-90; one within it was not reflected: the virtual body's)
  if (m_cos(rr) < 0 && m_fabs(p) > 90) p = p > 0 ? 180 - p : -180 - p;
  real pr = radians(p);
  V3 z = {-m_sin(pr), -m_cos(pr) * m_sin(rr), m_cos(pr) * m_cos(rr)};
  V3 e = m_fabs(z.x) < (real)0.9 ? V3{1, 0, 0} : V3{0, 1, 0};
  real d = e.x * z.x + e.y * z.y + e.z * z.z;
  V3 x = {e.x - d * z.x, e.y - d * z.y, e.z - d * z.z};
  real L = m_sqrt(x.x * x.x + x.y * x.y + x.z * x.z);
  x = {x.x / L, x.y / L, x.z / L};
  V3 y = {z.y * x.z - z.z * x.y, z.z * x.x - z.x * x.z, z.x * x.y - z.y * x.x};
  const V3 rows[3] = {x, y, z};
  *out = Rest();
  for (int a = 0; a < 3; a++) {
    out->R[a][0] = rows[a].x;
    out->R[a][1] = rows[a].y;
    out->R[a][2] = rows[a].z;
  }
}

void Along::add(const Rest& r) {
  margin = m_min(margin, r.margin);
  drop = m_max(drop, r.drop);
  contacts |= r.contacts;
  roll_max = m_max(roll_max, m_fabs(r.roll));
  pitch_lo = m_min(pitch_lo, r.pitch);
  pitch_hi = m_max(pitch_hi, r.pitch);
}

int follow_samples(const BodyModel& m, Servos s, const Joints& a, const Joints& b, real deg_per_sample) {
  real span = 0;
  for (int k = 0; k < kJoints; k++)
    span = m_max(span, m_fabs(applied(m, s, k, b.a[k]) - applied(m, s, k, a.a[k])));
  int n = (int)(span / deg_per_sample);
  if ((real)n < span / deg_per_sample) n++;
  return n < 2 ? 2 : n;
}

void follow_sample(const BodyModel& m, Servos s, const Joints& a, const Joints& b, int i, int n, Rest* cur,
                   Along* along) {
  Joints j;
  real f = (real)i / (real)n;
  for (int k = 0; k < kJoints; k++) j.a[k] = a.a[k] + (b.a[k] - a.a[k]) * f;
  *cur = rest(m, s, j, cur);
  along->add(*cur);
  // (support_margin() counts more supports than the rigid rest: never less than its margin; the hull only
  // where that is under kEdgeMm)
  if (cur->topples == 0)
    along->share_margin = m_min(along->share_margin, cur->margin >= kEdgeMm ? cur->margin : support_margin(m, s, j, *cur));
  along->add_load(worst_load(m, s, j, *cur));
}

void follow(const BodyModel& m, Servos s, const Joints& a, const Joints& b, Rest* cur, Along* along,
            real deg_per_sample) {
  int n = follow_samples(m, s, a, b, deg_per_sample);
  for (int i = 1; i <= n; i++) follow_sample(m, s, a, b, i, n, cur, along);
}

}  // namespace engine
}  // namespace kilo
