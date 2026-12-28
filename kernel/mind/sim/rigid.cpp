#include "sim/rigid.h"
#include <math.h>

namespace kilo {
namespace sim {

using engine::Along;
using engine::BodyModel;
using engine::Joints;
using engine::Rest;
using engine::Servos;
using planner::radians;
using planner::real;
using planner::V3;

namespace {

V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, real k) { return {a.x * k, a.y * k, a.z * k}; }
real dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
real unit(real v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

// The least distance between the segments p1-q1 and p2-q2 (either may be a point).
real apart(V3 p1, V3 q1, V3 p2, V3 q2) {
  V3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  real a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r), s = 0, t = 0;
  if (a >= 1e-9 || e >= 1e-9) {
    if (a < 1e-9) {
      t = unit(f / e);
    } else {
      real c = dot(d1, r);
      if (e < 1e-9) {
        s = unit(-c / a);
      } else {
        real b = dot(d1, d2), den = a * e - b * b;
        s = den > 1e-9 ? unit((b * f - c * e) / den) : 0;
        t = (b * s + f) / e;
        if (t < 0) {
          t = 0;
          s = unit(-c / a);
        } else if (t > 1) {
          t = 1;
          s = unit((b - c) / a);
        }
      }
    }
  }
  V3 d = (p1 + d1 * s) - (p2 + d2 * t);
  return sqrt(dot(d, d));
}

struct Rod {
  V3 a, b;
  real r;
};

Joints between(const Joints& a, const Joints& b, real f) {
  Joints j;
  for (int k = 0; k < engine::kJoints; k++) j.a[k] = a.a[k] + (b.a[k] - a.a[k]) * f;
  return j;
}

}  // namespace

real head_gap(const BodyModel& m, Servos s, const Joints& j) {
  const BodyModel::Head& h = m.head;
  const real w = h.half_width_mm, muzzle = (real)0.6 * w, ear = (real)0.8 * w;
  const Rod head[4] = {{{h.ear_x_mm, 0, 10}, {h.ear_x_mm, 0, 10}, w},
                       {{18, 0, -4}, {h.len_mm - muzzle, 0, -4}, muzzle},
                       {{h.ear_x_mm, ear, 30}, {h.ear_x_mm, ear, h.ear_z_mm}, 3},
                       {{h.ear_x_mm, -ear, 30}, {h.ear_x_mm, -ear, h.ear_z_mm}, 3}};
  const V3 neck = {h.neck_x_mm, 0, h.neck_z_mm};
  const real tilt = radians(engine::applied(m, s, engine::kTilt, j.a[engine::kTilt]));
  real best = (real)1e9;
  for (int way = -1; way <= 1; way += 2) {
    const real pan = way * radians(engine::applied(m, s, engine::kPan, j.a[engine::kPan]));
    auto at = [&](V3 p) {  // the tilt about y (+ lifts the nose), then the pan about z, from the neck
      real x = p.x * cos(tilt) - p.z * sin(tilt), z = p.x * sin(tilt) + p.z * cos(tilt);
      return neck + V3{x * cos(pan) - p.y * sin(pan), x * sin(pan) + p.y * cos(pan), z};
    };
    for (int leg = 0; leg < 2; leg++) {
      V3 hip, k, f;
      engine::leg_at(m, s, j, leg, &hip, &k, &f);
      const Rod parts[2] = {{k, k, m.outline.knee_r}, {k, f, m.foot_r_mm}};
      for (const Rod& p : parts)
        for (const Rod& q : head) best = fmin(best, apart(p.a, p.b, at(q.a), at(q.b)) - p.r - q.r);
    }
  }
  return best;
}

RigidCheck rigid_check(const BodyModel& m, Servos s, const std::vector<Joints>& poses) {
  RigidCheck out;
  if (poses.empty()) return out;
  Rest cur = engine::rest(m, s, poses[0]);
  out.along.add(cur);
  out.head_mm = head_gap(m, s, poses[0]);
  real drop = 0;
  for (size_t f = 1; f < poses.size(); f++) {
    const Joints &a = poses[f - 1], &b = poses[f];
    int n = engine::follow_samples(m, s, a, b);
    for (int i = 1; i <= n; i++) {
      Rest before = cur;
      engine::follow_sample(m, s, a, b, i, n, &cur, &out.along);
      real d = cur.drop;
      if (d > m.change.drop_max_mm) {
        d = 0;
        for (int k = 1; k <= kFiner; k++) {
          before = engine::rest(m, s, between(a, b, (i - 1 + (real)k / kFiner) / n), &before);
          d = fmax(d, before.drop);
        }
      }
      drop = fmax(drop, d);
      out.head_mm = fmin(out.head_mm, head_gap(m, s, between(a, b, (real)i / n)));
    }
  }
  out.along.drop = drop;
  return out;
}

}  // namespace sim
}  // namespace kilo
