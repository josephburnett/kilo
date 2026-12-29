#include "state/view.h"
#include "engine/rest.h"
#include "state/kilo.h"
#include "util/dmath.h"

namespace kilo {
namespace state {

namespace {
constexpr double kHalfPi = 1.57079632679489661923;
double sin_deg(double d) { return d_sin(d * kHalfPi / 90); }
double cos_deg(double d) { return d_sin(kHalfPi - d_fabs(d) * kHalfPi / 90); }
P3 p3(const double p[3]) { return {p[0], p[1], p[2]}; }
}  // namespace

P3 Frame3::turned(const P3& p) const {
  return {R[0][0] * p.x + R[0][1] * p.y + R[0][2] * p.z, R[1][0] * p.x + R[1][1] * p.y + R[1][2] * p.z,
          R[2][0] * p.x + R[2][1] * p.y + R[2][2] * p.z};
}

P3 Frame3::turned_back(const P3& p) const {
  return {R[0][0] * p.x + R[1][0] * p.y + R[2][0] * p.z, R[0][1] * p.x + R[1][1] * p.y + R[2][1] * p.z,
          R[0][2] * p.x + R[1][2] * p.y + R[2][2] * p.z};
}

Frame3 Frame3::of(const Frame3& inner) const {
  Frame3 o;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      o.R[i][j] = 0;
      for (int k = 0; k < 3; k++) o.R[i][j] += R[i][k] * inner.R[k][j];
    }
  o.at = out(inner.at);
  return o;
}

// (planner/model.h: R = Rz(left) Ry(down) Rx(-right_up))
Frame3 turned_by(double left, double down, double right_up) {
  const double cz = cos_deg(left), sz = sin_deg(left), cy = cos_deg(down), sy = sin_deg(down), cx = cos_deg(right_up),
               sx = -sin_deg(right_up);
  Frame3 f;
  const double R[3][3] = {{cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
                          {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
                          {-sy, cy * sx, cy * cx}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) f.R[i][j] = R[i][j];
  return f;
}

void body_attitude(const planner::BodyModel& m, double telemetry_pitch, double telemetry_roll, Where* w) {
  w->pitch = telemetry_pitch - (double)m.imu_pitch_deg;
  w->roll = telemetry_roll - (double)m.imu_roll_deg;
}

double height_of(const planner::BodyModel& m, const Moment& joints, double pitch, double roll) {
  planner::V3 p[engine::kPoints];
  planner::real r[engine::kPoints];
  engine::body_points(m, engine::Servos::Calibrated, engine::joints_of(joints), p, r);
  const Frame3 f = turned_by(0, pitch, roll);
  double lowest = 1e9;
  for (int i = 0; i < engine::kPoints; i++)
    lowest = d_min(lowest, f.turned({(double)p[i].x, (double)p[i].y, (double)p[i].z}).z - (double)r[i]);
  return -lowest;
}

Frame3 body_in_world(const Where& w) {
  Frame3 f = turned_by(w.heading, w.pitch, w.roll);
  f.at = {w.x, w.y, w.height};
  return f;
}

Frame3 head_in_body(const planner::BodyModel& m, const Head& h) {
  Frame3 f = turned_by(h.pan, -h.tilt, 0);
  f.at = {(double)m.head.neck_x_mm, 0, (double)m.head.neck_z_mm};
  return f;
}

Frame3 camera_in_head(const Body& body) {
  const auto& c = body.numbers.model.camera;
  Frame3 f = turned_by(c.turned_deg[0], -c.turned_deg[1], c.turned_deg[2]);
  f.at = p3(c.place_mm);
  // its axes: right is his -y, down his -z, along his x
  Frame3 axes;
  const double R[3][3] = {{0, 0, 1}, {-1, 0, 0}, {0, -1, 0}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) axes.R[i][j] = R[i][j];
  return f.of(axes);
}

Frame3 sensor_in_head(const Body& body) {
  Frame3 f;
  f.at = p3(body.numbers.model.sensor.ultrasonic_place_mm);
  return f;
}

Hears sensor_hears(const Body& body) {
  const auto& s = body.numbers.model.sensor;
  return {(double)s.ultrasonic_cone_deg, (double)(s.ultrasonic_floor_tilt_deg + s.ultrasonic_cone_deg)};
}

Frame3 camera_in_world(const Body& body, const Where& w, const Head& h) {
  return body_in_world(w).of(head_in_body(body, h)).of(camera_in_head(body));
}

double upright_deg(const Frame3& cam) {
  // down in the world, in the camera's axes (x to the right of its picture, y down it): the third row of its axes, turned over
  const double right = -cam.R[2][0], down = -cam.R[2][1];
  return (double)planner::degrees(planner::m_atan2((planner::real)-right, (planner::real)down));
}

Frame3 sensor_in_world(const Body& body, const Where& w, const Head& h) {
  return body_in_world(w).of(head_in_body(body, h)).of(sensor_in_head(body));
}

namespace {
constexpr double kAspect = (double)camera::kWidth / camera::kHeight;
// How far from the axis the lens puts a ray that is `r` from it, over r (r: as a share of its length along the axis).
double bent(const double d[2], double r2) { return 1 + r2 * (d[0] + r2 * d[1]); }
// ... and how much more, a step of r further out.
double bent_slope(const double d[2], double r2) { return 1 + r2 * (3 * d[0] + r2 * 5 * d[1]); }
}  // namespace

bool seen_at(const Body& body, const P3& p, double* u, double* v) { return seen_at(body, p, u, v, nullptr); }

bool seen_at(const Body& body, const P3& p, double* u, double* v, double J[2][3]) {
  const auto& c = body.numbers.model.camera;
  if (p.z <= 0) return false;
  const double x = p.x / p.z, y = p.y / p.z, r2 = x * x + y * y;
  if (bent_slope(c.distortion, r2) <= 0) return false;  // (past this two rays would be seen in one place)
  const double b = bent(c.distortion, r2), k = c.focal * b;
  *u = c.centre[0] + k * x;
  *v = c.centre[1] + k * y * kAspect;
  if (J != nullptr) {
    // by x and y over z first: the bend grows with r2 by db, and r2 with x by 2x; then those by the point
    const double db = c.distortion[0] + 2 * r2 * c.distortion[1];
    const double ux = c.focal * (b + 2 * db * x * x), uy = c.focal * 2 * db * x * y, vy = c.focal * (b + 2 * db * y * y);
    J[0][0] = ux / p.z, J[0][1] = uy / p.z, J[0][2] = -(ux * x + uy * y) / p.z;
    J[1][0] = kAspect * uy / p.z, J[1][1] = kAspect * vy / p.z, J[1][2] = -kAspect * (uy * x + vy * y) / p.z;
  }
  return true;
}

P3 looks_along(const Body& body, double u, double v) {
  const auto& c = body.numbers.model.camera;
  const double x = (u - c.centre[0]) / c.focal, y = (v - c.centre[1]) / (c.focal * kAspect);
  const double at = d_sqrt(x * x + y * y);
  if (at == 0) return {0, 0, 1};
  double r = at;
  for (int i = 0; i < 12; i++) {  // Newton: r bent is `at`
    const double slope = bent_slope(c.distortion, r * r);
    if (slope <= 0) break;
    r -= (r * bent(c.distortion, r * r) - at) / slope;
  }
  return {x * r / at, y * r / at, 1};
}

double row_after_ms(const Body& body, double v) { return body.numbers.model.camera.rows_ms * v; }

bool his_face(const Body& body, double u, double v) {
  const auto& c = body.numbers.model.camera;
  return u >= 0 && v <= 1 && u * 100 / c.hidden_bottom_pct + (1 - v) * 100 / c.hidden_left_pct < 1;
}

double px_per_deg(const Body& body, int width) { return body.numbers.model.camera.focal * width * kHalfPi / 90; }

}  // namespace state
}  // namespace kilo
