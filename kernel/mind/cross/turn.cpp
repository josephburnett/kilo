#include "cross/turn.h"
#include "planner/fmath.h"
#include "util/dmath.h"

namespace kilo {
namespace cross {

namespace {
double sin_deg(double d) { return planner::m_sin(planner::radians((planner::real)d)); }
double cos_deg(double d) { return planner::m_cos(planner::radians((planner::real)d)); }
constexpr double kRad = 3.14159265358979323846 / 180;
Up unit(const Up& u) {
  const double n = d_sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
  return n > 0 ? Up{u.x / n, u.y / n, u.z / n} : Up();
}
Up crossed(const Up& a, const Up& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
}  // namespace

// (past the vertical TELEMETRY's pitch goes on past 90 and its roll says he is over: body/src/core/attitude.h)
Up up_of(double pitch, double roll) {
  const double c = d_fabs(cos_deg(pitch));
  return {sin_deg(pitch), c * sin_deg(roll), c * cos_deg(roll)};
}

void attitude_of(const Up& u, double* pitch, double* roll) {
  using planner::real;
  double p = planner::degrees(planner::m_atan2((real)u.x, (real)d_sqrt(u.y * u.y + u.z * u.z)));
  if (u.z < 0) p = p > 0 ? 180 - p : -180 - p;
  *pitch = p;
  *roll = planner::degrees(planner::m_atan2((real)u.y, (real)u.z));
}

// (the sensor turns about x at the roll rate, about y at minus the pitch rate, about z at the yaw rate: attitude.cpp)
Up carried(const Up& u, double dt, const double rate[3]) {
  const Up w = {rate[1] * dt * kRad, -rate[0] * dt * kRad, rate[2] * dt * kRad};
  const Up a = crossed(u, w), b = crossed(a, w);
  return unit({u.x + a.x + b.x / 2, u.y + a.y + b.y / 2, u.z + a.z + b.z / 2});
}

void apart(const Up& read, const Up& expected, double* pitch, double* roll) {
  const Up w = crossed(read, expected);  // the turn that takes expected to read, but for one about up itself
  const double side = d_sqrt(expected.y * expected.y + expected.z * expected.z);  // 0: his nose straight up or down
  *roll = w.x / kRad;
  *pitch = side > 0 ? (expected.y * w.z - expected.z * w.y) / side / kRad : 0;
}

void picture_turn(const state::Body& model, const double body[3], const state::Head& from, const state::Head& to, double out[3]) {
  // the body's turn about ahead, left and up in its own axes; then the camera after it, in the camera's axes before
  const state::Frame3 a = state::camera_in_body(model, from), b = state::turned_about({-body[1], body[0], body[2]}).of(state::camera_in_body(model, to));
  state::Frame3 back;  // the camera before, in the one after: what it sees turns the other way than it does
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      back.R[i][j] = 0;
      for (int k = 0; k < 3; k++) back.R[i][j] += b.R[k][i] * a.R[k][j];
    }
  const state::P3 w = state::turn_of(back);  // about the camera's right, down and ahead
  out[0] = w.y, out[1] = -w.x, out[2] = w.z;
}

bool picture_place(const double turn[3], double x, double y, double* to_x, double* to_y) {
  // the turn as one about an axis (x right, y down, z ahead): what he sees goes right about y, down about -x, clockwise about z
  const Up w = {-turn[1] * kRad, turn[0] * kRad, turn[2] * kRad}, p = {x, y, 1};
  const double angle = d_sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
  // (Rodrigues: p + s (w x p) + c (w x (w x p)), s = sin a / a, c = (1 - cos a) / a^2)
  const double s = angle > 1e-6 ? sin_deg(angle / kRad) / angle : 1, c = angle > 1e-6 ? (1 - cos_deg(angle / kRad)) / (angle * angle) : 0.5;
  const Up a = crossed(w, p), b = crossed(w, a);
  const double z = p.z + s * a.z + c * b.z;
  if (!(z > 0.1)) return false;
  *to_x = (p.x + s * a.x + c * b.x) / z;
  *to_y = (p.y + s * a.y + c * b.y) / z;
  return true;
}

}  // namespace cross
}  // namespace kilo
