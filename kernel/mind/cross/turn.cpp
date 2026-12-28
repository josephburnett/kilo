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

void picture_turn(const double body[3], double pan0, double tilt0, double pan1, double tilt1, double out[3]) {
  // the turn about ahead, left and up in his own axes, the head's pan with it
  const double ahead = -body[1], left = body[0], up = body[2] + (pan1 - pan0);
  const double pan = (pan0 + pan1) / 2, tilt = (tilt0 + tilt1) / 2;
  const double cp = cos_deg(pan), sp = sin_deg(pan), ct = cos_deg(tilt), st = sin_deg(tilt);
  const double f = ahead * cp + left * sp, l = left * cp - ahead * sp - (tilt1 - tilt0);  // the head's, before its tilt
  out[0] = up * ct - f * st;     // the camera to the left: what it sees goes right
  out[1] = -l;                   // nose down: up
  out[2] = -(f * ct + up * st);  // clockwise from behind: anticlockwise
}

}  // namespace cross
}  // namespace kilo
