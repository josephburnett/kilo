#include "map/view.h"
#include "planner/fmath.h"

namespace kilo {
namespace map {

View view_of(const state::Body& body, const state::Where& how, const state::Head& head) {
  state::Where w = how;
  w.x = w.y = w.heading = 0;
  const state::Frame3 cam = state::camera_in_world(body, w, head), sensor = state::sensor_in_world(body, w, head);
  View v;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) v.A[i][j] = (float)cam.R[i][j];
  v.c[0] = (float)cam.at.x, v.c[1] = (float)cam.at.y, v.c[2] = (float)cam.at.z;
  for (int i = 0; i < 3; i++) v.beam[i] = (float)sensor.R[i][0];
  v.beam_at[0] = (float)sensor.at.x, v.beam_at[1] = (float)sensor.at.y, v.beam_at[2] = (float)sensor.at.z;
  return v;
}

bool lands(const state::Body& body, const float p[3], float* u, float* v, float J[2][3]) {
  double su, sv, D[2][3];
  if (!state::seen_at(body, {p[0], p[1], p[2]}, &su, &sv, J != nullptr ? D : nullptr)) return false;
  *u = (float)su * kWide, *v = (float)sv * kHigh;
  if (J != nullptr)
    for (int k = 0; k < 3; k++) J[0][k] = (float)D[0][k] * kWide, J[1][k] = (float)D[1][k] * kHigh;
  return true;
}

void ray(const state::Body& body, float u, float v, float m[3]) {
  const state::P3 d = state::looks_along(body, u / kWide, v / kHigh);
  const float n = 1 / (float)planner::m_sqrt((planner::real)(d.x * d.x + d.y * d.y + d.z * d.z));
  m[0] = (float)d.x * n, m[1] = (float)d.y * n, m[2] = (float)d.z * n;
}

}  // namespace map
}  // namespace kilo
