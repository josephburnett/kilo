#include "map/view.h"
#include "cross/turn.h"
#include "planner/fmath.h"

namespace kilo {
namespace map {

using planner::m_cos;
using planner::m_sin;
using planner::m_sqrt;
using planner::radians;

bool Lens::project(const float p[3], float* u, float* v, float J[2][3]) const {
  if (!(p[2] > 1e-6f)) return false;
  const float iz = 1 / p[2], xn = p[0] * iz, yn = p[1] * iz, r2 = xn * xn + yn * yn, d = 1 + k1 * r2;
  if (!(d > 0.2f)) return false;  // past where the distortion folds the picture back
  *u = cx + f * d * xn, *v = cy + f * d * yn;
  if (J != nullptr) {
    // d(u, v) / d(xn, yn), then d(xn, yn) / dp
    const float uu = f * (d + 2 * k1 * xn * xn), uv = f * 2 * k1 * xn * yn, vv = f * (d + 2 * k1 * yn * yn);
    J[0][0] = uu * iz, J[0][1] = uv * iz, J[0][2] = -(uu * xn + uv * yn) * iz;
    J[1][0] = uv * iz, J[1][1] = vv * iz, J[1][2] = -(uv * xn + vv * yn) * iz;
  }
  return true;
}

void Lens::ray(float u, float v, float m[3]) const {
  const float xd = (u - cx) / f, yd = (v - cy) / f;
  float xn = xd, yn = yd;
  for (int i = 0; i < 6; i++) {  // the distortion undone by repeating it: it is small
    const float d = 1 + k1 * (xn * xn + yn * yn);
    xn = xd / d, yn = yd / d;
  }
  const float n = 1 / m_sqrt(xn * xn + yn * yn + 1);
  m[0] = xn * n, m[1] = yn * n, m[2] = n;
}

void up_in_body(double pitch_deg, double roll_deg, float up[3]) {
  const cross::Up u = cross::up_of(pitch_deg, roll_deg);  // the sensor's axes: x back, y right, z up
  up[0] = (float)-u.x, up[1] = (float)-u.y, up[2] = (float)u.z;
}

View view_of(const Mount& m, const float up[3], float height_mm, float pan_deg, float tilt_deg) {
  // His heading's axes from his own: the rows are ahead (level), left and up as his own axes have them.
  float B[3][3];
  const float h = m_sqrt(1 - up[0] * up[0]);  // his long axis less its part along up; 0: nose straight up or down
  if (h > 1e-3f) {
    B[0][0] = h, B[0][1] = -up[0] * up[1] / h, B[0][2] = -up[0] * up[2] / h;
  } else {
    B[0][0] = 0, B[0][1] = 0, B[0][2] = up[0] > 0 ? -1.0f : 1.0f;
  }
  for (int k = 0; k < 3; k++) B[2][k] = up[k];
  B[1][0] = B[2][1] * B[0][2] - B[2][2] * B[0][1];
  B[1][1] = B[2][2] * B[0][0] - B[2][0] * B[0][2];
  B[1][2] = B[2][0] * B[0][1] - B[2][1] * B[0][0];
  // The head on the body: the pan about his up, then the tilt about the head's own side axis (nose up +).
  const float cp = m_cos(radians(pan_deg + m.off_pan)), sp = m_sin(radians(pan_deg + m.off_pan));
  const float ct = m_cos(radians(tilt_deg + m.off_tilt)), st = m_sin(radians(tilt_deg + m.off_tilt));
  const float cr = m_cos(radians(m.off_roll)), sr = m_sin(radians(m.off_roll));
  // the head's axes (ahead, left, up) in his: Rz(pan) Ry(-tilt)
  const float H[3][3] = {{cp * ct, -sp, -cp * st}, {sp * ct, cp, -sp * st}, {st, 0, ct}};
  // the camera's axes in the head's: right, down and out, turned about its axis by off_roll
  const float C[3][3] = {{0, 0, 1}, {-cr, sr, 0}, {-sr, -cr, 0}};
  View v;
  float HC[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) HC[i][j] = H[i][0] * C[0][j] + H[i][1] * C[1][j] + H[i][2] * C[2][j];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) v.A[i][j] = B[i][0] * HC[0][j] + B[i][1] * HC[1][j] + B[i][2] * HC[2][j];
  const float eye[3] = {m.eye_x, 0, m.eye_z};
  float in_body[3], lens[3];
  mul(H, eye, in_body);
  in_body[0] += m.neck_x, in_body[2] += m.neck_z;
  mul(B, in_body, lens);
  v.c[0] = lens[0], v.c[1] = lens[1], v.c[2] = lens[2] + height_mm;
  return v;
}

}  // namespace map
}  // namespace kilo
