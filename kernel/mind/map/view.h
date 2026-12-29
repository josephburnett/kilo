// view: the camera as the estimator (map/estimate.h) holds it. Where the camera is and what its lens does are
// state/view.h's, the one place that has them; here is only what the estimator keeps of them and the units it works
// in: pixels of the working picture, which a track's place is given in, and float.
//
// A View is the part of the camera's place that does not hang on where he is: with him at the world's origin heading
// along x, where the lens is and which way it looks (state::camera_in_world for that Where), and the same of the
// distance sensor's beam. So the camera at (x, y, heading) is Rz(heading) of it, moved to (x, y), and what his place
// does to a picture is three numbers' worth of calculus.
#ifndef KILO_MIND_MAP_VIEW_H
#define KILO_MIND_MAP_VIEW_H
#include <stdint.h>
#include "camera/camera.h"
#include "state/view.h"

namespace kilo {
namespace map {

constexpr float kWide = camera::kWidth / 2, kHigh = camera::kHeight / 2;  // the working picture, px

struct View {
  float A[3][3] = {{0, 0, 1}, {-1, 0, 0}, {0, -1, 0}};  // his heading's axes from the camera's
  float c[3] = {0, 0, 0};                              // the lens, from the floor under his body's origin (mm)
  float beam[3] = {1, 0, 0};                           // which way the distance sensor's beam goes, in his heading's axes
  float beam_at[3] = {0, 0, 0};                        // ... and where it leaves
};
// how: his height, pitch and roll (state::Where; its x, y and heading are not read).
View view_of(const state::Body& body, const state::Where& how, const state::Head& head);

// Where a point p of the camera's axes lands in the working picture, px (state::seen_at). False: behind the camera, or
// past where the lens's numbers hold. J: d(u, v) / dp.
bool lands(const state::Body& body, const float p[3], float* u, float* v, float J[2][3] = nullptr);
// The direction (unit) a place of the working picture looks along, in the camera's axes (state::looks_along).
void ray(const state::Body& body, float u, float v, float m[3]);

// ---- three by three, in float ----
inline void mul(const float a[3][3], const float v[3], float out[3]) {
  for (int i = 0; i < 3; i++) out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2];
}
inline void mul_t(const float a[3][3], const float v[3], float out[3]) {  // by the transpose
  for (int i = 0; i < 3; i++) out[i] = a[0][i] * v[0] + a[1][i] * v[1] + a[2][i] * v[2];
}

}  // namespace map
}  // namespace kilo

#endif
