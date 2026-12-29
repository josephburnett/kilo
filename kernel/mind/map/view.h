// view: where the camera is and how its lens puts a direction on the picture, as the estimator (map/estimate.h) needs
// them: the one lens model and the one camera pose. Axes: the world x ahead of where he first stood, y to his left, z
// up; a camera x to the right of its picture, y down it, z out along its axis. Angles as TELEMETRY and the head have
// them: pitch nose down +, roll right side up +, pan + left, tilt + nose up.
//
// A View is the part of the camera's pose that does not depend on where he is: with him at the origin heading along x,
// where the camera is and which way it looks. So the camera at (x, y, heading) is Rz(heading) of it, moved to (x, y),
// and what a place does to a picture is three numbers' worth of calculus.
#ifndef KILO_MIND_MAP_VIEW_H
#define KILO_MIND_MAP_VIEW_H
#include <stdint.h>

namespace kilo {
namespace map {

// The lens of the working picture: a pinhole with one term of radial distortion.
struct Lens {
  float f = 0;             // focal length, px
  float cx = 0, cy = 0;    // where its axis meets the picture, px from the top left
  float k1 = 0;            // a point at r (in focal lengths) off the axis lands at r (1 + k1 r^2)
  float width = 0, height = 0;  // the picture, px
  // Where a point p of the camera's axes lands. False: behind the camera (or nearly). J: d(u, v) / dp.
  bool project(const float p[3], float* u, float* v, float J[2][3] = nullptr) const;
  // The direction (unit) a place on the picture looks along, in the camera's axes.
  void ray(float u, float v, float m[3]) const;
  bool holds(float u, float v) const { return u >= 0 && v >= 0 && u < width && v < height; }
};

// How the camera sits on him: the neck on the body, the camera's centre in the head (mm), and how far its axis is
// turned off the head's own (deg: to the left, up, clockwise as it looks).
struct Mount {
  float neck_x = 0, neck_z = 0;  // the pan axis ahead of the shoulders' middle, and above it
  float eye_x = 0, eye_z = 0;    // the lens ahead of the neck, and above it, with the head level
  float off_pan = 0, off_tilt = 0, off_roll = 0;
};

struct View {
  float A[3][3] = {{0, 0, 1}, {-1, 0, 0}, {0, -1, 0}};  // his heading's axes from the camera's
  float c[3] = {0, 0, 0};                              // the lens, from the floor under his shoulders' middle (mm)
};
// up: which way is up in his own axes (ahead, left, up), by the board's attitude. height: his shoulders' middle above
// the floor.
View view_of(const Mount& m, const float up[3], float height_mm, float pan_deg, float tilt_deg);
// Up in his axes by TELEMETRY's attitude (cross/turn.h up_of, the one definition, turned into his axes).
void up_in_body(double pitch_deg, double roll_deg, float up[3]);

// ---- three by three, in float ----
inline void mul(const float a[3][3], const float v[3], float out[3]) {
  for (int i = 0; i < 3; i++) out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2];
}
inline void mul_t(const float a[3][3], const float v[3], float out[3]) {  // by the transpose
  for (int i = 0; i < 3; i++) out[i] = a[0][i] * v[0] + a[1][i] * v[1] + a[2][i] * v[2];
}
// Rz(heading) of a vector.
inline void turn_z(float c, float s, const float v[3], float out[3]) {
  out[0] = c * v[0] - s * v[1], out[1] = s * v[0] + c * v[1], out[2] = v[2];
}

}  // namespace map
}  // namespace kilo

#endif
