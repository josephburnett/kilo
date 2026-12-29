// view: where the camera and the distance sensor are, and what they look at, given where he is and how his joints
// stand: the one place that has it, by the one model (planner/model.h; spec [model.head], [model.camera],
// [model.sensor]). The check of the picture against the gyro, the estimator of where he is (docs/how-it-works.md, "Sight, the
// map and where he is"), the made scenes (kernel/host/made_scene.h) and the laptop ask here.
//
// The frames, each right handed, in mm:
//   world    fixed to the floor: x and y along it, z up, 0 at the floor
//   body     the model's: from midway between the shoulder axles, x ahead, y left, z up
//   head     from the neck, x ahead, y left, z up, turned with the pan (+ left), then the tilt (+ nose up)
//   camera   from the lens: x to the right in the picture, y down in it, z along the way it looks
//   sensor   the distance sensor's: from its front, x along its beam, y left, z up
//
// A place in a picture is a share of its width and of its height, from its top left corner: the same in the raw picture,
// the working one and the reduced one. In pixels it is that times the picture's width or height, a pixel's middle at a half.
#ifndef KILO_MIND_STATE_VIEW_H
#define KILO_MIND_STATE_VIEW_H
#include "state/moment.h"

namespace kilo {
namespace planner {
struct BodyModel;
}
namespace state {
struct Body;

struct P3 {
  double x = 0, y = 0, z = 0;
  P3 operator+(const P3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  P3 operator-(const P3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  P3 operator*(double k) const { return {x * k, y * k, z * k}; }
};
inline double dot(const P3& a, const P3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// One frame in another: its axes (the columns) and where its origin is.
struct Frame3 {
  double R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  P3 at;
  P3 turned(const P3& p) const;           // a direction of its own, in the other
  P3 turned_back(const P3& p) const;      // ... and one of the other, in its own
  P3 out(const P3& p) const { return turned(p) + at; }          // a point of its own, in the other
  P3 in(const P3& p) const { return turned_back(p - at); }      // a point of the other, in its own
  Frame3 of(const Frame3& inner) const;   // a frame of its own, in the other
};
// Turned about up by `left` degrees, then its nose down by `down`, then its right side up by `right_up`.
Frame3 turned_by(double left_deg, double down_deg, double right_up_deg);

// Where he is: the body in the world. pitch and roll are the body's own, degrees, nose down + and right side up +
// (TELEMETRY's less what the sensor reads level: body_attitude()).
struct Where {
  double x = 0, y = 0;     // mm
  double heading = 0;      // degrees, + left
  double height = 0;       // mm: the body's origin above the floor (height_of())
  double pitch = 0, roll = 0;
};
void body_attitude(const planner::BodyModel& m, double telemetry_pitch, double telemetry_roll, Where* w);
// How high the body's origin is with these joints and this attitude, his lowest point on the floor.
double height_of(const planner::BodyModel& m, const Moment& joints, double pitch, double roll);

// The head: where its servos have it, degrees, pan + left and tilt + nose up (cross/checks.h head_turned() gives both).
struct Head {
  double pan = 0, tilt = 0;
};
Frame3 body_in_world(const Where& w);
Frame3 head_in_body(const planner::BodyModel& m, const Head& h);
Frame3 camera_in_head(const Body& body);
Frame3 sensor_in_head(const Body& body);
// What the distance sensor hears: how far off its axis a thing may be, and how steeply its beam must meet a face (degrees between
// the two) for the echo to come back: the floor's angle when the cone's lower edge first hears that.
struct Hears {
  double cone = 0, steep = 0;
};
Hears sensor_hears(const Body& body);
// The function everything uses: where the camera is, given where he is and his joints.
Frame3 camera_in_world(const Body& body, const Where& w, const Head& h);
Frame3 sensor_in_world(const Body& body, const Where& w, const Head& h);

// How far clockwise what a camera sees is turned from upright, degrees: 0 when down in the world is down in its picture.
double upright_deg(const Frame3& camera_in_world);

// The lens. Where in the picture a point of the camera's frame is seen; false: it is behind, or so far aside that the
// distortion's numbers no longer hold. It may lie outside the picture (u, v not in 0 to 1).
bool seen_at(const Body& body, const P3& in_camera, double* u, double* v);
// ... with how a step of the point moves that place: J, d(u, v) by the point's x, y and z.
bool seen_at(const Body& body, const P3& in_camera, double* u, double* v, double J[2][3]);
// The other way: which way a place in the picture looks, in the camera's frame, as long along the optical axis as 1.
P3 looks_along(const Body& body, double u, double v);
// The rows are read one after another: how long after the first a place's row is, ms.
double row_after_ms(const Body& body, double v);
// His own face is there and nothing of the room is seen (spec [model.camera] hidden_*).
bool his_face(const Body& body, double u, double v);
// How many pixels of a picture `width` across a small turn moves its middle, a degree.
double px_per_deg(const Body& body, int width);

}  // namespace state
}  // namespace kilo

#endif
