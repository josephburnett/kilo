// view: where the camera and the distance sensor are, and what they look at, given where he is and how his joints
// stand: the one place that has it, by the one model (planner/model.h; spec [model.head], [model.camera],
// [model.sensor]). The check of the picture against the gyro, the estimator of where he is (docs/how-it-works.md, "Sight, the
// map and where he is"), the made scenes (kernel/host/made_scene.h) and the laptop ask here.
//
// The frames, each right handed, in mm:
//   world    fixed to the floor: x and y along it, z up, 0 at the floor
//   body     the model's: from midway between the shoulder axles, x ahead, y left, z up
//   head     from the neck, x ahead, y left, z up: the body's own while both servos are told 0. The pan servo turns it
//            about the neck's axis, which goes through the neck point and stands tipped in the body ([model.head]
//            pan_tip_deg forward, pan_lean_deg to his left); the tilt servo rides on the pan and turns it about its own
//            y. Each servo turns a share of what it is told (pan_scale, tilt_scale)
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
// Turned once about the axis `by` points along, by its length in degrees (the way a screw goes in), and the other way
// round: the one turn that makes the frame, 0 for none.
Frame3 turned_about(const P3& by_deg);
P3 turn_of(const Frame3& f);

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

// The head: what its servos are told, degrees, pan + left and tilt + nose up (cross/checks.h head_turned() gives both, as
// late as the servos follow). Where that has the head is head_in_body()'s to say, and nobody else's.
struct Head {
  double pan = 0, tilt = 0;
};
Frame3 body_in_world(const Where& w);
// The one place that has the neck: the head in the body for what the two servos are told.
Frame3 head_in_body(const Body& body, const Head& h);
Frame3 camera_in_head(const Body& body);
Frame3 sensor_in_head(const Body& body);
// The camera and the distance sensor in the body: what turns with the head goes by these.
Frame3 camera_in_body(const Body& body, const Head& h);
Frame3 sensor_in_body(const Body& body, const Head& h);
// What the distance sensor hears: how far off its axis a thing may be, and how steeply its beam must meet a face (degrees between
// the two) for the echo to come back: the floor's angle when the cone's lower edge first hears that.
struct Hears {
  double cone = 0, steep = 0;
};
Hears sensor_hears(const Body& body);
// The function everything uses: where the camera is, given where he is and his joints.
Frame3 camera_in_world(const Body& body, const Where& w, const Head& h);
Frame3 sensor_in_world(const Body& body, const Where& w, const Head& h);

// Which way the distance sensor's beam goes when TELEMETRY reads this pitch and roll (degrees: the body's own attitude is
// that less what the sensor reads level, body_attitude()) and the head's servos are told `h`: degrees below level, and to
// the left of where his body points; and how far above his body's origin it leaves (mm).
struct Beam {
  double down = 0, left = 0, rise = 0;
};
Beam beam_of(const Body& body, double pitch, double roll, const Head& h);

// The floor's echo: the one rule of what the distance sensor reads of a level floor, for a beam that leaves `high` mm
// above it and looks `down` degrees below level. The range (and so the guard), the grid, the floor about his feet and
// the looks that are chosen all ask here.
// What it reads is learned from his recordings ([model.sensor] floor_*; learn/floor.h): the way along one ray of the
// cone, floor_answer_deg off the axis towards the floor, from the sensor to the floor, and floor_late_mm more (at); a
// reading no more than floor_under_mm nearer and floor_over_mm further than that is the echo of the floor he stands on
// (lo to hi: own), which is what says "there is floor, a foot may go there". A wall or a hand beyond an edge, and ground
// that lies lower than his feet, answer from elsewhere.
// For whoever must not take the floor for a thing (the guard) the window is wider: from [loops.range] floor_share of
// where the cone's near rim meets the floor (rim: nothing of a floor can answer from nearer) up to the furthest the
// floor's echo is expected from, the cone's far rim or `hi`, and [loops.grid] floor_far_pct more. Nearer, it is
// something that stands before the floor; further, the floor did not answer there.
// Where on the floor an echo came from the recordings do not say (learned.toml [model.sensor]): no nearer than where the
// near rim meets it, `ground` mm over the floor from under the sensor, and that nearest place is the one taken as heard.
struct FloorEcho {
  double from = 0;                   // mm along the beam; 0: the beam does not look at the floor
  double rim = 0, axis = 0, far = 0;
  double at = 0;                     // what the sensor is expected to read of the floor
  double lo = 0, hi = 0;             // a reading from lo to hi is the echo of the floor he stands on
  double ground = 0;                 // mm over the floor, from under the sensor: the nearest ground the echo can be of
  bool in_reach = false;             // its axis meets the floor within what the sensor measures
  bool looks() const { return from > 0; }
  bool is(double reading_mm) const { return from > 0 && reading_mm >= from && reading_mm <= far; }
  bool own(double reading_mm) const { return from > 0 && reading_mm >= lo && reading_mm <= hi; }
};
// The rule's own two numbers, for whoever asks with others than the model's (learn/floor.h): what the sensor reads of a
// floor `high` below it with the beam `down` below level.
double floor_reads(const Body& body, double down_deg, double high_mm, double answer_deg, double late_mm);
FloorEcho floor_echo(const Body& body, double down_deg, double high_mm);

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
