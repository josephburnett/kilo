// turn: turning as the gyro and the head's keys say it: which way is up after a turn, and how a picture moves with the
// camera. Angles in degrees, pitch and roll as TELEMETRY has them (nose down +, right side up +), yaw + left.
#ifndef KILO_MIND_CROSS_TURN_H
#define KILO_MIND_CROSS_TURN_H
#include "cross/samples.h"
#include "state/view.h"

namespace kilo {
namespace cross {

// A direction in the sensor's axes (x back, y right, z up): up, as its accelerometer has it at rest.
struct Up {
  double x = 0, y = 0, z = 1;
};
Up up_of(double pitch_deg, double roll_deg);
void attitude_of(const Up& u, double* pitch_deg, double* roll_deg);
// Up after he turned at these rates for dt_s.
Up carried(const Up& u, double dt_s, const double rate[3]);
// Up at `from_us` carried by the samples to to_us. False: they do not say.
template <class S>
bool carry(const S& s, double from_us, double to_us, double gap_us, Up* u) {
  return over(s, from_us, to_us, gap_us, [u](double dt, const double* rate) { *u = carried(*u, dt, rate); });
}
// How far `read` is tipped from `expected`: about his side axis (pitch) and his long one (roll).
void apart(const Up& read, const Up& expected, double* pitch_deg, double* roll_deg);

// How a picture moves (deg: to the right, down, clockwise as seen) when the body turned by `body` (pitch, roll, yaw, as the
// gyro's rates add up) and the head's servos went from what `from` has them told to `to`. The camera's turn is the one
// model's (state/view.h camera_in_body): no second account of the neck is kept here.
void picture_turn(const state::Body& model, const double body[3], const state::Head& from, const state::Head& to, double out[3]);
// Where a point of the picture goes under such a turn. x to the right and y down from where the lens looks, in focal
// lengths, so no lens is in it: the caller's lens takes a pixel there and back. False: it goes behind the camera.
bool picture_place(const double turn[3], double x, double y, double* to_x, double* to_y);

}  // namespace cross
}  // namespace kilo

#endif
