// dynamics: Kilo as one compliant body on the floor, his joints moved frame by frame: what the tricks are
// judged on (the servos' lag, the legs' give, friction), where the predictor (engine/predict.h) is rigid and at
// rest at every sample.
//
// Not in the Pi's image: the laptop's library only (kernel/host/core), in double precision.
//
// One rigid body in 3-D on a flat floor, with the one model's masses, legs, tail and outline
// (planner/model.h; the geometry is engine/rest.h's):
//
// - the contacts: the points of engine/rest.h, each a spring-damper normal force and a stick-slip friction (a
//   spring along the floor to an anchor that slides when the force passes mu N) ([model.contact]);
// - the servos: the command of each 20 ms tick (the frames' easing, the end of each servo's travel, the
//   board's safety slew), a dead time and a first-order response, and a compliance: each leg joint gives
//   sag_deg_per_kgcm for the load its leg's contacts put on it, answering as the servo does;
// - the moving legs move the centre of mass. Lying, the moving parts' angular momentum about it turns the
//   frame too (a leg swung one way turns the body the other way); standing it is left out (small on four feet,
//   and what the rear-up was fitted without);
// - standing, the nose is the outline's fixed points and the shoulder housings carry nothing (outside()
//   watches the front ones); lying, the head moves on its two servos, with its own mass and its own points
//   (the ears, the cheeks, the muzzle, the chin), and the housings carry;
// - the IMU reads the body's pitch and roll plus the model's offsets.
//
// It does not model the tail servo giving, a foot rolling on its disc, a soft floor, a servo running out of
// torque, or backlash.
//
// The joints' compliance moves the contact points, and that motion is NOT fed into the contacts' dampers (only
// the commanded joints' motion is): fed in, the stiff dampers and the compliance form a loop that rings at the
// time step on a three-point stance.
#ifndef KILO_MIND_SIM_DYNAMICS_H
#define KILO_MIND_SIM_DYNAMICS_H
#include <stdint.h>
#include <vector>
#include "engine/rest.h"

namespace kilo {
namespace sim {

using engine::kJoints;
using planner::BodyModel;
using planner::real;
using planner::V3;

// The points that may touch the floor: engine/rest.h's Point, then the moving head's.
enum HeadPoint : int {
  kEarL = engine::kPoints, kEarR, kCheekL, kCheekR, kMuzzleL, kMuzzleR, kChinL, kChinR, kSimPoints,
};
const char* point_name(int p);  // "lf_foot" ... "chin_r"; null past the last

struct Params {
  BodyModel m;
  real mu[kSimPoints];              // each point's friction (init(): [model.contact] foot_mu)
  real offset_deg[kJoints] = {};    // each joint really sits this far off what it is sent (a study)
  bool lying = false;               // the head on its servos and the internal momentum (above)
  explicit Params(const BodyModel& body, bool lying_ = false);
};

// One frame of a play: the joints it goes to (NaN: as the frame before), its move's and hold's ticks.
struct Frame {
  real ang[kJoints];
  int dur, hold, easing;  // easing: tricks::Easing
};
// The mind's closed-loop wait at a frame (tricks/model.h TrickGate).
struct Gate {
  int frame, kind;  // kind: tricks::GateKind
  real past_deg;
  int lead_ms, max_ticks;
};
// The board in the loop: at each tick of the play it is given the IMU's reading (TELEMETRY's pitch and roll
// and their rates, degrees) and answers with the joints it sends (degrees, canonical order). *on_tripod: its
// stream stands him on his hind feet and tail (the fall reflex then judges the pitch by [fall] tripod_pitch_deg).
using BoardTick = void (*)(void* ctx, int tick, const real imu[4], real joints[kJoints], int* on_tripod);

struct Ask {
  std::vector<Frame> frames;
  real start[kJoints], end[kJoints];  // held for settle_s before; where a stop goes
  real settle_s = (real)0.6;
  int stop_tick = -1, stop_ticks = 75;  // cut there (-1: not), then straight to `end` over stop_ticks
  int after_ticks = 100;                // held after the last command
  real t_end = -1;                      // s after the play's first tick (< 0: to the commands' end)
  const real (*R0)[3] = nullptr;        // body -> world he starts in (null: level)
  std::vector<Gate> gates;              // read on the model's own TELEMETRY every 40 ms, as the player reads them
  bool gate_mirror = false;             // the trick plays mirrored
  uint64_t tripod = 0;  // the frames whose keys carry the tripod's support (when no board says)
  BoardTick board = nullptr;            // not with gates
  void* board_ctx = nullptr;
};

enum EventKind : int { kContact = 0, kGate = 1, kFell = 2 };
struct Event {
  double t;
  int kind;
  int gate, how, waited_ticks;  // kGate: how is tricks::GateHow
  uint64_t gone, added;         // kContact: the points that left the floor and that came onto it
};

// What happened, a sample every 20 ms from the play's first tick.
struct Played {
  std::vector<double> t, nose_up, roll;  // s; degrees as TELEMETRY has them, but nose UP +
  std::vector<int> frame;                // the frame playing (-2: after the end or a stop)
  std::vector<uint64_t> contacts;        // the points carrying more than 5 g
  std::vector<double> load, clear, grip;  // each sample's kSimPoints: g; mm above the floor; |F along| / N
  std::vector<double> up, gyro;  // each sample's 3: the world's up in the body frame; TELEMETRY's rates
  std::vector<double> servo;     // each sample's kJoints: the load on the servo over ~0.1 s, kg cm
  double slid[kSimPoints] = {};                    // mm each point slid along the floor
  double torque[kJoints] = {}, torque_t[kJoints] = {};  // the most of `servo`, and when
  std::vector<Event> events;
  double fell_t = -1;  // when the body's fall reflex would have tripped (-1: never)
  double over_t = -1;  // when he went over, the predictor's verdict (engine/predict.h): something but what he may
  int over_what = -1;  // ...rest on carried him (the point), or the reflex tripped (-1)
};

Played play(const Params& p, const Ask& ask);

// The points (body frame), the centre of mass and the inertia about it at joint angles q as they stand; the
// points `on` can touch the floor.
struct Shape {
  V3 p[kSimPoints];
  real r[kSimPoints];
  uint64_t on;
  V3 c;
  real I[3][3];
};
void shape(const Params& p, const real q[kJoints], Shape* out);

}  // namespace sim
}  // namespace kilo
#endif
