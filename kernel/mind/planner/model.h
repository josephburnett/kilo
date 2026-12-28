// model: Kilo's geometry and masses, and the attitude and support-polygon
// arithmetic on them: the one body model, the mind's and the laptop's (which
// reads it through the core library, kernel/host/core). The frames and
// conventions:
//
// - Body frame: origin midway between the four shoulder axles, x forward,
//   y LEFT, z UP, mm. Legs in protocol order LF RF RB LB.
// - A foot as a POSE gives it (in mm): x fore-aft from under its shoulder (+ forward),
//   z its depth below the shoulder, to the centre of the foot disc; the
//   ground is foot_r_mm lower.
// - Attitude as TELEMETRY reports it: pitch nose DOWN +, roll RIGHT side up
//   +. Body to world: R = Ry(pitch) Rx(-roll).
// - With every support foot on flat ground,
//     z_i + r = H - a X_i - b Y_i,  a = tan(pitch) / cos(roll),  b = tan(roll).
//
// The numbers are the spec's (protocol/model.toml, learned.toml), and reach the model by one way: the generated struct
// that has every one of them (proto/kilo_model.h ModelNumbers) makes a BodyModel, which has what the engine works with,
// in the planner's precision. So a BodyModel of other numbers is the engine on them: a study, a fit, a recording
// replayed (--set).
#ifndef KILO_MIND_PLANNER_MODEL_H
#define KILO_MIND_PLANNER_MODEL_H
#include <stdint.h>
#include "planner/fmath.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace planner {

constexpr int LF = 0, RF = 1, RB = 2, LB = 3;
constexpr int kLegs = 4;
constexpr bool kFront[kLegs] = {true, true, false, false};
constexpr bool kLeft[kLegs] = {true, false, false, true};
constexpr real kGmmS2 = (real)9810.0;

// The loads (kg cm) a move's time is counted at (engine/servo_load.h).
constexpr int kLoadLevels = (int)(sizeof kSpec.model.servo.load_levels_kgcm / sizeof kSpec.model.servo.load_levels_kgcm[0]);
inline constexpr Numbers<real>::Model::Servo kServoLevels{};  // (in the planner's precision)
inline constexpr const real (&kLoadLevelsKgcm)[kLoadLevels] = kServoLevels.load_levels_kgcm;

struct Mass {
  real grams, x, y, z;  // a lumped mass at a point of the body frame
};

struct V2 {
  real x, y;
};
struct V3 {
  real x, y, z;
};
struct Attitude {
  real pitch, roll;  // degrees
};

struct BodyModel {
  // The spec's numbers, or the ones given.
  BodyModel() : BodyModel(ModelNumbers()) {}
  explicit BodyModel(const ModelNumbers& n);
  // geometry (the LEG_* params), measured
  real l1_mm;
  real l2_mm;
  real foot_r_mm;
  real length_mm;  // front to back shoulder axle
  real track_mm;  // left to right foot centre
  // masses: a fit to the centre of gravity measured at STAND
  real stand_com_x_mm;  // ahead of the origin
  Mass body;
  Mass battery;
  Mass pi;
  real upper_leg_g;
  real upper_leg_at;
  real lower_leg_g;
  real lower_leg_at;
  // servos: fitted to the floor recordings: a dead time, then a
  // first-order response
  real servo_lag_ms;
  real servo_tau_ms;
  real slew_deg_per_tick;
  real reach_frac;
  real knee_max_deg;
  // corrections for this robot (spec [model.correction]): what a self-measurement finds, all
  // zero until one is applied (kilo model fit --apply); com() adds them.
  real com_dx_mm;  // the whole robot's centre of mass, forward
  real com_dy_mm;  // ...to the left
  real com_dz_mm;  // ...up
  // what TELEMETRY reads when he stands level: pitch nose down +, roll right side up + (the rest
  // finder's attitudes as TELEMETRY shows them, engine/rest.h)
  real imu_pitch_deg;
  real imu_roll_deg;
  // on the hind feet and the tail tip alone he stands leaned up to this far to either side, where the rigid
  // rest finder has him level (engine/rest.h leg_load counts it)
  real tripod_lean_deg;
  // each leg longer than commanded: only the dynamics (sim/) and the fit of the recordings read it
  real leg_dz_mm[kLegs];
  // the tail (spec [model.tail]) and the frame's outline ([model.outline]; some fitted): what may touch
  // the floor sitting and lying, for the rest finder (engine/rest.h)
  struct Tail {
    real pivot_x, pivot_z;
    real len, droop_deg;
    real axis_deg, sign;
    real g, com_frac;
    real servo_kgcm, mu;  // ESTIMATES
  } tail;
  struct Outline {
    real rear_x, belly_z;
    real haunch_z;  // the rear corners' height (fitted to recorded rear-ups)
    real back_z, pi_rear_x;
    real pi_top_z, nose_x;
    real nose_z, half_width;
    real hip_r, knee_r;
    real top_half_width;  // the top edges he rolls over (pi_top_z)
    real floor_mu;  // his frame, head and feet sliding on what he lies on
  } outline;
  // the frame lump's inertia box (spec [model.inertia]; the trick dynamics, kernel/mind/sim)
  real frame_box_mm[3];
  // the floor under his feet, in the trick dynamics (spec [model.contact]: none of it measured)
  struct Contact {
    real foot_mu;  // feet and tail tip on the floor
    real stiffness_g_s2;  // each contact a spring...
    real damping_g_s;  // ...and a damper
  } contact;
  // the head ([model.head], ESTIMATES): what the get-up keeps clear of the front legs (engine/pop.h)
  struct Head {
    real neck_x_mm, neck_z_mm;
    real len_mm, half_width_mm;
    real pan_sign;  // +1 a positive pan looks left, -1 right, 0 NOT KNOWN
    // what he lies and rolls on (the lying dynamics, kernel/mind/sim): the ears' tops and the chin from the neck,
    // and the head's moving part out of body's frame, its centre from the neck
    real ear_x_mm, ear_z_mm;
    real chin_z_mm;
    real g;
    real com_x_mm, com_z_mm;
  } head;
  // what the body does with a joint angle (spec [model.servo], body/src/core/joints.cpp): servo =
  // czp + dir * angle, pulse = a2p / 1000 * servo + b us, clamped to pulse_lo..pulse_hi
  real czp[16];
  real servo_dir[16];
  real a2p_x1000;
  real b_us;
  real pulse_us[2];
  // what the planners keep a pose he is to hold under (kg cm)
  real hold_kgcm;
  // how much longer than he has been shown to a servo may be asked to hold a load, to find out (s; limits/limits.h)
  real probe_step_s;
  // The angles joint `id` (legacy id 0..15) really reaches with servo zero `zero` (czp[id]: Kilo's):
  // its limits and its pulse window. A joint the body does not drive: its
  // limits.
  void reach(int id, real zero, real lo_limit, real hi_limit, real* lo, real* hi) const;
  // each servo's own performance, by legacy joint id 0..15 (none measured yet: all as the robot's)
  real servo_lag_d_ms[16];  // later than servo_lag_ms
  real servo_tau_d_ms[16];  // slower than servo_tau_ms
  real servo_give[16];  // gives this many times sag_deg_per_kgcm
  // how he turns (spec [model.travel]; the heading hold, engine/heading.h), by gait (walk, trot, crawl:
  // engine/gait.h's table order): walking straight a steer turns him this share of what it would turn two
  // wheels track_mm apart; turning in place, this share; and the gait's own turn (deg/s, + left) walking
  // straight and turning in place, which the hold steers off
  real steer_frac[3];
  real turn_frac[3];
  real yaw_dps[3];
  real turn_yaw_dps[3];
  // the share of the support feet's push he really goes over the floor, by gait (the walker's
  // odometry, engine/walker.h; `kilo log wall` measures it)
  real ground_frac[3];
  // the trot's rock (engine/gait.h Pendulum): each diagonal rocks him as if it lasted this much longer
  // than the plan's two-foot ticks
  real trot_rock_extra_ms;
  // the quick stop's way (spec [model.travel]; the distance guard, guard/guard.h): its deceleration by gait,
  // the slack at any speed, the crawl's lean as the legs square up
  struct Stop {
    double walk_decel_mm_s2;
    double trot_decel_mm_s2;
    double slack_mm;
    double crawl_mm;
  } stop;
  // the board's balance (spec [balance]): the gains it is given, how far it corrects, how fast the
  // correction follows (deg a tick) and its low-pass (k = 1 / 2^lowpass_shift a tick)
  struct Balance {
    uint8_t kp_q8, kd_ms, deadband_deg;
    uint8_t max_corr_deg;
    int slew_deg_per_tick;
    int lowpass_shift;
    // SET_BALANCE with these gains, on or off
    kilo_set_balance_t goal(bool on) const {
      return kilo_set_balance_t{(uint8_t)(on ? 1 : 0), kp_q8, kd_ms, deadband_deg, max_corr_deg};
    }
  } balance;
  // the board's fall reflex (spec [fall]): the tilt it trips past, the pitch it lets him reach on the
  // tripod, still (deg/s), and how long past the tilt before it trips
  struct Fall {
    int deg;
    int tripod_pitch_deg;
    int still_dps;
    double after_s;
  } fall;
  // where he lies on his back when nothing says (spec [model.lying]; the get-up's start, engine/pop.h)
  real on_back_pitch_deg;
  real on_back_roll_deg;
  // TELEMETRY's age and a key's way to the body (spec [model.servo] link_ms)
  int link_ms;
  // a front leg's half thickness and room (spec [model.outline] leg_clear_mm; the get-up, engine/pop.h)
  real leg_clear_mm;
  // the rear-up's crouch: a hind foot at most this far from under its knee (spec [model.moves])
  real rear_shank_mm;
  // each hind servo gives this much under load (spec [model.correction] sag_deg_per_kg_cm; engine/rear.h)
  real sag_deg_per_kgcm;
  // STANCE's height, /256 of L1 + L2 (spec [gait]): the board's own, which a walk starts from and ends in
  int stance_h_256;
  // the board's posture change when nothing says how long (the XFADE_TICKS param's default)
  uint8_t xfade_ticks;
  // the board's own posture change (its POSTURE_TICKS param): a move back to a posture is no quicker
  int posture_ticks;
  // the numbers of the walk's stages, of the moves' makers, the rest finder and the predictor, the trick dynamics, the
  // self-measurement and the pose feed, a table of the spec each ([loops.*], which says what each is)
  Numbers<real>::Loops::Gaits gaits;
  Numbers<real>::Loops::Walk walk;
  Numbers<real>::Loops::Heading heading;
  Numbers<real>::Loops::Righting righting;
  Numbers<real>::Loops::Feed feed;
  Numbers<real>::Loops::Watch watch;
  Numbers<real>::Loops::RearUp rear_up;
  Numbers<real>::Loops::WashFace wash_face;
  Numbers<real>::Loops::Pee pee;
  Numbers<real>::Loops::Stretch stretch;
  Numbers<real>::Loops::Change change;
  Numbers<real>::Loops::Foresee foresee;
  Numbers<real>::Loops::Tricks tricks;
  Numbers<real>::Loops::Sim sim;
  Numbers<real>::Loops::Measure measure;

  real total_g() const;
  V2 hip(int leg) const;  // shoulder axle (x, y) in the body frame
  real reach_mm() const { return reach_frac * (l1_mm + l2_mm); }
  real min_reach_mm() const;
  real stance_height(int h_256) const { return (real)h_256 / (real)256.0 * (l1_mm + l2_mm); }
  // rad/s^2 a side (or end) of the body can drop at under gravity, pivoting
  // on the far feet lever_mm away from the mass.
  real drop_accel(real lever_mm, real com_height_mm) const {
    return kGmmS2 * lever_mm / (com_height_mm * com_height_mm + lever_mm * lever_mm);
  }
  real lag_ticks(real tick_ms = 20) const { return servo_lag_ms / tick_ms; }  // the dead time
  // One servo's (legacy joint id 0..15): the robot's plus its own difference.
  real joint_lag_ms(int joint) const { return servo_lag_ms + servo_lag_d_ms[joint & 15]; }
  real joint_tau_ms(int joint) const { return servo_tau_ms + servo_tau_d_ms[joint & 15]; }
  // Ticks until a commanded move has nearly arrived (dead time + 1.5 time constants).
  int settle_ticks(real tick_ms = 20) const {
    real t = (servo_lag_ms + (real)1.5 * servo_tau_ms) / tick_ms - (real)1e-9;
    int i = (int)t;
    return (real)i < t ? i + 1 : i;
  }
  // Ticks a pose is held, whatever the tempo, between the weight moving and a foot leaving the floor or landing: until the
  // servos have the pose (settle_ticks(), and loops.change.carry_more_ticks).
  int carry_ticks() const { return settle_ticks() + change.carry_more_ticks; }
  // The first-order response's step per tick: y += (u - y) * alpha.
  real response_alpha(real tick_ms = 20) const {
    return servo_tau_ms <= 0 ? (real)1.0 : (real)1.0 - m_exp(-tick_ms / servo_tau_ms);
  }
  real tau_s(real com_height_mm) const { return m_sqrt(m_max(com_height_mm, 1) / kGmmS2); }

  bool reachable(real x, real z) const;
  // Foot (x, z) -> (theta1, theta2) radians, the distance clamped to the workspace.
  void ik(int leg, real x, real z, real* t1, real* t2) const;
  void fk(real t1, real t2, real* x, real* z) const;
  // Centre of mass in the body frame for feet (xs, zs).
  V3 com(const real xs[kLegs], const real zs[kLegs]) const;
  // ...standing with the feet under the shoulders at a gait's height: mm ahead of the shoulders' middle, to the
  // left, and above the floor.
  V3 stance_com(int h_256) const;
};

// (a, b) of the support plane for an attitude.
void plane_coeffs(real pitch_deg, real roll_deg, real* a, real* b);
Attitude attitude_of(real a, real b);
// z for every leg so that all four feet stand on flat ground with the body
// at pitch/roll and the legs' mean length height.
void leg_lengths(const BodyModel& m, const real xs[kLegs], real height, real pitch_deg, real roll_deg,
                 real zs[kLegs]);
// The attitude the body takes standing on the feet in support (bit i = leg
// i): least squares of the plane through them, pulled toward prev with
// weight reg (mm^2), which matters only on fewer than three feet. Solved in
// double (on two feet the regularisation is 1e-7 of the matrix: float loses it).
Attitude fit_attitude(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], uint8_t support,
                      Attitude prev = {0, 0}, double reg = 1e-3);
// The symmetric-or-not 3x3 system m x = v; false if |det| < 1e-12.
bool solve3(const double m[3][3], const double v[3], double x[3]);
void rotation(real pitch_deg, real roll_deg, real R[3][3]);
// World (x, y, height) of the centre of mass and of the four feet's ground points.
void world_points(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], real pitch_deg, real roll_deg,
                  V3* com, V3 feet[kLegs]);
// Convex hull (counter-clockwise) of n <= 4 points; returns its size.
int hull(const V2* pts, int n, V2 out[kLegs]);
// Signed distance (mm) of p from the convex polygon's boundary, + inside;
// a segment or a point has no inside (minus the distance to it).
real margin(V2 p, const V2* poly, int n);
// Margin of the centre of mass's projection inside the support feet's polygon.
real stability(const BodyModel& m, const real xs[kLegs], const real zs[kLegs], uint8_t support, real pitch_deg,
               real roll_deg);

}  // namespace planner
}  // namespace kilo

#endif
