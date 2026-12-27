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
// The numbers are protocol/spec.toml's ([model] and the LEG_* params), from
// the generated header: change them there and regenerate.
#ifndef KILO_MIND_PLANNER_MODEL_H
#define KILO_MIND_PLANNER_MODEL_H
#include <stdint.h>
#include "planner/fmath.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace planner {

constexpr int LF = 0, RF = 1, RB = 2, LB = 3;
constexpr int kLegs = 4;
constexpr bool kFront[kLegs] = {true, true, false, false};
constexpr bool kLeft[kLegs] = {true, false, false, true};
constexpr real kGmmS2 = (real)9810.0;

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
  // The defaults are protocol/spec.toml's (the LEG_* and SLEW_MAX_A16 params,
  // [model]): geometry, measured
  real l1_mm = KILO_PARAM_LEG_L1_MM_DEFAULT;
  real l2_mm = KILO_PARAM_LEG_L2_MM_DEFAULT;
  real foot_r_mm = KILO_MODEL_FOOT_R_MM;
  real length_mm = KILO_PARAM_LEG_LB_MM_DEFAULT;  // front to back shoulder axle
  real track_mm = KILO_PARAM_LEG_W_MM_DEFAULT;    // left to right foot centre
  // masses: a fit to the centre of gravity measured at STAND
  real stand_com_x_mm = (real)KILO_MODEL_STAND_COM_X_MM;  // ahead of the origin
  Mass body = KILO_MODEL_BODY_MASS_INIT;
  Mass battery = KILO_MODEL_BATTERY_MASS_INIT;
  Mass pi = KILO_MODEL_PI_MASS_INIT;
  real upper_leg_g = KILO_MODEL_UPPER_LEG_G;
  real upper_leg_at = (real)KILO_MODEL_UPPER_LEG_AT;
  real lower_leg_g = KILO_MODEL_LOWER_LEG_G;
  real lower_leg_at = (real)KILO_MODEL_LOWER_LEG_AT;
  // servos: fitted to the floor recordings: a dead time, then a
  // first-order response
  real servo_lag_ms = KILO_MODEL_SERVO_LAG_MS;
  real servo_tau_ms = KILO_MODEL_SERVO_TAU_MS;
  real slew_deg_per_tick = (real)KILO_PARAM_SLEW_MAX_A16_DEFAULT / 16;
  real reach_frac = (real)KILO_MODEL_REACH_FRAC;
  real knee_max_deg = KILO_MODEL_KNEE_MAX_DEG;
  // corrections for this robot (spec [model.correction]): what a self-measurement finds, all
  // zero until one is applied (kilo model apply); com() adds them.
  real com_dx_mm = (real)KILO_MODEL_CORRECTION_COM_DX_MM;  // the whole robot's centre of mass, forward
  real com_dy_mm = (real)KILO_MODEL_CORRECTION_COM_DY_MM;  // ...to the left
  real com_dz_mm = (real)KILO_MODEL_CORRECTION_COM_DZ_MM;  // ...up
  // what TELEMETRY reads when he stands level: pitch nose down +, roll right side up + (the rest
  // finder's attitudes as TELEMETRY shows them, engine/rest.h)
  real imu_pitch_deg = (real)KILO_MODEL_CORRECTION_IMU_PITCH_DEG;
  real imu_roll_deg = (real)KILO_MODEL_CORRECTION_IMU_ROLL_DEG;
  // on the hind feet and the tail tip alone he stands leaned up to this far to either side, where the rigid
  // rest finder has him level (engine/rest.h leg_load counts it)
  real tripod_lean_deg = (real)KILO_MODEL_CORRECTION_TRIPOD_LEAN_DEG;
  // each leg longer than commanded, and the body's sway on its feet: standing, it comes to the feet's plane
  // as a damped oscillator of this frequency and damping, nose up and down and side to side (0 Hz: at once).
  // The laptop's walking physics and the self-measurement's fit read them
  real leg_dz_mm[kLegs] = KILO_MODEL_CORRECTION_LEG_DZ_MM_INIT;
  real sway_pitch_hz = (real)KILO_MODEL_CORRECTION_SWAY_PITCH_HZ;
  real sway_pitch_damp = (real)KILO_MODEL_CORRECTION_SWAY_PITCH_DAMP;
  real sway_roll_hz = (real)KILO_MODEL_CORRECTION_SWAY_ROLL_HZ;
  real sway_roll_damp = (real)KILO_MODEL_CORRECTION_SWAY_ROLL_DAMP;
  // the tail (spec [model.tail]) and the frame's outline ([model.outline]; some fitted): what may touch
  // the floor sitting and lying, for the rest finder (engine/rest.h)
  struct Tail {
    real pivot_x = (real)KILO_MODEL_TAIL_PIVOT_X_MM, pivot_z = (real)KILO_MODEL_TAIL_PIVOT_Z_MM;
    real len = (real)KILO_MODEL_TAIL_LEN_MM, droop_deg = (real)KILO_MODEL_TAIL_DROOP_DEG;
    real axis_deg = (real)KILO_MODEL_TAIL_AXIS_DEG, sign = (real)KILO_MODEL_TAIL_SIGN;
    real g = (real)KILO_MODEL_TAIL_G, com_frac = (real)KILO_MODEL_TAIL_COM_FRAC;
    real servo_kgcm = (real)KILO_MODEL_TAIL_SERVO_KGCM, mu = (real)KILO_MODEL_TAIL_MU;  // ESTIMATES
  } tail;
  struct Outline {
    real rear_x = (real)KILO_MODEL_OUTLINE_REAR_X_MM, belly_z = (real)KILO_MODEL_OUTLINE_BELLY_Z_MM;
    real haunch_z = (real)KILO_MODEL_OUTLINE_HAUNCH_Z_MM;  // the rear corners' height (fitted to recorded rear-ups)
    real back_z = (real)KILO_MODEL_OUTLINE_BACK_Z_MM, pi_rear_x = (real)KILO_MODEL_OUTLINE_PI_REAR_X_MM;
    real pi_top_z = (real)KILO_MODEL_OUTLINE_PI_TOP_Z_MM, nose_x = (real)KILO_MODEL_OUTLINE_NOSE_X_MM;
    real nose_z = (real)KILO_MODEL_OUTLINE_NOSE_Z_MM, half_width = (real)KILO_MODEL_OUTLINE_HALF_WIDTH_MM;
    real hip_r = (real)KILO_MODEL_OUTLINE_HIP_R_MM, knee_r = (real)KILO_MODEL_OUTLINE_KNEE_R_MM;
    real top_half_width = (real)KILO_MODEL_OUTLINE_TOP_HALF_WIDTH_MM;  // the top edges he rolls over (pi_top_z)
    real floor_mu = (real)KILO_MODEL_OUTLINE_FLOOR_MU;  // his frame, head and feet sliding on what he lies on
  } outline;
  // the frame lump's inertia box (spec [model.inertia]; the trick dynamics, kernel/mind/sim)
  real frame_box_mm[3] = KILO_MODEL_INERTIA_FRAME_BOX_MM_INIT;
  // the floor under his feet, in the trick dynamics (spec [model.contact]: none of it measured)
  struct Contact {
    real foot_mu = (real)KILO_MODEL_CONTACT_FOOT_MU;                // feet and tail tip on the floor
    real stiffness_g_s2 = (real)KILO_MODEL_CONTACT_STIFFNESS_G_S2;  // each contact a spring...
    real damping_g_s = (real)KILO_MODEL_CONTACT_DAMPING_G_S;        // ...and a damper
  } contact;
  // the head ([model.head], ESTIMATES): what the get-up keeps clear of the front legs (engine/pop.h)
  struct Head {
    real neck_x_mm = (real)KILO_MODEL_HEAD_NECK_X_MM, neck_z_mm = (real)KILO_MODEL_HEAD_NECK_Z_MM;
    real len_mm = (real)KILO_MODEL_HEAD_LEN_MM, half_width_mm = (real)KILO_MODEL_HEAD_HALF_WIDTH_MM;
    real pan_sign = (real)KILO_MODEL_HEAD_PAN_SIGN;  // +1 a positive pan looks left, -1 right, 0 NOT KNOWN
    // what he lies and rolls on (the lying dynamics, kernel/mind/sim): the ears' tops and the chin from the neck,
    // and the head's moving part out of body's frame, its centre from the neck
    real ear_x_mm = (real)KILO_MODEL_HEAD_EAR_X_MM, ear_z_mm = (real)KILO_MODEL_HEAD_EAR_Z_MM;
    real chin_z_mm = (real)KILO_MODEL_HEAD_CHIN_Z_MM;
    real g = (real)KILO_MODEL_HEAD_G;
    real com_x_mm = (real)KILO_MODEL_HEAD_COM_X_MM, com_z_mm = (real)KILO_MODEL_HEAD_COM_Z_MM;
  } head;
  // what the body does with a joint angle (spec [model.servo], body/src/core/joints.cpp): servo =
  // czp + dir * angle, pulse = a2p / 1000 * servo + b us, clamped to pulse_lo..pulse_hi
  real czp[16] = KILO_MODEL_SERVO_CZP_INIT;
  real servo_dir[16] = KILO_MODEL_SERVO_DIR_INIT;
  real a2p_x1000 = KILO_MODEL_SERVO_A2P_X1000;
  real b_us = KILO_MODEL_SERVO_B_US;
  real pulse_us[2] = KILO_MODEL_SERVO_PULSE_US_INIT;
  // what a leg servo holds for as long as asked (kg cm), and how long it holds more before it gives way (s)
  real hold_kgcm = (real)KILO_MODEL_SERVO_HOLD_KGCM, hold_over_s = (real)KILO_MODEL_SERVO_HOLD_OVER_S;
  // The angles joint `id` (legacy id 0..15) really reaches with servo zero `zero` (czp[id]: Kilo's):
  // its limits and its pulse window. A joint the body does not drive: its
  // limits.
  void reach(int id, real zero, real lo_limit, real hi_limit, real* lo, real* hi) const;
  // each servo's own performance, by legacy joint id 0..15 (none measured yet: all as the robot's)
  real servo_lag_d_ms[16] = KILO_MODEL_CORRECTION_SERVO_LAG_D_MS_INIT;  // later than servo_lag_ms
  real servo_tau_d_ms[16] = KILO_MODEL_CORRECTION_SERVO_TAU_D_MS_INIT;  // slower than servo_tau_ms
  real servo_give[16] = KILO_MODEL_CORRECTION_SERVO_GIVE_INIT;  // gives this many times sag_deg_per_kgcm
  // how he turns (spec [model.travel]; the heading hold, engine/heading.h), by gait (walk, trot, crawl:
  // engine/gait.h's table order): walking straight a steer turns him this share of what it would turn two
  // wheels track_mm apart; turning in place, this share; and the gait's own turn (deg/s, + left) walking
  // straight and turning in place, which the hold steers off
  real steer_frac[3] = {(real)KILO_MODEL_TRAVEL_WALK_STEER_FRAC, (real)KILO_MODEL_TRAVEL_TROT_STEER_FRAC,
                        (real)KILO_MODEL_TRAVEL_CRAWL_STEER_FRAC};
  real turn_frac[3] = {(real)KILO_MODEL_TRAVEL_WALK_TURN_FRAC, (real)KILO_MODEL_TRAVEL_TROT_TURN_FRAC,
                       (real)KILO_MODEL_TRAVEL_CRAWL_TURN_FRAC};
  real yaw_dps[3] = {(real)KILO_MODEL_TRAVEL_WALK_YAW_DPS, (real)KILO_MODEL_TRAVEL_TROT_YAW_DPS,
                     (real)KILO_MODEL_TRAVEL_CRAWL_YAW_DPS};
  real turn_yaw_dps[3] = {(real)KILO_MODEL_TRAVEL_WALK_TURN_YAW_DPS, (real)KILO_MODEL_TRAVEL_TROT_TURN_YAW_DPS,
                          (real)KILO_MODEL_TRAVEL_CRAWL_TURN_YAW_DPS};
  // the share of the support feet's push he really goes over the floor, by gait (the walker's
  // odometry, engine/walker.h; `kilo log wall` measures it)
  real ground_frac[3] = {(real)KILO_MODEL_TRAVEL_WALK_GROUND_FRAC, (real)KILO_MODEL_TRAVEL_TROT_GROUND_FRAC,
                         (real)KILO_MODEL_TRAVEL_CRAWL_GROUND_FRAC};
  // the trot's rock (engine/gait.h Pendulum): each diagonal rocks him as if it lasted this much longer
  // than the plan's two-foot ticks
  real trot_rock_extra_ms = (real)KILO_MODEL_TRAVEL_TROT_ROCK_EXTRA_MS;
  // the quick stop's way (spec [model.travel]; the distance guard, guard/guard.h): its deceleration by gait,
  // the slack at any speed, the crawl's lean as the legs square up
  struct Stop {
    double walk_decel_mm_s2 = KILO_MODEL_TRAVEL_WALK_STOP_DECEL_MM_S2;
    double trot_decel_mm_s2 = KILO_MODEL_TRAVEL_TROT_STOP_DECEL_MM_S2;
    double slack_mm = KILO_MODEL_TRAVEL_STOP_SLACK_MM;
    double crawl_mm = KILO_MODEL_TRAVEL_CRAWL_STOP_MM;
  } stop;
  // the ultrasonic sensor (spec [model.sensor]; the distance guard): above the floor standing, and the beam's
  // tilt down past which the floor is in view
  struct Sensor {
    double height_mm = KILO_MODEL_SENSOR_ULTRASONIC_HEIGHT_MM;
    double floor_tilt_deg = KILO_MODEL_SENSOR_ULTRASONIC_FLOOR_TILT_DEG;
  } sensor;
  // the picture's own motion between two frames (spec [model.camera_motion]; vision/self_motion.h, which says
  // what each does). The grid and the range set the size of its working memory; the rest may be tried otherwise
  // over a recording. Whole numbers, as all of that stage. A pair is a test's score: 0 at the first, 100 at
  // the second.
  struct CameraMotion {
    static constexpr int kCols = KILO_MODEL_CAMERA_MOTION_COLS, kRows = KILO_MODEL_CAMERA_MOTION_ROWS;
    static constexpr int kSearchPct = KILO_MODEL_CAMERA_MOTION_SEARCH_PCT;  // of the picture's width
    int search_deg = KILO_MODEL_CAMERA_MOTION_SEARCH_DEG;
    int search_turns = KILO_MODEL_CAMERA_MOTION_SEARCH_TURNS;  // steps to it, each way
    int contrast_min = KILO_MODEL_CAMERA_MOTION_CONTRAST_MIN;
    int texture_min_16 = int(16 * KILO_MODEL_CAMERA_MOTION_TEXTURE_MIN);  // in 1/16
    int match_pct = KILO_MODEL_CAMERA_MOTION_MATCH_PCT;
    int agree_width_e5 = int(1000 * KILO_MODEL_CAMERA_MOTION_AGREE_WIDTH_PCT + 0.5);  // in 1/100000 of the width
    int blocks[2] = KILO_MODEL_CAMERA_MOTION_BLOCKS_INIT;
    int fit_pct[2] = KILO_MODEL_CAMERA_MOTION_FIT_PCT_INIT;
    int margin_pct[2] = KILO_MODEL_CAMERA_MOTION_MARGIN_PCT_INIT;
    int agree_pct[2] = KILO_MODEL_CAMERA_MOTION_AGREE_PCT_INIT;
    int lead_pct[2] = KILO_MODEL_CAMERA_MOTION_LEAD_PCT_INIT;
    int budget_us = KILO_MODEL_CAMERA_MOTION_BUDGET_US;
  } camera_motion;
  // the board's balance (spec [balance]): the gains it is given, how far it corrects, how fast the
  // correction follows (deg a tick) and its low-pass (k = 1 / 2^lowpass_shift a tick)
  struct Balance {
    uint8_t kp_q8 = KILO_BALANCE_KP_Q8, kd_ms = KILO_BALANCE_KD_MS, deadband_deg = KILO_BALANCE_DEADBAND_DEG;
    uint8_t max_corr_deg = KILO_BALANCE_MAX_CORR_DEG;
    int slew_deg_per_tick = KILO_BALANCE_SLEW_DEG_PER_TICK;
    int lowpass_shift = KILO_BALANCE_LOWPASS_SHIFT;
    // SET_BALANCE with these gains, on or off
    kilo_set_balance_t goal(bool on) const {
      return kilo_set_balance_t{(uint8_t)(on ? 1 : 0), kp_q8, kd_ms, deadband_deg, max_corr_deg};
    }
  } balance;
  // the board's fall reflex (spec [fall]): the tilt it trips past, the pitch it lets him reach on the
  // tripod, still (deg/s), and how long past the tilt before it trips
  struct Fall {
    int deg = KILO_FALL_DEG;
    int tripod_pitch_deg = KILO_FALL_TRIPOD_PITCH_DEG;
    int still_dps = KILO_FALL_STILL_DPS;
    double after_s = KILO_FALL_SAMPLES * KILO_TICK_MS / 1000.0;
  } fall;
  // where he lies on his back when nothing says (spec [model.lying]; the get-up's start, engine/pop.h)
  real on_back_pitch_deg = (real)KILO_MODEL_LYING_ON_BACK_PITCH_DEG;
  real on_back_roll_deg = (real)KILO_MODEL_LYING_ON_BACK_ROLL_DEG;
  // TELEMETRY's age and a key's way to the body (spec [model.servo] link_ms)
  int link_ms = KILO_MODEL_SERVO_LINK_MS;
  // the right hind shoulder's servo zero reseated (spec [model.servo]; engine/rest.h Servos::Reseated)
  real reseated_rb_shoulder_czp = (real)KILO_MODEL_SERVO_RESEATED_RB_SHOULDER_CZP;
  // a front leg's half thickness and room (spec [model.outline] leg_clear_mm; the get-up, engine/pop.h)
  real leg_clear_mm = (real)KILO_MODEL_OUTLINE_LEG_CLEAR_MM;
  // the rear-up's crouch: a hind foot at most this far from under its knee (spec [model.moves])
  real rear_shank_mm = (real)KILO_MODEL_MOVES_REAR_SHANK_MM;
  // each hind servo gives this much under load (spec [model.correction] sag_deg_per_kg_cm; engine/rear.h)
  real sag_deg_per_kgcm = (real)KILO_MODEL_CORRECTION_SAG_DEG_PER_KG_CM;
  // the board's posture change when nothing says how long (the XFADE_TICKS param's default)
  uint8_t xfade_ticks = KILO_PARAM_XFADE_TICKS_DEFAULT;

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
