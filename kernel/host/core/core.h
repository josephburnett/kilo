// core: the mind's own code as a library the laptop loads (mind/kilo/core): the one body model, the
// engine's planners, the one predictor and the rest finder (kernel/mind), and the trick dynamics
// (kernel/mind/sim). Data in, data out: every call takes and fills plain structs, and the library describes
// the structs itself (kc_structs(): each field's name, type, count and offset), so the laptop lays them
// out from that and has no copy of their definitions.
//
// Two builds of it (kernel/host/Makefile): libkilocore.so on the live model, libkilocore-frozen.so on the
// tests' (protocol/frozen_model.toml). kc_model_frozen() says which.
//
// Angles are degrees and lengths mm, joints in the tricks' canonical order (engine/rest.h), as the code
// behind each call has them; a call's own header says what its numbers mean. A call that makes something
// returns 1 when it did, else 0 with `why` saying why not.
#ifndef KILO_HOST_CORE_CORE_H
#define KILO_HOST_CORE_CORE_H
#include <stdint.h>

namespace kilo {
namespace planner {
struct BodyModel;
}
}  // namespace kilo

// A struct written once: its fields as a list, F(type, name) one value and A(type, name, n) an array.
#define KC_FIELD(T, name) T name;
#define KC_ARRAY(T, name, n) T name[n];
#define KC_STRUCT(tag, LIST) \
  struct tag {               \
    LIST(KC_FIELD, KC_ARRAY) \
  }

constexpr int kKcFrames = 48;  // tricks::kMaxFrames (core.cpp asserts it)
constexpr int kKcAngles = kKcFrames * 11;

// A walk asked for: gait and dir as kc_find_gait() and kc_find_direction() number them; speed < 0: the
// gait's own. learned_dps: the own turn the heading hold starts from (engine/heading.h).
#define KC_WALK_ASK(F, A) \
  F(int32_t, gait) F(int32_t, dir) F(float, speed) F(float, steer) F(int32_t, hold) F(float, learned_dps)
KC_STRUCT(kc_walk_ask, KC_WALK_ASK);

// A tick of a walk (engine/solve.h TickPlan), and the heading hold's state at it.
#define KC_TICK(F, A)                                                                                       \
  F(uint32_t, tick) F(uint8_t, support) F(uint8_t, lifting) A(int16_t, xq, 4) A(int16_t, zq, 4)             \
  F(float, pitch) F(float, roll) F(float, plan_pitch) F(float, plan_roll) F(float, margin) F(float, lean_dx) \
  F(float, lean_roll) F(float, trim) F(float, heading) F(float, learned) F(float, plan_dps)
KC_STRUCT(kc_tick, KC_TICK);

// done_tick < 0: still walking.
#define KC_WALK_STATS(F, A) \
  F(uint32_t, holds) F(uint32_t, catches) F(uint32_t, waits) F(float, min_margin) F(int32_t, done_tick)
KC_STRUCT(kc_walk_stats, KC_WALK_STATS);

// A trick as the player gets it (tricks/model.h Trick): `frames` of the n are filled, a joint a frame
// leaves unchanged is -128. gate_*: its closed-loop waits.
#define KC_TRICK(F, A)                                                                                          \
  F(int32_t, n) A(uint8_t, dur, kKcFrames) A(uint8_t, hold, kKcFrames) A(uint8_t, flags, kKcFrames)             \
  A(int8_t, ang, kKcAngles) F(int32_t, loop_start) F(int32_t, loop_end) F(int32_t, repeats)                     \
  F(int32_t, end_posture) F(int32_t, exp_roll) F(int32_t, exp_pitch) F(int32_t, stop_ticks)                     \
  F(int32_t, fall_ok) F(int32_t, watch_from) F(int32_t, watch_until) F(int32_t, n_gates) A(int32_t, gate_frame, 2) \
  A(int32_t, gate_kind, 2) A(int32_t, gate_past_a16, 2) A(int32_t, gate_lead_ms, 2) A(int32_t, gate_max_ticks, 2)
KC_STRUCT(kc_trick, KC_TRICK);

// What the engine says of a paw wash or a pee: its lean, and the least margin with the leg up.
#define KC_LEAN(F, A) F(float, lean_dx) F(float, lean_roll) F(float, margin) A(char, why, 160)
KC_STRUCT(kc_lean, KC_LEAN);

#define KC_STRETCH(F, A) F(float, margin) F(float, pitch) F(int32_t, shake_from) A(char, why, 160)
KC_STRUCT(kc_stretch_says, KC_STRETCH);

// A posture move (engine/posture.h PostureWay). via 0: straight there.
#define KC_POSTURE(F, A)                                                                    \
  F(float, margin) F(float, direct) F(int32_t, via) F(int32_t, stages) F(int32_t, refused)  \
  A(char, plan, 176) A(char, why, 160)
KC_STRUCT(kc_posture_says, KC_POSTURE);

// The get-up (engine/pop.h): where he lies at the start, and per frame the attitude the model predicts
// (TELEMETRY, as built) and what can push there.
#define KC_POP(F, A)                                                                                        \
  F(int32_t, mirror) F(int32_t, throw_ticks) F(float, head_clear) F(int32_t, lead_ms) F(float, lie_pitch)   \
  F(float, lie_roll) F(float, load_kgcm) F(int32_t, load_joint) F(int32_t, load_frame) F(float, over_s)     \
  A(float, pitch, kKcFrames) A(float, roll, kKcFrames) A(uint8_t, support, kKcFrames) A(char, why, 160)
KC_STRUCT(kc_pop_says, KC_POP);

// The rear-up (engine/rear.h RearStand and Rear): the stand, the gather, the settle and the crouch, the
// loads and margins along the move, and per frame its name, the TELEMETRY nose up at its end, the frame a
// stop lands from (255: the straight line) and the most a leg servo carries in its move.
#define KC_REAR(F, A)                                                                                         \
  F(int32_t, top_frame) F(int32_t, down_frame) F(float, pitch) F(float, top_margin) F(float, sh) F(float, kn)  \
  F(float, tail_kgcm) F(float, tail_g) F(float, paw) F(float, reach) F(float, nose) F(float, hip)             \
  F(float, stand_sh) F(float, stand_kn) F(float, gather_sh) F(float, gather_kn) F(float, gather_pitch)        \
  F(float, gather_margin) F(float, gather_kgcm) F(float, settle_pitch) F(float, room) F(float, room_kn)       \
  F(float, back) F(float, cap) F(float, load_peak) F(int32_t, load_joint) A(char, load_at, 16)                \
  F(float, over_up) F(float, over_down) F(float, hold) F(float, hold_over) F(float, edge) A(char, edge_at, 16) \
  F(float, drop) A(char, drop_at, 16) F(float, stop_margin) F(float, stop_drop) A(char, stop_at, 16)          \
  F(int32_t, pawed) F(float, crouch_pitch) F(float, crouch_shank) F(float, crouch_sh) F(float, crouch_kn)     \
  F(uint32_t, rest_steps) A(char, names, kKcFrames * 16) A(float, predicted, kKcFrames)                       \
  A(uint8_t, land, kKcFrames) A(float, frame_load, kKcFrames) A(char, why, 160)
KC_STRUCT(kc_rear_says, KC_REAR);

// What the one predictor says a trick does (engine/predict.h Prediction), TELEMETRY degrees. knot_u: how far
// along the move into the frame its path bends (0: nowhere); room: per frame, 4 ways.
#define KC_PREDICTION(F, A)                                                                                    \
  F(int32_t, n) F(int32_t, tips) F(int32_t, tip_frame) F(int32_t, tip_model) F(int32_t, rocks)                 \
  F(int32_t, rock_frame) F(float, drop) F(float, margin) F(int32_t, margin_frame) F(float, edge)               \
  F(int32_t, edge_frame) F(float, spread) F(int32_t, spread_frame) F(float, load_kgcm) F(int32_t, load_joint)  \
  F(int32_t, load_frame) F(float, over_s) F(uint32_t, steps) A(float, pitch, kKcFrames) A(float, roll, kKcFrames) \
  A(float, wide, kKcFrames) A(uint8_t, four_feet, kKcFrames) A(uint8_t, tripod, kKcFrames)                     \
  A(uint8_t, support, kKcFrames) A(float, room, kKcFrames * 4) A(float, knot_u, kKcFrames)                     \
  A(float, knot_pitch, kKcFrames) A(float, knot_roll, kKcFrames) A(char, why, 160) A(char, rock_why, 160)
KC_STRUCT(kc_prediction, KC_PREDICTION);

// The hind feet and tail tripod's statics (engine/rear.h Tripod), and the lean the balance has room for.
#define KC_TRIPOD(F, A)                                                                                     \
  F(float, pitch) F(float, hip_h) F(float, foot_x) F(float, com_x) F(float, tail_x) F(float, feet_g)        \
  F(float, tail_g) F(float, sh) F(float, kn) F(float, fwd) F(float, back) F(float, paw) F(float, nose)      \
  F(float, given) F(float, room)
KC_STRUCT(kc_tripod_says, KC_TRIPOD);

// Where the rest finder puts him (engine/rest.h Rest) and what the legs carry there (LegLoad): R the body to
// the world by rows, contacts a bit per point (kc_point_name); hind and front: grams on the pair's feet,
// the larger shoulder's and knee's load.
#define KC_REST(F, A)                                                                                          \
  A(float, R, 9) F(float, pitch) F(float, roll) F(float, margin) F(uint32_t, contacts) F(int32_t, topples)    \
  F(float, drop) F(float, com_h) F(float, support_margin) F(float, tel_pitch) F(float, tel_roll)               \
  A(float, hind, 3) A(float, front, 3) F(float, clear)
KC_STRUCT(kc_rest_says, KC_REST);

// What a straight move in joint space does (engine/rest.h Along).
#define KC_ALONG(F, A)                                                                                       \
  F(float, margin) F(float, share_margin) F(float, drop) F(uint32_t, contacts) F(float, roll_max)            \
  F(float, pitch_lo) F(float, pitch_hi) F(float, load_hi) F(int32_t, load_joint) F(int32_t, samples)         \
  F(int32_t, over)
KC_STRUCT(kc_along, KC_ALONG);

// A play on the trick dynamics (sim/dynamics.h Ask and Params, whose names these are). from_R: 1 when he starts
// in the attitude R (body -> world). t_end < 0: to the commands' end.
constexpr int kKcSimPoints = 33;  // sim::kSimPoints (play.cpp asserts it)
#define KCD_PLAY_ASK(F, A)                                                                                       \
  F(double, settle_s) F(double, t_end) A(double, start, 11) A(double, end, 11) A(double, R, 9)                   \
  A(double, mu, kKcSimPoints) A(double, offset_deg, 11) A(double, gate_past_deg, 2) F(uint64_t, tripod)          \
  F(int32_t, from_R) F(int32_t, lying) F(int32_t, stop_tick) F(int32_t, stop_ticks) F(int32_t, gate_mirror)      \
  F(int32_t, n_gates) A(int32_t, gate_frame, 2) A(int32_t, gate_kind, 2) A(int32_t, gate_lead_ms, 2)             \
  A(int32_t, gate_max_ticks, 2)
KC_STRUCT(kcd_play_ask, KCD_PLAY_ASK);

// What came of it: fell_t and over_t < 0: never.
#define KCD_PLAYED(F, A)                                                                                     \
  F(double, fell_t) F(double, over_t) A(double, slid, kKcSimPoints) A(double, torque, 11) A(double, torque_t, 11) \
  F(int32_t, over_what) F(int32_t, n_events)
KC_STRUCT(kcd_played_says, KCD_PLAYED);

#define KCD_EVENT(F, A) \
  F(double, t) F(uint64_t, gone) F(uint64_t, added) F(int32_t, kind) F(int32_t, gate) F(int32_t, how) F(int32_t, waited_ticks)
KC_STRUCT(kcd_event, KCD_EVENT);

#define KCD_RIGID(F, A)                                                                                    \
  F(double, margin) F(double, share_margin) F(double, drop) F(double, roll_max) F(double, pitch_lo)        \
  F(double, pitch_hi) F(double, load_hi) F(double, head_mm) F(uint32_t, contacts) F(int32_t, samples)
KC_STRUCT(kcd_rigid_says, KCD_RIGID);

// ---- what the mind makes of the body's reports (sense.cpp)
// A walk's errors (planner/errors.h): a TELEMETRY in a stream of poses, degrees; what came of n of them.
#define KC_ERROR_SAMPLE(F, A) \
  F(int64_t, tick) F(float, pitch) F(float, roll) F(float, ref_pitch) F(float, ref_roll) F(float, corr_pitch) F(float, corr_roll)
KC_STRUCT(kc_error_sample, KC_ERROR_SAMPLE);
#define KC_ERROR(F, A)                                                                                  \
  F(uint32_t, samples) F(int32_t, has_lag) F(float, offset_pitch_deg) F(float, offset_roll_deg)         \
  F(float, lag_ms) F(float, lag_quality) F(float, spike_deg) F(float, corr_pitch_deg) F(float, corr_roll_deg)
KC_STRUCT(kc_error, KC_ERROR);

// A reading for the detectors (perception/percepts.h Sample): degrees, deg/s, mm, seconds. What a log does
// not say: has_rates 0; dist_mm 0 (as no echo); mode and flags -1.
#define KC_READING(F, A) \
  F(double, t) F(double, pitch) F(double, roll) A(double, rates, 3) F(double, dist_mm) F(int32_t, has_rates) \
  F(int32_t, mode) F(int32_t, flags)
KC_STRUCT(kc_reading, KC_READING);
// An event of theirs (perception/events.h): its numbers, and each one's name ("": it has none).
#define KC_PERCEPT(F, A) \
  F(double, t) A(double, value, 3) A(char, name, 16) A(char, note, 16) A(char, value_name, 3 * 16)
KC_STRUCT(kc_percept, KC_PERCEPT);

// A TELEMETRY for the state estimate (intent/estimate.h Sample): 1/16 deg and deg/s; asked: enum Cmd.
#define KC_SEEN(F, A)                                                                                     \
  F(uint64_t, t_us) F(int16_t, pitch) F(int16_t, roll) F(int16_t, rate_pitch) F(int16_t, rate_roll)       \
  F(int16_t, rate_yaw) F(uint8_t, mode) F(uint8_t, asked)
KC_STRUCT(kc_seen, KC_SEEN);
// What it says: enum State; err_*: measured minus the model's for the state, 1/16 deg.
#define KC_STATE(F, A) \
  F(uint8_t, state) F(uint8_t, confidence) F(uint8_t, changed) F(uint8_t, settled) F(int16_t, err_pitch) F(int16_t, err_roll)
KC_STRUCT(kc_state, KC_STATE);

// A tick of the self-measurement's script (measure/script.h) and where the rigid model rests in it.
#define KC_MEASURE_TICK(F, A)                                                                          \
  F(int32_t, step) F(int32_t, first) A(int32_t, x, 4) A(int32_t, z, 4) F(int32_t, has_head) A(int32_t, head, 3) \
  F(float, pitch) F(float, roll) F(int32_t, support)
KC_STRUCT(kc_measure_tick, KC_MEASURE_TICK);

// A field of a struct: type as Python's struct module writes it ('f' float, 'd' double, 'i' int32 ...).
struct kc_field {
  const char* name;
  char type;
  int32_t count;
  int32_t offset;
};
struct kc_struct {
  const char* name;
  int32_t size;
  int32_t n_fields;
  const kc_field* fields;
};

extern "C" {
typedef kilo::planner::BodyModel kc_body;  // the struct "body": its fields named as the spec's keys

// ---- what the library is
int kc_struct_count();
const kc_struct* kc_struct_at(int i);
int kc_model_frozen();                 // 1: built on the frozen model
int kc_find_gait(const char* name);    // -1: none
int kc_find_direction(const char* name);
const char* kc_point_name(int p);      // engine/rest.h's points; null past the last

// ---- the one body model
void kc_body_init(kc_body* b);         // the model as built
void kc_gait(int i, void* gait);       // gait i's numbers, the struct "gait", for a study's change
void kc_solver(void* cfg);             // the solver's, the struct "solver"
// ---- the walks (engine/solve.h, engine/heading.h)
struct kc_walk;
// gait_numbers, solver: null, or the study's structs.
kc_walk* kc_walk_new(const kc_body* b, const kc_walk_ask* ask, const void* gait_numbers, const void* solver);
void kc_walk_free(kc_walk* w);
void kc_walk_speed(kc_walk* w, float mm_s);
void kc_walk_steer(kc_walk* w, float steer);
void kc_walk_dir(kc_walk* w, int dir);
void kc_walk_gait(kc_walk* w, int gait);
void kc_walk_stop(kc_walk* w);
void kc_walk_halt(kc_walk* w);
// The next tick; the yaw rates read since the last one (deg/s, + left) go to the hold. 0: the walk is over.
int kc_walk_next(kc_walk* w, const float* yaw_dps, int n_yaw, kc_tick* out);
void kc_walk_stats_of(const kc_walk* w, kc_walk_stats* out);

// ---- the engine's moves
int kc_paw_wash(const kc_body* b, float tempo, int strokes, int from, kc_trick* t, kc_lean* says);
int kc_pee(const kc_body* b, float tempo, int twitches, int from, kc_trick* t, kc_lean* says);
int kc_stretch(const kc_body* b, float tempo, float depth, int from, kc_trick* t, kc_stretch_says* says);
int kc_posture(const kc_body* b, const float* from, int to, float tempo, kc_trick* t, kc_posture_says* says);
int kc_pop(const kc_body* b, int left, float windup, float lie_pitch, float lie_roll, kc_trick* t, kc_pop_says* says);
// pitch_max < 0: the engine's own.
int kc_rear(const kc_body* b, float tempo, float pitch_max, int paw, kc_trick* t, kc_rear_says* says);
// at: the posture it starts from and comes back to, KILO_POSTURE_*; < 0: its own.
int kc_skill(const kc_body* b, const char* name, int at, kc_trick* t, char why[160]);

// ---- the predictor and the rest finder
// from: the pose he starts in, or null (frame 0's own rest). 0: the predictor could not follow it.
int kc_predict(const kc_body* b, const kc_trick* t, const float* from, int mirror, kc_prediction* out);
void kc_tripod(const kc_body* b, const float* joints, kc_tripod_says* out);
// servos: engine/rest.h Servos (0 as asked within the limits, 1 Kilo's EEPROM, 2 re-seated). from_R: the
// orientation to start from, or null (level).
void kc_rest(const kc_body* b, int servos, const float* joints, const float* from_R, kc_rest_says* out);
// The straight move from joints a to b, each rest from the one before; R (9) in and out.
void kc_follow(const kc_body* b, int servos, const float* a, const float* to, float* R, float deg_per_sample,
               kc_along* out);
void kc_points(const kc_body* b, int servos, const float* joints, float* xyz, float* radius, float* com);
float kc_head_clear(const kc_body* b, const float* joints);  // engine/pop.h head_clear_mm

// ---- what the mind makes of the body's reports (sense.cpp)
// The walk's errors over n samples, oldest first; 0: too few.
int kc_walk_error(const kc_error_sample* in, int n, kc_error* out);
// The detectors over n readings, oldest first: how many events, the first `max` of them in out.
int kc_percepts(const kc_body* b, const kc_reading* in, int n, kc_percept* out, int max);
// The state estimate over n TELEMETRY, oldest first: what it says after each.
void kc_states(const kc_body* b, const kc_seen* in, int n, kc_state* out);
// What a still body's attitude says (1/16 deg), with what was asked and the resting state before.
void kc_classify(const kc_body* b, int pitch, int roll, int asked, int before, kc_state* out);
const char* kc_state_name(int state);  // null past the last
const char* kc_asked_name(int asked);  // null past the last
int kc_asked_by_posture(int posture);  // enum Cmd of a KILO_POSTURE_*
int kc_state_meant(int asked);         // the resting state a posture asked for ends in; -1: none
// The self-measurement's script with n_tips tips told to it (each: seen at tick seen[i] of experiment
// exp[i], as soon as the script is `late` ticks past it): its ticks, the first `max` of them in out.
int kc_measure_script(const kc_body* b, const int* exp, const int* seen, int n_tips, int late, kc_measure_tick* out,
                      int max);

// ---- the same model in double (exact.cpp: the same source, compiled with KILO_PLANNER_DOUBLE): what the
// laptop computes with, whose fits take differences the Pi's float cannot carry. A body here is the struct
// "body_exact".
int kcd_struct_count();
const kc_struct* kcd_struct_at(int i);
void kcd_body_init(void* b);
double kcd_total_g(const void* b);
double kcd_min_reach(const void* b);
void kcd_com(const void* b, const double* xs, const double* zs, double* out);
void kcd_ik(const void* b, int leg, double x, double z, double* out);  // theta1, theta2, radians
void kcd_fk(const void* b, double t1, double t2, double* out);         // x, z
void kcd_reach(const void* b, int joint, double zero, double* out);    // the lowest and highest angle joint id reaches
void kcd_leg_lengths(const void* b, const double* xs, double height, double pitch, double roll, double* zs);
void kcd_fit_attitude(const void* b, const double* xs, const double* zs, int support, double prev_pitch,
                      double prev_roll, double reg, double* out);
void kcd_attitude_of(double a, double b, double* out);
void kcd_rotation(double pitch, double roll, double* R);
void kcd_world_points(const void* b, const double* xs, const double* zs, double pitch, double roll, double* out);
int kcd_hull(const double* xy, int n, double* out);  // n <= 4
double kcd_margin(double x, double y, const double* poly, int n);
double kcd_stability(const void* b, const double* xs, const double* zs, int support, double pitch, double roll);
void kcd_plane_coeffs(double pitch, double roll, double* out);  // (a, b)
int kcd_solve3(const double* m, const double* v, double* x);

// ---- the trick dynamics (sim/dynamics.h; play.cpp), on a "body_exact"
const char* kcd_point_name(int p);  // the dynamics' points: engine/rest.h's, then the head's
// frames: n rows of kKcSimFrame doubles (11 joints, NaN as the frame before; dur, hold, easing). board: the
// board in the loop, or null (sim/dynamics.h BoardTick). kcd_free() what it returns.
constexpr int kKcSimFrame = 14;
void* kcd_play(const void* b, const kcd_play_ask* ask, const double* frames, int n,
               void (*board)(void*, int, const double*, double*, int*));
void kcd_free(void* played);
void kcd_played(const void* played, kcd_played_says* out);
// A column of the play's samples, by its name in sim/dynamics.h Played: "t", "nose_up", "roll", "load",
// "clear", "grip", "up", "gyro", "servo" (double), "frame" (int32), "contacts" (uint64); *n its values.
const void* kcd_column(const void* played, const char* name, int* n);
void kcd_event_at(const void* played, int i, kcd_event* out);
// A move on the rigid model (sim/rigid.h), from rest in the first of n poses (11 joints each); servos as kc_rest.
void kcd_rigid(const void* b, int servos, const double* poses, int n, kcd_rigid_says* out);
// The points (x, y, z, radius each), those that can touch as bits, the centre of mass and the inertia about it.
uint64_t kcd_shape(const void* b, int lying, const double* joints, double* points, double* com, double* inertia);
}

#endif
