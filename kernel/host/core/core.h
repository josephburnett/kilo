// core: the mind's own code as a library the laptop loads (tools/kilo/core): the one body model, the
// engine's planners, the one predictor and the rest finder (kernel/mind), and the trick dynamics
// (kernel/mind/sim). Data in, data out: every call takes and fills plain structs.
//
// This header is the one description of the library: tools/kilo/core/header.py reads its structs and calls
// (and the model's own, planner/model.h) and the build has the compiler check what it read (Makefile, layout).
// So a struct here is plain data, and a call is declared inside extern "C" below.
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

constexpr int kKcFrames = 48;  // tricks::kMaxFrames (core.cpp asserts it)
constexpr int kKcAngles = kKcFrames * 11;
constexpr int kKcLevels = 11;  // engine/servo_load.h kLoadLevels
constexpr int kKcPast = 4 * kKcLevels;  // engine/servo_load.h ServoLoad::past_s (core.cpp asserts it)

// A walk asked for: gait and dir as kc_find_gait() and kc_find_direction() number them; speed < 0: the
// gait's own. learned_dps: the own turn the heading hold starts from (engine/heading.h).
struct kc_walk_ask {
  int32_t gait, dir;
  float speed, steer;
  int32_t hold;
  float learned_dps;
};

// A tick of a walk (engine/solve.h TickPlan), and the heading hold's state at it.
struct kc_tick {
  uint32_t tick;
  uint8_t support, lifting;
  int16_t xq[4], zq[4];
  float pitch, roll, plan_pitch, plan_roll, margin, lean_dx, lean_roll, trim, heading, learned, plan_dps;
};

// done_tick < 0: still walking.
struct kc_walk_stats {
  uint32_t holds, catches, waits;
  float min_margin;
  int32_t done_tick;
};

// A trick as the player gets it (tricks/model.h Trick): `frames` of the n are filled, a joint a frame
// leaves unchanged is -128. gate_*: its closed-loop waits.
struct kc_trick {
  int32_t n;
  uint8_t dur[kKcFrames], hold[kKcFrames], flags[kKcFrames];
  int8_t ang[kKcAngles];
  int32_t loop_start, loop_end, repeats, end_posture, exp_roll, exp_pitch, stop_ticks, fall_ok, watch_from,
      watch_until, n_gates, gate_frame[2], gate_kind[2], gate_past_a16[2], gate_lead_ms[2],
      gate_max_ticks[2];
};

// What the engine says of a paw wash or a pee: its lean, and the least margin with the leg up.
struct kc_lean {
  float lean_dx, lean_roll, margin;
  char why[160];
};

struct kc_stretch_says {
  int32_t shake_from;
  char why[160];
};

// A posture move (engine/posture.h PostureWay). via 0: straight there.
struct kc_posture_says {
  float margin, direct;
  int32_t via, stages, refused, least_bad;
  char plan[176], why[160];
};

// The get-up (engine/pop.h): where he lies at the start, and per frame the attitude the model predicts
// (TELEMETRY, as built) and what can push there.
struct kc_pop_says {
  int32_t mirror, throw_ticks;
  float head_clear;
  int32_t lead_ms;
  float lie_pitch, lie_roll, load_kgcm;
  int32_t load_joint, load_frame;
  float past_s[kKcPast];  // engine/servo_load.h
  float pitch[kKcFrames], roll[kKcFrames];
  uint8_t support[kKcFrames];
  char why[160];
};

// The rear-up (engine/rear.h RearStand and Rear): the stand, the gather, the settle and the crouch, the
// loads and margins along the move, and per frame its name, the TELEMETRY nose up at its end, the frame a
// stop lands from (255: the straight line) and the most a leg servo carries in its move.
struct kc_rear_says {
  int32_t top_frame, down_frame;
  float pitch, top_margin, sh, kn, tail_kgcm, tail_g, paw, reach, nose, hip, stand_sh, stand_kn, gather_sh,
      gather_kn, gather_pitch, gather_margin, gather_kgcm, settle_pitch, room, room_kn, back, cap,
      load_peak;
  int32_t load_joint;
  char load_at[16];
  float over_up, over_down, hold, edge;
  char edge_at[16];
  float drop;
  char drop_at[16];
  int32_t pawed, misses;
  float crouch_pitch, crouch_shank, crouch_sh, crouch_kn;
  uint32_t rest_steps;
  char names[kKcFrames * 16];
  float predicted[kKcFrames];
  uint8_t land[kKcFrames];
  float frame_load[kKcFrames];
  char why[160];
};

// What the one predictor says a trick does (engine/predict.h Prediction), TELEMETRY degrees. knot_u: how far
// along the move into the frame its path bends (0: nowhere); room: per frame, 4 ways.
struct kc_prediction {
  int32_t n, tips, tip_frame, tip_model, rocks, rock_frame;
  float drop, margin;
  int32_t margin_frame;
  float edge;
  int32_t edge_frame;
  float spread;
  int32_t spread_frame;
  float load_kgcm;
  int32_t load_joint, load_frame;
  float over_s;
  float past_s[kKcPast];  // engine/servo_load.h ServoLoad, a group of servos after the other
  uint32_t steps;
  float pitch[kKcFrames], roll[kKcFrames], wide[kKcFrames];
  uint8_t four_feet[kKcFrames], tripod[kKcFrames], support[kKcFrames];
  float room[kKcFrames * 4], knot_u[kKcFrames], knot_pitch[kKcFrames], knot_roll[kKcFrames];
  char why[160], rock_why[160];
};

// The hind feet and tail tripod's statics (engine/rear.h Tripod), and the lean the balance has room for.
struct kc_tripod_says {
  float pitch, hip_h, foot_x, com_x, tail_x, feet_g, tail_g, sh, kn, fwd, back, paw, nose, given, room;
};

// Where the rest finder puts him (engine/rest.h Rest) and what the legs carry there (LegLoad): R the body to
// the world by rows, contacts a bit per point (kc_point_name); hind and front: grams on the pair's feet,
// the larger shoulder's and knee's load.
struct kc_rest_says {
  float R[9], pitch, roll, margin;
  uint32_t contacts;
  int32_t topples;
  float drop, com_h, support_margin, tel_pitch, tel_roll, hind[3], front[3], clear;
};

// What a straight move in joint space does (engine/rest.h Along).
struct kc_along {
  float margin, share_margin, drop;
  uint32_t contacts;
  float roll_max, pitch_lo, pitch_hi, load_hi;
  int32_t load_joint, samples;
};

// A play on the trick dynamics (sim/dynamics.h Ask and Params, whose names these are). from_R: 1 when he starts
// in the attitude R (body -> world). t_end < 0: to the commands' end.
constexpr int kKcSimPoints = 33;  // sim::kSimPoints (play.cpp asserts it)
struct kcd_play_ask {
  double settle_s, t_end, start[11], end[11], R[9], mu[kKcSimPoints], offset_deg[11], gate_past_deg[2];
  uint64_t tripod;
  int32_t from_R, lying, stop_tick, stop_ticks, gate_mirror, n_gates, gate_frame[2], gate_kind[2],
      gate_lead_ms[2], gate_max_ticks[2];
};

// What came of it: fell_t and over_t < 0: never.
struct kcd_played_says {
  double fell_t, over_t, slid[kKcSimPoints], torque[11], torque_t[11];
  int32_t over_what, n_events;
};

struct kcd_event {
  double t;
  uint64_t gone, added;
  int32_t kind, gate, how, waited_ticks;
};

// What the stages of the control loop made of a reading (state/sensed.h Sensed, power/battery.h Battery). count:
// which reading; mode: the board's in it; asked: what the mind had asked (enum estimate_cmd). The state and its
// fields as enum estimate_state has them; err_*: 1/16 deg, measured less the model's for the state; still_*:
// perception/stillness.h Level and Held; the zones as perception/range.h Zone; the battery as power/battery.h PackNow;
// range_mm (0: none) and floor_mm (as Sensed::floor_mm) in mm.
struct kc_stages_says {
  uint64_t at_us, count, still_us;
  uint8_t mode, asked, state, resting, confidence, changed, settled, down, reflex, ahead, stand, still_level, still_held;
  uint8_t level, tired, board_low, board_critical;
  uint16_t rested_mv, need_mv;
  int16_t err_pitch, err_roll;
  double range_mm, floor_mm;
  uint8_t approach[12];  // the APPROACH record of it (rec_approach of the spec)
  uint8_t still[3];      // ... the STILL
  uint8_t range[8];      // ... the RANGE
  uint8_t error[8];      // ... the POSTURE_ERROR
  uint8_t board_down[7]; // ... the BOARD_DOWN
  uint8_t has_pack;              // there is a pack to read, and:
  uint8_t pack_expected[7];      // ... the PACK_EXPECTED
  uint8_t pack_residual[4];      // ... and the PACK_RESIDUAL
};

// A key of the mind's for the board in the dynamics' loop (board_loop.h): POSE's fields; tick: the one it is for, from
// the play's first; at_s: when it was sent, seconds from it (NAN: as soon as the board takes it).
struct kcd_key {
  double at_s;
  int64_t tick;
  int16_t leg[8], head[3], pitch, roll;
  uint8_t flags, support;
};
// The board at a tick of the play: the joints it sends and its correction (roll, pitch), a16; what its stream stands on.
struct kcd_board_says {
  int32_t out[11], corr[2], active, support, limited, on_tripod, fall;
};

struct kcd_rigid_says {
  double margin, share_margin, drop, roll_max, pitch_lo, pitch_hi, load_hi, head_mm;
  uint32_t contacts;
  int32_t samples;
};

// ---- what the mind makes of the body's reports (sense.cpp)
// A reading for the percepts: degrees, deg/s, mm, seconds. What a log does
// not say: has_rates 0; dist_mm 0 (as no echo); mode and flags -1.
struct kc_sensed {
  double t, pitch, roll, rates[3], dist_mm;
  int32_t has_rates, mode, flags;
};
// An event of theirs (perception/events.h): its numbers, and each one's name ("": it has none).
struct kc_percept {
  double t, value[3];
  char name[16], note[16], value_name[3 * 16];
};

typedef kilo::planner::BodyModel kc_body;

extern "C" {
// ---- what the library is
int kc_model_frozen();                 // 1: built on the frozen model
int kc_find_gait(const char* name);    // -1: none
int kc_find_direction(const char* name);
const char* kc_point_name(int p);      // engine/rest.h's points; null past the last

// ---- the one body model
void kc_body_init(kc_body* b);         // the model as built
// ---- the walks (engine/solve.h, engine/heading.h)
struct kc_walk;
kc_walk* kc_walk_new(const kc_body* b, const kc_walk_ask* ask);  // (a study's gait and solver are the body's: gaits, walk)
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

// ---- the limits (limits/limits.h)
// A row of evidence on a group of servos, and what the rows say of a load. n < 0: the spec's rows.
struct kc_load_row {
  int32_t group, gave, plays;
  float past_s[kKcLevels];
};
struct kc_limit_says {
  int32_t says, group, held, gave;
  int32_t thin;  // shown by few plays (limits.h Verdict::thin)
  float kgcm, asks_s;
};
// A move's balance by the plays of his body in its design now from posture `from` (limits::balance), by the spec's evidence.
void kc_balance(const char* move, int from, int tips, int in_a_corner, kc_limit_says* out);
int kc_expected(int balance_says, int load_says, int goes_over);  // engine/check.h expected(): enum move_expects
// Which move a play of this name is (tricks/model.h move_of): the name it is asked for by; *design 0: none, *known 0: no move's name.
const char* kc_move_of(const char* played, int* design, int* known);
void kc_limit(const kc_body* b, const float* past_s, const kc_load_row* rows, int n, kc_limit_says* out);

// ---- the predictor and the rest finder
// from: the pose he starts in, or null (frame 0's own rest). 0: the predictor could not follow it.
int kc_predict(const kc_body* b, const kc_trick* t, const float* from, int mirror, kc_prediction* out);
// The keys (kilo_pose_t each, its epoch and tick 0) of a move with these attitudes and supports at its frames' ends, as the
// player makes them (tricks/model.h KeySeq, state/moment.h pose_key), and the tick each is for, from the play's first; how many.
int kc_keys(const kc_trick* t, const float* pitch, const float* roll, const uint8_t* support, void* keys, int32_t* at, int cap);
float kc_servo_s(const kc_body* b);  // how long after a key the servos are there (watch/stages.h servo_us), s
void kc_tripod(const kc_body* b, const float* joints, kc_tripod_says* out);
// servos: engine/rest.h Servos (0 as asked within the limits, 1 Kilo's calibration). from_R: the
// orientation to start from, or null (level).
void kc_rest(const kc_body* b, int servos, const float* joints, const float* from_R, kc_rest_says* out);
// The straight move from joints a to b, each rest from the one before; R (9) in and out.
void kc_follow(const kc_body* b, int servos, const float* a, const float* to, float* R, float deg_per_sample,
               kc_along* out);
void kc_points(const kc_body* b, int servos, const float* joints, float* xyz, float* radius, float* com);
float kc_head_clear(const kc_body* b, const float* joints);  // engine/pop.h head_clear_mm

// ---- the corners of one whole frame (vision/points.h): a frame taken out of a recording through the stages half and points,
// with the model's numbers but the n named. px: the sensor's 10-bit pixels, row after row. seq: the frame's (whose turn each
// square has goes by it). x, y (1/16 px of the working picture), score: room for 160 of each. How many points; -1: no such
// frame, or a name is not one of the model's (why). gain: the sensor's when it took the frame (EXPOSURE; 0: not known, the
// noise is then taken as at gain 1). say (enum tracks_say), level: Points'. least: the bound a corner's score had in this
// picture (points.h corner_least), where asked for. working: the working picture itself, 320 x 240 grey, where it is asked
// for (not null).
int kc_frame_points(const char* const* names, const double* values, int n, char why[160], const uint16_t* px, int width, int height,
                    uint32_t seq, double gain, uint16_t* x, uint16_t* y, uint16_t* score, int* say, int* level, double* least, uint8_t* working);

// ---- a recording through the stages (replay.h)
struct kc_replay;
// With the model's numbers, but the n named (protocol/model.toml's tables, "loops.posture.side_deg") at values.
// Null: a name is not one of them (why).
int kc_numbers_ok(const char* const* names, const double* values, int n, char why[160]);  // 0 with *why: one cannot be set
kc_replay* kc_replay_new(const char* const* names, const double* values, int n, char why[160]);
void kc_replay_free(kc_replay* r);
// Its records one by one, in their order; 1: the stages ran on a reading, and says has what they made of it.
int kc_replay_feed(kc_replay* r, int kind, uint64_t t_us, const uint8_t* data, int n, kc_stages_says* says);
int kc_replay_finish(kc_replay* r, kc_stages_says* says);
// 1: the record just fed made a reduced picture whole, with one before it: how it moved, as the payloads of the MOTION
// and the BLOCKS record of it (rec_motion, rec_blocks of the spec).
int kc_replay_moved(const kc_replay* r, uint8_t* motion, uint8_t* blocks);
// 1: the record just fed made a working picture or a whole frame whole: what points, follow and tracks_check make of it, as
// the payloads of the POINTS, TRACKS and TRACKS_RESIDUAL records (rec_points, rec_tracks, rec_tracks_residual); and what the
// stage light made of the picture before them: SIGHT_LIGHT and what it would ask of the sensor, EXPOSE (rec_sight_light, rec_expose).
int kc_replay_tracked(const kc_replay* r, uint8_t* points, uint8_t* tracks, uint8_t* residual, uint8_t* light, uint8_t* expose);
// The estimator of where he is and the map (kernel/mind/map/, by core/mapped.h) runs with this replay from here on: asked
// before the first record is fed. file, n: the map he began the boot with, as the card's file had it (n 0: none); 0: it
// is no map he would load. The records its stages made of the record just fed, k from 0: its kind (enum walk_record) and
// its payload's bytes in out; 0: no more.
int kc_replay_maps(kc_replay* r, const uint8_t* file, int n);
int kc_replay_mapped(const kc_replay* r, int k, uint8_t* out, int cap, int* bytes);
// What a file of the map says of itself (kernel/mind/map/store.h stored()); 1: one he would load.
struct kc_map_file_says {
  int event;  // enum map_file_event: LOADED, or why not
  int version, keys, landmarks;
  uint32_t bytes, crc;
};
int kc_map_file(const uint8_t* file, int n, kc_map_file_says* out);
// 1: the record just fed was an EXPECTED, whose path and reading came before it: what the watch makes of it, as the
// payloads of the EXPECTED, RESIDUAL and JUDGED records.
int kc_replay_watched(const kc_replay* r, uint8_t* expected, uint8_t* residual, uint8_t* judged);
// What the stages of a walk made at the record just fed, as the payloads of the records they are; the answer says which:
// 1 a LEAN's, 2 a HEADING's, 4 a PLAN's with its SWAY, 8 a GYRO_OFFSET's. 0: none (or a walk whose WALK_ASK is not there).
int kc_replay_walked(const kc_replay* r, uint8_t* lean, uint8_t* heading, uint8_t* plan, uint8_t* sway, uint8_t* offset);
// Who has the body as the arbiter has it after the last record fed (state/owner.h). 1: the record told it something.
// ruled: something was asked in it, refused (why not empty: enum key_reason and the words) or not.
struct kc_owner {
  uint8_t holder, asker;
  uint16_t flags;
  uint8_t started, turns, ruled, reason;  // turns: the recording says what it was told (TURN)
  char name[24], why[80];
};
int kc_replay_owner(const kc_replay* r, kc_owner* out);
// The events the detectors made of the reading the last call ran the stages on (0: it ran none, or none came): how
// many, the first `max` of them in out. t: the mind's clock, s. (sense.cpp)
int kc_replay_felt(const kc_replay* r, kc_percept* out, int max);
// The loop of touch at that reading, as the payloads of its records: TOUCH_EXPECTED, TOUCH_RESIDUAL (second: it is full, and
// is one), and how many PERCEPTs, the first `max` in percepts. -1: it did not run.
int kc_replay_touched(const kc_replay* r, uint8_t* expected, uint8_t* residual, uint8_t* percepts, int max, int* second);
// ---- what the mind makes of the body's reports (sense.cpp)
// The detectors over n readings of a log that is no recording (nothing says where the head was held or what was asked),
// oldest first: how many events, the first `max` of them in out.
int kc_percepts(const kc_sensed* in, int n, kc_percept* out, int max);
// The state (enum State) a still body's attitude says (1/16 deg), with what was asked and the resting state before.
int kc_classify(const kc_body* b, int pitch, int roll, int asked, int before);
const char* kc_state_name(int state);  // null past the last
const char* kc_asked_name(int asked);  // null past the last
int kc_asked_by_posture(int posture);  // enum Cmd of a KILO_POSTURE_*
int kc_state_meant(int asked);         // the resting state a posture asked for ends in; -1: none

// ---- what the mind judges as it runs, over a recording (replay.cpp)
// The state the attitude (TELEMETRY degrees) alone names, still: intent/table.h state_name(), "UNKNOWN" for none.
const char* kc_lies(const kc_body* b, float pitch, float roll);
// Degrees still to turn to upright through the side the get-up throws over (tricks/model.h roll_to_go_a16).
float kc_roll_to_go(float roll, int left);
int kc_phase_ticks(int n, int speed_q6);    // ...phase_ticks

// ---- the same model in double (exact.cpp: the same source, compiled with KILO_PLANNER_DOUBLE): what the
// laptop computes with, whose fits take differences the Pi's float cannot carry. A body here is
// planner/model.h's BodyModel with double for its numbers.
void kcd_body_init(void* b);
double kcd_total_g(const void* b);
double kcd_min_reach(const void* b);
int kcd_reachable(const void* b, double x, double z);
double kcd_stance_height(const void* b, int h_256);
void kcd_stance_com(const void* b, int h_256, double* out);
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

// ---- the trick dynamics (sim/dynamics.h; play.cpp), on the same body
const char* kcd_point_name(int p);  // the dynamics' points: engine/rest.h's, then the head's
// frames: n rows of kKcSimFrame doubles (11 joints, NaN as the frame before; dur, hold, easing). board: the
// board in the loop (kcd_board), or null. kcd_free() what it returns.
constexpr int kKcSimFrame = 14;
void* kcd_play(const void* b, const kcd_play_ask* ask, const double* frames, int n, void* board);
// The board's own code standing in a posture, to be given the keys of a play (board_loop.h). library: its library's handle
// (a copy nobody else has: it keeps one board); kp_q8: SET_BALANCE's, < 0: never sent, the balance off.
void* kcd_board(void* library, int posture, int kp_q8);
void kcd_board_free(void* board);
void kcd_board_keys(void* board, const kcd_key* keys, int n);  // in the order they are sent
int kcd_board_log(const void* board, kcd_board_says* out, int cap);  // a tick each: how many there are
// ... on its own, without a body, its corrections the recorded ones (roll, pitch, a16 a tick): the joints it stands with,
// and those it sends at each of n ticks (degrees).
void kcd_board_joints(void* board, const int32_t* corr, int n, double* start, double* joints);
void kcd_free(void* played);
void kcd_played(const void* played, kcd_played_says* out);
// A column of the play's samples, by its name in sim/dynamics.h Played: "t", "nose_up", "roll", "load",
// "clear", "grip", "up", "gyro", "servo" (double), "frame" (int32), "contacts" (uint64); *n its values.
const void* kcd_column(const void* played, const char* name, int* n);
double kcd_turn_rate(double nose_up, double roll, const double* rates);  // sim/dynamics.h turn_rate; rates: pitch, roll, yaw
const char* kcd_band(int i, void* body, double* foot_mu);  // sim/dynamics.h band
// Him at the end of each frame played whole (TELEMETRY's pitch and roll; what of the feet and the tail's tip carries him, POSE's support bits):
// how many there are.
struct kcd_moment {
  double pitch, roll, joints[11];
  int32_t support;
};
int kcd_moments(const void* played, kcd_moment* out, int cap);
void kcd_event_at(const void* played, int i, kcd_event* out);
// Kilo standing on the floor (sim World), a tick of the board at a time: the joints it sends (degrees) in; 20 ms
// on, what TELEMETRY would read, and where on the floor he is.
struct kcd_world_says {
  double pitch, roll, rate_pitch, rate_roll, rate_yaw;
  double x, y, heading;  // mm from where he started, ahead and to his left; turned to his left in all (deg)
};
void* kcd_world(const void* body, const double* start, const double* mu);  // mu: kKcSimPoints
void kcd_world_tick(void* world, const double* joints, kcd_world_says* out);  // out: as the last call left it
void kcd_world_free(void* world);
// A tick of the self-measurement when no sweep tips (measure/script.h): its feet (mm) and head (deg), and the
// rigid model's rest there.
struct kcd_measure_tick {
  int step, has_head, support;
  int x[4], z[4], head[3];
  double pitch, roll;
};
int kcd_measure_script(const void* body, kcd_measure_tick* out, int max);  // the ticks in all (out null: counted)
const char* kcd_measure_step(const void* body, int step, int phase);  // the step's experiment, or its phase
// A move on the rigid model (sim/rigid.h), from rest in the first of n poses (11 joints each); servos as kc_rest.
void kcd_rigid(const void* b, int servos, const double* poses, int n, kcd_rigid_says* out);
// Body -> world (rows) at TELEMETRY's pitch and roll, any way up (engine/rest.h orientation_of); STANCE's joints.
void kcd_orientation(double pitch, double roll, double* R);
void kcd_stance_joints(const void* b, double* joints);
// The points (x, y, z, radius each), those that can touch as bits, the centre of mass and the inertia about it.
uint64_t kcd_shape(const void* b, int lying, const double* joints, double* points, double* com, double* inertia);
}

#endif
