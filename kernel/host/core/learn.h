// learn: what Kilo's recordings teach his model (kernel/mind/learn), as calls and structs the laptop's Python reads from
// this header (core.h says how). A recording is recording.h's; a body core.h's kc_body. NAN is "not known".
#ifndef KILO_HOST_CORE_LEARN_H
#define KILO_HOST_CORE_LEARN_H
#include <stdint.h>

constexpr int kKlLeft = 9;   // learn/wall.h's (learn.cpp asserts them)
constexpr int kKlTerms = 7;

// A walk toward a wall (learn/wall.h WallWalk, whose names these are). no_wall: enum NoWall.
struct kl_wall {
  char gait[16];
  double speed_set, seconds, cycles;
  int32_t steered, readings, used, left[kKlLeft], no_wall;
  int32_t one_gait;  // it says how far this gait goes of what its feet push
  double noise, fit_rms, start, end;
  int32_t start_still, start_n, end_still, end_n;
  double travel, travel_err, err[kKlTerms], commanded, commanded_speed, ground, ground_err, fit_ground, fit_ground_se, mind_pushed,
      mind_travel, mind_ground;
  int32_t offset_known;
  double offset, heading, heading_err, drift, pitch_corr, heading_corr;
};
struct kl_wall_stretch {
  char gait[16];
  double speed_set, steer, period_ms, from_s, to_s;
  int32_t n;
  double speed, speed_se, feet, per_cycle, feet_per_cycle;
};

// A tick of a walk (learn/walk.h Tick), degrees; -1 in a whole number, kNoTime in a time: not there.
struct kl_tick {
  int64_t tick, sent_us, read_us;
  int32_t lifting, support, mode, held, balance, stands, pose_queued;  // support: the plan's; stands: the board's
  double pred_pitch, pred_roll, plan_pitch, plan_roll, margin;
  double pitch, roll, ref_pitch, ref_roll, corr_pitch, corr_roll, rate_pitch, rate_roll;
};

// A stretch of a walk at one setting (learn/travel.h Stretch, whose names these are).
struct kl_stretch {
  char gait[16];
  uint32_t boot;
  int32_t clocked, direction, swing_ticks;
  double rested_mv, speed, steer, period_ms, from_s, seconds, low_mv, offset, yaw, wheels, roll_swing, roll_swing_plan, nose_swing,
      nose_swing_plan, corr_roll, corr_nose;
};
// What the stretches say of a gait's turn (learn/travel.h Turning); its boots are n_boots of the list from boots_at.
struct kl_trend {
  double slope, at0, rms, slope_sd, at0_sd;  // rms NAN: no line
};
struct kl_turning {
  char gait[16];
  int32_t turn, stretches, unclocked, boots_at, n_boots;
  double seconds, wheels_least, wheels_most, own, own_sd, off, off_rms;
  kl_trend by_wheels, by_speed, by_pack;
};
struct kl_boot_own {
  uint32_t boot;
  double own;
};
struct kl_ground {
  int32_t n;
  double mean, sd;
};
struct kl_rock {
  char gait[16];
  int32_t clocked, stretches, boots_at, n_boots;
  double speed, seconds, roll, roll_plan, nose, nose_plan;
};

// A run as the model is judged on it (learn/segment.h Segment): its keys (POSE's own units), its ticks, its steps.
struct kl_segment {
  char what[64];
  int64_t k0;  // its first tick
  int32_t n_keys, n_ticks, n_steps;
};
struct kl_key {
  int64_t tick;
  int16_t leg[8], head[3], pitch, roll;
  uint8_t flags, support;
};
struct kl_segment_tick {
  double pitch, roll, corr_pitch, corr_roll;
};
struct kl_segment_step {
  int32_t at;
  char experiment[20], phase[20];
};

// The model against a run (learn/fit.h Score), a number a fit may change (Param), how well one is known (Known, and each
// part's best), and what a turn of the head or the tail does (Swing).
struct kcd_score_says {
  int32_t n;
  double rms_pitch, rms_roll, bias_pitch, bias_roll, shape_pitch, shape_roll;
};
struct kcd_param_says {
  char name[16], what[96];
  double step, least, most;
};
struct kcd_known {
  double middle, pm;
  int32_t parts;
};
struct kcd_best {
  uint32_t part;
  double value;
};
struct kcd_swing_says {
  int32_t pairs, sign;
  double diff, pm;
};
typedef void (*kcd_round_fn)(int round, double cost, double cost0, const double* values);

extern "C" {
// The walk of that run id: how many stretches it has (the first cap of them in s), -1: no walk forward with planned steps.
int kl_wall_walk(const void* r, const void* body, uint32_t run, int taped, kl_wall* o, kl_wall_stretch* s, int cap);
const char* kl_left_name(int why);   // why a reading was not used: left[why] of them; null past the last
const char* kl_term_name(int term);  // a term of the travel's error; null past the last

// The ticks of the records from lo to hi (learn/walk.h Walk::ticks): how many, the first cap of them in o.
int kl_ticks(const void* r, int64_t lo, int64_t hi, kl_tick* o, int cap);
// The stretches of the walk of that run id.
int kl_stretches(const void* r, const void* body, uint32_t run, kl_stretch* o, int cap);
double kl_model_yaw(const void* body, const char* gait, int turn, double wheels);  // NAN: not a gait
double kl_own_yaw(const void* body, const kl_stretch* s);
// ... and what many say together: how many rows, their boots in a list of their own.
int kl_turnings(const void* body, const kl_stretch* s, int n, kl_turning* o, int cap, kl_boot_own* boots, int boots_cap);
int kl_rocks(const kl_stretch* s, int n, kl_rock* o, int cap, uint32_t* boots, int boots_cap);
int kl_ground_counts(double commanded_mm, double ground_err);
void kl_ground_of(const double* counted, int n, kl_ground* o);

// A run in which the mind streamed poses (learn/segment.h segment_of), and its lists, as long as it says; null: none.
void* kl_segment_of(const void* r, uint32_t run, int tricks, int min_ticks, kl_segment* o);
void kl_segment_read(const void* segment, kl_key* keys, kl_segment_tick* ticks, kl_segment_step* steps);
void kl_segment_free(void* segment);

// ---- the model judged and fitted by the dynamics (learn/fit.h; fit.cpp), on core.h's body in double. Attitudes are rows
// of TELEMETRY's pitch and roll (deg), NAN: none; joints rows of 11 (deg).
void* kcd_runs_new(int threads);
void kcd_runs_free(void* runs);
void kcd_runs_add(void* runs, uint32_t boot, const double* start, const double* sent, const double* read, int n);
void kcd_predict(const void* runs, const void* body, double* out);  // every run's ticks, one run after the other
void kcd_score(const double* read, const double* predicted, int n, kcd_score_says* o);
int kcd_param(int i, kcd_param_says* o);  // 0: no such
double kcd_value_of(const void* body, int param);
void kcd_set_value(void* body, int param, double v);
void kcd_fit(const void* runs, const void* body, const int32_t* numbers, int n, int rounds, kcd_round_fn say, double* start, double* values,
             double* cost0, double* cost);
void kcd_known_by_boots(const void* runs, const void* body, int param, const double* at, int n, kcd_known* o, kcd_best* parts, int cap);
void kcd_known_by_blocks(const void* runs, const void* body, int param, kcd_known* o, kcd_best* parts, int cap);
int kcd_differs(double was, double found, double pm);
void kcd_share_give(double* sag, double* give);
void kcd_swing(const int32_t* side, const double* roll, int n, kcd_swing_says* o);
}

#endif
