// learn: what Kilo's recordings teach his model (kernel/mind/learn), as calls and structs the laptop's Python reads from
// this header (core.h says how). A recording is recording.h's; a body core.h's kc_body. NAN is "not known".
#ifndef KILO_HOST_CORE_LEARN_H
#define KILO_HOST_CORE_LEARN_H
#include <stdint.h>
#include "core.h"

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

// ... and one for the model's error over a walk (learn/walk_error.h, whose names these are, in deg).
struct kl_walk_reading {
  int64_t tick;
  double pitch, roll, ref_pitch, ref_roll, corr_pitch, corr_roll;
};
struct kl_walk_error {
  int32_t samples;
  double offset_pitch_deg, offset_roll_deg, lag_ms, lag_quality, spike_deg, corr_pitch_deg, corr_roll_deg;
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
  double seconds, wheels_least, wheels_most, own, own_sd, own_tol, share_tol, off, off_rms;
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
  int32_t start, lying;  // enum posture; a get-up's
};
struct kl_segment_tick {
  double pitch, roll, corr_pitch, corr_roll, ref_pitch, ref_roll;
};
struct kl_segment_step {
  int32_t at;
  char experiment[20], phase[20];
};

// The battery (learn/pack.h, whose names these are), an entry for each of enum pack_load. NAN, or 0 where it is a
// voltage: not known.
constexpr int kKlLoads = 7;  // (learn_pack.cpp asserts them)
constexpr int kKlLevels = 4;
struct kl_pack_reading {
  int64_t t_us;
  int32_t mv, load, servos;
};
// What the board said of its battery that reads the pack (power/battery.h reads_pack). restarts: how often the board had started
// again before it: its filter began anew there, so nothing is worked out across one.
struct kl_pack_sample {
  int64_t t_us;
  int32_t tick, pack_counts, supply_counts;  // BATTERY_RAW's
  int32_t mv;                                // TELEMETRY's, filtered
  int32_t restarts;
};
struct kl_dip {
  int32_t why;  // enum DipWhy
  int32_t rested_mv, low_mv, cut;
  int64_t low_us, until_us;
};
struct kl_need {
  char move[32];
  int32_t limit_mv, plays, design, first_boot, last_boot;
  int64_t last_ms;
};
struct kl_taken {
  char move[32];
  int32_t boot, dip_mv, design, design_now, whole;
  int64_t t_us;
};
struct kl_counted {
  int32_t why, limit_mv, before_mv;  // why: enum NotCounted; before: the limit the play met, 0: its move's first
};
struct kl_boot_charge {
  double span_s;
  int32_t points, servo_steps, spells;
};
struct kl_charge_point {
  double t_s, spent[kKlLoads];
  int32_t mv;
};
struct kl_spell {
  double start_s, span_s, mv_per_min;
  int32_t load, first_mv, last_mv;
};
struct kl_charge {
  int32_t enough, used, fitted[kKlLoads], quartiles[kKlLoads * 3], told[kKlLevels], widest_mv, curve_span_mv, curve_enough;
  double seconds[kKlLoads], full_s[kKlLoads], untold_s[kKlLoads], mv_per_min[kKlLoads], mv_per_min_sd[kKlLoads];
  double factor[kKlLevels], factor_sd[kKlLevels], spec[kKlLevels], left_out_s;
};
struct kl_sag_sums {
  double xx[kKlLoads * kKlLoads], xy[kKlLoads], seconds[kKlLoads], yy, n;
};
struct kl_sag {
  int32_t boots, known[kKlLoads];
  double seconds[kKlLoads], mv[kKlLoads], sd[kKlLoads], rms, rms_without;
};

constexpr int kKlGroups = 4;  // (learn_pack.cpp asserts them)
constexpr int kKlLevelsAsked = 11;
// A play as evidence (learn/play.h; learn_play.cpp puts it together), NAN and -1 where a number is not known.
struct kl_play {
  char move[48], reason[32], why[256];
  uint32_t run;
  int64_t t_us, end_us;       // on the body; kNoTime: its end is not in the data
  int32_t outcome;            // enum Outcome (kl_outcome_name)
  int32_t legs;               // enum Legs: 0 says nothing, 1 held, 2 gave way
  int32_t rule;               // enum watch_rule, that stopped it on Kilo or would have, rule_s into it
  double rule_s;
  int32_t rested_mv, low_mv;  // the pack before it and its lowest; 0: not known
  double load_kgcm, over_s, margin_mm;
  int32_t load_joint;         // canonical
  int32_t by_watch, by_asking;  // whose numbers: the verdict of then, the predictor asked again
  double worst_deg, worst_nose_up, worst_roll;  // measured less the model
  int32_t own_path;           // a move with checks of its own
  char asked[48];             // the move it is (tricks/model.h move_of): the name it is asked for by ...
  int32_t design, known;      // ... its design as recorded, 0: a move with none; known 0: no move's name
  int32_t from;               // enum posture he began it in; LIMP: a get-up, from where he lay
  int32_t tips;               // the predictor asked again says he tips; -1: not asked
  // What it asked of his leg servos where they held or gave way (loads: 1), by today's model along the keys he was sent, up to
  // the one he was on the way to when they gave: s by group (enum servo_group) past each of [model.servo] load_levels_kgcm.
  int32_t loads, gave_group;  // gave_group: the one that gave way; -1
  float past_s[kKlGroups * kKlLevelsAsked];
};
// A run of a play's frames on one support, held: what he read over it less what today's model predicts (deg).
struct kl_held_run {
  char move[48];
  int64_t t_us;
  int32_t first, last, support, n;
  double s, model_nose_up, model_roll, off_nose_up, off_roll;
};
struct kl_pull {
  double kgcm;
  int32_t rested_mv, legs;
};
struct kl_strength {
  int32_t held, gave, span_mv, enough, separates;
  double high_kgcm, held_most, gave_least, kgcm, kgcm_sd, per_volt, per_volt_sd;
};
struct kl_kept {
  double margin_mm;
  int32_t held, own_path, tips;
};
struct kl_margin {
  int32_t held, over, own_held, own_over, asked, over_refused, over_passed, held_refused, held_passed, known, overlap, enough, between;
  double over_most, held_least, rule;
};
// A pose held (learn/held.h Hold), and what many holds say together.
struct kl_hold {
  char pose[64], kind[12];
  int64_t t_us;
  int32_t n, as_asked;
  double s, corr_nose_up, corr_roll, nose_up, roll, off_nose_up, off_roll;
};
struct kl_lasting {
  double mean, sd;
  int32_t off_zero;
};
// How well a number tells the boots it was not learned from, and a play put to the other boots' evidence (learn/held_out.h,
// whose names these are).
struct kl_held_out {
  int32_t boots;
  double left_out, left_out_sd, told, nothing;
};
struct kl_miss {
  uint32_t boot;
  double off, nothing;
};
struct kl_shown {
  char move[48];
  uint32_t boot;
  int32_t body, design, from, outcome, legs, gave_group;  // from: kl_play's
  float past_s[kKlGroups * kKlLevelsAsked];
  double off_deg;
};
// A play put to the evidence of the other boots (learn/held_out.h Judged): what they said (enum limit_says; -1: not judged), on how
// many plays that held and that did not, and how that was wrong.
struct kl_judged_says {
  int32_t says, held, gave, failed_allowed, held_refused;
};
// The plays as the evidence the mind judges by; the boots of a row's plays are n_boots of the list from boots_at.
struct kl_load_tally {
  char move[48];
  int32_t group, gave, boots_at, n_boots;
  float past_s[kKlLevelsAsked];
};
struct kl_balance_tally {
  char move[48];
  int32_t body, design, from, held, off, fell, gave, boots_at, n_boots;
  double off_deg;
};
// What a learned number rests on and what that allows (learn/evidence.h, whose names these are). boots_min 0: the rule's own.
struct kl_rests {
  int32_t boots, his_body, tally, by_hand, boots_min;
  double told, value, tolerance, left_out, left_out_sd, nothing;
};
struct kl_ruling {
  int32_t differs, enough, worse, refused, writes, few_boots, not_his_body, no_better_than_none;
};
// A trot's diagonal (learn/rock.h), and what they say.
constexpr int kKlRoll = 40;
struct kl_diagonal {
  uint32_t boot, build;
  int64_t tick;
  int32_t direction, swing_ticks, sign, n_roll;
  double speed, stride, lift, land, roll[kKlRoll];
};
struct kl_rock_group {
  uint32_t build;
  int32_t direction, swing_ticks, lift, diagonals, boots_at, n_boots;
  double speed, stride, land, tip, tip_sd, model;
};
struct kl_rock_says {
  int32_t groups, few, fitted;
  double extra_ms, catch_deg, rms, fitted_rms, best_extra_ms, best_rms, longer_off;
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
// What the hardware survived and where it failed (learn/low.h, whose names these are). kind: enum Fails, -1: another sign.
constexpr int kKlFails = 5;
struct kl_low_boot {
  uint32_t boot;
  int32_t low_mv, held_low_mv, flag_read, signs_at, n_signs;
};
struct kl_low_sign {
  int32_t kind, mv, at_low;
  int64_t ms;
};
struct kl_low_bound {
  int32_t survived_mv, survived_boot, failed_mv, failed_boot, sign;  // sign: its place in the list given; -1: as it was
  int64_t failed_ms;
};
// What a number's residual comes to in a boot with each value tried (learn/score.h); shortest: a wait.
constexpr int kKlTried = 7;
struct kl_tried {
  char number[48], of[96], unit[8];
  int32_t shortest, values;
  double at[kKlTried], square[kKlTried], n[kKlTried];
};
struct kl_scored_says {
  int32_t boots, few, edge, prefers;
  double n, best, told, left;
  kl_held_out held;
};
typedef void (*kcd_round_fn)(int round, double cost, double cost0, const double* values);

extern "C" {
// The numbers the learning goes by from now on: the spec's but for these (learn/numbers.h). 0: why not.
int kl_go_by(const char* const* names, const double* values, int n, char* why, int cap);
int kcd_go_by(const char* const* names, const double* values, int n);  // ... and those of the fits by the dynamics

// Which learning stages are to be run again (learn/stages.h Learner). text: as kl_learner_text gave it, or empty.
void* kl_learner_new(const char* text);
void kl_learner_free(void* learner);
void kl_learner_now(void* learner, int what, const char* name, const char* value);  // what: enum Input
int kl_learner_due(const void* learner, const char* stage, uint32_t boot, char* why, int cap);  // boot 0: over all
void kl_learner_made(void* learner, const char* stage, uint32_t boot);
int kl_learner_text(const void* learner, char* o, int cap);  // its length

// The walk of that run id: how many stretches it has (the first cap of them in s), -1: no walk forward with planned steps.
int kl_wall_walk(const void* r, const void* body, uint32_t run, int taped, kl_wall* o, kl_wall_stretch* s, int cap);
const char* kl_left_name(int why);   // why a reading was not used: left[why] of them; null past the last
const char* kl_term_name(int term);  // a term of the travel's error; null past the last

// The ticks of the records from lo to hi (learn/walk.h Walk::ticks): how many, the first cap of them in o.
int kl_ticks(const void* r, int64_t lo, int64_t hi, kl_tick* o, int cap);
int kl_walk_error_of(const void* body, const kl_walk_reading* walk, int n, kl_walk_error* o);  // 0: too few
int kl_walk_lag(const void* body, const kl_walk_reading* walk, int n, int max_ticks, double* ticks, double* corr);  // 0: it does not say
// The stretches of the walk of that run id.
int kl_stretches(const void* r, const void* body, uint32_t run, kl_stretch* o, int cap);
double kl_model_yaw(const void* body, const char* gait, int turn, double wheels);  // NAN: not a gait
double kl_own_yaw(const void* body, const kl_stretch* s);
// ... and what many say together: how many rows, their boots in a list of their own.
int kl_turnings(const void* body, const kl_stretch* s, int n, kl_turning* o, int cap, kl_boot_own* boots, int boots_cap);
void kl_turning_held_out(const void* body, const kl_stretch* s, int n, const char* gait, int turn, kl_held_out* o);
int kl_rocks(const kl_stretch* s, int n, kl_rock* o, int cap, uint32_t* boots, int boots_cap);
int kl_ground_counts(double commanded_mm, double ground_err);
void kl_ground_of(const double* counted, int n, kl_ground* o);

// A recording's pack: its readings, the pack at rest just before a moment (mV; 0: not known, *covered 0: the recording
// does not hold what it rests on), what a play took (next_us: the next move's start, kNoTime none).
void* kl_pack_of(const void* r);
void kl_pack_free(void* pack);
int kl_pack_recorded(const void* pack);  // the rests are the mind's own (BATTERY)
int kl_pack_readings(const void* pack, kl_pack_reading* o, int cap);
int kl_pack_samples(const void* r, int reported, kl_pack_sample* o, int cap);  // BATTERY_RAW's; reported: TELEMETRY's
int kl_pack_at(const void* pack, int64_t t_us, int boot_start, int* covered);
void kl_pack_dip(const void* pack, int64_t begin_us, int64_t end_us, int64_t next_us, int boot_start, kl_dip* o);
// The plays in time order put to the table of n moves (room for cap): how many moves it has then.
int kl_count(kl_need* table, int n, int cap, const kl_taken* plays, int n_plays, int floor_mv, int empty_mv, int since_boot, kl_counted* o);
// The boot's charge (0: none), start_us the mind's start; then its lists, as long as it says; and many boots' together.
void* kl_charge_of(const void* pack, int64_t start_us, kl_boot_charge* o);
void kl_charge_read(const void* charge, kl_charge_point* points, double* servo_steps, kl_spell* spells);
void* kl_charge_again(const kl_charge_point* points, int n, const double* servo_steps, int n_steps);  // from what was read
void kl_charge_held_out(const void* const* charges, int n, kl_held_out* o);  // mV: a reading less what the falls make of the work before it
void kl_charge_free(void* charge);
void kl_charge_fit(const void* const* charges, int n, kl_charge* o);
double kl_charge_pct(double mv);
void kl_sag_of(const void* pack, kl_sag_sums* o);
void kl_sag_fit(const kl_sag_sums* boots, int n, kl_sag* o);

// bounds: kKlFails of them, the spec's now on the way in. raises: by kind, the failures that raise the floor. The floor; the signs with
// a voltage, and those at one the other boots went under unharmed.
int kl_low(const kl_low_boot* boots, int n, const kl_low_sign* signs, kl_low_bound* bounds, const int32_t* raises, int cell_floor_mv, int* n_signs,
           int* unforeseen);
double kl_sd(const double* v, int n);  // stats.h sd
void kl_held_out_middle(const double* boots, int n, int median, double told, kl_held_out* o);
void kl_held_out_sag(const kl_sag_sums* boots, int n, const double* told, kl_held_out* o);
void kl_held_out_misses(const kl_miss* misses, int n, kl_held_out* o);
void kl_ruled(const kl_rests* now, const kl_rests* was, int accepted, kl_ruling* o);  // was null: never written
// How many rows of each there are; the first of them, as many as there is room for (cap: of each list).
void kl_tally(const kl_shown* plays, int n, kl_load_tally* loads, int* n_loads, kl_balance_tally* balance, int* n_balance, uint32_t* boots, int cap);
void kl_judged(const kl_shown* plays, int n, const void* body, kl_judged_says* o);  // his balance; with a body (its step past what was shown) his servos

// How each bound a loop goes by stands to what the loop leaves over in the recording (learn/bound.h Stands, whose names these are):
// how many there are something of, the first cap of them in o.
struct kl_bound {
  char number[48], what[64];
  int32_t n, past;
  double usual, most;
};
int kl_bounds(const void* r, kl_bound* o, int cap);
int kl_waits(const void* r, kl_bound* o, int cap);  // each wait of the model to how long what it waits for took (learn/waits.h)

// Each gain and wait the recording has a residual of, with each value tried; and many boots' of one number (told: the model's).
int kl_tries(const void* r, kl_tried* o, int cap);
void kl_scored(const kl_tried* boots, int n, double told, kl_scored_says* o);

// The plays of a recording, each on the model; its held runs; its held poses.
int kl_plays(const void* r, const void* pack, int loads, kl_play* o, int cap);  // loads: what they asked of his servos too
int kl_held_runs(const void* r, const void* body, kl_held_run* o, int cap);
int kl_holds(const void* r, kl_hold* o, int cap);
const char* kl_outcome_name(int outcome);  // null past the last
int kl_legs(int rule, int outcome);
void kl_strength_of(const kl_pull* plays, int n, double hold_kgcm, kl_strength* o);
void kl_margin_of(const kl_kept* plays, int n, kl_margin* o);
void kl_lasting_of(const double* v, int n, kl_lasting* o);
int kl_diagonals(const void* r, uint32_t run, int64_t lo, int64_t hi, kl_diagonal* o, int cap);  // the walk of that id (0: the only one), its records from lo to hi
double kl_tip(const kl_diagonal* like, int n);
int kl_rocking(const void* body, const kl_diagonal* all, int n, kl_rock_says* says, kl_rock_group* o, int cap, uint32_t* boots, int boots_cap);
void kl_rock_held_out(const void* body, const kl_diagonal* all, int n, double* sd_ms, kl_held_out* o);  // of trot_rock_extra_ms, in deg of the tips
double kl_caught(const void* body, const kl_rock_group* groups, int n, double extra_ms, double* catch_deg);  // the rms

// A run in which the mind streamed poses (learn/segment.h segment_of), and its lists, as long as it says; null: none.
void* kl_segment_of(const void* r, uint32_t run, int tricks, int min_ticks, kl_segment* o);
void* kl_segment_of_play(const void* r, int64_t play_us, int min_ticks, kl_segment* o);  // a play without a run
void kl_segment_read(const void* segment, kcd_key* keys, kl_segment_tick* ticks, kl_segment_step* steps);
void kl_segment_free(void* segment);

// ---- the model judged and fitted by the dynamics (learn/fit.h; fit.cpp), on core.h's body in double. Attitudes are rows
// of TELEMETRY's pitch and roll (deg), NAN: none; joints rows of 11 (deg).
void* kcd_runs_new(int threads);
void kcd_runs_free(void* runs);
// lay: the attitude he starts lying in, or null.
void kcd_runs_add(void* runs, uint32_t boot, const double* start, const double* lay, const double* sent, const double* read, int n);
void kcd_predict(const void* runs, const void* body, double* out);  // every run's ticks, one run after the other
void kcd_score(const double* read, const double* predicted, int n, double most_deg, kcd_score_says* o);  // most_deg: learn/fit.h residuals
void kcd_total(const kcd_score_says* runs, int n, kcd_score_says* o);  // over every tick of them
int kcd_part_of(uint32_t boot, uint32_t run);  // enum Part: 0 the fit's, 1 held out, 2 neither
int kcd_param(int i, kcd_param_says* o);  // 0: no such
double kcd_value_of(const void* body, int param);
double kcd_tried(const void* body, int param, int i);  // the i-th of the kKlTried values it is scored with: [loops.score] tried_steps of its steps from its own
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
