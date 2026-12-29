// recording: Kilo's recordings through the library: opened, their records, streams and plays (kernel/mind/record/
// reader.h, plays.h), the repository's filter on what is private (record/private.h), and the run card (run_card.cpp), as
// calls and structs the laptop's Python reads from this header (core.h).
//
// Times are the mind's clock in microseconds; kNoTime (INT64_MIN) is "not in the data".
#ifndef KILO_HOST_CORE_RECORDING_H
#define KILO_HOST_CORE_RECORDING_H
#include <stdint.h>
#include "record/old_text.h"
#include "record/plays.h"
#include "record/reader.h"

struct kr_says_t {
  int64_t first_us, last_us;
  int32_t n_items, n_blocks;
  uint32_t bad_records, garbage, bytes, blocks_at, blocks_bytes;
  int32_t meta_bytes, typed, bare, restart_asked;
  int64_t start_us;  // the mind's start on its clock (START); -1: not in the data
  int32_t body;      // whose it is ([[bodies]]; record/reader.h body()); 0: not known
  int32_t senses;    // its format has STILL, RANGE, EXPOSURE and CAMERA_COUNTERS (record/reader.h senses())
  int32_t feels;     // ... TOUCH_EXPECTED and TOUCH_RESIDUAL, by today's percepts (feels())
  int32_t checks;    // ... BOARD_CLOCK, TILT_*, JOINTS_* and SIGHT_* (checks())
  int32_t settles;   // ... SETTLED (settles())
  int32_t lands;     // ... HARD_LANDING (lands())
};

// A stretch of the recording's bytes (a MARK's word, key or value: of the text it was given).
struct kr_span {
  uint32_t at, len;
};

struct kr_run {
  uint32_t id, kind;
  int64_t begin_us, end_us;
};

// In maintenance with the servos still on (record/plays.h maintenance_not_limp): until end_us (kNoTime: to the end).
// stopped: C7 stopped him on the way down; reason: enum key_reason's name, what refused the lie-down (NONE: nothing).
struct kr_not_limp {
  int64_t begin_us, end_us;
  int32_t stopped;
  char reason[20];
};

// A posture that moved him outside every play and walk (record/plays.h BodyMove), in degrees.
struct kr_body_move {
  int64_t t_us, until_us;
  int32_t posture, transition_ticks;
  double from_nose_up, from_roll, to_nose_up, to_roll;
};

// A play (record/plays.h Play): -1 (margin_mm: -3276.8) where a number is not said, and its verdict in degrees,
// kg cm, s and mm.
struct kr_play {
  char trick[48];
  uint32_t run;
  int32_t made;
  int64_t begin_us, play_us, end_us, stop_us, watch_stop_us;
  int64_t fell_us;  // he fell in it, here (falls.h)
  int32_t base_tick;
  char reason[32], why[256];
  int32_t speed, mirror, design, by;
  char mode[16];
  int32_t battery_mv, end_battery_mv, elapsed_ms, expected_ticks, stop_cause;
  char stop_why[256];
  int32_t landing, land_from, land_to, has_verdict, off_balance, refused, reached, has_worst;
  int32_t worst_found;  // the reading it names is in the recording: roll to model_nose_up hold
  double worst_deg;     // no sign
  int32_t worst_at_ms, worst_frame;
  double roll, model_roll, nose_up, model_nose_up;
  int32_t predicted;
  double load_kgcm, over_s;
  int32_t adapted, load_joint, load_frame;
  double margin_mm;
  int32_t refused_by;  // enum move_check
  // what the recorded plays said of it: enum limit_says, enum servo_group, how many held and gave way, and where it
  // was furthest past them (more than limit_kgcm for limit_s)
  int32_t limit, limit_group, limit_held, limit_gave;
  double limit_kgcm, limit_s;
};

// A reading the watch compared (record/plays.h Watched), its angles in degrees.
struct kr_watched {
  int64_t t_us;
  int32_t move, tick, at_ms, frame, support;
  double expected[2], off[2], rate[2], grown[2], ahead[2], room[2];  // rate: deg/s
  int32_t predicted[2], takes[2], losing, watched, past, over, action, rule, axis;
};

// A move's readings put together (kr_tally): each axis's error ([0] the roll, [1] nose up; measured less expected, deg;
// the largest, signed), and which of them, by its place: the farthest off either way that a rule judged, and where
// the watch stopped it (-1: none).
struct kr_tally_t {
  int32_t readings, top, stop;
  double worst[2], mean[2], rms[2], rms_less_mean[2];
  int64_t worst_us[2];
};
// A frame of it: its readings up to where the watch stopped the move, their mean error.
struct kr_tally_frame {
  int32_t frame, readings;
  double mean[2];
};

// A play's keys put to today's predictor (asked.cpp): the posture he starts from (KILO_POSTURE_*), the board's tick its
// clock counts from, its frames, whether the model says it tips him, the least margin, and the most a leg servo carries.
// own: the attitudes are the recording's own model's; named: the recording says the trick's frames, so its way down is
// known (else the frames are the keys' poses, and none is taken for the way down); own_path: a move with a path of
// its own, the rear-up or the get-up. No keys: nothing is asked; a get_up: the predictor is not, what it expected of itself is taken.
struct kr_asked {
  int32_t keys, get_up, start, base_tick, n, own, named, own_path, tips;
  double margin_mm;
  int32_t margin_frame, load_joint;
  double load_kgcm, over_s;
  char why[160];
};
// ... and each frame: its first and last key's tick from base_tick, the attitude at its end (TELEMETRY's, degrees).
struct kr_asked_frame {
  int32_t first, last;
  double pitch, roll;
  int32_t support;
};

// ---- a recorded play made again, and put to the one check (moves.cpp) ------------------------------------------
struct kr_move {
  int64_t t_us;       // the play's start on the body, as the learning has it (learn.h)
  char trick[24], tip[32];
  int32_t design, today;        // as recorded; [designs] now
  int32_t start;                // enum posture
  int32_t frames;               // sent, to its end or a stop
  int32_t whole;                // 1: it played to its last key
  int32_t made;                 // enum kr_made
  int32_t asked;                // 1: of its recorded ask (MAKE); 0: what was asked is found by trying
  int32_t first_diff;           // the first frame (played out) whose pose is another; -1: none
  double most_diff;             // ... the most any joint of any differs, degrees
  int32_t same_times;           // every way and stay as long as it was sent
  int32_t holds;                // the watch held the keys this often: its times are then longer
  int32_t refused, found, balance, load, expects;  // enum move_check, flags move_found, enum limit_says twice, enum move_expects
  double margin_mm, edge_mm, load_kgcm;
  int32_t tip_frame, tip_shift;
  int32_t ways, stop_tips, stop_nominal, stop_frame, stop_landing, stop_shift, stop_limit, stop_limit_frame;  // STOP_WAYS
  double stop_edge_mm, stop_load_kgcm;
  char stop_tip[32];
  int32_t again;                // its FORESEEN, CHECK and STOP_WAYS made again: 1 alike, 0 not, -1 it has none or cannot be
  int32_t other_design;         // ... it cannot: it is of another design ([designs]) than its maker makes now
  char differs[48];             // ... the record that is not
};
enum kr_made { KR_MADE_NOT = 0, KR_MADE_SAME = 1, KR_MADE_OTHER = 2, KR_MADE_FAILED = 3, KR_MADE_DRAWN = 4 };
// NOT: a move he has no more; DRAWN: one of the idle layer's, drawn by chance, and its ask is not recorded
// A move as it was asked of its maker (MAKE), made again (moves.cpp).
struct kr_make {
  int64_t t_us;
  int32_t id, maker;            // enum move_maker
  int32_t made;                 // 1: its MADE is there; 0: nobody waited for it
  int32_t alike;                // ... and this one's is the same (but the slices it took)
  int32_t other_design;         // ... or is of another design ([designs]), which the maker of then alone could make again: not compared
  int32_t steps, passes;        // on Kilo
  int32_t steps_now;
  int32_t misses, misses_now;   // how much of what it is meant to have it has not (MADE misses), on Kilo and made again
  char differs[16];             // the first field of its MADE that is another
  char move[24];
};

// ---- the run card (run_card.cpp says how each is judged) ---------------------------------------------------
// count: the readings past the near share (a walk: the legs landed at once).
// Times on the card are the mind's uptime: `t0_us` taken off (as its log lines count).
struct kr_card {
  int64_t t0_us, first_us, last_us;
  int32_t boot, records, typed;
  uint32_t mind_build, body_build;
  int32_t body_proto, body_starts, flashed, battery_first_mv, battery_low_mv, battery_last_mv;
  int64_t battery_low_us;
  // What sight costs him: under one load (pack_load), how far the pack read off the model (PACK_RESIDUAL, the middle one, mV) in the
  // seconds the points and the map were worked on, and in those they were not; how many of each. 0 of either: not known.
  int32_t power_load, power_on_mv, power_off_mv, power_on, power_off;
  int32_t lands;  // it can say whether he came down hard (falls.h told())
  int32_t telemetry, events, states, plays, plays_watched, plays_verdict, plays_bare, walks, presses;
  int32_t requests, watch_samples;
  int32_t replaced;  // keys whose wish a newer key took the place of: not refused
  int32_t blocks_read, blocks_missing, heartbeats;  // (heartbeats: counted by the mind, not kept)
  int32_t held_plays, holds;                        // plays the watch held back, and how often
  double near_share, near_deg, surprise_share, hold_kgcm;
  int64_t flash_us;  // the board's flash (FLASH): what became of it
  char flash[12], flash_why[96], flash_error[20];  // enum flash_outcome, its words, enum flash_error
};

// Every FELL of the board's, and the fall (kr_fall) it belongs to.
struct kr_fell {
  int64_t t_us;
  int32_t axis, fall;
};

// A fall: from the board's FELL (or the mind's own "down" without one) until he was up again. fells: the board's
// FELLs in it (0: the mind saw him lie, the board felt nothing; or he came down hard and did not go over: up_us is t_us).
struct kr_fall {
  int64_t t_us;
  int32_t fells, mind, axis;
  char move[48];
  int64_t move_us;
  int32_t frame;
  int64_t stop_us;
  char lay[16];
  int64_t up_us;
  char up_as[16], up_by[12];
  int32_t tries, over_left, last;
  int32_t hard;  // it began with a hard landing (falls.h): how he turned into it (deg/s), and the knock
  double turn_nose_down, turn_roll, jolt_g;
};

// A move held against the model at one moment: what the watch stopped, a near miss, a surprise. share: of the
// room the rule gives him there (a walk: of what makes it land a leg at once); 0: the room is not recorded.
// rule: enum watch_rule's name, the one that stopped it or came nearest; LOSING: the share is of the band and of the
// growth it allows while the board acts (grown_room_deg), whichever is less; grown_deg how much the error grew.
struct kr_off {
  char move[48];
  int64_t move_us, t_us;
  int32_t frame, roll_axis;
  double off_deg, ahead_deg, room_deg, share, measured_deg, model_deg;
  int32_t board_takes, walk, count, todays;  // todays: the mind that made the recording had no such rule
  double grown_deg, grown_room_deg;  // (NOT_UP: off_deg is his nose from where the frame has it, room_deg the band)
  double worst_deg;
  double down_deg;  // stopped: the largest error on the way down (0: not recorded)
  char rule[12];
  char why[160];
};

// A key, a wish, a request or a play that did not become what was asked.
struct kr_refused {
  int64_t t_us;
  char key[12], what[48], how[16], reason[20], detail[160];
  // when a check on the model refused the move (enum move_check, else 0): the evidence it rested on, as kr_load's
  int32_t check, limit, limit_group, limit_held, limit_gave;
  double limit_kgcm, limit_s;
  int32_t pack_mv, need_mv;  // refused for the pack: what there was and what the move needs (PACK_REFUSAL); 0: not that
  char not_made[16], where[24];  // the move could not be made: enum not_made's name, the frame it is found in (MADE); "": not that
  int32_t made_value;            // ... and how much
};

struct kr_load {
  char move[48];
  int64_t move_us;
  double load_kgcm, over_s;
  int32_t joint, frame;
  // what the recorded plays said of it (enum limit_says; enum servo_group), and how it ended (enum play_end's name)
  int32_t limit, limit_group, limit_held, limit_gave;
  double limit_kgcm, limit_s;
  char end[16];
};

// One count of the data's health: `count` of `of`; the first moments of it; `worst` where a size means anything.
struct kr_health {
  char what[40];
  int64_t count, of;
  char of_what[24];
  int32_t n_at;
  int64_t at_us[4];
  double worst;
  int64_t worst_us;
  char detail[96];
};

extern "C" {
// A recording's bytes (reader.h says which); null: `why` says why not. A saved log's text always opens.
void* kr_open(const uint8_t* data, uint64_t n, char* why, int cap);
void* kr_open_log(const char* text, uint64_t n);
void kr_close(void* r);
void kr_say(const void* r, kr_says_t* o);
const char* kr_meta(const void* r);
const uint8_t* kr_bytes(const void* r);
const kilo::recording::Item* kr_items(const void* r);
const kilo::recording::Block* kr_blocks(const void* r);

int kr_size(int kind, int msg, int old);  // of the kind's struct (a frame's fixed part), -1: no such record
// The structs of every record of a kind (frame of a type) back to back, each padded with 0 to today's size.
// They are written up to cap bytes; the count of them comes back whatever cap is.
int kr_rows(const void* r, int kind, int msg, int old, uint8_t* o, uint64_t cap);
int kr_texts(const void* r, int kind, int k, kr_span* o, int cap);  // the k-th string of each
// A named stream (reader.h find_column) as times and values; -1: no such stream.
int kr_stream(const void* r, const char* name, int64_t* t_us, double* v, int cap);
// A MARK line's word, then each key and value: spans of the text; at all ones: the `text` field's name, which
// a key's MARK does not write. How many spans.
int kr_mark(const char* text, int n, kr_span* o, int cap);
int kr_runs(const void* r, int64_t lo, int64_t hi, kr_run* o, int cap);
// A run's records with what came just before and after it (record/plays.h span_of), for a run of those times.
void kr_span_of(const void* r, const kr_run* run, kr_run* o);
double kr_turned(const void* r, uint32_t walk, int* offset_known);  // record/plays.h turn_of, of the run of that id
int kr_body_moves(const void* r, kr_body_move* o, int cap);
// EVENT JOINT_TRAVEL's arg: the joint, and what the servo's travel cut off it (deg, asked less reached).
double kr_joint_travel(int arg, int* joint);
int kr_is_old_frame(int msg, int len);  // record/reader.h is_old_frame
int64_t kr_start_by_log(const void* r, const void* log);  // record/old_text.h
// Light sleep's and maintenance's spans (record/plays.h) as kr_run's: begin_us the start, end_us the end (kNoTime: not
// in the stretch).
int kr_sleeps(const void* r, int64_t lo, int64_t hi, kr_run* o, int cap);
int kr_maintenance(const void* r, int64_t lo, int64_t hi, kr_run* o, int cap);
int kr_plays(const void* r, int64_t lo, int64_t hi, kr_play* o, int cap);
// The records of the watch's inputs for the play that began at play_us (kr_play), up to a stop, which the replay (core.h kc_replay_*)
// takes: PATH, its WAYs, and each TELEMETRY with an EXPECTED that has only its clock; each as its kind (1 byte), t_us
// (8), length (4) and payload. own: with the attitudes of the recording's own model where it has them, else today's.
// Freed by kr_free; null: nothing to compare (o says what there is).
uint8_t* kr_ask(const void* r, int64_t play_us, int own, kr_asked* o, kr_asked_frame* frames, int cap, uint32_t* n);
// Every play that was sent keys, made again by today's planner and put to the one check; how many there are.
// (names, values: numbers of the model other than the spec's, core/numbers.h set_numbers; -1 with *why: one cannot be set)
// had: the evidence he was checked by ([limits] of the build that played them); null: today's.
struct kr_load_row {
  char move[48];
  int32_t group, gave, plays, first_boot, last_boot;
  float past_s[11];
};
struct kr_balance_row {
  char move[48];
  int32_t from, design, held, off, fell;  // from: enum posture; 255: any (evidence from before it was told apart)
};
struct kr_evidence {
  int32_t loads, plays;  // how many rows
};
int kr_moves(const void* r, const kr_evidence* had, const kr_load_row* loads, const kr_balance_row* plays, kr_move* out, int cap,
             const char* const* names, const double* values, int n_set, char why[160]);
int kr_makes(const void* r, kr_make* out, int cap, const char* const* names, const double* values, int n_set, char why[160]);
int kr_own_path(const char* name);  // engine/maker.h own_path (the rear-up, the get-up)
void kr_tilt_off(double pitch, double roll, double from_pitch, double from_roll, double out[2]);  // util/angle.h tilt_off, deg
int kr_watch(const void* r, int64_t lo, int64_t hi, kr_watched* o, int cap);
int kr_tally(const kr_watched* w, int n, kr_tally_t* o, kr_tally_frame* frames, int cap);  // how many frames
int kr_file_kind(const uint8_t* data, uint64_t n);  // reader.h kind_of_file: 0 neither, 1 .krec, 2 .kwalk
// Blocks as a .krec (reader.h as_file), in a buffer of its own; null: the meta is too long.
uint8_t* kr_as_file(const char* meta, uint32_t n_meta, const uint8_t* data, uint64_t n, uint64_t* n_out);

typedef void (*kr_put_fn)(uint32_t boot, const uint8_t* data, uint32_t n, uint8_t* sha256);
typedef int32_t (*kr_get_fn)(uint32_t boot, const uint8_t* sha256, uint8_t* data, uint32_t n);
// The bytes come back in a buffer of their own (kr_free); null: something of it is not in the store.
uint8_t* kr_without_private(const uint8_t* blocks, uint32_t n, kr_put_fn put, uint32_t* n_out);
uint8_t* kr_with_private(const uint8_t* kept, uint32_t n, kr_get_fn get, uint32_t* n_out);
void kr_free(uint8_t* p);
void kr_unpack(const uint8_t* packed, uint32_t n, uint16_t* px);  // camera/camera.h unpack

// t0_us: the mind's start on its clock, which the card's times count from.
void* kr_card_of(const void* r, int64_t t0_us);
void kr_card_close(void* c);
void kr_card_say(const void* c, kr_card* o);
// A list of the card's by its struct's name ("kr_fall"); "kr_stop", "kr_near" and "kr_surprise" are kr_off's,
// "kr_maintenance" kr_run's.
const void* kr_card_list(const void* c, const char* name, int* n);
}

#endif
