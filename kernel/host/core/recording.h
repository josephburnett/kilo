// recording: Kilo's recordings through the library: opened, their records, streams and plays (kernel/mind/record/
// reader.h, plays.h), the repository's picture filter (record/pictures.h), and the run card (run_card.cpp), as
// calls and structs the laptop's Python reads from this header (core.h).
//
// Times are the mind's clock in microseconds; kNoTime (INT64_MIN) is "not in the data".
#ifndef KILO_HOST_CORE_RECORDING_H
#define KILO_HOST_CORE_RECORDING_H
#include <stdint.h>
#include "record/plays.h"
#include "record/reader.h"

struct kr_says_t {
  int64_t first_us, last_us;
  int32_t n_items, n_blocks;
  uint32_t bad_records, garbage, bytes, blocks_at, blocks_bytes;
  int32_t meta_bytes, typed, bare, restart_asked;
};

// A stretch of the recording's bytes (a MARK's word, key or value: of the text it was given).
struct kr_span {
  uint32_t at, len;
};

struct kr_run {
  uint32_t id, kind;
  int64_t begin_us, end_us;
};

// A play (record/plays.h Play): -1 (margin_mm: -3276.8) where a number is not said, and its verdict in degrees,
// kg cm, s and mm.
struct kr_play {
  char trick[48];
  uint32_t run;
  int32_t made;
  int64_t begin_us, play_us, end_us, stop_us, watch_stop_us;
  int32_t base_tick;
  char reason[32], why[256];
  int32_t speed, mirror, design, by;
  char mode[16];
  int32_t battery_mv, end_battery_mv, elapsed_ms, expected_ticks, stop_cause;
  char stop_why[256];
  int32_t landing, land_from, land_to, has_verdict, off_balance, refused, reached, has_worst;
  double worst_deg;
  int32_t worst_at_ms, worst_frame;
  double roll, model_roll, nose_up, model_nose_up;
  int32_t predicted;
  double load_kgcm, over_s;
  int32_t overload, adapted, load_joint, load_frame;
  double margin_mm;
  int32_t refused_by;  // enum move_check
};

// A reading the watch compared (record/plays.h Watched), its angles in degrees.
struct kr_watched {
  int64_t t_us;
  int32_t tick, at_ms, frame;
  double expected[2], ahead[2], room[2];
  int32_t takes[2], watched, past, over, action, rule, axis;
};

// A play's keys put to today's predictor (asked.cpp): the posture he starts from (KILO_POSTURE_*), the board's tick its
// clock counts from, its frames, whether the model says it tips him, the least margin, and the most a leg servo carries.
// own: the attitudes are the recording's own model's; named: its landing's frames are known (a rear-up without its
// frames' names: none is taken for the way down). get_up, or no keys: nothing is asked.
struct kr_asked {
  int32_t keys, get_up, start, base_tick, n, own, named, tips;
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

// ---- the run card (run_card.cpp says how each is judged) ---------------------------------------------------
// count: the readings past the near share (a walk: the legs landed at once).
// Times on the card are the mind's uptime: `t0_us` taken off (as its log lines count).
struct kr_card {
  int64_t t0_us, first_us, last_us;
  int32_t boot, records, typed;
  uint32_t mind_build, body_build;
  int32_t body_proto, body_starts, flashed, battery_first_mv, battery_low_mv, battery_last_mv;
  int64_t battery_low_us;
  int32_t telemetry, events, states, plays, plays_watched, plays_verdict, plays_bare, walks, presses;
  int32_t requests, watch_samples;
  double near_share, near_deg, hold_kgcm;
};

// A fall: from the board's FELL (or the mind's own "down" without one) until he was up again.
struct kr_fall {
  int64_t t_us;
  int32_t board, mind, more, axis;
  char move[48];
  int64_t move_us;
  int32_t frame;
  int64_t stop_us;
  char lay[16];
  int64_t up_us;
  char up_as[16], up_by[12];
  int32_t tries, over_left, last;
};

// A move held against the model at one moment: what the watch stopped, a near miss, a surprise. share: of the
// room the watch gives him there (a walk: of what makes it land a leg at once); 0: the room is not recorded.
struct kr_off {
  char move[48];
  int64_t move_us, t_us;
  int32_t frame, roll_axis;
  double off_deg, ahead_deg, room_deg, share, measured_deg, model_deg;
  int32_t board_takes, walk, count;
  double worst_deg;
  char why[160];
};

// A key, a wish, a request or a play that did not become what was asked.
struct kr_refused {
  int64_t t_us;
  char key[12], what[48], how[16], reason[20], detail[160];
};

struct kr_load {
  char move[48];
  int64_t move_us;
  double load_kgcm, over_s;
  int32_t joint, frame;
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
// EVENT JOINT_TRAVEL's arg: the joint, and what the servo's travel cut off it (deg, asked less reached).
double kr_joint_travel(int arg, int* joint);
int kr_is_old_frame(int msg, int len);  // record/reader.h is_old_frame
int64_t kr_start_by_log(const void* r, const void* log);  // record/old_text.h
int kr_guard_sagged(const char* why);  // record/old_text.h
// Light sleep's changes as kr_run's: begin_us the start, end_us the end (kNoTime: not in the stretch).
int kr_sleeps(const void* r, int64_t lo, int64_t hi, kr_run* o, int cap);
int kr_plays(const void* r, int64_t lo, int64_t hi, kr_play* o, int cap);
// The records of the watch's inputs for the play that began at play_us (kr_play), up to a stop, which the replay (core.h kc_replay_*)
// takes: PATH, its WAYs, and each TELEMETRY with an EXPECTED that has only its clock; each as its kind (1 byte), t_us
// (8), length (4) and payload. own: with the attitudes of the recording's own model where it has them, else today's.
// Freed by kr_free; null: nothing to compare (o says what there is).
uint8_t* kr_ask(const void* r, int64_t play_us, int own, kr_asked* o, kr_asked_frame* frames, int cap, uint32_t* n);
int kr_nearest_posture(double nose_up, double roll);  // the posture whose attitude by the model is nearest
int kr_watch(const void* r, int64_t lo, int64_t hi, kr_watched* o, int cap);

typedef void (*kr_put_fn)(uint32_t boot, const uint8_t* data, uint32_t n, uint8_t* sha256);
typedef int32_t (*kr_get_fn)(uint32_t boot, const uint8_t* sha256, uint8_t* data, uint32_t n);
// The bytes come back in a buffer of their own (kr_free); null: a picture is not in the store.
uint8_t* kr_without_pictures(const uint8_t* blocks, uint32_t n, kr_put_fn put, uint32_t* n_out);
uint8_t* kr_with_pictures(const uint8_t* kept, uint32_t n, kr_get_fn get, uint32_t* n_out);
void kr_free(uint8_t* p);
void kr_unpack(const uint8_t* packed, uint32_t n, uint16_t* px);  // camera/camera.h unpack

// t0_us: the mind's start on its clock, which the card's times count from.
void* kr_card_of(const void* r, int64_t t0_us);
void kr_card_close(void* c);
void kr_card_say(const void* c, kr_card* o);
// A list of the card's by its struct's name ("kr_fall"); "kr_stop", "kr_near" and "kr_surprise" are kr_off's.
const void* kr_card_list(const void* c, const char* name, int* n);
}

#endif
