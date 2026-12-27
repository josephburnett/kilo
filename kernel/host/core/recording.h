// recording: Kilo's recordings through the library: opened, their records, streams and plays (kernel/mind/record/
// reader.h, plays.h), the repository's picture filter (record/pictures.h), and the run card (run_card.cpp), as
// calls and structs the laptop's Python lays out from their own descriptions (core.h).
//
// Times are the mind's clock in microseconds; kNoTime (INT64_MIN) is "not in the data".
#ifndef KILO_HOST_CORE_RECORDING_H
#define KILO_HOST_CORE_RECORDING_H
#include <stdint.h>
#include "core.h"
#include "record/plays.h"
#include "record/reader.h"

#define KR_SAYS(F, A)                                                                                              \
  F(int64_t, first_us) F(int64_t, last_us) F(int32_t, n_items) F(int32_t, n_blocks) F(uint32_t, bad_records)       \
  F(uint32_t, garbage) F(uint32_t, bytes) F(uint32_t, blocks_at) F(uint32_t, blocks_bytes) F(int32_t, meta_bytes)  \
  F(int32_t, typed) F(int32_t, bare) F(int32_t, restart_asked)
KC_STRUCT(kr_says_t, KR_SAYS);

// A stretch of the recording's bytes (a MARK's word, key or value: of the text it was given).
#define KR_SPAN(F, A) F(uint32_t, at) F(uint32_t, len)
KC_STRUCT(kr_span, KR_SPAN);

#define KR_RUN(F, A) F(uint32_t, id) F(uint32_t, kind) F(int64_t, begin_us) F(int64_t, end_us)
KC_STRUCT(kr_run, KR_RUN);

// A play (record/plays.h Play): -1 (margin_mm: -3276.8) where a number is not said, and its verdict in degrees, kg cm, s and mm.
#define KR_PLAY(F, A)                                                                                                    \
  A(char, trick, 48) F(uint32_t, run) F(int32_t, made) F(int64_t, begin_us) F(int64_t, play_us) F(int64_t, end_us)       \
  F(int64_t, stop_us) F(int64_t, watch_stop_us) F(int32_t, base_tick) A(char, reason, 32) A(char, why, 256)              \
  F(int32_t, speed) F(int32_t, mirror) F(int32_t, design) F(int32_t, by) A(char, mode, 16) F(int32_t, battery_mv)        \
  F(int32_t, end_battery_mv) F(int32_t, elapsed_ms) F(int32_t, expected_ticks) F(int32_t, stop_cause)                    \
  A(char, stop_why, 256) F(int32_t, landing) F(int32_t, land_from) F(int32_t, land_to) F(int32_t, has_verdict)           \
  F(int32_t, off_balance) F(int32_t, refused) F(int32_t, reached) F(int32_t, has_worst) F(double, worst_deg)             \
  F(int32_t, worst_at_ms) F(int32_t, worst_frame) F(double, roll) F(double, model_roll) F(double, nose_up)               \
  F(double, model_nose_up) F(int32_t, predicted) F(double, load_kgcm) F(double, over_s) F(int32_t, overload)             \
  F(int32_t, adapted) F(int32_t, load_joint) F(int32_t, load_frame) F(double, margin_mm)
KC_STRUCT(kr_play, KR_PLAY);

// ---- the run card (run_card.cpp says how each is judged) ---------------------------------------------------
// count: the readings past the near share (a walk: the legs landed at once).
// Times on the card are the mind's uptime: `t0_us` taken off (as its log lines count).
#define KR_CARD(F, A)                                                                                                    \
  F(int64_t, t0_us) F(int64_t, first_us) F(int64_t, last_us) F(int32_t, boot) F(int32_t, records) F(int32_t, typed)      \
  F(uint32_t, mind_build) F(uint32_t, body_build) F(int32_t, body_proto) F(int32_t, body_starts) F(int32_t, flashed)     \
  F(int32_t, battery_first_mv) F(int32_t, battery_low_mv) F(int32_t, battery_last_mv) F(int64_t, battery_low_us)         \
  F(int32_t, telemetry) F(int32_t, events) F(int32_t, states) F(int32_t, plays) F(int32_t, plays_watched)                \
  F(int32_t, plays_verdict) F(int32_t, plays_bare) F(int32_t, walks) F(int32_t, presses) F(int32_t, requests)            \
  F(int32_t, watch_samples) F(double, near_share) F(double, near_deg) F(double, hold_kgcm)
KC_STRUCT(kr_card, KR_CARD);

// A fall: from the board's FELL (or the mind's own "down" without one) until he was up again.
#define KR_FALL(F, A)                                                                                                    \
  F(int64_t, t_us) F(int32_t, board) F(int32_t, mind) F(int32_t, more) F(int32_t, axis) A(char, move, 48)                \
  F(int64_t, move_us) F(int32_t, frame) F(int64_t, stop_us) A(char, lay, 16) F(int64_t, up_us) A(char, up_as, 16)        \
  A(char, up_by, 12) F(int32_t, tries) F(int32_t, over_left) F(int32_t, last)
KC_STRUCT(kr_fall, KR_FALL);

// A move held against the model at one moment: what the watch stopped, a near miss, a surprise. share: of the
// room the watch gives him there (a walk: of what makes it land a leg at once); 0: the room is not recorded.
#define KR_OFF(F, A)                                                                                                     \
  A(char, move, 48) F(int64_t, move_us) F(int64_t, t_us) F(int32_t, frame) F(int32_t, roll_axis) F(double, off_deg)      \
  F(double, ahead_deg) F(double, room_deg) F(double, share) F(double, measured_deg) F(double, model_deg)                 \
  F(int32_t, board_takes) F(int32_t, walk) F(int32_t, count) F(double, worst_deg) A(char, why, 160)
KC_STRUCT(kr_off, KR_OFF);

// A key, a wish, a request or a play that did not become what was asked.
#define KR_REFUSED(F, A)                                                                                                 \
  F(int64_t, t_us) A(char, key, 12) A(char, what, 48) A(char, how, 16) A(char, reason, 20) A(char, detail, 160)
KC_STRUCT(kr_refused, KR_REFUSED);

#define KR_LOAD(F, A)                                                                                                    \
  A(char, move, 48) F(int64_t, move_us) F(double, load_kgcm) F(double, over_s) F(int32_t, joint) F(int32_t, frame)
KC_STRUCT(kr_load, KR_LOAD);

// One count of the data's health: `count` of `of`; the first moments of it; `worst` where a size means anything.
#define KR_HEALTH(F, A)                                                                                                  \
  A(char, what, 40) F(int64_t, count) F(int64_t, of) A(char, of_what, 24) F(int32_t, n_at) A(int64_t, at_us, 4)          \
  F(double, worst) F(int64_t, worst_us) A(char, detail, 96)
KC_STRUCT(kr_health, KR_HEALTH);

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

int kr_struct_count();
const kc_struct* kr_struct_at(int i);
}

#endif
