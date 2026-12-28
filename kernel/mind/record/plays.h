// plays: each run and each trick play a recording holds, put together from its records (record/reader.h).
#ifndef KILO_MIND_RECORD_PLAYS_H
#define KILO_MIND_RECORD_PLAYS_H
#include <stdint.h>
#include <functional>
#include <string>
#include <vector>
#include "engine/sway.h"
#include "record/reader.h"
#include "state/reading.h"

namespace kilo {
namespace recording {

constexpr int64_t kNoTime = INT64_MIN;

struct Run {
  uint32_t id;
  uint8_t kind;               // enum run_kind
  int64_t begin_us = kNoTime;  // not in the data
  int64_t end_us = kNoTime;    // still running, or not in the data
};
std::vector<Run> runs(const Recording& r, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX);

// What the mind concluded of a play (VERDICT; PLAY_VERDICT before host.walk_format 10), its worst reading's own
// numbers beside it: the TELEMETRY and the EXPECTED it names. Angles a16, TELEMETRY's; pairs: the roll, the pitch.
struct Verdict {
  bool off_balance = false, refused = false;
  uint8_t refused_by = KILO_MOVE_CHECK_NONE;  // (NONE with refused: a recording that does not say)
  int16_t reached = -1;                       // the furthest frame begun before a stop
  bool has_worst = false;                     // readings were compared: the worst_* hold
  bool found = false;                         // the reading it names is in the recording: measured and model hold
  int16_t worst = 0;                          // the largest residual (PLAY_VERDICT: without its sign)
  uint8_t worst_axis = 0, worst_frame = 0;
  uint32_t worst_at_ms = 0;
  int16_t measured[2] = {}, model[2] = {};
  bool loaded = false;                        // the model gives its servo load
  uint8_t adapted = 0;                        // holds the watch asked for
  int8_t load_joint = -1;
  int16_t load_frame = -1;
  uint16_t load = 0, over = 0;                // 0.01 kg cm; 0.01 s
  int16_t margin = 0;                         // 0.1 mm; INT16_MIN: not said
  uint8_t limit = KILO_LIMIT_SAYS_NONE;       // what the recorded plays said of it, and of which servos
  uint8_t limit_group = 0;
  uint16_t limit_held = 0, limit_gave = 0;    // the plays that rested on
  uint16_t limit_level = 0, limit_asks = 0;   // 0.01 kg cm; 0.01 s
};

struct Play {
  std::string trick;
  uint32_t run = 0;             // the run's id; 0: a play without a run (the alive layer's small moves)
  bool made = false;            // from sentences (a recording before the typed records)
  int64_t begin_us = kNoTime;   // asked (the run's start; a play without a run: its start)
  int64_t play_us = kNoTime;    // its start on the body: the keyframes' times count from here
  int32_t base_tick = -1;       // the body tick (low 16 bits) its keys count from
  int64_t end_us = kNoTime;     // not in the data
  std::string reason = "?";     // enum play_end's name; an older mind's own word
  std::string why;
  int32_t speed = -1;           // 1/64
  bool mirror = false;
  int32_t design = -1;          // [designs]; what plays() gives always has one
  uint8_t by = KILO_PLAY_BY_OTHER;
  std::string mode;             // the board's at its start; empty: not said
  int32_t battery_mv = -1, end_battery_mv = -1;
  int32_t elapsed_ms = -1, expected_ticks = -1;
  int64_t stop_us = kNoTime;        // stopped: from here the keys are the way down, not the frames
  int64_t watch_stop_us = kNoTime;  // stopped by the watch, here
  bool off_balance() const { return watch_stop_us != kNoTime; }  // the one count of them: stopped by the watch on Kilo
  int32_t stop_cause = -1;          // enum stop_cause
  std::string stop_why;
  int32_t landing = 0;              // it went on into the planned way down
  int32_t land_from = -1, land_to = -1;  // the frame playing then, the frame the landing went on from
  bool get_up = false;       // the get-up's move
  bool has_verdict = false;  // (reached and load_frame may hold without it: an older play's own lines say them)
  Verdict verdict;
};

// The trick's frames (PLAY_FRAME) in the order it plays them, its loop played out (PLAY_START; one that repeats until it is
// stopped: once), each as long as it takes at the play's speed. Of the records from lo to hi. None: not said.
struct PlayedFrame {
  int frame;         // the trick's
  std::string name;  // "frame 3" where it has none
  int32_t dur, hold;  // ticks: the way to it, the stay
};
std::vector<PlayedFrame> played_frames(const Recording& r, const Play& play, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX);

// What the watch made of one reading, whichever records say it: EXPECTED and, by its tick, RESIDUAL and JUDGED.
// A recording from before them (host.walk_format 10) has a play's readings in WATCH: their residual is made here, by the
// watch's own stage (watch/stages.h residual), and so is `grown` before PATH (12). A walk's are gone over whole, from its
// PLAN and POSE, by the walk's own stage and the watch's (engine/sway.h).
struct Watched {
  int64_t t_us;
  uint8_t move;              // enum watch_move
  uint16_t tick;             // the TELEMETRY's
  uint32_t at_ms;            // the watch's clock (the play's, less holds; a walk's since it began)
  uint8_t frame;
  int16_t expected[2], off[2], ahead[2], room[2];  // a16; off: the reading less expected
  float rate[2];                                   // a16/s: how fast that changes
  int16_t grown[2];                                // a16: how much farther off he got while the board's correction acts
  uint8_t support;                                 // what he stood on (TELEMETRY support)
  bool predicted[2], takes[2];                     // the model predicts it; the board takes the error back
  bool watched, past, own_band, losing;            // a rule judged it; past the room; judged by a get-up's band; flags LOSING
  uint8_t over;                                    // readings past the room in a row
  int16_t action;                                  // enum watch_action; -1: a recording that does not say (WATCH, PLAN)
  uint8_t rule, axis;                              // enum watch_rule, and the axis it is about
};
// lost: how many RESIDUAL and JUDGED records name a reading that is not in the recording, or EXPECTED ones have no RESIDUAL.
std::vector<Watched> watched(const Recording& r, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX, int* lost = nullptr);

// Every walk gone over by the walk's own stage on these numbers: each reading of it, with the run's id and the sway of its tick
// from what was planned and sent (learn/walk.h).
void each_sway(const Recording& r, const ModelNumbers& n, const std::function<void(uint32_t, const state::Reading&, const engine::Sway&)>& each);

// A stretch of the recording, from ACTIVITY's records: light sleep (its flag ASLEEP); maintenance (its holder), when
// nothing may move him, no picture is recorded and the battery reads the charger as much as the pack.
struct Span {
  int64_t from_us, to_us;  // to_us kNoTime: not over in it
  bool has(int64_t t) const { return t >= from_us && (to_us == kNoTime || t < to_us); }
};
// The pack as the mind held it, each time that changed: PACK_STATE, or BATTERY before it (host.walk_format 24).
struct PackState {
  int64_t t_us;
  kilo_rec_pack_state_t v;
};
std::vector<PackState> pack_states(const Recording& r);
std::vector<Span> sleeps(const Recording& r, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX);
std::vector<Span> maintenance(const Recording& r, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX);
std::vector<Span> maintenance_not_limp(const Recording& r);  // ... with the servos still on (no flag LIMP)

// A run's records with what came just before and after (host.walk_preroll_ms, walk_postroll_ms), to_us among them; the
// recording's own ends where the run's are not in it.
Span span_of(const Recording& r, const Run& run);

// Every play that begins in lo..hi, by its begin.
std::vector<Play> plays(const Recording& r, int64_t lo = INT64_MIN, int64_t hi = INT64_MAX);

// How far he turned in a walk, by the gyro (+: the nose to the left), less the gyro's resting offset as the walk's
// WALK_HEADING says it.
struct Turn {
  double deg = 0;
  bool offset_known = false;  // false: nothing is taken off
};
Turn turn_of(const Recording& r, const Run& walk);

// A posture asked of the board outside every play and walk, or ending one, that moved him: the board's own move,
// which the model does not predict. ([loops.card] body_*)
struct BodyMove {
  int64_t t_us, until_us;  // looked at until then: the next play or walk, or body_ms
  uint8_t posture;         // enum posture
  uint16_t transition_ticks;
  int16_t from[2], to[2];  // a16, TELEMETRY's: the roll, the pitch, at the first and the last reading
};
std::vector<BodyMove> body_moves(const Recording& r);

}  // namespace recording
}  // namespace kilo

#endif
