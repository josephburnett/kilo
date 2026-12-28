// stages: the watch on what he does, a loop in three stages (protocol/streams.toml [stages]; watch/watch.h runs
// them on every TELEMETRY while anything moves him):
//
//   expect    predict   where the model has him now: the keys' path (Path), as the servos answer it
//                       ([model] servo_lag_ms dead, then a first-order servo_tau_ms); a walk's (engine/sway.h) has
//                       that answer in it already. One axis the model says
//                       nothing of is marked not predicted; its reference is then where he was at the start.
//   residual  observe   the reading less that, per axis; how fast that changes (the gyro's rate now less the
//                       model's: two attitudes say only how fast he turned between them); and how much farther off
//                       he got while the board's correction acts, by a line through the readings of that time (one
//                       reading's noise, or a pause in the fall, moves a line little).
//   judge     act       whether to go on, hold the move, or stop it.
//
// Attitudes are TELEMETRY's, in 1/16 degree: roll right side up + (falling to his right is negative), pitch
// nose down +. Every number comes from the body handed in (state/kilo.h Body, its numbers' [loops.watch]) or with
// the path, so the same code runs over a recording with others. A stage keeps nothing: what it needs of the
// readings before is its own last output, handed back to it.
//
// The rules that stop a move (judge), on an axis the model predicts:
//   ROOM         the reading, carried on at the residual's rate for as long as nothing can act on it, is past the
//                attitudes the move passes through by more than the room that way (Segment::room: how far he tips
//                before his weight is over the edge of what he stands on), over_readings in a row. What acts
//                first: the board where its balance corrects that axis on that support, the error is within its
//                reach and slow enough to follow (board_acts_us); else a stop (stop_acts_us).
//   LOSING       on fewer than four feet his roll is past what the move passes through by more than the band,
//                over_readings in a row, and got losing_grown_deg farther off in the time a correction takes. The
//                room there is the rigid model's; the legs that give under him leave less. Where the board corrects
//                it (the hind feet) the reading is carried on until its correction acts. Where nothing does (three
//                feet) the reading alone counts: he goes over slowly at first, and the paw that moves in the air
//                swings the rate more than that. Not the pitch: short of a rise he is not falling (NOT_UP).
//   NOT_UP       the way he has gone was to lift his front feet, the servos have had their time, and his nose is nearer
//                where it was before that way than where it leads, off it by more than not_up_deg, over_readings
//                in a row. The frames after it, and the support the board balances through, have him up.
//   GET_UP_BAND  a get-up (he lies; no feet, no room): a residual past its own band.
// A move already on its way down (a landing, the way back) is compared and never stopped: there is nothing better
// to do. The same holds for LOSING in a frame whose landing is itself (Segment::down).
//
// Only a move that is played (enum watch_move PLAY) is stopped by them. A walk is judged by the same rules, a foot at a
// time as it carries him, and what they would have done is recorded; what acts on a walk is said in watch.h.
//
// HOLD: the residual past a share of the band for some readings in a row holds the keys until it settles.
#ifndef KILO_MIND_WATCH_STAGES_H
#define KILO_MIND_WATCH_STAGES_H
#include <stdint.h>
#include "planner/fmath.h"
#include "planner/model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {
struct Body;
struct Reading;
}
namespace watch {

using planner::BodyModel;
using planner::real;

constexpr uint8_t kMaxSegments = 128;  // a move's frame plays (a loop's repeats unrolled)
constexpr int kRoll = 0, kPitch = 1;  // the axes, everywhere an [2] is one

// The way to one key and the stay there.
struct Segment {
  uint32_t from_us = 0, to_us = 0, end_us = 0;  // the watch's clock: the way begins, arrives, the stay ends
  uint8_t frame = 0;
  bool eased = false;     // a cosine, else a straight line
  bool down = false;      // stopping here would play the same way down: LOSING does not
  uint8_t support = 0;    // what he stands on, there (POSE support bits)
  int16_t at[2] = {};     // the attitude at its end
  uint8_t knot_u[2] = {};  // per axis: the path bends this far along (/ 255; 0: it does not) ...
  int16_t knot[2] = {};   // ... at this attitude
  int16_t room[2][2] = {};  // per axis: growing, falling
  int16_t wide = 0;       // what the band is widened by here
};

// What the model says a move will do: the POSE keys' attitudes, their times and what goes with them.
struct Path {
  uint8_t move = KILO_WATCH_MOVE_NONE;  // enum watch_move
  uint8_t n = 0;
  bool predicted[2] = {};    // the model predicts this axis
  bool rooms = false;        // the segments' rooms hold (else no ROOM, no LOSING)
  bool may_hold = false;
  bool cut = false;          // the move goes on past the segments: nothing is expected there
  bool answered = false;     // the attitudes are as the servos have answered already (a walk's, engine/sway.h)
  int16_t own_band = 0;      // a get-up's band (0: none)
  uint32_t watch_from_us = 0, watch_until_us = 0;  // judged between these (until 0: to the end)
  Segment seg[kMaxSegments];
};

// When a reading is of: as it is recorded (EXPECTED), so the stages run again on the same.
struct At {
  uint16_t tick = 0;       // its TELEMETRY's
  uint32_t ms = 0;         // the watch's clock: since the play began, less the holds
  uint16_t held_ms = 0;    // the holds
  bool keys_left = false;  // there is something to hold back
  uint32_t us() const { return ms * 1000u; }
  uint32_t play_us() const { return (ms + held_ms) * 1000u; }  // since the play began: a hold stops the model, not him
};

struct Expected {
  bool any = false;         // false: nothing to compare with
  bool predicted[2] = {};
  uint8_t seg = 0;
  int16_t at[2] = {};       // where the model has him now
  // carried from reading to reading: where he was at the path's start, the servos' answer so far
  int16_t start[2] = {};
  real follow[2] = {};
  uint32_t follow_us = 0;
  uint32_t play_us = 0;     // the reading's (At)
  real rate[2] = {};        // how fast it moves there (a16/s), since the reading before
};

struct Residual {
  static constexpr int kPast = 16;  // readings kept: more than come while the board's correction acts
  bool any = false;
  uint32_t us = 0;         // the reading's (At)
  int16_t off[2] = {};     // the reading less the model
  real rate[2] = {};       // a16/s
  int16_t grown[2] = {};   // farther off by this much in board_acts_us, by the line through its readings (0: too few)
  // carried from reading to reading: the last ones, the newest first
  uint8_t n = 0;
  uint32_t past_us[kPast] = {};  // (the play's clock)
  int16_t past[kPast][2] = {};
};

struct Judged {
  uint8_t action = KILO_WATCH_ACTION_NONE;  // enum watch_action
  uint8_t rule = KILO_WATCH_RULE_NONE;      // enum watch_rule: which stopped it, or would have
  uint8_t axis = kRoll;
  uint8_t flags = 0;                        // flags judged_flags
  uint8_t over = 0;                         // readings past the room (a get-up: its band) in a row
  uint8_t losing = 0;                       // readings LOSING in a row
  uint8_t not_up = 0;                       // readings NOT_UP in a row
  int16_t ahead[2] = {}, room[2] = {};
  uint32_t lead_us[2] = {};
  // the hold
  bool holding = false;
  uint8_t hold_n = 0, holds = 0;  // readings counted toward its start or end; holds so far
  uint32_t hold_from_us = 0;      // (the play's clock)
};

void expect(const state::Body& body, const Path& path, const At& at, const state::Reading& reading,
            const Expected& before, Expected* out);
void residual(const state::Body& body, const At& at, const state::Reading& reading, const Expected& expected,
              const Residual& before, Residual* out);
void judge(const state::Body& body, const Path& path, const At& at, const state::Reading& reading,
           const Expected& expected, const Residual& residual, const Judged& before, Judged* out);

// What LOSING holds his roll against (a16): both past, it is losing. share(): how much of what it allows.
struct Losing {
  bool may = false;           // it looks here: fewer than four feet, the roll predicted, a path with rooms
  real lost = 0, band = 0;    // how far past what the way passes through, on the side he is off (0: not past it)
  real grown = 0, least = 0;  // how much farther off he got in the time a correction takes
  bool past() const { return may && (lost < 0 ? -lost : lost) > band && grown > least; }
  real share() const { return may ? planner::m_max(planner::m_min((lost < 0 ? -lost : lost) / band, grown / least), (real)0) : 0; }
};
Losing losing(const state::Body& body, const Path& path, const state::Reading& reading, const Expected& expected,
              const Residual& residual);

// What NOT_UP holds his nose against (a16) once the way that lifts his front feet (segment e.seg) has had its time.
struct NotUp {
  bool may = false;                      // it looks here
  int32_t off = 0;                       // his nose less where the way leads
  int32_t from = 0;                      // ... and less where it began
  real band = 0;
  bool past() const { return may && (off < 0 ? -off : off) > (from < 0 ? -from : from) && (real)(off < 0 ? -off : off) > band; }
};
NotUp not_up(const state::Body& body, const Path& path, uint32_t us, int16_t pitch, const Expected& expected);

// The path's attitude on an axis at t_us as commanded, no servo between; false: past where it is cut.
bool path_at(const Path& p, const int16_t start[2], uint32_t t_us, int axis, real* a16, uint8_t* seg);

// How fast a TELEMETRY's roll and pitch change (a16/s) by the gyro's rates in it, which are about the body's own
// axes: nose up, a turn about them rolls him too. steepest_deg: [loops.watch].
void attitude_rates(const kilo_telemetry_t& t, real steepest_deg, real out[2]);

// The body's times, from its model: the servos' dead time; that and their time constant; the board's low-pass
// and the servos; the next reading, a tick and the servos.
inline uint32_t servo_dead_us(const BodyModel& m) { return (uint32_t)m.servo_lag_ms * 1000u; }
inline uint32_t servo_us(const BodyModel& m) { return (uint32_t)(m.servo_lag_ms + m.servo_tau_ms) * 1000u; }
uint32_t board_acts_us(const BodyModel& m);
inline uint32_t stop_acts_us(const BodyModel& m) {
  return 1000000u / KILO_TELEMETRY_DEFAULT_HZ + KILO_TICK_MS * 1000u + servo_us(m);
}
// The axes the board's balance corrects on this support (POSE support bits): bit 0 the roll, bit 1 the pitch.
uint8_t balance_axes(uint8_t support);
// An angle difference (a16) the shorter way round: -180 (exclusive) .. 180 degrees.
inline int32_t wrap_a16(int32_t d) {
  while (d > 180 * 16) d -= 360 * 16;
  while (d <= -180 * 16) d += 360 * 16;
  return d;
}

}  // namespace watch
}  // namespace kilo

#endif
