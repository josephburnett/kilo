// watch: the one loop that compares what he does with what the model said he would, whoever moves him (a trick, a
// posture, a get-up, a stop's way down or back, a walk): its three stages (watch/stages.h) run on every TELEMETRY,
// each timed (stream/stage.h Runner). The mind has one; who has the body says what the model expects:
//
//   follow(path)   a move begins, or another path takes over from it (a landing): compared with from now on
//   read(...)      one TELEMETRY: true when it was compared; judged() then says what to do, and its mover does it
//   end()          nothing moves him by a path any more
//
// Each records what it was given and what the stages made of it as it happens (watch/records.h: PATH and its WAYs;
// EXPECTED, RESIDUAL, JUDGED a reading), straight into the flight recorder: nothing waits, nothing is lost here.
//
// A walk is followed too, by the sway the model has of it (engine/sway.h), and judged by the same rules; what they say
// is recorded and stops nothing. What acts on a walk: the lift that waits and the foot that lands early, on the same
// reading (engine/sway.h walk_lean, engine/solve.h), and the board's fall reflex.
#ifndef KILO_MIND_WATCH_WATCH_H
#define KILO_MIND_WATCH_WATCH_H
#include <stdint.h>
#include "platform.h"
#include "stream/stage.h"
#include "watch/stages.h"

namespace kilo {
namespace record {
class Recorder;
}
namespace watch {

// The farthest he got from what the model predicted, in a play's judged readings before a stop.
struct Worst {
  bool any = false;
  int16_t off = 0;    // a16, signed, on `axis`
  uint8_t axis = kRoll;
  uint8_t frame = 0;
  uint16_t tick = 0;  // the TELEMETRY it was
  uint32_t us = 0;    // the watch's clock
};

class Watch {
 public:
  // runner: the control loop's (Mind has it, and what records its times). rec: null, nothing is recorded.
  Watch(Clock& clock, stream::Runner& runner, record::Recorder* rec = nullptr) : runner_(runner), clock_(clock), rec_(rec) {}

  // The path to write; then follow(). (In place: a path is some KB.)
  Path& path() { return path_; }
  const Path& path() const { return path_; }
  // The path written is the one he is on now. fresh: a new move (the worst and the holds start again).
  void follow(bool fresh);
  void end() { path_.n = 0; }

  stream::Runner& stages() { return runner_; }  // the control loop's
  bool read(const At& at, const kilo_telemetry_t& t);
  // A reading that a newer one came with: compared and recorded (EXPECTED flag ASIDE), and neither judged nor kept for
  // the next one's: read() goes on as if it had not been.
  void aside(const At& at, const kilo_telemetry_t& t);
  // The readings' attitude is to be believed (state/reading.h settled): without it nothing is compared.
  void believe(bool attitude) { believed_ = attitude; }
  const Expected& expected() const { return expected_; }
  const Residual& off() const { return residual_; }
  const Judged& judged() const { return judged_; }
  const Worst& worst() const { return worst_; }
  uint8_t frame() const { return path_.n > 0 ? path_.seg[expected_.seg].frame : 0; }
  uint32_t readings() const { return n_; }  // compared since boot

 private:
  stream::Runner& runner_;
  Clock& clock_;
  record::Recorder* rec_;
  Path path_;
  Expected expected_;
  Residual residual_;
  Judged judged_;
  Worst worst_;
  uint32_t n_ = 0;
  bool believed_ = true;
};

// What stopped the move, for the log and the PLAY_STOP record's text.
const char* say(const Watch& w, char* buf, uint32_t cap);

}  // namespace watch
}  // namespace kilo

#endif
