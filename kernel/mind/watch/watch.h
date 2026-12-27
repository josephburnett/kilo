// watch: the one loop that compares what he does with what the model said he would, whoever moves him (a trick, a
// posture, a get-up, a stop's way down or back, a walk): its three stages (watch/stages.h) run on every TELEMETRY,
// each timed (stream/stage.h Runner). The mind has one; who has the body says what the model expects:
//
//   follow(path)   a move begins, or another path takes over from it (a landing): compared with from now on
//   read(...)      one TELEMETRY: true when it was compared; judged() then says what to do, and its mover does it
//   end()          nothing moves him by a path any more
//
// record() hands the readings' streams (EXPECTED, RESIDUAL, JUDGED) and the stages' TIMING to the recorder.
//
// The walks are followed too, and never stopped here: the plan has the attitude of the feet's plane but not the
// rock of the two-foot phases, so the roll is not predicted and there is no room; the residual is what a
// prediction can be fitted to. What acts on a walk: the lift gate and the early landing (engine/solve.h) and the
// board's fall reflex.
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
  Watch(Clock& clock, const state::Body& body) : runner_(clock, body, notes_), clock_(clock) {}

  // The path to write; then follow(). (In place: a path is some KB.)
  Path& path() { return path_; }
  const Path& path() const { return path_; }
  // The path written is the one he is on now. fresh: a new move (the worst and the holds start again).
  void follow(bool fresh);
  void end() { path_.n = 0; }

  bool read(const At& at, int16_t roll, int16_t pitch);
  const Expected& expected() const { return expected_; }
  const Residual& off() const { return residual_; }
  const Judged& judged() const { return judged_; }
  const Worst& worst() const { return worst_; }
  uint8_t frame() const { return path_.n > 0 ? path_.seg[expected_.seg].frame : 0; }
  uint32_t readings() const { return n_; }  // compared since boot

  // The streams since the last call.
  void record(record::Recorder& rec);

 private:
  stream::Notes notes_;
  stream::Runner runner_;
  Clock& clock_;
  Path path_;
  Expected expected_;
  Residual residual_;
  Judged judged_;
  Worst worst_;
  uint32_t n_ = 0, lost_said_ = 0;
  // the readings not recorded yet, as their records (a walk's wake may take several)
  struct Row {
    kilo_rec_expected_t e;
    kilo_rec_residual_t r;
    kilo_rec_judged_t j;
    bool judged;
  };
  static constexpr uint32_t kRows = 16;
  Row rows_[kRows];
  uint32_t n_rows_ = 0;
  void row(const At& at);
};

// What stopped the move, for the log and the PLAY_STOP record's text.
const char* say(const Watch& w, char* buf, uint32_t cap);

}  // namespace watch
}  // namespace kilo

#endif
