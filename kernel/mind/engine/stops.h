// stops: where a stop would take him, from each frame of a move. A stop goes on into the planned way down
// (tricks/model.h Trick.land_to) or straight back to the end posture (tricks/player.cpp stop_stream), and either way is
// a move of its own: it can tip him, and it asks something of his servos. So each is followed by the one predictor as
// any move is (its five models), from the moment the model has him in at that frame, attitude and all.
//
// What it finds is recorded (STOP_WAYS) and refuses nothing. A way is followed from the ends of the frames: a stop comes
// anywhere along one, and what lies between two ends is not looked at. The player works it out while the move plays,
// in what the pass has left over, so nothing waits for it; the laptop at once.
//
//   begin()   the move as it plays (its prediction, mirrored with it), its frames' times and landings kept
//   next()    the next way to put to the predictor (engine/predict.h move_predict), null: all are done
//   took()    what the predictor said of it
#ifndef KILO_MIND_ENGINE_STOPS_H
#define KILO_MIND_ENGINE_STOPS_H
#include <stdint.h>
#include "engine/predict.h"
#include "limits/limits.h"

namespace kilo {
namespace engine {

struct StopFound {
  bool done = false;
  uint8_t ways = 0;          // how many different ones there are
  uint8_t tips = 0;          // that tip him, in any model ...
  uint8_t nominal = 0;       // ... with his weight where the model has it
  int16_t frame = -1;        // the first that tips him: a stop in this frame ...
  bool landing = false;      // ... into the planned way down, else straight back
  Tip tip;                   // ... how (its frame: of the way)
  real edge = 0;             // the least any keeps to the edge of what carries him, mm
  int16_t edge_frame = -1;   // ... a stop in this frame
  real load_kgcm = 0;        // the most a leg servo carries on one
  int16_t load_frame = -1;
  limits::Verdict limit;     // what the recorded plays say of the way that asks most
  int16_t limit_frame = -1;
};

class StopWays {
 public:
  void begin(const tricks::Trick& t, uint8_t speed_q6, const Prediction& p, const limits::Evidence& e, const BodyModel& m);
  void drop() { n_ = 0; f_ = 0; found_ = StopFound(); }
  const Foresee* next();
  void took(const Prediction& p);
  const StopFound& found() const { return found_; }

 private:
  bool seen(int f) const;  // an earlier frame's stop is the same way
  uint8_t n_ = 0, end_ = 0, stop_ticks_ = 0;
  int f_ = 0;
  const Prediction* p_ = nullptr;
  uint8_t dur_[tricks::kMaxFrames] = {}, hold_[tricks::kMaxFrames] = {}, land_[tricks::kMaxFrames] = {};
  limits::Evidence evidence_ = {};
  real step_s_ = 0;
  tricks::Keyframe frames_[tricks::kMaxFrames] = {};
  tricks::Trick way_ = {};
  Foresee ask_;
  StopFound found_;
};

}  // namespace engine
}  // namespace kilo

#endif
