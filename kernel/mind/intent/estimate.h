// estimate: which posture Kilo is in, from every TELEMETRY, what the mind last asked for and the attitude
// the body model has him read in each posture (table.h Table). Its numbers: spec [loops.posture].
//
// 1. MOVING while the board moves him by itself (state/reading.h board_moves_unfallen) or he has not been at rest for
//    still_ms (perception/stillness.h Rest), or it is not known, the board's attitude not settled yet. Under the fall reflex (FALLEN) he is judged like any other time.
// 2. A fallen state from the attitude alone: ON_END (|pitch| folded about 90 deg at least end_deg), ON_BACK
//    (|roll| over back_deg), ON_LEFT_SIDE or ON_RIGHT_SIDE (|roll| from side_deg; roll + is the right side up:
//    he lies on his left).
// 3. Otherwise upright: the postures whose attitude in the model is within the tolerance (the model's error and
//    `spreads` of a posture's spread) of the measured one FIT. The posture last asked for is a prior, never the
//    answer: it wins if it fits; if it does not but others do, the nearest of those; with nothing asked and
//    several fitting, the state he was in before; nothing fits: UNKNOWN. Nothing asked and the body LIMP: the
//    prior is LIMP (he cannot be standing).
// 4. A new answer must hold confirm_ms before it replaces the state.
//
// All integer arithmetic on TELEMETRY's a16 (1/16 deg). It only reads: nothing here moves Kilo.
#ifndef KILO_MIND_INTENT_ESTIMATE_H
#define KILO_MIND_INTENT_ESTIMATE_H
#include <stdint.h>
#include "intent/table.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace intent {

// One TELEMETRY as the estimate reads it.
struct Sample {
  uint64_t t_us;  // the mind's clock
  int16_t pitch, roll;
  uint64_t still_us;  // at rest this long (perception/stillness.h Rest; 0: he moves)
  uint8_t mode;
  Cmd cmd;
};

// classify()'s answer for a still body.
struct Answer {
  State state;
  uint8_t confidence;  // 0..100
  int16_t err_pitch;   // a16: measured minus the model's for the state (0 where the model has none)
  int16_t err_roll;
};

struct Estimate {
  State state = State::Unknown;
  uint8_t confidence = 0;
  uint64_t since_us = 0;
  int16_t err_pitch = 0, err_roll = 0;
};

// The attitude's error against the model, for the last reading: what the board's gyro says
// less what the belief predicts, kept so that it can be recorded and learned from. against: the state whose
// attitude is meant: the one the reading was judged to be, or, when none fits, the one asked. UNKNOWN: no
// prediction (he moves, is on his back or his end, or nothing fits and nothing was asked).
struct Residual {
  State against = State::Unknown;
  uint64_t at_us = 0;       // the reading's time
  bool has_pitch = false;   // on a side the model says the roll alone
  int16_t err_pitch = 0, err_roll = 0;  // a16, measured less the model's
};

class Estimator {
 public:
  // m: what he is, by whose attitudes it judges. n: the model's numbers ([loops.posture]).
  Estimator(const planner::BodyModel& m, const ModelNumbers& n) : n_(n.loops.posture), table_(m, n_) {}
  // The state a still body's attitude says, with the prior cmd and the resting state before (prev).
  Answer classify(int16_t pitch, int16_t roll, Cmd cmd, State prev) const;
  // The fallen state the attitude alone names; false: upright.
  bool attitude_class(int16_t pitch, int16_t roll, State* out) const;
  // Every TELEMETRY. True when the state changed.
  bool feed(const Sample& s);
  const Estimate& estimate() const { return est_; }
  const Residual& residual() const { return residual_; }
  State state() const { return est_.state; }
  // The last upright or fallen state held (MOVING and UNKNOWN do not replace it).
  State resting() const { return resting_; }
  // The body settled (still for still_ms) at the last sample.
  bool settled() const { return settled_; }
  uint32_t changes() const { return changes_; }
  bool started() const { return started_; }  // it has been fed

  // The last reading is as he holds the state by himself: no further off the model's attitude for it than one posture's
  // reading varies (table.h varies_deg). Further, and something pushes or holds him, though he may still be in it.
  bool as_held(State s) const;

  // What the model has him read in each upright state.
  const Table& table() const { return table_; }

 private:
  void residual(const Sample& s, const Answer& ans);

  ModelNumbers::Loops::Posture n_;
  Table table_;
  Estimate est_;
  Residual residual_;
  int16_t pitch_ = 0, roll_ = 0;  // the last reading's
  State resting_ = State::Unknown;
  bool settled_ = false;
  State cand_ = State::Unknown;
  uint64_t cand_since_ = 0;
  bool started_ = false;
  uint32_t changes_ = 0;
};

}  // namespace intent
}  // namespace kilo

#endif
