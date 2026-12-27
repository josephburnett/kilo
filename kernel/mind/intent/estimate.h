// estimate: which resting state Kilo is in, from every TELEMETRY (pitch, roll, the three rates, the body's
// mode), what the mind last asked for (Cmd) and the body model's predictions (table.h Table). It only
// reads: nothing here moves Kilo. In this order:
//
// 1. MOVING while the body's mode is a moving one (STREAM, BOOT) or it has not been at rest
//    (perception/stillness.h Rest) for kStillUs. FALLEN is not a moving mode: while the fall reflex has him he is judged by his
//    rates and his attitude like any other time, so a Kilo lying still on his side reads ON_x_SIDE.
// 2. A fallen state from the attitude alone, by where gravity points in his frame: ON_END (|pitch| folded
//    about 90 deg at least kEndA16), ON_BACK (|roll| over kBackA16), ON_LEFT_SIDE or ON_RIGHT_SIDE (|roll|
//    from kSideA16; roll + is the right side up: he lies on his left). The body's fall reflex trips later
//    (spec [fall] deg): these classes name where he has come to rest, not when to react.
// 3. Otherwise upright, and the model says which: a state FITS when the reading's pitch and roll are both
//    within the tolerance of the state's. The posture last asked for is a prior, never the answer:
//      - it fits: that state;
//      - it does not, others do: the nearest of those (he is not where he was told to be: half the
//        confidence);
//      - nothing was asked and several fit (standing and resting read alike: both are level): the state he
//        was in before if it is one of them, else UNKNOWN;
//      - nothing fits: UNKNOWN (leaning on something, held at an angle).
//    With nothing asked and the body LIMP (the servos off, as at power-on) the prior is LIMP: he cannot be
//    standing.
// 4. A new answer must hold kConfirmUs before it replaces the state.
//
// All integer arithmetic on TELEMETRY's a16 (1/16 deg; pitch nose down +, reflected past 90 deg when he is
// upside down: body/src/core/attitude.h).
#ifndef KILO_MIND_INTENT_ESTIMATE_H
#define KILO_MIND_INTENT_ESTIMATE_H
#include <stdint.h>
#include "intent/table.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace intent {

// The belief's numbers (spec [loops.posture], which says what each is; the rows' tolerance is in table.cpp).
constexpr uint64_t kStillUs = KILO_LOOP_POSTURE_STILL_MS * 1000u;
constexpr uint64_t kConfirmUs = KILO_LOOP_POSTURE_CONFIRM_MS * 1000u;
constexpr int16_t kEndA16 = KILO_LOOP_POSTURE_END_DEG * 16;
constexpr int16_t kSideA16 = KILO_LOOP_POSTURE_SIDE_DEG * 16;
constexpr int16_t kBackA16 = KILO_LOOP_POSTURE_BACK_DEG * 16;
constexpr uint8_t kFallenPct = KILO_LOOP_POSTURE_FALLEN_PCT;
constexpr int32_t kAskedPct = KILO_LOOP_POSTURE_ASKED_PCT, kAskedLossPct = KILO_LOOP_POSTURE_ASKED_LOSS_PCT;
constexpr int32_t kOtherPct = KILO_LOOP_POSTURE_OTHER_PCT, kOtherLossPct = KILO_LOOP_POSTURE_OTHER_LOSS_PCT;
constexpr int32_t kAlonePct = KILO_LOOP_POSTURE_ALONE_PCT, kAloneLossPct = KILO_LOOP_POSTURE_ALONE_LOSS_PCT;
constexpr uint8_t kBeforePct = KILO_LOOP_POSTURE_BEFORE_PCT;

// One TELEMETRY as the estimate reads it.
struct Sample {
  uint64_t t_us;  // the mind's clock
  int16_t pitch, roll;
  uint64_t still_us;  // at rest this long (Kilo::now.still, Still::Rest; 0: he moves)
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

// |pitch| folded about 90 deg (the body reflects it past 90 when he is upside down).
int16_t fold_pitch(int16_t pitch);
// The fallen state the attitude alone names; false: upright.
bool attitude_class(int16_t pitch, int16_t roll, State* out);
// The state a still body's attitude says, with the prior cmd and the resting state before (prev).
Answer classify(int16_t pitch, int16_t roll, Cmd cmd, State prev, const Table& table);

class Estimator {
 public:
  explicit Estimator(const Table& table) : table_(table) {}
  // Every TELEMETRY. True when the state changed.
  bool feed(const Sample& s);
  const Estimate& estimate() const { return est_; }
  const Residual& residual() const { return residual_; }
  State state() const { return est_.state; }
  // The last upright or fallen state held (MOVING and UNKNOWN do not replace it).
  State resting() const { return resting_; }
  // The body settled (still for kStillUs) at the last sample.
  bool settled() const { return settled_; }
  uint32_t changes() const { return changes_; }

  // What the model has him read in each upright state.
  const Table& table() const { return table_; }

 private:
  void residual(const Sample& s, const Answer& ans);

  Table table_;
  Estimate est_;
  Residual residual_;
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
