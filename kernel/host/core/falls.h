// falls: what he was over a recording, and whose a fall is. One definition for every count of falls: the plays'
// (kr_play fell_us, which the evidence of what he can do rests on, kilo.logs.limits) and the run card's.
//
// He fell when the board says so (FELL: his attitude past its limits), and when he came down hard without going over (the stage
// landing, kernel/mind/cross/landing.h): onto his face he ends nearly level, and the board says nothing. A recording from
// before HARD_LANDING has it of the same stage, run over its accelerometer; one whose accelerometer is not there every
// tick (told()) cannot say.
//
// A fall is a move's (a play's or a walk's) when it comes from its start on, until he has been upright for
// [loops.card] settled_ms after its end, or his next move begins: how soon after the end it comes is not the
// question, for a stopped move may leave him leaning for seconds before he goes. (A posture the board is asked for after it
// does not end it: it comes with the stop.)
#ifndef KILO_HOST_CORE_FALLS_H
#define KILO_HOST_CORE_FALLS_H
#include <vector>
#include "intent/table.h"
#include "record/plays.h"

namespace kilo {
namespace recording {

// What he was from t_us on, until the next.
struct Moment {
  int64_t t_us;
  intent::State state;
  bool down;
  bool upright() const { return !down && intent::upright(state); }
};

// He came down hard: when the knock began, and the stage's record of it.
struct Hard {
  int64_t t_us;
  kilo_rec_hard_landing_t v;
};

class Falls {
 public:
  explicit Falls(const Recording& r);
  // By the mind's own account (POSTURE, else STATE); else by the state estimate, run over the recording.
  const std::vector<Moment>& moments() const { return moments_; }
  // Until when a fall is that of the move that began and ended then (kNoTime: it has no end in the recording).
  int64_t until(int64_t begin_us, int64_t end_us) const;
  // When he fell in it: the board's first FELL, or the first hard landing; kNoTime: he did not.
  int64_t in(int64_t begin_us, int64_t end_us) const;
  const std::vector<Hard>& hard() const { return hard_; }
  bool told() const { return told_; }  // the recording can say whether he came down hard

 private:
  std::vector<Moment> moments_;
  std::vector<int64_t> begins_, fells_;  // every play's and walk's start; the board's FELLs and the hard landings, by time
  std::vector<Hard> hard_;
  bool told_ = false;
};

}  // namespace recording
}  // namespace kilo

#endif
