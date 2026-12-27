// falls: what he was over a recording, and whose a fall is. One definition for every count of falls: the plays'
// (kr_play fell_us, which the evidence of what he can do rests on, kilo.logs.limits) and the run card's.
//
// A fall is a move's (a play's or a walk's) when the board says FELL from its start on, until he has been upright for
// [loops.card] settled_ms after its end, or his next move begins (a posture the board took
// him to by itself too, record/plays.h BodyMove): how soon after the end it comes is not the
// question, for a stopped move may leave him leaning for seconds before he goes.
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

class Falls {
 public:
  explicit Falls(const Recording& r);
  // By the mind's own account (POSTURE, else STATE); else by the state estimate, run over the recording.
  const std::vector<Moment>& moments() const { return moments_; }
  // Until when a fall is that of the move that began and ended then (kNoTime: it has no end in the recording).
  int64_t until(int64_t begin_us, int64_t end_us) const;
  // When he fell in it: the board's first FELL; kNoTime: he did not.
  int64_t in(int64_t begin_us, int64_t end_us) const;

 private:
  std::vector<Moment> moments_;
  std::vector<int64_t> begins_, fells_;  // every play's, walk's and board's own move's start; the board's FELLs
};

}  // namespace recording
}  // namespace kilo

#endif
