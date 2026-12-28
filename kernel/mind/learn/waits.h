// waits: how long what a wait is for has taken, over a recording: each wait of the model ([loops.feed], [loops.link],
// [loops.remote], the board's) beside the times it would have had to cover. One shorter than any of them has given up on
// something that was coming; the longest of them is the least the wait can be. They stand to the number as a loop's
// residuals to its bound (learn/bound.h Stands).
#ifndef KILO_MIND_LEARN_WAITS_H
#define KILO_MIND_LEARN_WAITS_H
#include <map>
#include <string>
#include "learn/stats.h"
#include "record/plays.h"

namespace kilo {
namespace learn {

// The times (ms) by the number of the model that waits for them; none of a number whose asking the recording lacks.
//   loops.link.hello_answer_ms    a HELLO after the HELLO_REQ before it
//   params.wd_stop_ms             the mind's silence: from one frame it sent to the next, the board heard all along
//   loops.feed.stream_rate_ms     SET_STREAM to the board's ACK of it
//   loops.feed.enter_ms           the first POSE of a stream to the board's first reading in it
//   loops.feed.walk_handover_ms   STANCE asked of the board in a stream to its first reading out of it
//   loops.feed.play_start_ms      a move asked to its start on the board
//   loops.remote.trick_stop_ms    a move stopped to its end
std::map<std::string, Values> waited(const recording::Recording& r);

}  // namespace learn
}  // namespace kilo

#endif
