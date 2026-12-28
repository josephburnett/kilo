// The library's call for how the model's waits stand to what they wait for (learn.h kl_waits; learn/waits.h, learn/bound.h).
#include <stdio.h>
#include "learn.h"
#include "learn/bound.h"
#include "learn/waits.h"
#include "proto/kilo_model.h"

using namespace kilo;
using namespace kilo::learn;

extern "C" int kl_waits(const void* r, kl_bound* o, int cap) {
  static const ModelNumbers n;
  const struct {
    const char *number, *what;
    double ms;
  } kWaits[] = {
      {"loops.link.hello_answer_ms", "answers to a HELLO_REQ", (double)n.loops.link.hello_answer_ms},
      {"params.wd_stop_ms", "times from one frame the mind sent to the next", (double)n.params.wd_stop_ms},
      {"loops.feed.stream_rate_ms", "answers to a SET_STREAM", (double)n.loops.feed.stream_rate_ms},
      {"loops.feed.enter_ms", "starts of a stream", (double)n.loops.feed.enter_ms},
      {"loops.feed.walk_handover_ms", "ends of a walk", (double)n.loops.feed.walk_handover_ms},
      {"loops.feed.play_start_ms", "moves begun", (double)n.loops.feed.play_start_ms},
      {"loops.remote.trick_stop_ms", "moves stopped", (double)n.loops.remote.trick_stop_ms},
  };
  const auto took = waited(*static_cast<const recording::Recording*>(r));
  int m = 0;
  for (const auto& w : kWaits) {
    const auto of = took.find(w.number);
    if (of == took.end() || of->second.empty()) continue;
    const Stands s = stands(of->second, w.ms);
    if (m++ >= cap) continue;
    kl_bound& x = o[m - 1];
    x = {};
    snprintf(x.number, sizeof x.number, "%s", w.number);
    snprintf(x.what, sizeof x.what, "%s", w.what);
    x.n = s.n, x.past = s.past, x.usual = rounded(s.usual, 1), x.most = rounded(s.most, 1);
  }
  return m;
}
