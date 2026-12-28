// over: a recording run through the control loop's stages (replay.h), a call for every TELEMETRY with what they made of it:
// what the learning takes of the mind's own beliefs.
#ifndef KILO_HOST_CORE_OVER_H
#define KILO_HOST_CORE_OVER_H
#include <memory>
#include "record/reader.h"
#include "replay.h"

namespace kilo {

template <class F>
void over_readings(const recording::Recording& r, F&& each) {
  auto over = std::make_unique<Replay>();
  uint32_t seen = 0;
  const auto ran = [&]() {
    if (over->reading().count == seen) return;  // (a PACK_STATE record between two readings)
    seen = over->reading().count;
    each(*over);
  };
  for (const recording::Item& i : r.items()) {
    if (i.flags != 0 && i.kind != KILO_WALK_RECORD_ACTIVITY) continue;  // (light sleep of old is made from sentences)
    // (the pictures and what the watch was given say nothing of these beliefs)
    if (i.t_us < 0 || i.kind == KILO_WALK_RECORD_REDUCED || i.kind == KILO_WALK_RECORD_EXPECTED || i.kind == KILO_WALK_RECORD_PLAN) continue;
    const uint32_t head = i.kind == KILO_WALK_RECORD_RX || i.kind == KILO_WALK_RECORD_TX ? 2 : 0;  // a frame's type and number
    if (over->feed(i.kind, (uint64_t)i.t_us, r.payload(i) - head, i.len + head)) ran();
  }
  if (over->finish()) ran();
}

}  // namespace kilo

#endif
