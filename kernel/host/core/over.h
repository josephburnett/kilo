// over: a recording run through the control loop's stages (replay.h), a call with what they made of it:
// what the learning takes of the mind's own beliefs.
#ifndef KILO_HOST_CORE_OVER_H
#define KILO_HOST_CORE_OVER_H
#include <math.h>
#include <memory>
#include "learn/walk.h"
#include "record/reader.h"
#include "replay.h"

namespace kilo {

// each(over, reading): after every record up to until_us, the stages on these numbers; reading: with it a TELEMETRY was gone over.
template <class F>
void over_records(const recording::Recording& r, F&& each, int64_t until_us = INT64_MAX, const ModelNumbers& n = ModelNumbers()) {
  auto over = std::make_unique<Replay>(n);
  uint32_t seen = 0;
  const auto ran = [&]() {
    const bool reading = over->reading().count != seen;
    seen = over->reading().count;
    each(*over, reading);
  };
  for (const recording::Item& i : r.items()) {
    if (i.t_us > until_us) break;
    if (i.flags != 0 && i.kind != KILO_WALK_RECORD_ACTIVITY) continue;  // (light sleep of old is made from sentences)
    // (the pictures and what the watch was given say nothing of these beliefs)
    if (i.t_us < 0 || i.kind == KILO_WALK_RECORD_REDUCED || i.kind == KILO_WALK_RECORD_EXPECTED || i.kind == KILO_WALK_RECORD_PLAN) continue;
    const uint32_t head = i.kind == KILO_WALK_RECORD_RX || i.kind == KILO_WALK_RECORD_TX ? 2 : 0;  // a frame's type and number
    over->feed(i.kind, (uint64_t)i.t_us, r.payload(i) - head, i.len + head);
    ran();
  }
  if (over->finish()) ran();
}
// A call for every TELEMETRY.
template <class F>
void over_readings(const recording::Recording& r, F&& each, int64_t until_us = INT64_MAX) {
  over_records(r, [&](const Replay& over, bool reading) {
    if (reading) each(over);
  }, until_us);
}

// The gyro's resting offset as a walk begins (deg/s): what gyro_offset had made of the readings before its first plan; where
// that is too little (a file cut just before the walk), what he recorded of it (WALK_HEADING). NAN: neither.
inline double offset_before(const learn::Walk& w) {
  const int64_t begin = w.plans.empty() ? w.span.to_us : w.plans.front().t_us;
  double offset = NAN;
  over_readings(w.r, [&](const Replay& over) {
    if ((int64_t)over.reading().heard_us < begin && over.offset().known()) offset = over.offset().bias();
  }, begin);
  if (!isnan(offset)) return offset;
  for (const auto& h : w.of<kilo_rec_walk_heading_t>(KILO_WALK_RECORD_WALK_HEADING))
    if (h.v.offset_known) return h.v.gyro_offset / 1000.0;
  return NAN;
}

}  // namespace kilo

#endif
