// ledger: the loop's side of a worker's Notes (stream/stage.h). It takes every note waiting into the flight
// recorder, adds the stages' timings up for the metrics, and says in SHED, kind by kind, how many notes found
// no room. A run of a stage of the control loop is not a record of its own unless it went over its budget: once a
// second a TIMES says how many there were, how long together and the longest.
#ifndef KILO_MIND_STREAM_LEDGER_H
#define KILO_MIND_STREAM_LEDGER_H
#include <stdint.h>
#include "record/recorder.h"
#include "stream/stage.h"

namespace kilo {
namespace stream {

class Ledger {
 public:
  void record(Notes& notes, record::Recorder& rec, uint64_t now_us) {
    while (const Note* n = notes.front()) {
      if (n->kind == KILO_WALK_RECORD_TIMING) {
        kilo_rec_timing_t t;
        mem_copy(&t, n->data, sizeof t);
        add(t);
        if (streams::kLoop[t.stage] && t.result == KILO_STAGE_RESULT_RAN) {
          Sum& s = sum_[t.stage];
          s.runs++;
          s.sum_us += t.took_us;
          if (t.took_us > s.max_us) s.max_us = t.took_us;
          notes.pop();
          continue;
        }
      } else if (n->kind == KILO_WALK_RECORD_FRAME) {
        frames_++;
      }
      rec.typed(n->kind, n->data, n->len);
      notes.pop();
    }
    for (uint32_t kind = 0; kind < Notes::kKinds; kind++) {
      uint32_t lost = notes.lost((uint8_t)kind);
      if (lost == said_[kind]) continue;
      said_[kind] = lost;
      kilo_rec_shed_t r = {(uint8_t)kind, KILO_SHED_WHY_NOTES, 0, lost};
      rec.typed(KILO_WALK_RECORD_SHED, &r, sizeof r);
    }
    if (now_us < times_at_us_) return;
    times_at_us_ = now_us + kTimesUs;
    for (uint32_t id = 0; id < streams::kStages; id++) {
      Sum& s = sum_[id];
      if (s.runs == 0) continue;
      kilo_rec_times_t r = {(uint8_t)id, s.runs, s.sum_us, s.max_us};
      rec.typed(KILO_WALK_RECORD_TIMES, &r, sizeof r);
      s = Sum();
    }
  }

  // What the records said so far, per stage, for the metrics.
  struct Stage {
    uint32_t runs = 0, over = 0, skipped = 0, max_us = 0;
  };
  const Stage& stage(uint8_t id) const { return stage_[id]; }
  uint32_t frames() const { return frames_; }

 private:
  static constexpr uint64_t kTimesUs = 1000000;
  struct Sum {
    uint16_t runs = 0;
    uint32_t sum_us = 0, max_us = 0;
  };
  void add(const kilo_rec_timing_t& t) {
    Stage& s = stage_[t.stage];
    if (t.result == KILO_STAGE_RESULT_RAN || t.result == KILO_STAGE_RESULT_OVERRAN) s.runs++;
    else s.skipped++;
    if (t.result == KILO_STAGE_RESULT_OVERRAN) s.over++;
    if (t.took_us > s.max_us) s.max_us = t.took_us;
  }

  Stage stage_[streams::kStages];
  Sum sum_[streams::kStages];
  uint64_t times_at_us_ = 0;
  uint32_t frames_ = 0, said_[Notes::kKinds] = {};
};

}  // namespace stream
}  // namespace kilo

#endif
