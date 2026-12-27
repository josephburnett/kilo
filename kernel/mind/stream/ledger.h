// ledger: the loop's side of a worker's Notes (stream/stage.h). It takes every note waiting into the flight
// recorder, adds the stages' timings up for the metrics, and says in SHED, kind by kind, how many notes found
// no room.
#ifndef KILO_MIND_STREAM_LEDGER_H
#define KILO_MIND_STREAM_LEDGER_H
#include <stdint.h>
#include "record/recorder.h"
#include "stream/stage.h"

namespace kilo {
namespace stream {

class Ledger {
 public:
  void record(Notes& notes, record::Recorder& rec) {
    while (const Note* n = notes.front()) {
      if (n->kind == KILO_WALK_RECORD_TIMING) {
        kilo_rec_timing_t t;
        mem_copy(&t, n->data, sizeof t);
        add(t);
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
  }

  // What the records said so far, per stage, for the metrics.
  struct Stage {
    uint32_t runs = 0, over = 0, skipped = 0, max_us = 0;
  };
  const Stage& stage(uint8_t id) const { return stage_[id]; }
  uint32_t frames() const { return frames_; }

 private:
  void add(const kilo_rec_timing_t& t) {
    Stage& s = stage_[t.stage];
    if (t.result == KILO_STAGE_RESULT_RAN || t.result == KILO_STAGE_RESULT_OVERRAN) s.runs++;
    else s.skipped++;
    if (t.result == KILO_STAGE_RESULT_OVERRAN) s.over++;
    if (t.took_us > s.max_us) s.max_us = t.took_us;
  }

  Stage stage_[streams::kStages];
  uint32_t frames_ = 0, said_[Notes::kKinds] = {};
};

}  // namespace stream
}  // namespace kilo

#endif
