// map: the worker that works out where he is (stream/worker.h, on core 3): the back half of sight (docs/how-it-works.md, "Sight, the
// map and where he is"). Sight's core hands it each picture's tracks (vision/tracks.h), the loop what it hears of the body
// and says to it; it runs the estimator's stages on them (picture(): where_now, then map_adjust when a keyframe was taken or he
// is lost), and what they make goes two ways: their records by its notes, as every worker's, which record() puts into the
// recorder; and what is around him to the loop (around()), which everything above reads.
//
// The order is the same on Kilo and over a recording. A picture's stages run once the body's streams have come as far as the
// moment the picture came, and have been given no more than that: samples_, sent_ and reading_ are then what they were at
// that moment, however late the core got to it. (A stage that works at an earlier moment, the picture's light, finds it in
// their history.) A body that says nothing is not waited for longer than [loops.sight] body_wait_ms, or than the next picture.
#ifndef KILO_MIND_MAP_WORKER_H
#define KILO_MIND_MAP_WORKER_H
#include <stdint.h>
#include "map/stages.h"
#include "state/around.h"
#include "stream/worker.h"
#include "vision/tracks.h"

namespace kilo {
namespace map {

// Large (the map, what the slow side works in, what is around him three times): the platform allocates it once, before the
// start.
class Worker : public stream::Worker {
 public:
  Worker(Clock& clock, const state::Body& body);

  // ---- sight's side (its core) ----
  // One picture's tracks, each picture's once and in their order; t_us: when it came (Frame::t_us), period_us: from one to
  // the next. One that finds no room is counted (SHED MAP, kind FRAME).
  void hand(const vision::Tracks& tracks, uint64_t t_us, uint32_t period_us);

  // ---- the loop's side ----
  void record(record::Recorder& rec, uint64_t now_us);
  // The newest there is, for Kilo::around: it stays as it is until this is asked again.
  const state::Around& around();

 protected:
  struct Seen {
    uint64_t t_us = 0;
    uint64_t next_us = 0;  // when this picture's work is to be over: the next one comes
    vision::Tracks tracks;
  };
  // The estimator's stages on one picture.
  virtual void picture(const Seen& seen);
  stream::Channel<state::Around, 3> around_;  // (one the loop reads, one waiting, one being written)

 public:
  // The estimate as the last picture left it: for the tests and the laptop, which run this worker by themselves.
  const Estimate& estimate() const { return estimate_; }

 private:
  bool work(bool closed) override;
  void tell(const Estimate::Told& told);
  Estimate estimate_;
  Adjusted adjusted_;
  AdjustWork adjust_work_;
  stream::Channel<Seen, 8> seen_;  // half a second of pictures
  uint32_t lost_ = 0, lost_said_ = 0;
};

}  // namespace map
}  // namespace kilo

#endif
