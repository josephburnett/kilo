#include "map/worker.h"
#include "state/kilo.h"

namespace kilo {
namespace map {

Worker::Worker(Clock& clock, const state::Body& body) : stream::Worker(clock, body, KILO_SHED_WHY_MAP) {}

void Worker::hand(const vision::Tracks& tracks, uint64_t t_us, uint32_t period_us) {
  Seen* s = seen_.claim();
  if (s == nullptr) {
    __atomic_store_n(&lost_, lost_ + 1, __ATOMIC_RELAXED);
    return;
  }
  s->t_us = t_us;
  s->next_us = clock_.now_us() + period_us;
  s->tracks = tracks;
  seen_.publish();
  wake();
}

bool Worker::work(bool closed) {
  const auto& sight = numbers_.loops.sight;
  const uint64_t now = clock_.now_us(), kept = (uint64_t)sight.body_keep_ms * 1000u, wait = (uint64_t)sight.body_wait_ms * 1000u;
  while (closed && seen_.front() != nullptr) seen_.pop();
  const Seen* s = seen_.front();
  if (s == nullptr) {
    // (no picture waits: what is older than any still to come is needed no more than as history)
    if (now > kept) take_body(now - kept);
    return false;
  }
  if (!take_body(s->t_us) && seen_.waiting() < 2 && now < s->t_us + wait) return false;
  picture(*s);
  seen_.pop();
  return true;
}

void Worker::picture(const Seen&) {}

const state::Around& Worker::before() const {
  const state::Around* a = around_.back(0);
  return a != nullptr ? *a : state::kNothingAround;
}

const state::Around& Worker::around() {
  while (around_.waiting() > 1) around_.pop();
  const state::Around* a = around_.front();
  return a != nullptr ? *a : state::kNothingAround;
}

void Worker::record(record::Recorder& rec, uint64_t now_us) {
  take(rec, now_us);
  const uint32_t lost = __atomic_load_n(&lost_, __ATOMIC_RELAXED);
  if (lost == lost_said_) return;
  lost_said_ = lost;
  const kilo_rec_shed_t r = {KILO_WALK_RECORD_FRAME, KILO_SHED_WHY_MAP, 0, lost};
  rec.typed(KILO_WALK_RECORD_SHED, &r, sizeof r);
}

}  // namespace map
}  // namespace kilo
