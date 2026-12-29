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

// The slow side runs in the same turn as the picture it follows, and what it works out is taken in at the next: so a
// recording gives the same order, whichever core ran it. (Both stages' TIMING lie before the picture's own records:
// whoever reads the recording knows what ran before it sees what that made.)
void Worker::picture(const Seen& seen) {
  const uint32_t seq = seen.tracks.frame;
  camera::Frame frame;
  frame.seq = seq, frame.t_us = seen.t_us;
  if (!runner_.run<streams::WhereNow>(seq, seen.next_us, &estimate_, seen.tracks, frame, samples_, reading_, sent_, adjusted_)) return;
  if (adjust_due(estimate_)) runner_.run<streams::MapAdjust>(seq, seen.next_us, &adjusted_, estimate_, adjust_work_);
  tell(estimate_.told);
  state::Around* a = around_.claim();
  if (a == nullptr) return;  // (the loop has not looked for three pictures: what it has stays)
  around_of(estimate_, seen.t_us, a);
  around_.publish();
}

void Worker::tell(const Estimate::Told& t) {
  if (t.where) notes_.put(KILO_WALK_RECORD_WHERE, t.w);
  if (t.seen) notes_.put(KILO_WALK_RECORD_SEEN_RESIDUAL, t.s);
  if (t.step) notes_.put(KILO_WALK_RECORD_STEP_RESIDUAL, t.st);
  if (t.heading) notes_.put(KILO_WALK_RECORD_HEADING_RESIDUAL, t.h);
  if (t.range) notes_.put(KILO_WALK_RECORD_RANGE_MAP_RESIDUAL, t.r);
  if (t.found) notes_.put(KILO_WALK_RECORD_FOUND, t.f);
  if (t.adjusted) notes_.put(KILO_WALK_RECORD_MAP_ADJUSTED, t.a);
  for (int i = 0; i < t.keys; i++) notes_.put(KILO_WALK_RECORD_KEYFRAME, t.key[i]);
  for (int i = 0; i < t.landmarks; i++) notes_.put(KILO_WALK_RECORD_LANDMARK, t.landmark[i]);
  for (int i = 0; i < t.movings; i++) notes_.put(KILO_WALK_RECORD_MOVING, t.moving[i]);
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
