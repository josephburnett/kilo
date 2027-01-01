#include "map/worker.h"
#include "state/kilo.h"
#include "util/mem.h"

namespace kilo {
namespace map {

Worker::Worker(Clock& clock, const state::Body& body) : stream::Worker(clock, body, KILO_SHED_WHY_MAP, kEstimatorCore) {}

void Worker::hand(const vision::Tracks& tracks, uint64_t t_us, uint32_t period_us) {
  if (failed() || began() == 0xFF) return;  // (he takes none before he knows what map he has: MAP_FILE says from when he does)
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

void Worker::begin(const uint8_t* file, uint32_t n, uint8_t none) {
  if (file != file_ && n != 0 && n <= sizeof file_) mem_copy(file_, file, n);
  begin_n_ = n <= sizeof file_ ? n : 0;
  none_ = none;
  __atomic_store_n(&begin_asked_, 1u, __ATOMIC_RELEASE);
  wake();
}

bool Worker::hold_file() {
  uint32_t none = 0;
  __atomic_compare_exchange_n(&late_, &none, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
  return __atomic_load_n(&late_, __ATOMIC_ACQUIRE) == 2;
}

void Worker::begin_late(uint32_t n, uint8_t none) {
  begin_n_ = n <= sizeof file_ ? n : 0;
  none_ = none;
  __atomic_store_n(&began_, (uint8_t)0xFF, __ATOMIC_RELEASE);
  __atomic_store_n(&late_, 3u, __ATOMIC_RELEASE);
  wake();
}

Worker::Holds Worker::holds() const {
  const uint32_t w = __atomic_load_n(&holds_, __ATOMIC_RELAXED);
  Holds h;
  h.keys = (uint16_t)(w & 0xFF), h.landmarks = (uint16_t)(w >> 8 & 0xFFF);
  h.begun = (w >> 20 & 1) != 0, h.lost = (w >> 21 & 1) != 0, h.adrift = (w >> 22 & 1) != 0;
  const uint32_t c = __atomic_load_n(&cells_, __ATOMIC_RELAXED);
  h.known = (uint16_t)(c & 0xFFFF), h.walkable = (uint16_t)(c >> 16);
  return h;
}

void Worker::count() {
  uint32_t keys = 0, landmarks = 0;
  for (int i = 0; i < kKeys; i++) keys += estimate_.key[i].used;
  for (int i = 0; i < kLandmarks; i++) landmarks += estimate_.landmark[i].placed();
  __atomic_store_n(&holds_, keys | landmarks << 8 | (uint32_t)estimate_.began << 20 | (uint32_t)estimate_.astray() << 21 | (uint32_t)estimate_.adrift << 22,
                   __ATOMIC_RELAXED);
  __atomic_store_n(&cells_, (uint32_t)gridded_.own.known | (uint32_t)gridded_.own.walkable << 16, __ATOMIC_RELAXED);
}

// The map into the file's bytes, for the loop to hand to the card. False: the last one is still on its way there.
bool Worker::pack(uint64_t now_us) {
  if (__atomic_load_n(&packed_, __ATOMIC_ACQUIRE) != 0 || __atomic_load_n(&late_, __ATOMIC_ACQUIRE) != 0) return false;
  const uint32_t n = map::pack(estimate_, gridded_, file_);
  changed_ = false, packed_us_ = now_us;
  // (keyframes with no landmark placed are no map, nor is one of a size take_file would refuse: nothing to save)
  if (stored(file_, n).landmarks == 0 || !share_holds(numbers_, estimate_.gain * estimate_.scale)) return true;
  __atomic_store_n(&packed_, n, __ATOMIC_RELEASE);
  return true;
}

// The card's file into the estimate. False: it says what cannot be (its numbers point outside the map, or the map is of a
// size his feet cannot have pushed him over), and there is no map.
bool Worker::take_file() {
  if (!unpack(file_, begin_n_, &estimate_, &gridded_)) return false;
  if (share_holds(numbers_, estimate_.loaded.gain * estimate_.loaded.scale)) return true;
  renew(&estimate_), renew(&gridded_);
  return false;
}

bool Worker::work(bool closed) {
  const auto& sight = numbers_.loops.sight;
  const uint64_t now = clock_.now_us(), kept = (uint64_t)sight.body_keep_ms * 1000u, wait = (uint64_t)sight.body_wait_ms * 1000u;
  if (!begun_) {
    // (no picture is taken before he knows what map he has)
    if (__atomic_load_n(&begin_asked_, __ATOMIC_ACQUIRE) == 0) {
      if (now > kept) take_body(now - kept);
      return false;
    }
    Stored s = stored(file_, begin_n_);
    if (begin_n_ == 0) s.event = none_;
    if (s.event == KILO_MAP_FILE_EVENT_LOADED && s.landmarks == 0) s.event = KILO_MAP_FILE_EVENT_NONE;  // (no landmark placed: no map)
    if (s.event == KILO_MAP_FILE_EVENT_LOADED && !take_file()) s.event = KILO_MAP_FILE_EVENT_DAMAGED;
    notes_.put(KILO_WALK_RECORD_MAP_FILE, kilo_rec_map_file_t{s.event, s.version, s.keys, s.landmarks, s.bytes, s.crc});
    begun_ = true;
    count();
    __atomic_store_n(&began_, s.event, __ATOMIC_RELEASE);
    return true;
  }
  // A late card's file (hold_file(), begin_late()): the bytes are let go of here, on the core that packs into them; and
  // when the file is in them he begins anew with it.
  const uint32_t late = __atomic_load_n(&late_, __ATOMIC_ACQUIRE);
  if (late == 1) {
    __atomic_store_n(&packed_, 0u, __ATOMIC_RELEASE);  // (one packed of the map he made without a card: the card's is the older)
    __atomic_store_n(&late_, 2u, __ATOMIC_RELEASE);
    return true;
  }
  if (late == 3) {
    Stored s = stored(file_, begin_n_);
    if (begin_n_ == 0) s.event = none_;
    if (s.event == KILO_MAP_FILE_EVENT_LOADED && s.landmarks == 0) s.event = KILO_MAP_FILE_EVENT_NONE;
    if (s.event == KILO_MAP_FILE_EVENT_LOADED) {
      const Estimate::Heard heard = estimate_.heard;  // (what the body said last is no part of the map)
      grid_clear(estimate_.frame, &gridded_);
      if (gridded_.told.at) notes_.put(KILO_WALK_RECORD_GRID_AT, gridded_.told.a);
      if (!take_file()) s.event = KILO_MAP_FILE_EVENT_DAMAGED;
      estimate_.heard = heard;
      adjusted_.serial = 0, adjusted_.adjusted = adjusted_.found = adjusted_.again = false;
      chosen_ = Chosen();
      changed_ = false;
    }
    notes_.put(KILO_WALK_RECORD_MAP_FILE, kilo_rec_map_file_t{s.event, s.version, s.keys, s.landmarks, s.bytes, s.crc});
    count();
    __atomic_store_n(&late_, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&began_, s.event, __ATOMIC_RELEASE);
    return true;
  }
  if (__atomic_load_n(&clear_asked_, __ATOMIC_ACQUIRE) != 0) {
    __atomic_store_n(&clear_asked_, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&save_asked_, 0u, __ATOMIC_RELEASE);
    const Estimate::Heard heard = estimate_.heard;  // (what the body said last is no part of the map)
    const uint32_t frame = estimate_.frame;
    renew(&estimate_);
    estimate_.heard = heard;
    adjusted_.serial = 0, adjusted_.adjusted = adjusted_.found = adjusted_.again = false;
    grid_clear(frame, &gridded_);
    if (gridded_.told.at) notes_.put(KILO_WALK_RECORD_GRID_AT, gridded_.told.a);
    renew(&chosen_);
    changed_ = false;
    notes_.put(KILO_WALK_RECORD_MAP_FILE, kilo_rec_map_file_t{KILO_MAP_FILE_EVENT_CLEARED, 0, 0, 0, 0, 0});
    count();
    return true;
  }
  if (__atomic_load_n(&save_asked_, __ATOMIC_ACQUIRE) != 0 && (!changed_ || pack(now))) __atomic_store_n(&save_asked_, 0u, __ATOMIC_RELEASE);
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
  if (!runner_.run<streams::WhereNow>(seq, seen.next_us, &estimate_, seen.tracks, frame, samples_, reading_, sent_, off_feet_, adjusted_)) return;
  const bool gridded = runner_.run<streams::GridNow>(seq, seen.next_us, &gridded_, estimate_);
  if (gridded) gridded_us_ = seen.t_us;
  if (adjust_due(estimate_)) runner_.run<streams::MapAdjust>(seq, seen.next_us, &adjusted_, estimate_, adjust_work_);
  const bool chose = runner_.run<streams::ActChoose>(seq, seen.next_us, &chosen_, estimate_, gridded_, choose_work_);
  tell(estimate_.told);
  if (gridded) {
    const Gridded::Told& g = gridded_.told;
    if (g.at) notes_.put(KILO_WALK_RECORD_GRID_AT, g.a);
    if (g.range) notes_.put(KILO_WALK_RECORD_RANGE_GRID_RESIDUAL, g.r);
    for (int i = 0; i < g.cells; i++) notes_.put(KILO_WALK_RECORD_GRID_CELLS, g.c[i]);
    if (gridded_.footed.told) notes_.put(KILO_WALK_RECORD_FOOTING, gridded_.footed.r);
  }
  if (chose && chosen_.told) notes_.put(KILO_WALK_RECORD_ACT_CHOICE, chosen_.c);
  count();
  // The map for the card: after a keyframe (or what the slow side made of one). Adrift too: the file is then the map he had
  // with the grid kept for it, and nothing of the piece he makes (map/store.h pack). A lift before the first save would
  // else lose the boot's map. Its size is the one number he has of how long his steps are, whichever he goes by.
  changed_ = changed_ || estimate_.key_new || estimate_.told.adjusted || estimate_.told.found || (gridded && gridded_.told.cells != 0);
  if (changed_ && estimate_.key_new && clock_.now_us() >= packed_us_ + (uint64_t)numbers_.loops.map.save_every_s * 1000000u) pack(clock_.now_us());
  state::Around* a = around_.claim();
  if (a == nullptr) return;  // (the loop has not looked for three pictures: what it has stays)
  around_of(estimate_, gridded_, chosen_, seen.t_us, gridded_us_, a);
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
  if (failed()) return state::kNothingAround;  // (where he was is not where he is)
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
