#include "vision/worker.h"
#include "state/kilo.h"
#include "util/mem.h"

namespace kilo {
namespace vision {

namespace {

const uint8_t* bytes(const Reduced& p, uint32_t* n) {
  *n = (uint32_t)p.width * p.height;
  return p.px;
}
const uint8_t* bytes(const Packed& p, uint32_t* n) {
  *n = (uint32_t)p.width * p.height / 4u * 5u;
  return p.data;
}

}  // namespace

Worker::Worker(Clock& clock, camera::Camera& camera, const state::Body& body)
    : clock_(clock), camera_(camera), numbers_(body.numbers), runner_(clock, body, notes_) {}

Worker::FromBody* Worker::claim_body(bool sent) {
  FromBody* b = body_.claim();
  if (b == nullptr) lost_[sent]++;
  return b;
}

void Worker::heard(const cross::Sample& s, const state::Reading* r) {
  FromBody* b = claim_body(false);
  if (b == nullptr) return;
  b->type = 0;
  b->sample = s;
  b->now = r != nullptr ? *r : state::Reading();
  body_.publish();
}

void Worker::said(uint64_t at_us, uint8_t type, const uint8_t* payload, uint8_t len, const state::Reading& now) {
  FromBody* b = len <= sizeof(FromBody::payload) ? claim_body(true) : nullptr;
  if (b == nullptr) return;
  b->type = type;
  b->at_us = at_us;
  b->len = len;
  mem_copy(b->payload, payload, len);
  b->now = now;
  body_.publish();
}

void Worker::take_body() {
  for (const FromBody* b; (b = body_.front()) != nullptr; body_.pop()) {
    if (b->type != 0) {
      sent_.on_sent(b->at_us, b->type, b->payload, b->len, b->now);
      continue;
    }
    samples_.add(b->sample);
    if (b->now.any()) sent_.on_reading(b->now);
  }
}

bool Worker::step() {
  // busy first, then the look at closed: a close() that finds it idle knows no frame is taken after it
  __atomic_store_n(&busy_, 1u, __ATOMIC_SEQ_CST);
  camera::Frame f;
  bool any = __atomic_load_n(&closed_, __ATOMIC_SEQ_CST) == 0 && camera_.hold(last_seq_, &f);
  take_body();
  if (any) {
    last_seq_ = f.seq;
    notes_.put(KILO_WALK_RECORD_FRAME, kilo_rec_frame_t{f.seq, (uint32_t)f.t_us, (uint32_t)(f.t_us >> 32)});
    uint8_t fps = camera_.found().fps;
    uint64_t next = f.t_us + 1000000u / (fps != 0 ? fps : 1u);
    if (runner_.run<streams::Reduce>(f.seq, next, reduced_.claim(), f)) {
      reduced_.publish();
      const Reduced* before = reduced_.back(1);
      if (before != nullptr && runner_.run<streams::SelfMotion>(f.seq, next, motion_.claim(), *reduced_.back(0), *before, work_)) {
        motion_.publish();
        const SelfMotionResult* m = motion_.back(1);
        if (m != nullptr && runner_.run<streams::SightCheck>(m->motion.seq, next, &sight_, *m, samples_, sent_) && sight_.any) {
          notes_.put(KILO_WALK_RECORD_SIGHT_EXPECTED, sight_.expected);
          if (sight_.seen) notes_.put(KILO_WALK_RECORD_SIGHT_RESIDUAL, sight_.residual);
        }
      }
    }
    if (runner_.run<streams::Half>(f.seq, next, &working_, f)) track(working_, f.seq, next);
    if (raw_every_.due(f.t_us) && runner_.run<streams::RawPack>(f.seq, next, raw_.claim(), f)) {
      raw_.publish();
      raw_every_.took(f.t_us);
    }
    camera_.release(f);
    ask_exposure(f.seq, next);
  }
  __atomic_store_n(&busy_, 0u, __ATOMIC_SEQ_CST);
  return any;
}

// The points of a working picture and the tracks through it. A stage left out (its budget, the time to the next picture)
// leaves the ones after it what there is: with no points the tracks there are are still followed.
void Worker::track(const Working& w, uint32_t seq, uint64_t next) {
  take_body();  // (what came of the body while the stages before ran)
  if (!runner_.run<streams::Points>(seq, next, &points_, w, followed_, samples_, sent_, exposed_, points_work_)) {
    points_.seq = seq;
    points_.say = TracksSay::OK;
    points_.n = 0;
    points_.blur = 0xFFFF;
  } else {
    notes_.put(KILO_WALK_RECORD_POINTS, kilo_rec_points_t{seq, (uint8_t)points_.say, points_.n, points_.level, points_.blur});
  }
  const SelfMotionResult* m = motion_.back(0);
  kilo_rec_tracks_t* to = tracks_.claim();
  if (!runner_.run<streams::Follow>(seq, next, to != nullptr ? &followed_ : nullptr, w, points_, m != nullptr ? *m : no_motion_, samples_, sent_, follow_work_))
    return;
  record_of(followed_, to);
  tracks_.publish();
  if (runner_.run<streams::TracksCheck>(seq, next, &tracks_off_, followed_, m != nullptr ? *m : no_motion_) && tracks_off_.any)
    notes_.put(KILO_WALK_RECORD_TRACKS_RESIDUAL, tracks_off_.residual);
}

void Worker::ask_exposure(uint32_t seq, uint64_t next_us) {
  const uint64_t start = clock_.now_us();
  const uint32_t limit_us = numbers_.loops.sight.exposure_us;
  if (start + limit_us > next_us) return;
  camera::Exposure e;
  camera_.exposure(limit_us, &e);
  if (asked_ && e.lines_q4 == exposed_.lines_q4 && e.gain_q4 == exposed_.gain_q4) return;
  const uint64_t took = clock_.now_us() - start;
  notes_.put(KILO_WALK_RECORD_EXPOSURE, kilo_rec_exposure_t{seq, (uint32_t)start, (uint16_t)(took < 0xFFFF ? took : 0xFFFF),
                                                            e.lines_q4, e.gain_q4, e.line_ns});
  asked_ = true;
  exposed_ = e;
}

// One part of the oldest picture waiting; false when there is none (or it had no room: it is let go).
template <typename C>
bool Worker::send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
                  uint32_t card_pct) {
  const auto* p = from.front();
  if (p == nullptr) return false;
  uint32_t total = 0;
  const uint8_t* data = bytes(*p, &total);
  if (total == 0 || (*at == 0 && !rec.admit(numbers_, kind, p->seq, unsaved_seq, card_pct))) {
    from.pop();
    return false;
  }
  kilo_rec_picture_t h;
  mem_zero(&h, sizeof h);
  h.seq = p->seq;
  h.offset = *at;
  h.bytes = total;
  h.width = p->width;
  h.height = p->height;
  h.format = format;
  uint32_t n = total - *at < KILO_HOST_RECORD_PICTURE_PART ? total - *at : KILO_HOST_RECORD_PICTURE_PART;
  rec.picture(kind, h, data + *at, n);
  *at += n;
  if (*at >= total) {
    *at = 0;
    from.pop();
  }
  return true;
}

void Worker::record(record::Recorder& rec, uint64_t now_us, uint32_t unsaved_seq, uint32_t card_pct) {
  ledger_.record(notes_, rec, now_us);
  for (int sent = 0; sent < 2; sent++) {
    if (lost_[sent] == lost_said_[sent]) continue;
    lost_said_[sent] = lost_[sent];
    const kilo_rec_shed_t r = {(uint8_t)(sent ? KILO_WALK_RECORD_TX : KILO_WALK_RECORD_RX), KILO_SHED_WHY_SIGHT, 0, lost_[sent]};
    rec.typed(KILO_WALK_RECORD_SHED, &r, sizeof r);
  }
  while (const SelfMotionResult* m = motion_.front()) {
    rec.typed(KILO_WALK_RECORD_MOTION, &m->motion, sizeof m->motion);
    if (blocks_every_.due(now_us)) {
      blocks_every_.took(now_us);
      if (rec.admit(numbers_, KILO_WALK_RECORD_BLOCKS, m->motion.seq, unsaved_seq, card_pct)) {
        kilo_rec_blocks_t b;
        record_of(*m, &b);
        rec.blocks(b);
      }
    }
    motion_.pop();
  }
  while (const kilo_rec_tracks_t* t = tracks_.front()) {
    if (rec.admit(numbers_, KILO_WALK_RECORD_TRACKS, t->seq, unsaved_seq, card_pct)) rec.tracks(*t);
    tracks_.pop();
  }
  if (!send(rec, reduced_, &reduced_at_, KILO_WALK_RECORD_REDUCED, KILO_CAMERA_FORMAT_GREY8, unsaved_seq, card_pct))
    send(rec, raw_, &raw_at_, KILO_WALK_RECORD_RAW, KILO_CAMERA_FORMAT_GBRG10P, unsaved_seq, card_pct);
}

}  // namespace vision
}  // namespace kilo
