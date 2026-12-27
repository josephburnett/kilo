#include "camera/vision.h"
#include "util/mem.h"

namespace kilo {
namespace camera {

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

bool Vision::step() {
  // busy first, then the look at closed: a close() that finds it idle knows no frame is taken after it
  __atomic_store_n(&busy_, 1u, __ATOMIC_SEQ_CST);
  Frame f;
  bool any = __atomic_load_n(&closed_, __ATOMIC_SEQ_CST) == 0 && camera_.hold(last_seq_, &f);
  if (any) {
    last_seq_ = f.seq;
    notes_.put(KILO_WALK_RECORD_FRAME, kilo_rec_frame_t{f.seq, (uint32_t)f.t_us, (uint32_t)(f.t_us >> 32)});
    uint8_t fps = camera_.found().fps;
    uint64_t next = f.t_us + 1000000u / (fps != 0 ? fps : 1u);
    if (runner_.run<streams::Reduce>(f.seq, next, reduced_.claim(), f)) reduced_.publish();
    if (raw_every_.due(f.t_us) && runner_.run<streams::RawPack>(f.seq, next, raw_.claim(), f)) {
      raw_.publish();
      raw_every_.took(f.t_us);
    }
    camera_.release(f);
  }
  __atomic_store_n(&busy_, 0u, __ATOMIC_SEQ_CST);
  return any;
}

// One part of the oldest picture waiting; false when there is none (or it had no room: it is let go).
template <typename C>
bool Vision::send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
                  uint32_t card_pct) {
  const auto* p = from.front();
  if (p == nullptr) return false;
  uint32_t total = 0;
  const uint8_t* data = bytes(*p, &total);
  if (total == 0 || (*at == 0 && !rec.admit(kind, p->seq, unsaved_seq, card_pct))) {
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

void Vision::record(record::Recorder& rec, uint32_t unsaved_seq, uint32_t card_pct) {
  while (const stream::Note* n = notes_.front()) {
    if (n->kind == KILO_WALK_RECORD_FRAME) {
      frames_++;
    } else if (n->kind == KILO_WALK_RECORD_TIMING) {
      kilo_rec_timing_t t;
      mem_copy(&t, n->data, sizeof t);
      Stage& s = stage_[t.stage];
      if (t.result == KILO_STAGE_RESULT_RAN || t.result == KILO_STAGE_RESULT_OVERRAN) s.runs++;
      else s.skipped++;
      if (t.result == KILO_STAGE_RESULT_OVERRAN) s.over++;
      if (t.took_us > s.max_us) s.max_us = t.took_us;
    }
    rec.typed(n->kind, n->data, n->len);
    notes_.pop();
  }
  uint32_t lost = notes_.lost();
  if (lost != lost_said_) {
    lost_said_ = lost;
    kilo_rec_shed_t r = {KILO_WALK_RECORD_TIMING, KILO_SHED_WHY_NOTES, 0, lost};
    rec.typed(KILO_WALK_RECORD_SHED, &r, sizeof r);
  }
  if (!send(rec, reduced_, &reduced_at_, KILO_WALK_RECORD_REDUCED, KILO_CAMERA_FORMAT_GREY8, unsaved_seq, card_pct))
    send(rec, raw_, &raw_at_, KILO_WALK_RECORD_RAW, KILO_CAMERA_FORMAT_GBRG10P, unsaved_seq, card_pct);
}

}  // namespace camera
}  // namespace kilo
