#include "stream/worker.h"
#include "state/kilo.h"
#include "util/mem.h"

namespace kilo {
namespace stream {

Worker::Worker(Clock& clock, const state::Body& body, uint8_t why, uint8_t core)
    : clock_(clock), numbers_(body.numbers), runner_(clock, body, notes_), why_(why) {
  fault_.core = core;
}

bool Worker::step() {
  if (failed()) return false;
  __atomic_store_n(&turns_, turns_ + 1, __ATOMIC_RELAXED);
  // busy first, then the look at closed: a close() that finds it idle knows nothing is taken after it
  __atomic_store_n(&busy_, 1u, __ATOMIC_SEQ_CST);
  const bool any = work(__atomic_load_n(&closed_, __ATOMIC_SEQ_CST) != 0);
  __atomic_store_n(&busy_, 0u, __ATOMIC_SEQ_CST);
  return any;
}

void Worker::fault(uint8_t kind, uint32_t pc, uint32_t at, uint32_t lr) {
  uint32_t works = kWorks;
  if (!__atomic_compare_exchange_n(&fault_state_, &works, (uint32_t)kFails, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
  fault_.kind = kind;
  fault_.stage = runner_.running();
  fault_.pc = pc, fault_.at = at, fault_.lr = lr;
  __atomic_store_n(&fault_state_, (uint32_t)kSaid, __ATOMIC_RELEASE);
}

bool Worker::look(uint64_t now_us) {
  if (told_) return false;
  const uint32_t turn = __atomic_load_n(&turns_, __ATOMIC_RELAXED);
  if (__atomic_load_n(&busy_, __ATOMIC_SEQ_CST) == 0 || turn != turn_seen_ || turn_from_us_ == 0) turn_seen_ = turn, turn_from_us_ = now_us;
  const uint64_t lasted = now_us - turn_from_us_;
  if (!failed() && lasted > (uint64_t)numbers_.loops.sight.hang_ms * 1000u) {
    fault_.ms = (uint32_t)(lasted / 1000u);
    fault(KILO_CORE_FAULT_KIND_HUNG);
  }
  if (__atomic_load_n(&fault_state_, __ATOMIC_ACQUIRE) != kSaid) return false;
  told_ = true;
  return true;
}

Worker::FromBody* Worker::claim(bool sent) {
  if (failed()) return nullptr;
  FromBody* b = body_.claim();
  if (b == nullptr) lost_[sent]++;
  return b;
}

void Worker::heard(const cross::Sample& s, const state::Reading* r) {
  FromBody* b = claim(false);
  if (b == nullptr) return;
  b->type = 0;
  b->sample = s;
  b->now = r != nullptr ? *r : state::Reading();
  body_.publish();
  wake();
}

void Worker::said(uint64_t at_us, uint8_t type, const uint8_t* payload, uint8_t len, const state::Reading& now) {
  FromBody* b = len <= sizeof(FromBody::payload) ? claim(true) : nullptr;
  if (b == nullptr) return;
  b->type = type;
  b->at_us = at_us;
  b->len = len;
  mem_copy(b->payload, payload, len);
  b->now = now;
  body_.publish();
  wake();
}

void Worker::told(const state::OffFeet& off_feet) {
  FromBody* b = claim(true);
  if (b == nullptr) return;
  b->type = kOffFeet;
  b->off_feet = off_feet;
  body_.publish();
  wake();
}

bool Worker::take_body(uint64_t until_us) {
  while (const FromBody* b = body_.front()) {
    // (the samples of one tick come the newest first: those older than it belong to it, so what comes next says that it is whole)
    const bool of_the_last = b->type == 0 && b->sample.older;
    if (!of_the_last && samples_.size() != 0 && samples_.last().at_us >= 0 && (uint64_t)samples_.last().at_us >= until_us) return true;
    if (b->type == kOffFeet) {
      off_feet_ = b->off_feet;
    } else if (b->type != 0) {
      sent_.on_sent(b->at_us, b->type, b->payload, b->len, b->now);
    } else {
      samples_.add(b->sample);
      if (b->now.any()) {
        reading_ = b->now;
        sent_.on_reading(reading_);
      }
    }
    body_.pop();
  }
  return false;
}

void Worker::take(record::Recorder& rec, uint64_t now_us) {
  ledger_.record(notes_, rec, now_us);
  for (int sent = 0; sent < 2; sent++) {
    if (lost_[sent] == lost_said_[sent]) continue;
    lost_said_[sent] = lost_[sent];
    const kilo_rec_shed_t r = {(uint8_t)(sent ? KILO_WALK_RECORD_TX : KILO_WALK_RECORD_RX), why_, 0, lost_[sent]};
    rec.typed(KILO_WALK_RECORD_SHED, &r, sizeof r);
  }
}

}  // namespace stream
}  // namespace kilo
