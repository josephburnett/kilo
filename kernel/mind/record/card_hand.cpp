#include "record/card_hand.h"

namespace kilo {
namespace record {

bool CardHand::post() {
  if (closed() || load() != kFree) return false;
  call_.seq = ++posted_;
  call_.result = RecordCard::Result::Failed;
  call_.took_us = 0;
  __atomic_store_n(&state_, kPosted, __ATOMIC_RELEASE);
  if (wake_ != nullptr) wake_(wake_ctx_);
  return true;
}

void CardHand::take() {
  if (load() == kDone) __atomic_store_n(&state_, kFree, __ATOMIC_RELEASE);
}

void CardHand::execute(RecordCard& card, CardCall& c) {
  RecordCard::Result r = RecordCard::Result::Failed;
  switch (c.op) {
    case CardCall::Op::Create:
      r = card.create(c.path);
      break;
    case CardCall::Op::Append:
      r = card.append(c.path);
      break;
    case CardCall::Op::Write:
      r = c.len <= CardCall::kDataMax ? card.write(c.data, c.len) : RecordCard::Result::Failed;
      break;
    case CardCall::Op::Close:
      r = card.close();
      break;
    case CardCall::Op::Remove:
      r = card.remove(c.path);
      break;
    case CardCall::Op::Rename:
      r = card.rename(c.path, c.path2);
      break;
    case CardCall::Op::Open:
      r = card.open(c.path);
      break;
    case CardCall::Op::Read: {
      const int32_t n = c.len <= CardCall::kDataMax ? card.read(c.data, c.len) : -1;
      c.len = n > 0 ? (uint32_t)n : 0;
      r = n < 0 ? RecordCard::Result::Failed : RecordCard::Result::Ok;
      break;
    }
  }
  c.result = r;
}

bool CardHand::serve(RecordCard& card, Clock& clock) {
  if (!pending()) return false;
  CardCall& c = pending_call();
  uint64_t t0 = clock.now_us();
  execute(card, c);
  uint64_t dt = clock.now_us() - t0;
  c.took_us = dt > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)dt;
  finish();
  return true;
}

}  // namespace record
}  // namespace kilo
