// The card saver's hand-over (record/card_hand.h) between two real threads, as
// between the Pi's core 0 and core 1, built with ThreadSanitizer: the loop
// posts writes whose bytes name their number, the card's thread serves them
// as fast as it can, and every write reaches the card once, whole, in order,
// with its result back to the loop; a closed hand-over takes no more posts
// and a call under way still ends.
#include <atomic>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>
#include "platform.h"
#include "record/card_hand.h"
#include "stream/channel.h"
#include "tests/check.h"

using namespace kilo;
using record::CardCall;
using record::CardHand;

namespace {

struct ThreadClock final : Clock {
  uint64_t now_us() override { return 0; }
};

// Only write and close matter here; the rest answer Ok.
struct CountingCard final : RecordCard {
  std::vector<uint32_t> got;  // the number each write's bytes named
  uint32_t torn = 0;          // a write whose bytes do not all name the same number
  bool ready() override { return true; }
  uint64_t capacity() override { return 0; }
  Result make_dir(const char*) override { return Result::Ok; }
  Result create(const char*) override { return Result::Ok; }
  Result append(const char*) override { return Result::Ok; }
  Result open(const char*) override { return Result::Ok; }
  Result seek(uint32_t) override { return Result::Ok; }
  Result write(const uint8_t* d, uint32_t n) override {
    uint32_t v;
    std::memcpy(&v, d, 4);
    for (uint32_t i = 0; i + 4 <= n; i += 4) {
      uint32_t w;
      std::memcpy(&w, d + i, 4);
      if (w != v) torn++;
    }
    got.push_back(v);
    return Result::Ok;
  }
  int32_t read(uint8_t*, uint32_t) override { return 0; }
  Result sync() override { return Result::Ok; }
  Result close() override { return Result::Ok; }
  Result remove(const char*) override { return Result::Missing; }
  Result rename(const char*, const char*) override { return Result::Ok; }
  Result list_begin(const char*) override { return Result::Ok; }
  Result list_next(char*, uint32_t, uint32_t*) override { return Result::Missing; }
};

void test_two_threads() {
  CardHand hand;
  CountingCard card;
  ThreadClock clock;
  std::atomic<bool> stop{false};
  std::atomic<uint32_t> wakes{0};
  hand.set_wake([](void* p) { static_cast<std::atomic<uint32_t>*>(p)->fetch_add(1); }, &wakes);
  std::thread core([&] {
    while (!stop.load()) hand.serve(card, clock);
  });
  constexpr uint32_t kCalls = 20000;
  uint32_t sent = 0, taken = 0, bad = 0, wrong_seq = 0, spins = 0;
  while (taken < kCalls) {
    if (hand.done()) {
      const CardCall& r = hand.result();
      if (r.result != (r.op == CardCall::Op::Remove ? RecordCard::Result::Missing : RecordCard::Result::Ok)) bad++;
      if (r.seq != taken + 1) wrong_seq++;
      hand.take();
      taken++;
    }
    if (hand.free() && sent < kCalls) {
      CardCall& c = hand.call();
      c.op = sent % 7 == 6 ? CardCall::Op::Remove : CardCall::Op::Write;
      uint32_t v = sent + 1;
      c.len = 4u * (1u + sent % 1024u);
      for (uint32_t i = 0; i < c.len; i += 4) std::memcpy(c.data + i, &v, 4);
      std::snprintf(c.path, sizeof c.path, "kilorec/x%u", (unsigned)v);
      CHECK(hand.post());
      CHECK(!hand.post());  // one at a time
      sent++;
    } else {
      spins++;
    }
  }
  // closed: no more posts; nothing is left under way
  hand.close();
  CHECK(hand.free() && !hand.post() && hand.idle());
  stop.store(true);
  core.join();
  uint32_t writes = 0, order = 0;
  for (uint32_t i = 0; i < kCalls; i++)
    if (i % 7 != 6) writes++;
  for (size_t i = 0; i < card.got.size(); i++) {
    uint32_t expect = (uint32_t)i + 1 + (uint32_t)(i / 6);  // every 7th call was a remove
    if (card.got[i] != expect) order++;
  }
  std::printf("  two threads: %u calls, %zu writes on the card (%u expected), %u torn, %u out of order, %u bad "
              "results, %u wrong counts, %u wakes\n",
              (unsigned)kCalls, card.got.size(), (unsigned)writes, (unsigned)card.torn, (unsigned)order,
              (unsigned)bad, (unsigned)wrong_seq, (unsigned)wakes.load());
  CHECK(card.got.size() == writes && card.torn == 0 && order == 0 && bad == 0 && wrong_seq == 0);
  CHECK(wakes.load() == kCalls && hand.posted() == kCalls);
}

// A stream between two cores (stream/channel.h): every item read is whole, in order and once; an item the writer
// had no slot for is known to it, and neither side waits.
void test_channel() {
  struct Item {
    uint32_t n[64];
  };
  static stream::Channel<Item, 4> ch;
  std::atomic<bool> stop{false};
  constexpr uint32_t kItems = 200000;
  uint32_t published = 0, full = 0, back_wrong = 0;
  std::thread writer([&] {
    for (uint32_t i = 1; i <= kItems; i++) {
      Item* it = ch.claim();
      if (it == nullptr) {
        full++;
        if (full % 64 == 0) std::this_thread::yield();
        continue;
      }
      for (uint32_t& w : it->n) w = i;
      ch.publish();
      published++;
      const Item* before = ch.back(1);  // the writer's own look back, while the reader reads
      back_wrong += ch.back(0)->n[0] != i || (before != nullptr && before->n[63] >= i);
    }
    stop.store(true);
  });
  uint32_t got = 0, torn = 0, order = 0, last = 0;
  for (;;) {
    bool over = stop.load();
    const Item* it = ch.front();
    if (it == nullptr) {
      if (over) break;
      continue;
    }
    for (uint32_t w : it->n) torn += w != it->n[0];
    order += it->n[0] <= last;
    last = it->n[0];
    ch.pop();
    got++;
  }
  writer.join();
  std::printf("  a channel: %u items, %u had no slot, %u read, %u torn, %u out of order\n", (unsigned)kItems,
              (unsigned)full, (unsigned)got, (unsigned)torn, (unsigned)order);
  CHECK(got == published && published + full == kItems && torn == 0 && order == 0 && back_wrong == 0 && got > 0);
}

// One call under way when the hand-over is closed: it ends, its result is there to take.
void test_close_with_a_call_under_way() {
  CardHand hand;
  CountingCard card;
  ThreadClock clock;
  CardCall& c = hand.call();
  c.op = CardCall::Op::Write;
  c.len = 8;
  std::memset(c.data, 0, 8);
  CHECK(hand.post());
  hand.close();
  CHECK(!hand.idle() && hand.pending());
  std::thread core([&] { hand.serve(card, clock); });
  core.join();
  CHECK(hand.idle() && hand.done() && hand.result().result == RecordCard::Result::Ok);
  hand.take();
  CHECK(hand.free() && !hand.post());
}

}  // namespace

int main() {
  test_two_threads();
  test_channel();
  test_close_with_a_call_under_way();
  return report("card_hand");
}
