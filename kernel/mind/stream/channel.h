// channel: how one core hands a stream to another. One writer, one reader, N slots of T in a ring; the writer
// fills a slot where it lies and publishes it, the reader reads it where it lies and lets it go. Nothing is
// copied, nothing is locked and neither side ever waits: a writer with no free slot is told so (its item is
// dropped and counted by whoever dropped it), a reader with nothing new gets null.
//
// The two counts are the sequence numbers: how many items were published and how many taken since the start.
// Each is written by one side only.
#ifndef KILO_MIND_STREAM_CHANNEL_H
#define KILO_MIND_STREAM_CHANNEL_H
#include <stdint.h>

namespace kilo {
namespace stream {

template <typename T, uint32_t N>
class Channel {
 public:
  static constexpr uint32_t kSlots = N;

  // ---- the writer's side ----
  // The slot to fill, or null: the reader has them all still to read. Asked again before publish(), the same one.
  T* claim() {
    if (published_ - __atomic_load_n(&taken_, __ATOMIC_ACQUIRE) >= N) return nullptr;
    return &slot_[published_ % N];
  }
  // The claimed slot is whole: the reader may have it.
  void publish() { __atomic_store_n(&published_, published_ + 1, __ATOMIC_RELEASE); }
  // The item published k before the newest (0: the newest), for the writer's own later stages: it stays as it is
  // until its slot is claimed again, so k is at most N - 2 while one is claimed. Null: there was none.
  const T* back(uint32_t k) const {
    return k + 1 >= N || k >= published_ ? nullptr : &slot_[(published_ - 1 - k) % N];
  }

  // ---- the reader's side ----
  // The oldest item not taken yet, or null.
  const T* front() const {
    return __atomic_load_n(&published_, __ATOMIC_ACQUIRE) == taken_ ? nullptr : &slot_[taken_ % N];
  }
  // How many there are, front() the oldest.
  uint32_t waiting() const { return __atomic_load_n(&published_, __ATOMIC_ACQUIRE) - taken_; }
  // Done with front(): its slot is the writer's again.
  void pop() { __atomic_store_n(&taken_, taken_ + 1, __ATOMIC_RELEASE); }

 private:
  uint32_t published_ = 0;  // the writer's
  uint32_t taken_ = 0;      // the reader's
  T slot_[N] = {};
};

}  // namespace stream
}  // namespace kilo

#endif
