// card_hand: the card saver's calls handed to the card's own core, so the
// mind's loop never waits for the SD card while Kilo moves.
//
// The loop (the Pi's core 0) fills the one call slot and posts it; the
// card's core (the Pi's core 1, kernel/src/cores.h; in kilo-mind-host the
// loop itself after each pass; in the tests a simulated core) runs it
// against the RecordCard, times it and posts the result back; the loop takes
// the result in a later pass (record/saver.h). One call at a time. A state
// word says whose the slot is:
//   Free    the loop's: it may fill the slot
//   Posted  the card core's: it runs the call and writes the result
//   Done    the loop's again: it reads the result, then frees the slot
// Each side touches the slot only while the state says it is its own, and
// hands it over with a release store that the other side reads with an
// acquire load, so every byte of the call (or of the result) is on the
// other core before it sees the new state. Neither side ever waits for the
// other: the loop looks once a pass, the card's core sleeps until woken.
// A write carries its bytes in the slot (a copy made when it is posted), so
// the flight recorder may reuse the block's RAM while the card writes it.
//
// Only the saver's own save goes this way, and its read of the map's file. The scan at boot, a laptop's
// read-back, a delete and the card bench stay on the loop in quiet passes,
// started only while nothing is posted; the kernel updater, the boot flash
// check and the kept body images call the card on the loop too. On the Pi
// FatFs's volume lock (addon/fatfs, FF_FS_REENTRANT) makes each of their
// calls wait for a call the card's core has under way, so the card has one
// owner at a time.
#ifndef KILO_MIND_RECORD_CARD_HAND_H
#define KILO_MIND_RECORD_CARD_HAND_H
#include <stdint.h>
#include "platform.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace record {

struct CardCall {
  enum class Op : uint8_t {
    Create,  // path: opened for writing, created or emptied
    Append,  // path: opened for writing at its end, created if missing
    Write,   // data[0..len) onto the open file
    Close,   // the open file (its size on the card)
    Remove,  // path (Missing if there is none)
    Rename,  // path to path2 (path2 must not exist)
    Open,    // path: opened for reading (Missing if there is none)
    Read,    // up to len bytes of the open file into data: len is then how many came (0: its end)
  };
  static constexpr uint32_t kPathMax = 48;
  static constexpr uint32_t kDataMax = KILO_HOST_RECORD_WRITE_CHUNK;

  Op op;
  char path[kPathMax];
  char path2[kPathMax];
  uint32_t len;  // Write: the bytes in data; Read: the most wanted, then those that came
  uint32_t seq;  // the hand's count of posted calls (this one's), for the tests and the log
  uint8_t data[kDataMax];
  // the card core's answer
  RecordCard::Result result;
  uint32_t took_us;  // the call's own time on the card's core
};

class CardHand {
 public:
  // The Pi wakes the card's core after a post (sev); null elsewhere.
  using Wake = void (*)(void* ctx);
  void set_wake(Wake wake, void* ctx) {
    wake_ = wake;
    wake_ctx_ = ctx;
  }

  // ---- the loop's side ----
  // Nothing posted and no result waiting: the slot may be filled.
  bool free() const { return load() == kFree; }
  // The posted call's result is there.
  bool done() const { return load() == kDone; }
  // The slot to fill (only while free()).
  CardCall& call() { return call_; }
  // Hand the filled slot to the card's core. False (nothing posted) while
  // closed or when the slot is not free.
  bool post();
  // The result of the posted call (only while done()).
  const CardCall& result() const { return call_; }
  // The result read: the slot is free again.
  void take();
  // No more posts (the kernel is about to restart): a call under way still
  // ends. idle() once it has.
  void close() { __atomic_store_n(&closed_, 1u, __ATOMIC_RELEASE); }
  bool closed() const { return __atomic_load_n(&closed_, __ATOMIC_ACQUIRE) != 0; }
  // Nothing posted that the card's core has not finished.
  bool idle() const { return load() != kPosted; }
  uint32_t posted() const { return posted_; }

  // ---- the card's core ----
  // A posted call waits to be run.
  bool pending() const { return load() == kPosted; }
  // The posted call (only while pending()).
  CardCall& pending_call() { return call_; }
  // Its result written: hand the slot back to the loop.
  void finish() { __atomic_store_n(&state_, kDone, __ATOMIC_RELEASE); }
  // Run the posted call against card, timed by clock, and hand it back;
  // false if nothing was posted.
  bool serve(RecordCard& card, Clock& clock);
  // The call itself (serve's, and a simulated core's): the result in c.result.
  static void execute(RecordCard& card, CardCall& c);

 private:
  static constexpr uint32_t kFree = 0, kPosted = 1, kDone = 2;
  uint32_t load() const { return __atomic_load_n(&state_, __ATOMIC_ACQUIRE); }

  uint32_t state_ = kFree;
  uint32_t closed_ = 0;
  uint32_t posted_ = 0;  // the loop's only
  Wake wake_ = nullptr;
  void* wake_ctx_ = nullptr;
  CardCall call_ = {};
};

}  // namespace record
}  // namespace kilo

#endif
