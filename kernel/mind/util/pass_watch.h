// pass_watch: how long one pass of the mind's loop took, and which part of it
// took longest (Mind::poll). The board plays the POSE stream 3 ticks (60 ms)
// ahead and stops everything when it hears nothing for 500 ms, so a pass
// longer than a tick while the link is up is worth a warning that names what
// ran (working out a posture move held the loop 574 ms).
//
// Except in a quiet pass: one in which the Mind lets the card saver stall the
// loop (Mind::card_moment: nothing streams or moves, nothing is about to,
// for 2 s). There a card call of up to kQuietUs is what the saver is for (an
// SD write busy-waits in the driver: 29-34 ms after a run save,
// 95.6 ms the slowest), and with no stream there is no look-ahead to eat
// into; the link's heartbeat waits at most that long and the board's
// watchdog is 500 ms. Such passes are counted (quiet_stalls()), and one
// longer than kQuietUs is warned of as any other (the saver's own limit:
// it backs off after a card call that slow).
//
//   w.begin(now);  ...  w.part("walker", now);  ...  w.part("intent", now);
//   if (w.end(now, link_up, quiet)) logf(... w.total_us(), w.worst(), w.worst_us() ...)
#ifndef KILO_MIND_UTIL_PASS_WATCH_H
#define KILO_MIND_UTIL_PASS_WATCH_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {

class PassWatch {
 public:
  static constexpr uint64_t kLongUs = 20000;      // a tick of the board's
  static constexpr uint64_t kQuietUs = KILO_HOST_RECORD_SLOW_WRITE_MS * 1000ull;  // a quiet pass's allowance
  static constexpr uint64_t kWarnEveryUs = 1000000;  // at most one warning a second (the rest are counted)

  void begin(uint64_t now) {
    start_ = at_ = now;
    worst_ = "";
    worst_us_ = 0;
  }
  // The part of the pass called `name` ends now.
  void part(const char* name, uint64_t now) {
    uint64_t d = now - at_;
    if (d > worst_us_) {
      worst_us_ = d;
      worst_ = name;
    }
    at_ = now;
  }
  // The pass ends now: true when it should be warned of (longer than kLongUs, or than kQuietUs in a quiet
  // pass; the link up; the first such pass this second; long_passes() counts them all).
  bool end(uint64_t now, bool link_up, bool quiet) {
    total_us_ = now - start_;
    if (total_us_ > max_us_) max_us_ = total_us_;
    if (total_us_ <= kLongUs || !link_up) return false;
    if (quiet) {
      quiet_++;
      if (total_us_ <= kQuietUs) return false;
    }
    long_++;
    if (warned_ && now - warned_at_ < kWarnEveryUs) return false;
    warned_ = true;
    warned_at_ = now;
    return true;
  }
  uint64_t start_us() const { return start_; }
  uint64_t total_us() const { return total_us_; }
  const char* worst() const { return worst_; }
  uint64_t worst_us() const { return worst_us_; }
  uint32_t long_passes() const { return long_; }    // warned of, or would have been (one a second)
  uint32_t quiet_stalls() const { return quiet_; }  // over a tick in a quiet pass, the link up
  uint64_t max_us() const { return max_us_; }

 private:
  uint64_t start_ = 0, at_ = 0, total_us_ = 0, worst_us_ = 0, max_us_ = 0, warned_at_ = 0;
  const char* worst_ = "";
  uint32_t long_ = 0, quiet_ = 0;
  bool warned_ = false;
};

}  // namespace kilo

#endif
