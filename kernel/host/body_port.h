// body_port: where the mind meets the body and time. Its serial line, its clock, and how its loop waits for
// the next pass are one thing, because whoever plays the body decides how time passes:
//
//   RealPort      a tty or pty (posix.h PosixSerial), the machine's clock, poll(): for a NyBoard on a USB
//                 adapter, and for a virtual body or a laptop tool used by hand.
//   LockstepPort  a virtual body on a Unix socket (tools/kilo/vbody/lockstep.py), which owns the clock. Time
//                 stands still while either side works and moves only when both have done what was due, so a
//                 busy machine makes a run longer, never different, and a run takes as long as its
//                 computation. The tests' clock.
//
// The mind is the same program on both: it sees a Serial and a Clock (mind/platform.h).
#ifndef KILO_HOST_BODY_PORT_H
#define KILO_HOST_BODY_PORT_H
#include <poll.h>
#include <stdint.h>
#include <vector>
#include "platform.h"
#include "posix.h"

namespace kilo {

class BodyPort {
 public:
  virtual ~BodyPort() = default;
  // Open the body at path: false and error() on failure. The clock runs from here on.
  virtual bool open(const char* path) = 0;
  virtual void close() = 0;
  virtual const char* error() const = 0;
  virtual Serial& serial() = 0;
  virtual Clock& clock() = 0;
  // The end of a pass of the loop: until the body or one of the n laptop sockets has something, or kPassUs.
  virtual void wait(const struct pollfd* sockets, uint32_t n) = 0;

  static constexpr uint64_t kPassUs = 2000;  // the longest wait: the mind's timers
};

class RealPort final : public BodyPort {
 public:
  bool open(const char* path) override { return serial_.open(path); }
  void close() override { serial_.close(); }
  const char* error() const override { return serial_.error(); }
  Serial& serial() override { return serial_; }
  Clock& clock() override { return clock_; }
  void wait(const struct pollfd* sockets, uint32_t n) override;

 private:
  PosixSerial serial_;
  MonotonicClock clock_;
};

// The exchange, little-endian (lockstep.py has the other half):
//   body -> mind, once:  u64 now_us
//   mind -> body:        u64 now_us, u64 want_us, u32 n, the n bytes the mind wrote in the pass at now_us
//   body -> mind:        u64 now_us, u64 next_us, u32 flags (1: keep to the wall clock), u32 n, n bytes
// The body does what is due up to the time it answers with, at most want_us. Nothing happens on its side
// before next_us unless the mind writes, so passes until then need no exchange.
class LockstepPort final : public BodyPort, public Serial, public Clock {
 public:
  bool open(const char* path) override;
  void close() override;
  const char* error() const override { return error_; }
  Serial& serial() override { return *this; }
  Clock& clock() override { return *this; }
  void wait(const struct pollfd* sockets, uint32_t n) override;

  uint64_t now_us() override { return now_; }
  int32_t read(uint8_t* buf, uint32_t n) override;
  int32_t write(const uint8_t* buf, uint32_t n) override;
  uint32_t tx_free() override { return tx_.size() < kTxBytes ? kTxBytes - (uint32_t)tx_.size() : 0; }
  bool set_baud(uint32_t) override { return true; }

 private:
  static constexpr uint32_t kTxBytes = 4096;  // as PosixSerial assumes of a tty
  bool take(void* out, size_t n);
  void keep_to_the_wall(const struct pollfd* sockets, uint32_t n, uint64_t* want);

  int fd_ = -1;
  uint64_t now_ = 0;
  uint64_t next_ = 0;
  bool wall_ = false;       // a laptop tool is being served: time no faster than the machine's
  uint64_t wall_last_ = 0;  // the machine's clock when now_ was reached
  std::vector<uint8_t> tx_, rx_;
  char error_[256] = {};
};

}  // namespace kilo

#endif
