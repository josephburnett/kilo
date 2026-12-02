// uart_errors: what the UART driver under the body link reported, counted by
// kind, with the overruns split by where the byte was lost. The Pi's PL011
// (kernel/src/seams.h Pl011Serial, on Circle's CSerialDevice) has a 16-byte
// receive FIFO that its interrupt empties into a 2048-byte RX ring, which the
// main loop's link reads; Circle reports both kinds of loss as one
// "overrun". They have different causes:
//   - the FIFO: the interrupt came too late (16 bytes last 0.64 ms at
//     250000 baud): something held interrupts off, or the bus;
//   - the ring: the loop read too late (2047 bytes, 82 ms of input at the
//     line's full rate, seconds at the body's ~4 kB/s).
// Only reads empty the ring, so the bytes waiting at a read are the most
// there were since the last one: an overrun reported by a read that found
// the ring full is the ring's, any other the FIFO's.
//
//   e.read(result, fill_before_read, ring_capacity);   // every read
//   if (e.grew()) ... report ...                        // once a stats period
#ifndef KILO_MIND_LINK_UART_ERRORS_H
#define KILO_MIND_LINK_UART_ERRORS_H
#include <stdint.h>

namespace kilo {

struct UartErrors {
  // The kinds, as Circle's SERIAL_ERROR_* (circle/serial.h); 0: any other code.
  enum Kind : uint32_t { kOther = 0, kBreak = 1, kOverrun = 2, kFraming = 3, kParity = 4, kKinds = 5 };

  uint32_t kind[kKinds] = {};
  uint32_t ring_full = 0;  // overruns reported while the ring was full: the loop read too late
  uint32_t fill_peak = 0;  // the most bytes waiting at a read since take_peak()
  uint32_t fill_max = 0;   // ... since the start

  // A read: fill bytes were waiting in a ring of cap bytes (it holds cap - 1), and the driver returned
  // result (negative: -kind, a line error reported once and cleared; the data still queued).
  void read(int32_t result, uint32_t fill, uint32_t cap) {
    if (fill > fill_peak) fill_peak = fill;
    if (fill > fill_max) fill_max = fill;
    if (result >= 0) return;
    uint32_t k = (uint32_t)-result;
    if (k >= kKinds) k = kOther;
    kind[k]++;
    if (k == kOverrun && cap != 0 && fill >= cap - 1) ring_full++;
  }

  uint32_t total() const { return kind[0] + kind[1] + kind[2] + kind[3] + kind[4]; }
  uint32_t overruns() const { return kind[kOverrun]; }
  uint32_t fifo_overruns() const { return kind[kOverrun] - ring_full; }

  // True when there were errors since the last call: once a stats period, to report them.
  bool grew() {
    uint32_t t = total();
    bool g = t != reported_;
    reported_ = t;
    return g;
  }
  // The peak fill since the last call, and a new period starts.
  uint32_t take_peak() {
    uint32_t p = fill_peak;
    fill_peak = 0;
    return p;
  }

 private:
  uint32_t reported_ = 0;
};

}  // namespace kilo

#endif
