// line_hold: log text held back from an output that must not be written
// now, and let out a line at a time when it may. The Pi kernel puts it in
// front of the HDMI screen (kernel/src/seams.h CScreenHold): a line on the
// screen scrolls the whole frame buffer, and on boot 20 each one written
// while the body was talking cost a PL011 overrun (2-5 lost TELEMETRY
// frames), so while the body link is up the screen gets nothing and the
// text waits here (every line is in the RAM log and on the card anyway).
//
//   LineHold h(buf, sizeof buf);
//   h.put(text, n);                 // false: no room, the text is dropped (counted)
//   n = h.take_line(out, sizeof out);  // the oldest line, its '\n' included; 0: nothing held
//
// Text is taken whole or not at all, so a line is never cut in two. Not
// safe against a writer in an interrupt: the caller locks.
#ifndef KILO_MIND_UTIL_LINE_HOLD_H
#define KILO_MIND_UTIL_LINE_HOLD_H
#include <stdint.h>

namespace kilo {

class LineHold {
 public:
  // buf: the storage, cap bytes (the ring holds cap - 1).
  LineHold(char* buf, uint32_t cap) : buf_(buf), cap_(cap) {}

  // n bytes of text, all of them or none: false (dropped_puts() counts it) when they do not fit.
  bool put(const char* p, uint32_t n) {
    if (n == 0) return true;
    if (n > free_bytes()) {
      dropped_puts_++;
      dropped_bytes_ += n;
      return false;
    }
    for (uint32_t i = 0; i < n; i++) {
      buf_[in_] = p[i];
      in_ = in_ + 1 == cap_ ? 0 : in_ + 1;
    }
    puts_++;
    return true;
  }

  // The oldest held line, up to and including its '\n' (or all that is held, if no '\n' is), at most cap
  // bytes, into out (not null-terminated): its length; 0 when nothing is held.
  uint32_t take_line(char* out, uint32_t cap) {
    uint32_t n = 0;
    while (out_ != in_ && n < cap) {
      char c = buf_[out_];
      out_ = out_ + 1 == cap_ ? 0 : out_ + 1;
      out[n++] = c;
      if (c == '\n') break;
    }
    return n;
  }

  bool empty() const { return in_ == out_; }
  uint32_t held_bytes() const { return in_ >= out_ ? in_ - out_ : cap_ - out_ + in_; }
  uint32_t free_bytes() const { return cap_ - 1 - held_bytes(); }
  uint32_t puts() const { return puts_; }                    // texts held
  uint32_t dropped_puts() const { return dropped_puts_; }    // texts that did not fit
  uint32_t dropped_bytes() const { return dropped_bytes_; }

 private:
  char* buf_;
  uint32_t cap_;
  uint32_t in_ = 0, out_ = 0;
  uint32_t puts_ = 0, dropped_puts_ = 0, dropped_bytes_ = 0;
};

// Where a gate's text goes (the screen).
class LineOut {
 public:
  virtual void out(const char* p, uint32_t n) = 0;

 protected:
  ~LineOut() = default;
};

// A LineHold with a gate in front of an output: while the gate is shut nothing reaches the output, the text
// is held; while it is open, release() lets one held line out a call, and new text goes straight through
// once none is held (so the order is kept). A panic (urgent()) goes out at once, all that is held first.
// lock()/unlock(): the platform's lock around the ring (an interrupt-level lock on the Pi, where a driver
// may log from an interrupt); never held while the output is written.
class LineGate {
 public:
  LineGate(char* buf, uint32_t cap, LineOut& out) : hold_(buf, cap), out_(&out) {}
  void set_output(LineOut& out) { out_ = &out; }

  // Circle marks a panic line with "\x1b[1m" (CLogger::Write); the kernel stops after it.
  static bool urgent(const char* p, uint32_t n) {
    return n >= 4 && p[0] == '\x1b' && p[1] == '[' && p[2] == '1' && p[3] == 'm';
  }

  void write(const char* p, uint32_t n) {
    if (urgent(p, n)) {
      open_ = true;
      while (!hold_.empty() || dropped_said_ != hold_.dropped_puts()) release();
      out_->out(p, n);
      return;
    }
    lock();
    bool through = open_ && hold_.empty();
    if (!through) hold_.put(p, n);  // whole or not at all: dropped() counts it
    unlock();
    if (through) out_->out(p, n);
  }

  void set_open(bool open) { open_ = open; }
  bool is_open() const { return open_; }

  // While open: one held line out, or first a note of how many were dropped.
  void release() {
    if (!open_) return;
    uint32_t dropped = hold_.dropped_puts();
    if (dropped != dropped_said_) {
      char note[96];
      uint32_t n = dropped_note(note, sizeof note, dropped - dropped_said_);
      dropped_said_ = dropped;
      out_->out(note, n);
      return;
    }
    char line[256];
    lock();
    uint32_t n = hold_.take_line(line, sizeof line);
    unlock();
    if (n != 0) out_->out(line, n);
  }

  uint32_t held() const { return hold_.puts(); }             // texts held since the start
  uint32_t dropped() const { return hold_.dropped_puts(); }  // ... never shown: no room
  bool empty() const { return hold_.empty(); }

 protected:
  virtual void lock() {}
  virtual void unlock() {}
  ~LineGate() = default;

 private:
  // "kilo: N lines were not shown here (the body link was up); the log has them\n"
  static uint32_t dropped_note(char* out, uint32_t cap, uint32_t lines) {
    const char* a = "kilo: ";
    const char* b = " lines were not shown here (the body link was up); the log has them\n";
    char digits[11];
    uint32_t nd = 0;
    do {
      digits[nd++] = (char)('0' + lines % 10);
      lines /= 10;
    } while (lines != 0 && nd < sizeof digits);
    uint32_t n = 0;
    for (const char* c = a; *c != 0 && n < cap; c++) out[n++] = *c;
    while (nd != 0 && n < cap) out[n++] = digits[--nd];
    for (const char* c = b; *c != 0 && n < cap; c++) out[n++] = *c;
    return n;
  }

  LineHold hold_;
  LineOut* out_;
  volatile bool open_ = true;
  uint32_t dropped_said_ = 0;
};

}  // namespace kilo

#endif
