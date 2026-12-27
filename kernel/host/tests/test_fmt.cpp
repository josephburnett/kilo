// util/fmt and util/log: the core's own printf, against the C library's
// for every case both define. util/line_hold: the screen's gate (the Pi
// kernel's CScreenHold), and the boot-20 overrun loop it ends.
#include <climits>
#include <cstdio>
#include <cstring>
#include <string>
#include "tests/check.h"
#include "tests/fakes.h"
#include "util/fmt.h"
#include "util/line_hold.h"
#include "util/log.h"

using namespace kilo;

namespace {

// A screen: what reached it, and (the boot-20 fault) an overrun for every write while the body talks.
struct FakeScreen : LineOut {
  std::string text;
  int writes = 0;
  bool body_talking = false;
  int overruns = 0;
  void out(const char* p, uint32_t n) override {
    text.append(p, n);
    writes++;
    if (body_talking) overruns++;
  }
};

struct Gate : LineGate {
  char buf[64];
  explicit Gate(LineOut& o) : LineGate(buf, sizeof buf, o) {}
};

// LineHold: whole texts or none, a line at a time, wrapping round its ring.
void test_line_hold() {
  char buf[16];
  LineHold h(buf, sizeof buf);
  char out[32];
  CHECK(h.empty() && h.take_line(out, sizeof out) == 0 && h.free_bytes() == 15);
  CHECK(h.put("ab\n", 3) && h.put("cde\nf", 5));
  CHECK(!h.put("0123456789", 10) && h.dropped_puts() == 1 && h.dropped_bytes() == 10);  // 7 free: not cut
  uint32_t n = h.take_line(out, sizeof out);
  CHECK(n == 3 && std::memcmp(out, "ab\n", 3) == 0);
  n = h.take_line(out, sizeof out);
  CHECK(n == 4 && std::memcmp(out, "cde\n", 4) == 0);
  CHECK(h.put("0123456789\n", 11));  // wraps round the end of the ring
  n = h.take_line(out, 4);           // capped: a long line comes out in pieces
  CHECK(n == 4 && std::memcmp(out, "f012", 4) == 0);
  n = h.take_line(out, sizeof out);
  CHECK(n == 8 && std::memcmp(out, "3456789\n", 8) == 0 && h.empty() && h.puts() == 3);
}

// LineGate: shut, nothing reaches the output; open, held lines go out one a release, in order, and new
// text goes straight through only once nothing is held; a panic goes out at once, the held text first.
void test_line_gate() {
  FakeScreen screen;
  Gate g(screen);
  g.write("boot\n", 5);
  CHECK(screen.text == "boot\n");  // open from the start
  g.set_open(false);
  g.write("one\n", 4);
  g.write("two\n", 4);
  g.release();
  CHECK(screen.text == "boot\n" && g.held() == 2);
  g.set_open(true);
  g.write("three\n", 6);  // held: two lines are still waiting
  g.release();
  CHECK(screen.text == "boot\none\n");
  g.release();
  g.release();
  CHECK(screen.text == "boot\none\ntwo\nthree\n" && g.empty());
  g.write("four\n", 5);
  CHECK(screen.text == "boot\none\ntwo\nthree\nfour\n");
  // Full: dropped whole and counted; the screen is told how many when it may be written again.
  screen.text.clear();
  g.set_open(false);
  for (int i = 0; i < 20; i++) g.write("0123456789\n", 11);
  CHECKF(g.dropped() == 15 && screen.text.empty(), "%u", (unsigned)g.dropped());  // 63 bytes hold 5
  g.set_open(true);
  g.release();
  CHECK(screen.text == "kilo: 15 lines were not shown here (the body link was up); the log has them\n");
  for (int i = 0; i < 5; i++) g.release();
  CHECK(g.empty());
  // A panic, the gate shut: out now, after what was held.
  screen.text.clear();
  g.set_open(false);
  g.write("held\n", 5);
  g.write("\x1b[1mpanic\x1b[0m\n", 14);
  CHECK(screen.text == "held\n\x1b[1mpanic\x1b[0m\n");
}

// Boot 20's loop, on the gate's own code: a warning on the screen while the body talks costs an overrun;
// the once-a-second line-errors report is a warning when the count grew. With the gate open while the
// link is up (as before) one warning feeds itself every second; shut, the first warning costs nothing
// and the loop never starts. The held warning reaches the screen once the body is silent.
void test_overrun_loop() {
  for (int shut = 0; shut < 2; shut++) {
    FakeScreen screen;
    Gate g(screen);
    screen.body_talking = true;
    g.set_open(shut == 0);
    g.write("loop: a pass took 30 ms\n", 24);  // the card saver's warning
    int reported = 0, reports = 0;
    for (int second = 0; second < 60; second++) {
      for (int pass = 0; pass < 1000; pass++) g.release();
      if (screen.overruns != reported) {  // LogStats: the count grew, a warning
        reported = screen.overruns;
        reports++;
        char line[80];
        size_t n = format(line, sizeof line, "PL011 line errors: overrun %d\n", reported);
        g.write(line, (uint32_t)n);
      }
    }
    if (shut == 0)
      CHECKF(screen.overruns >= 59 && reports >= 59, "open gate: %d overruns, %d reports", screen.overruns,
             reports);  // it feeds itself
    else
      CHECKF(screen.overruns == 0 && reports == 0 && screen.writes == 0 && g.held() == 1, "shut gate: %d overruns",
             screen.overruns);
    screen.body_talking = false;
    g.set_open(true);
    g.release();
    // (the test's own line: what the gate lets through is text, worklist 180)
    CHECK(screen.text.find("loop: a pass took 30 ms") != std::string::npos);
  }
}

}  // namespace

// kilo::format and snprintf must agree on fmt with these arguments.
#define SAME(fmt, ...)                                                          \
  do {                                                                          \
    char a[64], b[64];                                                          \
    size_t n = format(a, sizeof a, fmt, __VA_ARGS__);                           \
    std::snprintf(b, sizeof b, fmt, __VA_ARGS__);                               \
    CHECKF(std::strcmp(a, b) == 0 && n == std::strlen(b), "%s: \"%s\" != \"%s\"", fmt, a, b); \
  } while (0)

int main() {
  SAME("%d", 0);
  SAME("%d", 42);
  SAME("%d", -42);
  SAME("%d", INT_MAX);
  SAME("%d", INT_MIN);
  SAME("%u", 0u);
  SAME("%u", UINT_MAX);
  SAME("%x", 0xBEEFu);
  SAME("%08x", 0x45524F43u);
  SAME("%x", 0u);
  SAME("%5d", 42);
  SAME("%5d", -42);
  SAME("%05d", -42);
  SAME("%03u", 7u);
  SAME("%2d", 12345);
  SAME("%s", "hello");
  SAME("%8s|", "ab");
  SAME("%c%c", 'o', 'k');
  SAME("%3c", 'x');
  SAME("100%% %s", "done");
  SAME("HELLO proto %u.%u build %08x reset %s epoch %u%s", 2u, 0u, 0xdeadbeefu, "COLD", 3u, "");

  char buf[64];
  // A null string, an unknown conversion, a trailing '%'. The formats are
  // not literals: GCC's format check would reject these at compile time.
  const char* volatile null_str = nullptr;  // volatile: GCC would see the null
  const char* unknown = "a%qb";
  const char* trailing = "end%";
  format(buf, sizeof buf, "%s", null_str);
  CHECK(std::strcmp(buf, "(null)") == 0);
  format(buf, sizeof buf, unknown, 1);
  CHECKF(std::strcmp(buf, "a?b") == 0, "%s", buf);
  format(buf, sizeof buf, trailing, 0);
  CHECKF(std::strcmp(buf, "end") == 0, "%s", buf);

  // cut to fit, always terminated
  char small[6];
  size_t n = format(small, sizeof small, "%s", "abcdefgh");
  CHECKF(n == 5 && std::strcmp(small, "abcde") == 0, "%zu %s", n, small);
  char one[1] = {'x'};
  CHECK(format(one, sizeof one, "%d", 123) == 0 && one[0] == '\0');
  char two[2];
  format(two, sizeof two, "%05d", -1);
  CHECK(std::strcmp(two, "-") == 0);

  // format_fixed: a scaled integer with its sign in front, never in the
  // decimals (the remote's and the walker's speeds once printed -55 as "-5.-5")
  struct Fixed {
    int32_t n;
    int decimals;
    bool plus;
    const char* want;
  };
  const Fixed fixed[] = {
      {556, 1, false, "55.6"},   {-556, 1, false, "-55.6"}, {-5, 1, false, "-0.5"},  {0, 1, false, "0.0"},
      {850, 2, false, "8.50"},   {-7, 2, false, "-0.07"},   {136, 2, true, "+1.36"}, {0, 2, true, "+0.00"},
      {-136, 2, true, "-1.36"},  {1234, 3, false, "1.234"}, {-1, 3, false, "-0.001"},
      {INT_MIN, 1, false, "-214748364.8"},
  };
  for (const Fixed& f : fixed) {
    size_t len = format_fixed(buf, sizeof buf, f.n, f.decimals, f.plus);
    CHECKF(std::strcmp(buf, f.want) == 0 && len == std::strlen(f.want), "%d/%d: \"%s\" != \"%s\"", (int)f.n,
           f.decimals, buf, f.want);
  }

  // logf: one line per call, cut at kLogLineMax - 1
  CaptureLog log;
  logf(log, LogLevel::Warn, "x=%d", 5);
  CHECK(log.lines.size() == 1 && log.lines[0] == "x=5");
  char longs[400];
  std::memset(longs, 'a', sizeof longs - 1);
  longs[sizeof longs - 1] = '\0';
  logf(log, LogLevel::Info, "%s", longs);
  CHECKF(log.lines[1].size() == kLogLineMax - 1, "%zu", log.lines[1].size());
  test_line_hold();
  test_line_gate();
  test_overrun_loop();
  return report("fmt");
}
