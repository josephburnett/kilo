// The camera (mind/camera/): the buffers against a receiver made of code that takes each frame's address when
// the frame starts, as the Pi's does; the packing; the state; and the host channel's CAMERA_* with a camera that
// sends a test pattern (made_pictures.h): status, the newest frame, the next after a seq, the chunks, no camera,
// a frame replaced while it is sent, a client that leaves or stops reading.
#include <cstdlib>
#include <cstring>
#include <vector>
#include "camera/camera.h"
#include "camera/frames.h"
#include "net/host_server.h"
#include "made_pictures.h"
#include "tests/check.h"
#include "tests/fake_net.h"
#include "tests/fakes.h"
#include "tests/host_rig.h"
#include "tests/mind_rig.h"
#include "util/logring.h"

using namespace kilo;
using camera::FrameKeeper;

namespace {

// ---- the buffers ----------------------------------------------------------------------------

// The receiver and its interrupt handler as src/camera.cpp has them, a "frame" being one number written into
// a buffer in two halves: a torn frame has two numbers.
struct Receiver {
  struct Buffer {
    uint32_t a = 0, b = 0;
  };
  FrameKeeper keeper;
  Buffer mem[FrameKeeper::kBuffers];
  int address = FrameKeeper::kNone;  // the register
  int taken = FrameKeeper::kNone;    // what the running frame is written to
  uint32_t n = 0;                    // frames sent

  void offer() {
    if (keeper.promised() == FrameKeeper::kNone) address = keeper.frame_start();
  }
  // One frame; which of its interrupts the handler gets to see (it always sees the end).
  void frame(bool see_start = true, bool see_line = true, bool whole = true) {
    n++;
    taken = address;
    if (taken >= 0) mem[taken].a = n;
    if (see_start) {
      if (keeper.promised() == FrameKeeper::kNone) address = FrameKeeper::kNone;
      offer();
    }
    if (see_line) offer();
    if (taken >= 0 && whole) mem[taken].b = n;
    bool promised = keeper.promised() != FrameKeeper::kNone;
    keeper.frame_end(whole, n * 1000u);
    if (!promised) address = FrameKeeper::kNone;
  }
};

void test_buffers() {
  Receiver r;
  CHECK(r.keeper.hold(0) == FrameKeeper::kNone && r.keeper.latest_seq() == 0);
  r.frame();  // goes nowhere: no address was there when it started
  CHECK(r.keeper.latest_seq() == 0 && r.keeper.dropped() == 0);
  r.frame();
  CHECKF(r.keeper.latest_seq() == 2 && r.keeper.first_us() == 2000 && r.keeper.frames() == 1, "the second frame is whole");
  int a = r.keeper.hold(0);
  CHECK(a >= 0 && r.mem[a].a == 2 && r.mem[a].b == 2 && r.keeper.seq(a) == 2 && r.keeper.t_us(a) == 2000);
  CHECKF(r.keeper.hold(2) == FrameKeeper::kNone, "nothing after 2 yet");
  for (int i = 0; i < 100; i++) r.frame();
  CHECKF(r.mem[a].a == 2 && r.mem[a].b == 2, "a held frame stays as it was for 100 frames");
  CHECKF(r.keeper.frames() == 101 && r.keeper.dropped() == 0, "and none is lost meanwhile");
  int b = r.keeper.hold(2);
  CHECK(b >= 0 && b != a && r.mem[b].a == 102);
  r.frame();
  CHECKF(r.keeper.hold(0) == FrameKeeper::kNone, "a third hold is refused");
  r.keeper.release(a);
  int c = r.keeper.hold(0);
  CHECK(c >= 0 && r.mem[c].a == 103);
  r.keeper.release(b);
  r.keeper.release(b);  // twice does no harm
  r.keeper.release(c);
  r.keeper.release(FrameKeeper::kNone);
}

void test_short_frames() {
  Receiver r;
  for (int i = 0; i < 3; i++) r.frame();
  r.frame(true, true, false);
  CHECKF(r.keeper.latest_seq() == 3 && r.keeper.broken() == 1, "a short frame is never the newest");
  r.frame();
  CHECK(r.keeper.latest_seq() == 5 && r.keeper.frames() == 3);
}

// Interrupts missed at random, holds taken and released at random: a held frame is always one whole frame.
void test_never_tears() {
  std::srand(7);
  Receiver r;
  struct Held {
    int buffer;
    uint32_t n;
  };
  std::vector<Held> held;
  uint32_t last = 0, holds = 0;
  for (int i = 0; i < 200000; i++) {
    r.frame(std::rand() % 8 != 0, std::rand() % 8 != 0, std::rand() % 16 != 0);
    if (std::rand() % 3 == 0) {
      int b = r.keeper.hold(last);
      if (b >= 0) {
        CHECKF(r.mem[b].a == r.keeper.seq(b) && r.mem[b].b == r.mem[b].a, "frame %u: buffer %d has %u, %u",
               (unsigned)r.keeper.seq(b), b, (unsigned)r.mem[b].a, (unsigned)r.mem[b].b);
        CHECK(r.keeper.seq(b) > last);
        last = r.keeper.seq(b);
        held.push_back({b, last});
        holds++;
      }
    }
    for (const Held& h : held) CHECK(r.mem[h.buffer].a == h.n && r.mem[h.buffer].b == h.n);
    if (!held.empty() && std::rand() % 4 == 0) {
      size_t k = (size_t)std::rand() % held.size();
      r.keeper.release(held[k].buffer);
      held.erase(held.begin() + (long)k);
    }
  }
  CHECKF(holds > 20000, "%u holds", (unsigned)holds);
  CHECK(r.keeper.frames() + r.keeper.broken() + r.keeper.dropped() <= r.n);
}

// ---- the packing and the state -----------------------------------------------------------------

std::vector<uint16_t> unpack(const std::vector<uint8_t>& p) {
  std::vector<uint16_t> out;
  for (size_t i = 0; i + 5 <= p.size(); i += 5)
    for (int k = 0; k < 4; k++) out.push_back((uint16_t)(p[i + (size_t)k] << 2 | (p[i + 4] >> (2 * k) & 3)));
  return out;
}

void test_pack() {
  constexpr uint32_t kW = 8, kH = 3, kStride = 11;  // rows with something else between them
  std::vector<uint16_t> px(kStride * kH, 0xFFFF);
  for (uint32_t y = 0; y < kH; y++)
    for (uint32_t x = 0; x < kW; x++) px[y * kStride + x] = (uint16_t)((y * 397 + x * 131) & 1023);
  camera::Frame f;
  f.pixels = px.data();
  f.stride = kStride;
  f.width = kW;
  f.height = kH;
  CHECK(camera::packed_bytes(f) == 30);
  std::vector<uint8_t> whole(30), parts(30);
  camera::pack(f, 0, whole.data(), 30);
  camera::pack(f, 0, parts.data(), 5);
  camera::pack(f, 5, parts.data() + 5, 15);  // over the end of a row
  camera::pack(f, 20, parts.data() + 20, 10);
  CHECK(whole == parts);
  std::vector<uint16_t> back = unpack(whole);
  for (uint32_t y = 0; y < kH; y++)
    for (uint32_t x = 0; x < kW; x++) CHECK(back[y * kW + x] == px[y * kStride + x]);
}

constexpr uint32_t kQuietMs = 2000;

void test_state() {
  camera::State s;
  camera::Counters c;
  kilo_now_camera_t absent = {};
  absent.error = KILO_CAMERA_ERROR_NO_ANSWER;
  CHECKF(s.step(absent, c, 1, kQuietMs), "the first look is a change");
  CHECK(!s.step(absent, c, 90000000, kQuietMs) && s.now().state == KILO_CAMERA_STATE_ABSENT);
  camera::State t;
  kilo_now_camera_t f = {};
  f.state = KILO_CAMERA_STATE_STARTING;
  c.started_us = 1000000;
  CHECK(t.step(f, c, 1100000, kQuietMs) && t.now().state == KILO_CAMERA_STATE_STARTING);
  c.t_us = 1200000;
  CHECK(t.step(f, c, 1300000, kQuietMs) && t.now().state == KILO_CAMERA_STATE_CAPTURING);
  uint64_t quiet = c.t_us + kQuietMs * 1000u;
  CHECK(!t.step(f, c, quiet, kQuietMs));
  CHECK(t.step(f, c, quiet + 1, kQuietMs) && t.now().state == KILO_CAMERA_STATE_FAILED &&
        t.now().error == KILO_CAMERA_ERROR_NO_FRAMES);
  c.t_us = quiet + 2;
  CHECK(t.step(f, c, quiet + 3, kQuietMs) && t.now().state == KILO_CAMERA_STATE_CAPTURING && t.now().error == 0);
}

// ---- over the host channel ------------------------------------------------------------------------

struct Rig {
  FakeSerial serial;
  FakeClock clock;
  CaptureLog capture;
  LogRing ring{clock, &capture};
  SerialLink link{serial, clock, ring};
  FakeListener listener;
  FakeRandom random;
  HostServer server{listener, link, clock, ring, ring, 1};
  made::MadeCamera cam;
  camera::State now;

  explicit Rig(bool present = true, bool attach = true) : cam(clock, present) {
    link.connect();
    use_test_keys(server, random);
    if (attach) server.attach_camera(cam, now);
    look();
  }
  void look() {
    camera::Counters c;
    cam.counters(&c);
    now.step(cam.found(), c, clock.now_us(), kQuietMs);
  }
  void pass() {
    link.mark_alive();
    look();
    server.poll();
    link.poll();
    server.collect();
  }
  void run_ms(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t++) {
      clock.advance_ms(1);
      pass();
    }
  }
  FakeConn& connect(int32_t slot) {
    return connect_client(listener, slot, [this] { pass(); });
  }
};

struct Got {
  int code = -1;  // a RESULT's
  bool answered = false;
  kilo_host_camera_frame_t head = {};
  std::vector<uint8_t> data;
  uint32_t chunks = 0;
};

void take(FakeConn& a, Got& g) {
  for (const HostFrame& f : a.take()) {
    if (f.type == KILO_HOST_MSG_RESULT) g.code = f.payload[1];
    if (f.type == KILO_HOST_MSG_CAMERA_FRAME) {
      CHECK(f.len == sizeof g.head && !g.answered);
      std::memcpy(&g.head, f.payload, sizeof g.head);
      g.answered = true;
    }
    if (f.type == KILO_HOST_MSG_CAMERA_DATA) {
      uint32_t seq, off;
      std::memcpy(&seq, f.payload, 4);
      std::memcpy(&off, f.payload + 4, 4);
      CHECKF(g.answered && seq == g.head.seq && off == g.data.size(), "chunk %u of frame %u at %u", (unsigned)g.chunks,
             (unsigned)seq, (unsigned)off);
      CHECK((f.len - 8) % 5 == 0);
      g.data.insert(g.data.end(), f.payload + 8, f.payload + f.len);
      g.chunks++;
    }
  }
}

void ask(FakeConn& a, uint32_t after, uint8_t seq = 9) { a.send(KILO_HOST_MSG_CAMERA_FETCH, seq, &after, sizeof after); }

Got fetch(Rig& r, FakeConn& a, uint32_t after) {
  Got g;
  ask(a, after);
  for (int ms = 0; ms < 3000; ms++) {
    r.run_ms(1);
    take(a, g);
    if (g.code >= 0 || (g.answered && g.data.size() >= g.head.bytes)) break;
  }
  return g;
}

void check_pattern(const Got& g) {
  CHECK(g.head.result == KILO_CAMERA_FETCH_RESULT_OK && g.head.format == KILO_CAMERA_FORMAT_GBRG10P);
  CHECK(g.head.width == 640 && g.head.height == 480 && g.head.bytes == 384000 && g.data.size() == 384000);
  std::vector<uint16_t> px = unpack(g.data);
  uint32_t wrong = 0;
  for (uint32_t y = 0; y < 480; y++)
    for (uint32_t x = 0; x < 640; x++) wrong += px[y * 640 + x] != made::pattern(x, y, g.head.seq);
  CHECKF(wrong == 0, "frame %u: %u pixels are not its own", (unsigned)g.head.seq, (unsigned)wrong);
}

kilo_host_camera_status_t status(Rig& r, FakeConn& a) {
  kilo_host_camera_status_t s = {};
  a.send(KILO_HOST_MSG_CAMERA_REQ, 3);
  r.run_ms(3);
  bool got = false;
  for (const HostFrame& f : a.take())
    if (f.type == KILO_HOST_MSG_CAMERA_STATUS && f.seq == 3 && f.len == sizeof s) {
      std::memcpy(&s, f.payload, sizeof s);
      got = true;
    }
  CHECKF(got, "no CAMERA_STATUS");
  return s;
}

void test_status_and_frames() {
  Rig r;
  FakeConn& a = r.connect(0);
  Got g;
  ask(a, 0);
  r.run_ms(3);
  take(a, g);
  CHECKF(g.answered && g.head.result == KILO_CAMERA_FETCH_RESULT_NOT_YET && g.head.bytes == 0, "nothing captured yet");
  r.run_ms(500);
  kilo_host_camera_status_t s = status(r, a);
  CHECK(s.now.state == KILO_CAMERA_STATE_CAPTURING && s.now.sensor == 0x5647 && s.now.width == 640 && s.now.fps == 15);
  CHECKF(s.seq == 7 && s.frames == 7 && s.first_ms > 0 && s.frame_ms >= s.first_ms && s.clock_ms >= s.frame_ms,
         "seq %u, first %u ms, last %u ms, now %u ms", (unsigned)s.seq, (unsigned)s.first_ms, (unsigned)s.frame_ms,
         (unsigned)s.clock_ms);
  g = fetch(r, a, 0);
  check_pattern(g);
  CHECKF(g.head.seq == 7, "the newest: %u", (unsigned)g.head.seq);
  CHECKF(g.chunks == 1670 && g.data.size() % KILO_HOST_CAMERA_CHUNK_MAX == 130, "%u chunks", (unsigned)g.chunks);
  CHECK(r.cam.held == 0);
  CHECK((((uint64_t)g.head.t_us_hi << 32) | g.head.t_us_lo) != 0);
  // the next after the last seq, again and again: each once, in order
  uint32_t last = g.head.seq;
  for (int k = 0; k < 4; k++) {
    do {
      g = fetch(r, a, last);
    } while (g.head.result == KILO_CAMERA_FETCH_RESULT_NOT_YET);
    check_pattern(g);
    CHECK(g.head.seq > last);
    last = g.head.seq;
  }
  g = fetch(r, a, 0xFFFFFF);
  CHECK(g.answered && g.head.result == KILO_CAMERA_FETCH_RESULT_NOT_YET && r.cam.held == 0);
}

// Newer frames come while one is sent: what arrives is still all of the one announced (check_pattern:
// the blue of every pixel is the seq's). The other client waits its turn; the status still answers.
void test_one_at_a_time() {
  Rig r;
  FakeConn& a = r.connect(0);
  FakeConn& b = r.connect(1);
  r.run_ms(200);
  Got g, h;
  ask(a, 0);
  r.run_ms(100);  // a frame takes 209 passes of 1 ms
  take(a, g);
  CHECK(g.answered && g.data.size() < g.head.bytes && r.cam.held == 1);
  h = fetch(r, b, 0);
  CHECKF(h.code == KILO_HOST_RESULT_CODE_BUSY, "code %d", h.code);
  CHECKF(status(r, b).seq > g.head.seq, "frames go on while one is sent");
  for (int ms = 0; ms < 3000 && g.data.size() < g.head.bytes; ms++) {
    r.run_ms(1);
    take(a, g);
  }
  check_pattern(g);
  CHECK(r.cam.held == 0);
  h = fetch(r, b, 0);
  check_pattern(h);
  // a new fetch ends the one before, whose chunks already on the way come first
  ask(a, 0, 20);
  r.run_ms(20);
  take(a, g = Got());
  uint32_t first = g.head.seq;
  CHECK(g.answered && !g.data.empty() && g.data.size() < g.head.bytes);
  r.run_ms(100);  // still under way
  ask(a, first, 21);
  uint32_t heads = 0, seq = 0;
  size_t bytes = 0;
  for (int ms = 0; ms < 3000; ms++) {
    r.run_ms(1);
    for (const HostFrame& f : a.take()) {
      if (f.type == KILO_HOST_MSG_CAMERA_FRAME && f.seq == 21) {
        kilo_host_camera_frame_t head;
        std::memcpy(&head, f.payload, sizeof head);
        seq = head.seq;
        heads++;
      } else if (f.type == KILO_HOST_MSG_CAMERA_DATA) {
        uint32_t s;
        std::memcpy(&s, f.payload, 4);
        CHECK(s == (heads != 0 ? seq : first));
        if (heads != 0) bytes += f.len - 8u;
      }
    }
  }
  CHECKF(heads == 1 && seq > first && bytes == 384000, "%u answers, %u then %u, %u B", (unsigned)heads, (unsigned)first,
         (unsigned)seq, (unsigned)bytes);
}

void test_client_gone_or_stuck() {
  Rig r;
  FakeConn& a = r.connect(0);
  FakeConn& b = r.connect(1);
  r.run_ms(200);
  ask(a, 0);
  r.run_ms(20);
  CHECK(r.cam.held == 1);
  a.peer_closed = true;
  r.run_ms(5);
  CHECKF(r.cam.held == 0, "its frame is let go with it");
  ask(b, 0);
  r.run_ms(2);
  b.write_room = 0;  // it stops reading
  r.run_ms(4900);
  CHECK(r.cam.held == 1 && b.open);
  r.run_ms(200);
  CHECKF(r.cam.held == 0 && !b.open, "closed after 5 s of taking nothing");
  FakeConn& c = r.connect(2);
  check_pattern(fetch(r, c, 0));
}

void test_no_camera() {
  {
    Rig r(false);
    FakeConn& a = r.connect(0);
    r.run_ms(3000);
    kilo_host_camera_status_t s = status(r, a);
    CHECK(s.now.state == KILO_CAMERA_STATE_ABSENT && s.seq == 0 && s.frames == 0);
    Got g = fetch(r, a, 0);  // (it never completes: no bytes follow)
    CHECK(g.answered && g.head.result == KILO_CAMERA_FETCH_RESULT_NO_CAMERA && g.data.empty());
  }
  {
    Rig r(false, false);
    FakeConn& a = r.connect(0);
    CHECK(fetch(r, a, 0).code == KILO_HOST_RESULT_CODE_UNSUPPORTED);
  }
  {
    Rig r;  // it stops sending: no old frame is passed off as a new one
    FakeConn& a = r.connect(0);
    r.run_ms(500);
    r.cam.silent = true;
    r.run_ms(2200);
    CHECK(status(r, a).now.error == KILO_CAMERA_ERROR_NO_FRAMES);
    CHECK(fetch(r, a, 0).head.result == KILO_CAMERA_FETCH_RESULT_NO_CAMERA);
  }
}

// ---- in the Mind ------------------------------------------------------------------------------------

struct CameraRig : MindRig {
  made::MadeCamera cam;
  explicit CameraRig(bool present) : MindRig(remote_cfg()), cam(body.clock, present) {
    attach_recorder();
    mind.attach_camera(cam);
  }
  // The CAMERA records so far.
  std::vector<kilo_now_camera_t> records() {
    std::vector<kilo_now_camera_t> out;
    const record::FlightStore& f = mind.recorder().flight();
    for (uint32_t s = f.first_seq(); s < f.next_seq(); s++) {
      const uint8_t* b = f.block(s);
      for (uint32_t at = sizeof(kilo_record_block_header_t); at + sizeof(kilo_walk_record_header_t) <= f.used(s);) {
        kilo_walk_record_header_t h;
        std::memcpy(&h, b + at, sizeof h);
        at += (uint32_t)sizeof h;
        if (h.kind == KILO_WALK_RECORD_CAMERA) {
          CHECK(h.len == sizeof(kilo_now_camera_t));
          kilo_now_camera_t n;
          std::memcpy(&n, b + at, sizeof n);
          out.push_back(n);
        }
        at += h.len;
      }
    }
    return out;
  }
  int lines(const char* part) {
    int n = 0;
    for (const auto& l : log.lines) n += l.find(part) != std::string::npos;
    return n;
  }
};

void test_mind() {
  CameraRig r(true);
  r.start(1000);
  std::vector<kilo_now_camera_t> rec = r.records();
  CHECKF(rec.size() == 2 && rec[0].state == KILO_CAMERA_STATE_STARTING && rec[1].state == KILO_CAMERA_STATE_CAPTURING,
         "%u records", (unsigned)rec.size());
  CHECK(r.lines("camera: the first frame at") == 1);
  CHECK(r.mind.kilo().now.camera.now().state == KILO_CAMERA_STATE_CAPTURING);
  r.run_ms(5000);
  CHECKF(r.records().size() == 2, "nothing is recorded per frame");
  r.cam.silent = true;
  r.run_ms(2500);
  r.cam.silent = false;
  r.run_ms(500);
  rec = r.records();
  CHECK(rec.size() == 4 && rec[2].error == KILO_CAMERA_ERROR_NO_FRAMES && rec[3].state == KILO_CAMERA_STATE_CAPTURING);
  CHECK(r.lines("camera: no whole frame for 2000 ms") == 1 && r.lines("camera: frames again") == 1);
  CHECK(r.lines("camera: the first frame at") == 1);
  r.run_ms(60000);
  CHECKF(r.lines("the loop's longest pass this minute") >= 1, "the counters once a minute");
  CHECKF(r.lines("pass this minute") < 3 && r.records().size() == 4, "and no more than that");
}

void test_mind_without() {
  CameraRig r(false);
  r.start(3000);
  CHECK(r.records().size() == 1 && r.records()[0].state == KILO_CAMERA_STATE_ABSENT);
  CHECKF(r.lines("camera") == 0, "the platform's own warning is the only line");
}

}  // namespace

int main(int, char**) {
  test_buffers();
  test_short_frames();
  test_never_tears();
  test_pack();
  test_state();
  test_status_and_frames();
  test_one_at_a_time();
  test_client_gone_or_stuck();
  test_no_camera();
  test_mind();
  test_mind_without();
  return report("test_camera");
}
