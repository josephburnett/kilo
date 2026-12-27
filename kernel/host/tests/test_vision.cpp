// The stages and the worker that runs them: the mechanism (a budget, an overrun, the skips, the timing record,
// each said), the first stages against cases worked out by hand, one whole picture in five seconds, the
// pictures in the flight recorder part by part, and what is dropped when there is no room: pictures, raw ones
// first, each counted, never a record of the body's.
#include <cstring>
#include <map>
#include <vector>
#include "camera/vision.h"
#include "flash/flasher.h"
#include "pattern_camera.h"
#include "record/saver.h"
#include "stream/stage.h"
#include "tests/blocks.h"
#include "tests/check.h"
#include "tests/fake_card.h"
#include "tests/mind_rig.h"

using namespace kilo;

namespace {

const state::Body& a_body() {
  static state::Body b(MindRig::kFreshPack);
  return b;
}

template <typename T>
T as(const std::string& s) {
  T t = {};
  CHECK(s.size() >= sizeof t);
  std::memcpy(&t, s.data(), std::min(s.size(), sizeof t));
  return t;
}

// ---- the mechanism -------------------------------------------------------------------------

FakeClock* g_clock;
uint64_t g_takes;  // what the test's stage takes

struct Twice {
  static constexpr uint8_t kId = KILO_STAGE_REDUCE;
  static constexpr uint32_t kBudgetUs = 1000;
  static constexpr bool kLoop = false;
  using Out = int;
  static void run(const state::Body&, const int& in, int* out) {
    g_clock->t += g_takes;
    *out = 2 * in;
  }
};

void test_runner() {
  FakeClock clock;
  g_clock = &clock;
  clock.t = 5000000000ull;  // past 32 bits
  static stream::Notes notes;
  stream::Runner run(clock, a_body(), notes);
  auto said = [&](uint8_t result, uint32_t seq, uint32_t took) {
    const stream::Note* n = notes.front();
    CHECK(n != nullptr);
    if (n == nullptr) return;
    CHECK(n->kind == KILO_WALK_RECORD_TIMING && n->len == sizeof(kilo_rec_timing_t));
    kilo_rec_timing_t t;
    std::memcpy(&t, n->data, sizeof t);
    CHECKF(t.stage == Twice::kId && t.result == result && t.seq == seq && t.took_us == took &&
               t.start_us == (uint32_t)(clock.t - took),
           "result %u seq %u took %u", t.result, (unsigned)t.seq, (unsigned)t.took_us);
    notes.pop();
    CHECK(notes.front() == nullptr);
  };
  int out = 0;
  uint64_t far = clock.t + 1000000000u;
  g_takes = 1000;
  CHECK(run.run<Twice>(1, far, &out, 21) && out == 42);
  said(KILO_STAGE_RESULT_RAN, 1, 1000);
  g_takes = 1001;
  CHECKF(run.run<Twice>(2, far, &out, 4) && out == 8, "over its budget its output is still good");
  said(KILO_STAGE_RESULT_OVERRAN, 2, 1001);
  CHECK(!run.run<Twice>(3, far, &out, 5) && out == 8);
  said(KILO_STAGE_RESULT_SKIPPED_OVER, 3, 0);
  g_takes = 10;
  CHECKF(run.run<Twice>(4, far, &out, 5) && out == 10, "tried again the time after");
  said(KILO_STAGE_RESULT_RAN, 4, 10);
  CHECK(!run.run<Twice>(5, clock.t + 999, &out, 6) && out == 10);
  said(KILO_STAGE_RESULT_SKIPPED_LATE, 5, 0);
  CHECK(run.run<Twice>(6, clock.t + 1000, &out, 6));
  said(KILO_STAGE_RESULT_RAN, 6, 10);
  CHECK(!run.run<Twice>(7, far, nullptr, 6));
  said(KILO_STAGE_RESULT_SKIPPED_FULL, 7, 0);
  for (int i = 0; i < 1000; i++) run.run<Twice>(8, far, &out, 6);
  for (uint32_t i = 0; i < 50; i++) notes.put(KILO_WALK_RECORD_FRAME, kilo_rec_frame_t{i, 0, 0});
  uint32_t kept = 0, lost = notes.lost(KILO_WALK_RECORD_TIMING);
  for (; notes.front() != nullptr; notes.pop()) kept++;
  CHECKF(kept > 0 && kept + lost == 1000, "%u kept, %u lost", (unsigned)kept, (unsigned)lost);
  CHECKF(notes.lost(KILO_WALK_RECORD_FRAME) == 50, "each kind is counted by itself");
}

void test_every() {
  stream::Every e(5000000);
  CHECK(e.due(7));
  e.took(7);
  CHECK(!e.due(5000006) && e.due(5000007));
  CHECKF(e.due(9000000), "due until it is taken");
  e.took(9000000);
  CHECK(!e.due(13999999) && e.due(14000000));
}

// ---- the stages ------------------------------------------------------------------------------

void test_reduce() {
  constexpr uint32_t kW = 26, kH = 17, kStride = 31, kB = camera::kBin;  // three squares and two, some left over
  std::vector<uint16_t> px(kStride * kH, 0xFFFF);
  auto at = [&](uint32_t x, uint32_t y) -> uint16_t& { return px[y * kStride + x]; };
  for (uint32_t y = 0; y < kH; y++)
    for (uint32_t x = 0; x < kW; x++) at(x, y) = 1023;
  for (uint32_t y = 0; y < kB; y++) {
    for (uint32_t x = 0; x < kB; x++) at(x, y) = 400;  // the first square: 400 / 4
    for (uint32_t x = kB; x < 2 * kB; x++)             // the second: green 200, blue 0, red 800: (200 + 200 + 0 + 800) / 4 / 4
      at(x, y) = (y & 1) == (x & 1) ? 200 : (y & 1) ? 800 : 0;
  }
  for (uint32_t y = kB; y < 2 * kB; y++)
    for (uint32_t x = 0; x < kB; x++) at(x, y) = 0;
  at(0, kB) = 255;  // one bright pixel in a dark square: 255 / 64 / 4 is under 1 ...
  at(kB, kB) = 0;   // ... and one dark one in a white square: 1023 * 63 / 64 / 4 = 251.75
  camera::Frame f;
  f.pixels = px.data();
  f.stride = kStride;
  f.width = kW;
  f.height = kH;
  f.seq = 9;
  static camera::Reduced r;
  camera::reduce(a_body(), f, &r);
  const uint8_t want[6] = {100, 75, 255, 0, 251, 255};
  CHECK(r.seq == 9 && r.width == 3 && r.height == 2);
  for (int i = 0; i < 6; i++) CHECKF(r.px[i] == want[i], "pixel %d is %u, not %u", i, r.px[i], want[i]);
  f.width = camera::kWidth + 4;
  camera::reduce(a_body(), f, &r);
  static camera::Packed p;
  camera::pack_raw(a_body(), f, &p);
  CHECKF(r.width == 0 && p.width == 0, "a frame that does not fit makes nothing");
}

// ---- in the Mind -------------------------------------------------------------------------------

struct Picture {
  kilo_rec_picture_t head;
  std::string data;
  uint32_t parts = 0;
};

struct VisionRig : MindRig {
  PatternCamera cam;
  camera::Vision vision;
  explicit VisionRig(uint32_t ram = 32u << 20) : MindRig(remote_cfg()), cam(body.clock, true), vision(body.clock, cam, mind.kilo().body) {
    attach_history();
    attach_recorder(ram);
    mind.attach_camera(cam);
    mind.attach_vision(vision, false);
  }
};

// The pictures of a kind by their frame, whole or not; every part follows the one before it.
std::map<uint32_t, Picture> pictures(const std::vector<Rec>& rs, uint8_t kind) {
  std::map<uint32_t, Picture> out;
  for (const Rec& r : rs) {
    if (r.kind != kind) continue;
    kilo_rec_picture_t h = as<kilo_rec_picture_t>(r.payload);
    Picture& p = out[h.seq];
    CHECKF(h.offset == p.data.size() && r.payload.size() - sizeof h <= KILO_HOST_RECORD_PICTURE_PART, "seq %u at %u",
           (unsigned)h.seq, (unsigned)h.offset);
    p.head = h;
    p.data += r.payload.substr(sizeof h);
    p.parts++;
  }
  return out;
}

void test_the_streams() {
  VisionRig r;
  r.start();
  r.run_ms(11000);
  std::vector<Rec> rs = ram_records(r.mind.recorder().flight());
  std::vector<uint32_t> frames;
  std::map<uint8_t, uint32_t> ran;
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_FRAME) {
      kilo_rec_frame_t f = as<kilo_rec_frame_t>(x.payload);
      CHECK(frames.empty() || f.seq == frames.back() + 1);
      uint64_t t = (uint64_t)f.t_us_hi << 32 | f.t_us_lo;
      CHECKF(t <= x.t_us && x.t_us - t <= 8000, "recorded %u us after it came", (unsigned)(x.t_us - t));
      frames.push_back(f.seq);
    } else if (x.kind == KILO_WALK_RECORD_TIMING) {
      kilo_rec_timing_t t = as<kilo_rec_timing_t>(x.payload);
      CHECK(t.result == KILO_STAGE_RESULT_RAN);
      ran[t.stage]++;
    }
    CHECK(x.kind != KILO_WALK_RECORD_SHED);
  }
  std::map<uint32_t, Picture> small = pictures(rs, KILO_WALK_RECORD_REDUCED), raw = pictures(rs, KILO_WALK_RECORD_RAW);
  CHECKF(frames.size() >= 160 && small.size() == frames.size() && raw.size() == 3, "%zu frames, %zu reduced, %zu raw",
         frames.size(), small.size(), raw.size());
  CHECK(ran[KILO_STAGE_REDUCE] == frames.size() && ran[KILO_STAGE_RAW_PACK] == raw.size());
  // each picture is its own frame's: made again here from the pattern
  std::vector<uint16_t> px((size_t)camera::kWidth * camera::kHeight);
  static camera::Reduced want_small;
  static camera::Packed want_raw;
  auto frame = [&](uint32_t seq) {
    for (uint32_t y = 0; y < camera::kHeight; y++)
      for (uint32_t x = 0; x < camera::kWidth; x++) px[y * camera::kWidth + x] = pattern_pixel(x, y, seq);
    camera::Frame f;
    f.pixels = px.data();
    f.stride = f.width = camera::kWidth;
    f.height = camera::kHeight;
    f.seq = seq;
    return f;
  };
  for (const auto& kv : small) {
    if (kv.first % 10 != 0 && kv.first != frames.back()) continue;
    camera::reduce(a_body(), frame(kv.first), &want_small);
    const Picture& p = kv.second;
    CHECK(p.head.format == KILO_CAMERA_FORMAT_GREY8 && p.head.flags == 0 && p.head.width == 80 && p.head.height == 60);
    CHECK(p.data.size() == 4800 && p.head.bytes == 4800 && std::memcmp(p.data.data(), want_small.px, 4800) == 0);
  }
  uint32_t last = 0;
  for (const auto& kv : raw) {
    const Picture& p = kv.second;
    if (last != 0) CHECKF(kv.first - last == 15 * KILO_HOST_CAMERA_RAW_EVERY_S, "%u after %u", (unsigned)kv.first, (unsigned)last);
    last = kv.first;
    camera::pack_raw(a_body(), frame(kv.first), &want_raw);
    CHECK(p.head.format == KILO_CAMERA_FORMAT_GBRG10P && p.head.width == 640 && p.head.height == 480 && p.parts == 48);
    CHECK(p.data.size() == sizeof want_raw.data && std::memcmp(p.data.data(), want_raw.data, p.data.size()) == 0);
  }
  CHECKF(r.vision.reduced(0) != nullptr && r.vision.reduced(0)->seq == frames.back() &&
             r.vision.reduced(1)->seq == frames.back() - 1, "the last ones stay for the next stages");
  char line[256];
  r.mind.metric_line(r.mind.metric_lines() - 1, line, 204);
  CHECKF(std::strstr(line, "stages: frames=") == line && std::strstr(line, " REDUCE=") && std::strstr(line, " shed_raw=0"),
         "%s", line);
  // a closed worker takes nothing more
  r.vision.close();
  size_t before = ram_records(r.mind.recorder().flight()).size();
  uint32_t seen = r.vision.ledger().frames();
  r.run_ms(1000);
  CHECK(r.vision.idle() && r.vision.ledger().frames() == seen && ram_records(r.mind.recorder().flight()).size() > before);
}

// A flash has the UART for seconds and the body is silent; the worker goes on, and the loop goes on taking what
// it makes: every frame, every timing, every picture.
void test_while_the_board_is_flashed() {
  VisionRig r;
  struct NoGpio final : Gpio {
    void reset_assert() override {}
    void reset_release() override {}
  } gpio;
  Flasher flasher(r.body.serial, r.body.clock, gpio, r.mind.link(), r.log);
  static FlashImage image;
  const uint8_t code[128] = {1};
  CHECK(image.load_from(Manifest{7, sizeof code, crc32(code, sizeof code)}, code, sizeof code) == KILO_FLASH_ERROR_NONE);
  r.mind.host().attach_flasher(flasher, image);
  r.start();
  CHECK(flasher.start(image, false) && r.mind.host().link_paused());
  r.run_ms(12000);  // (nobody answers, and without a laptop's channel nobody polls it: it holds the UART)
  CHECK(r.mind.host().link_paused());
  std::vector<Rec> rs = ram_records(r.mind.recorder().flight());
  uint32_t frames = 0, last = 0, timings = 0;
  for (const Rec& x : rs) {
    CHECK(x.kind != KILO_WALK_RECORD_SHED);
    timings += x.kind == KILO_WALK_RECORD_TIMING;
    if (x.kind != KILO_WALK_RECORD_FRAME) continue;
    kilo_rec_frame_t f = as<kilo_rec_frame_t>(x.payload);
    CHECK(last == 0 || f.seq == last + 1);
    last = f.seq;
    frames++;
  }
  size_t raw = pictures(rs, KILO_WALK_RECORD_RAW).size(), small = pictures(rs, KILO_WALK_RECORD_REDUCED).size();
  CHECKF(frames >= 175 && timings == frames + raw && small == frames && raw == 3, "%u frames, %u timings, %zu, %zu",
         (unsigned)frames, (unsigned)timings, small, raw);
}

void test_no_camera() {
  VisionRig r;
  r.cam.silent = true;
  r.start();
  r.run_ms(3000);
  CHECK(r.vision.ledger().frames() == 0 && r.cam.held == 0);
}

// The link's frames in the recording against what the scripted body sent: none missing.
void check_body_whole(const std::vector<Rec>& rs) {
  int last = -1;
  uint32_t n = 0, gaps = 0;
  for (const Rec& x : rs) {
    if (x.kind != KILO_WALK_RECORD_RX || x.payload.size() < 2 || (uint8_t)x.payload[0] != KILO_MSG_TELEMETRY) continue;
    kilo_telemetry_t t;
    std::memcpy(&t, x.payload.data() + 2, sizeof t);
    if (last >= 0 && (uint16_t)(t.tick - last) > 4) gaps++;
    last = t.tick;
    n++;
  }
  CHECKF(n > 100 && gaps == 0, "%u TELEMETRY, %u gaps", (unsigned)n, (unsigned)gaps);
}

// What SHED said of a kind: the first why, the last count, and whether raw pictures went first.
struct ShedSaid {
  uint64_t first_us = 0;
  uint8_t why = 0, last_why = 0;
  uint32_t count = 0, records = 0;
};
ShedSaid shed_said(const std::vector<Rec>& rs, uint8_t kind) {
  ShedSaid s;
  for (const Rec& x : rs) {
    if (x.kind != KILO_WALK_RECORD_SHED) continue;
    kilo_rec_shed_t e = as<kilo_rec_shed_t>(x.payload);
    if (e.kind != kind) continue;
    if (s.first_us == 0) {
      s.first_us = x.t_us;
      s.why = e.why;
    }
    CHECK(e.count >= s.count);
    s.count = e.count;
    s.last_why = e.why;
    s.records++;
  }
  return s;
}

// No card at all: the pictures stop when they have had their part of the RAM, the raw ones first, and the
// body's records have the rest.
void test_ram_shedding() {
  VisionRig r(4u << 20);
  r.start();
  r.run_ms(60000);
  const record::FlightStore& f = r.mind.recorder().flight();
  std::vector<Rec> rs = ram_records(f);
  CHECKF(f.dropped_blocks() == 0 && f.used_bytes() < (3u << 20), "%u B used", (unsigned)f.used_bytes());
  ShedSaid raw = shed_said(rs, KILO_WALK_RECORD_RAW), small = shed_said(rs, KILO_WALK_RECORD_REDUCED);
  CHECK(raw.why == KILO_SHED_WHY_RAM && small.why == KILO_SHED_WHY_RAM && raw.first_us < small.first_us);
  uint32_t got_raw = (uint32_t)pictures(rs, KILO_WALK_RECORD_RAW).size(), got = (uint32_t)pictures(rs, KILO_WALK_RECORD_REDUCED).size();
  // (the last count said is up to a second old)
  CHECKF(got_raw + r.mind.recorder().shed(KILO_WALK_RECORD_RAW) == r.vision.ledger().stage(KILO_STAGE_RAW_PACK).runs, "%u raw", got_raw);
  CHECKF(got + r.mind.recorder().shed(KILO_WALK_RECORD_REDUCED) == r.vision.ledger().stage(KILO_STAGE_REDUCE).runs, "%u reduced", got);
  CHECK(r.mind.recorder().shed(KILO_WALK_RECORD_REDUCED) - small.count <= 16 && small.records > 10);
  CHECKF(r.mind.recorder().shed(KILO_WALK_RECORD_TIMING) == 0, "a kind that never gives way");
  check_body_whole(rs);
}

struct CardVisionRig : VisionRig {
  FakeCard& card;
  record::CardHand hand;
  SimCardCore core;
  record::Saver saver;
  explicit CardVisionRig(FakeCard& c, uint32_t ram = 32u << 20)
      : VisionRig(ram), card(c), core(hand, c, body.clock), saver(body.clock, mind.log(), mind.recorder(), mind.log(), c, hand) {
    c.set_clock(body.clock);
    c.write_us = 33000;  // a block, as the Pi's bench measured it
    card_core = &core;
    mind.attach_saver(saver);
  }
  std::vector<Rec> on_card(uint32_t boot) {
    std::vector<Rec> out;
    char pre[32];
    std::snprintf(pre, sizeof pre, "kilorec/b%05u-s", (unsigned)boot);
    for (const auto& kv : card.files) {
      if (kv.first.compare(0, std::strlen(pre), pre) != 0) continue;
      std::vector<Block> bs;
      CHECK(parse_blocks(kv.second.data(), kv.second.size(), &bs));
      for (const Block& b : bs) out.insert(out.end(), b.recs.begin(), b.recs.end());
    }
    return out;
  }
};

// A card as fast as the bench measured takes everything; one that stops for a while costs raw pictures, and
// when it goes on they come back, and SHED says both.
void test_card() {
  FakeCard card;
  CardVisionRig r(card, 16u << 20);
  r.start();
  r.run_ms(20000);
  CHECK(r.mind.recorder().shed(KILO_WALK_RECORD_RAW) == 0 && r.mind.recorder().shed(KILO_WALK_RECORD_REDUCED) == 0);
  CHECKF(r.saver.behind_max_s() <= 2 && r.saver.cap() == (512ull - KILO_HOST_RECORD_CARD_RESERVE_MB) << 20,
         "%u s behind, room for %u MB", (unsigned)r.saver.behind_max_s(), (unsigned)(r.saver.cap() >> 20));
  r.core.extra_us = 60000000;  // one call that takes a minute
  r.run_ms(1500);
  r.core.extra_us = 0;
  r.run_ms(110000);
  std::vector<Rec> rs = r.on_card(1);
  ShedSaid raw = shed_said(rs, KILO_WALK_RECORD_RAW);
  CHECKF(raw.count > 0 && raw.why == KILO_SHED_WHY_RAM && raw.last_why == KILO_SHED_WHY_RECORDED_AGAIN, "%u shed, last %u",
         (unsigned)raw.count, raw.last_why);
  for (const std::string& l : r.log.lines) CHECK(l.find("were overwritten") == std::string::npos);
  check_body_whole(rs);
}

// A card nearly full of a boot nobody has fetched: no picture is written over it, the body's records go on; the
// same card with that boot fetched (bN.known) takes pictures.
void test_card_full() {
  for (bool known : {false, true}) {
    FakeCard card;
    card.files["kilorec/b00007-s0000000.krc"] = std::vector<uint8_t>(9500000);
    if (known) card.files["kilorec/b7.known"] = {};
    CardVisionRig r(card);
    r.saver.set_cap(10000000);
    r.start();
    r.run_ms(8000);
    CHECKF(r.saver.boot() == 8 && (known ? r.saver.unfetched_pct() < 75 : r.saver.unfetched_pct() >= 95), "%u %%",
           (unsigned)r.saver.unfetched_pct());
    std::vector<Rec> rs = r.on_card(8);
    ShedSaid small = shed_said(rs, KILO_WALK_RECORD_REDUCED);
    if (known) {
      CHECK(small.records == 0 && pictures(rs, KILO_WALK_RECORD_RAW).size() >= 1);
    } else {
      // (those of the first moment came before the card was read)
      CHECK(small.why == KILO_SHED_WHY_CARD && small.count > 90 && card.files.count("kilorec/b00007-s0000000.krc") == 1);
    }
    check_body_whole(rs);
  }
}

}  // namespace

int main() {
  test_runner();
  test_every();
  test_reduce();
  test_the_streams();
  test_while_the_board_is_flashed();
  test_no_camera();
  test_ram_shedding();
  test_card();
  test_card_full();
  std::printf("  sizeof(Vision) %zu B\n", sizeof(camera::Vision));
  return report("vision");
}
