// The stages and the worker that runs them: the mechanism (a budget, an overrun, the skips, the timing record,
// each said), the first stages against cases worked out by hand, one whole picture in five seconds, the
// pictures in the flight recorder part by part, and what is dropped when there is no room: pictures, raw ones
// first, each counted, never a record of the body's.
#include <cstring>
#include <functional>
#include <dirent.h>
#include <fstream>
#include <map>
#include <vector>
#include "flash/flasher.h"
#include <algorithm>
#include <cmath>
#include "map/worker.h"
#include "tests/records.h"
#include "vision/worker.h"
#include "core/replay.h"
#include "made_pictures.h"
#include "proto/kilo_names.h"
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
  constexpr uint32_t kW = 26, kH = 17, kStride = 31, kB = 8;  // three squares and two, some left over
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
  static vision::Reduced r;
  vision::reduce(a_body(), f, &r);
  const uint8_t want[6] = {100, 75, 255, 0, 251, 255};
  CHECK(a_body().numbers.loops.sight.picture_bin == (int32_t)kB);
  CHECK(r.seq == 9 && r.width == 3 && r.height == 2);
  for (int i = 0; i < 6; i++) CHECKF(r.px[i] == want[i], "pixel %d is %u, not %u", i, r.px[i], want[i]);
  ModelNumbers finer;
  finer.loops.sight.picture_bin = 4;
  vision::reduce(state::Body(power::spec_moves(), finer), f, &r);
  CHECKF(r.width == 6 && r.height == 4 && r.px[0] == 100 && r.px[2] == 75 && r.px[4] == 255 && r.px[2 * 6] == 3,
         "a square of 4: %u %u %u %u", r.px[0], r.px[2], r.px[4], r.px[2 * 6]);  // (255 / 16 / 4)
  // the working picture, by the same reading of the sensor's pixels: the least square there is
  static vision::Working half;
  f.t_us = 77;
  vision::half(a_body(), f, &half);
  CHECK(half.seq == 9 && half.t_us == 77 && half.width == kW / 2 && half.height == kH / 2);
  const auto of = [&](uint32_t x, uint32_t y) { return half.px[y * (kW / 2) + x]; };
  CHECKF(of(0, 0) == 100 && of(4, 0) == 75 && of(8, 0) == 255 && of(0, 4) == 255 / 16 && of(1, 4) == 0 && of(4, 4) == 1023 * 3 / 16 && of(5, 4) == 255,
         "%u %u %u %u %u %u", of(0, 0), of(4, 0), of(8, 0), of(0, 4), of(1, 4), of(4, 4));
  f.width = camera::kWidth + 4;
  vision::half(a_body(), f, &half);
  CHECK(half.width == 0);
  vision::reduce(a_body(), f, &r);
  static vision::Packed p;
  vision::pack_raw(a_body(), f, &p);
  CHECKF(r.width == 0 && p.width == 0, "a frame that does not fit makes nothing");
}

// ---- in the Mind -------------------------------------------------------------------------------

struct Picture {
  kilo_rec_picture_t head;
  std::string data;
  uint32_t parts = 0;
};

// The estimator's worker with one stage of the test's: what it was handed, and how far the body's streams had come then.
struct Order final : map::Worker {
  static inline stream::Worker* fails = nullptr;  // its stage does what a fault on its core does, as it runs
  struct Run {
    uint32_t frame;
    uint64_t t_us;
    int64_t sample_us, sample_before_us;  // the newest of the samples it had, and the one before it
    uint32_t reading;
    uint16_t key;
  };
  std::vector<Run> runs;
  struct Times {
    static constexpr uint8_t kId = KILO_STAGE_HALF;  // (any id of a stage that is not the control loop's: its TIMING)
    static constexpr uint32_t kBudgetUs = 1000;
    static constexpr bool kLoop = false;
    using Out = state::Around;
    static void run(const state::Body&, const vision::Tracks& tracks, const state::Around& before, state::Around* out) {
      if (fails != nullptr) fails->fault(KILO_CORE_FAULT_KIND_DATA, 0x8124, 0xDEAD0000u, 0x9000);
      *out = before;
      out->here.any = true;
      out->here.frame = tracks.frame;
      out->here.x += 1;
    }
  };
  using map::Worker::Worker;
  void picture(const Seen& seen) override {
    const int n = samples_.size();
    runs.push_back({seen.tracks.frame, seen.t_us, n > 0 ? samples_.last().at_us : -1, n > 1 ? samples_[n - 2].at_us : -1, reading_.count, sent_.key.tick});
    const state::Around* last = around_.back(0);
    if (runner_.run<Times>(seen.tracks.frame, seen.next_us, around_.claim(), seen.tracks, last != nullptr ? *last : state::kNothingAround))
      around_.publish();
  }
};

// in_use: sight is in use from the first frame on (the worker is told so itself: the tests of what it records then; the
// switch and who may ask for it are test_sight_in_use's).
struct VisionRig : MindRig {
  made::MadeCamera cam;
  vision::Worker vision;
  explicit VisionRig(uint32_t ram = 32u << 20, made::MadeCamera::Paint paint = made::pattern, bool in_use = true)
      : MindRig(remote_cfg()), cam(body.clock, true, std::move(paint)), vision(body.clock, cam, mind.kilo().body) {
    attach_history();
    attach_recorder(ram);
    mind.attach_camera(cam);
    mind.attach_vision(vision, false);
    vision.use(in_use);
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

// Maintenance: no picture and nothing worked out from one is recorded; the rest of the recording goes on, and the
// pictures come again after it.
void test_no_pictures_in_maintenance() {
  VisionRig r;
  r.start();
  r.run_ms(3000);
  kilo_host_maintenance_status_t st = {};
  CHECK(r.mind.maintenance(1, &st) == nullptr && st.on == 1);
  r.run_ms(500);  // the frame under way
  auto counts = [&r](std::initializer_list<uint8_t> kinds) {
    std::vector<Rec> rs = ram_records(r.mind.recorder().flight());
    size_t n = 0;
    for (uint8_t k : kinds) n += count_kind(rs, k);
    return n;
  };
  const std::initializer_list<uint8_t> sight = {KILO_WALK_RECORD_FRAME, KILO_WALK_RECORD_REDUCED, KILO_WALK_RECORD_HALF,
                                                KILO_WALK_RECORD_RAW, KILO_WALK_RECORD_MOTION, KILO_WALK_RECORD_BLOCKS};
  const size_t seen = counts(sight), heard = counts({KILO_WALK_RECORD_RX});
  CHECK(seen > 0);
  r.run_ms(10000);
  CHECKF(counts(sight) == seen && counts({KILO_WALK_RECORD_RX}) > heard, "%zu -> %zu sight records", seen, counts(sight));
  CHECK(r.mind.maintenance(0, &st) == nullptr && st.on == 0);
  r.run_ms(2000);
  CHECK(counts(sight) > seen);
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
    if (x.kind == KILO_WALK_RECORD_SHED) {
      const kilo_rec_shed_t e = as<kilo_rec_shed_t>(x.payload);
      CHECKF(false, "shed %s, why %u, %u at %.2f s", kilo_walk_record_name(e.kind), e.why, (unsigned)e.count, x.t_us / 1e6);
    }
  }
  std::map<uint32_t, Picture> small = pictures(rs, KILO_WALK_RECORD_REDUCED), raw = pictures(rs, KILO_WALK_RECORD_RAW),
                              half = pictures(rs, KILO_WALK_RECORD_HALF);
  CHECKF(frames.size() >= 160 && small.size() == frames.size() && raw.size() == 3, "%zu frames, %zu reduced, %zu raw",
         frames.size(), small.size(), raw.size());
  CHECK(ran[KILO_STAGE_REDUCE] == frames.size() && ran[KILO_STAGE_RAW_PACK] == raw.size() &&
        ran[KILO_STAGE_SELF_MOTION] == frames.size() - 1 && ran[KILO_STAGE_HALF] == frames.size());
  CHECKF(half.size() == (frames.size() + 14) / 15, "%zu working pictures of %zu frames: one a second", half.size(), frames.size());
  CHECK(ran[KILO_STAGE_POINTS] == frames.size() && ran[KILO_STAGE_FOLLOW] == frames.size() && ran[KILO_STAGE_TRACKS_CHECK] == frames.size());
  // each picture is its own frame's: made again here from the pattern
  std::vector<uint16_t> px((size_t)camera::kWidth * camera::kHeight);
  static vision::Reduced want_small;
  static vision::Packed want_raw;
  auto frame = [&](uint32_t seq) {
    for (uint32_t y = 0; y < camera::kHeight; y++)
      for (uint32_t x = 0; x < camera::kWidth; x++) px[y * camera::kWidth + x] = made::pattern(x, y, seq);
    camera::Frame f;
    f.pixels = px.data();
    f.stride = f.width = camera::kWidth;
    f.height = camera::kHeight;
    f.seq = seq;
    return f;
  };
  for (const auto& kv : small) {
    if (kv.first % 10 != 0 && kv.first != frames.back()) continue;
    vision::reduce(a_body(), frame(kv.first), &want_small);
    const Picture& p = kv.second;
    CHECK(p.head.format == KILO_CAMERA_FORMAT_GREY8 && p.head.flags == 0 && p.head.width == 80 && p.head.height == 60);
    CHECK(p.data.size() == 4800 && p.head.bytes == 4800 && std::memcmp(p.data.data(), want_small.px, 4800) == 0);
  }
  static vision::Working want_half;
  for (const auto& kv : half) {
    CHECKF(kv.first % 15 == 1, "one a second: %u", (unsigned)kv.first);
    vision::half(a_body(), frame(kv.first), &want_half);
    const Picture& p = kv.second;
    CHECK(p.head.format == KILO_CAMERA_FORMAT_GREY8 && p.head.width == 320 && p.head.height == 240 && p.head.bytes == 76800);
    if (kv.first == half.rbegin()->first && p.data.size() < 76800) continue;  // (the recording ends in it)
    CHECK(p.data.size() == 76800 && std::memcmp(p.data.data(), want_half.px, 76800) == 0);
  }
  CHECKF(r.vision.half(0) != nullptr && r.vision.half(0)->seq == frames.back() && r.vision.half(1)->seq == frames.back() - 1,
         "the newest two stay for the next stages, recorded or not");
  uint32_t last = 0;
  for (const auto& kv : raw) {
    const Picture& p = kv.second;
    if (last != 0) CHECKF(kv.first - last == 15 * (uint32_t)a_body().numbers.loops.sight.raw_every_s, "%u after %u", (unsigned)kv.first, (unsigned)last);
    last = kv.first;
    vision::pack_raw(a_body(), frame(kv.first), &want_raw);
    CHECK(p.head.format == KILO_CAMERA_FORMAT_GBRG10P && p.head.width == 640 && p.head.height == 480 && p.parts == 48);
    CHECK(p.data.size() == sizeof want_raw.data && std::memcmp(p.data.data(), want_raw.data, p.data.size()) == 0);
  }
  CHECKF(r.vision.reduced(0) != nullptr && r.vision.reduced(0)->seq == frames.back() &&
             r.vision.reduced(1)->seq == frames.back() - 1, "the last ones stay for the next stages");
  CHECK(!r.metric("stages", "frames").empty() && !r.metric("stages", "REDUCE").empty() && r.metric("stages", "shed_raw") == "0");
  // a closed worker takes nothing more
  r.vision.close();
  size_t before = ram_records(r.mind.recorder().flight()).size();
  uint32_t seen = r.vision.ledger().frames();
  r.run_ms(1000);
  CHECK(r.vision.idle() && r.vision.ledger().frames() == seen && ram_records(r.mind.recorder().flight()).size() > before);
}

// A room that moves across the picture, a known way a frame: every picture's motion since the one before is
// recorded and is that way, the blocks once a second; and the recording run through the stage again gives the same
// records byte for byte, with other numbers others.
void test_the_picture_moves() {
  made::Look room;
  VisionRig r(32u << 20, [&room](uint32_t x, uint32_t y, uint32_t seq) {
    static std::vector<double> cell(320 * 240);  // of 2 x 2 pixels
    static uint32_t made_for = 0;
    if (made_for != seq) {
      made_for = seq;
      const double dx = 1.5 * (seq % 8), dy = -0.75 * (seq % 8);  // in 1/160 of the width: there, and back every 8th
      for (uint32_t j = 0; j < 240; j++)
        for (uint32_t i = 0; i < 320; i++)
          cell[j * 320 + i] = made::brightness(room.scene, (i + 0.5) / 2 - 80 - dx, (j + 0.5) / 2 - 60 - dy, 1);
    }
    return (uint16_t)(4 * cell[y / 2 * 320 + x / 2]);
  });
  r.start();
  r.run_ms(3300);
  const std::vector<Rec> rs = ram_records(r.mind.recorder().flight());
  uint32_t reduced = 0, last = 0, motions = 0, blocks = 0, others = 0;
  std::map<uint32_t, std::string> motion_of, blocks_of;
  static Replay same;
  ModelNumbers n;
  n.model.camera_motion.match_pct = 99;
  static Replay strict(n);
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_MOTION) {
      const kilo_rec_motion_t m = as<kilo_rec_motion_t>(x.payload);
      motion_of[m.seq] = x.payload;
      motions++;
      CHECK(m.before == m.seq - 1 && (last == 0 || m.seq == last + 1));
      last = m.seq;
      const int back = m.seq % 8 == 0 ? -7 : 1;
      CHECKF(m.quality >= 60 && std::abs(m.shift_x - back * 192) <= 20 && std::abs(m.shift_y + back * 96) <= 20 &&
                 std::abs(m.roll) <= 30,
             "%u: quality %u, %d %d, turn %d", (unsigned)m.seq, m.quality, m.shift_x, m.shift_y, m.roll);
    } else if (x.kind == KILO_WALK_RECORD_BLOCKS) {
      blocks_of[as<kilo_rec_blocks_t>(x.payload).seq] = x.payload;
      blocks++;
    }
  }
  uint32_t alike = 0;
  for (const Rec& x : rs) {
    const uint8_t* p = (const uint8_t*)x.payload.data();
    reduced += x.kind == KILO_WALK_RECORD_REDUCED;
    same.feed(x.kind, x.t_us, p, (uint32_t)x.payload.size());
    strict.feed(x.kind, x.t_us, p, (uint32_t)x.payload.size());
    const vision::SelfMotionResult* m = same.moved();
    CHECK((m != nullptr) == (strict.moved() != nullptr));
    if (m == nullptr) continue;
    const std::string& rec = motion_of[m->motion.seq];
    CHECKF(rec.size() == sizeof m->motion && std::memcmp(rec.data(), &m->motion, rec.size()) == 0, "%u", (unsigned)m->motion.seq);
    others += std::memcmp(&strict.moved()->motion, &m->motion, sizeof m->motion) != 0;
    if (blocks_of.count(m->motion.seq) == 0) continue;
    kilo_rec_blocks_t b;
    record_of(*m, &b);
    CHECK(std::memcmp(blocks_of[m->motion.seq].data(), &b, sizeof b) == 0);
    alike++;
  }
  CHECKF(reduced >= 45 && motions == reduced - 1 && (blocks == 3 || blocks == 4) && alike == blocks && others > motions / 2,
         "%u pictures, %u motions, %u blocks (%u alike), %u others", (unsigned)reduced, (unsigned)motions, (unsigned)blocks,
         (unsigned)alike, (unsigned)others);
}

// A wall of patches, seen square on, that goes `step` px of the working picture across a frame (and half that up).
uint16_t wall(uint32_t x, uint32_t y, uint32_t seq, double step) {
  static std::vector<uint16_t> cell(320 * 240);  // of 2 x 2 pixels: a pixel of the working picture
  static uint32_t made_for = 0;
  static double made_step = -1;
  if (made_for != seq || made_step != step) {
    made_for = seq, made_step = step;
    const double dx = step * seq, dy = -step / 2 * seq;
    for (uint32_t j = 0; j < 240; j++)
      for (uint32_t i = 0; i < 320; i++) {
        double sum = 0;  // the wall's mean over the pixel: four places of it
        for (int k = 0; k < 4; k++) {
          const double u = i + 0.25 + 0.5 * (k % 2) - dx, v = j + 0.25 + 0.5 * (k / 2) - dy, a = 0.87 * u + 0.5 * v, b = -0.5 * u + 0.87 * v;
          sum += 500 + 300 * (2 * made::lattice((int)std::floor(a / 26), (int)std::floor(b / 26), 3) - 1) +
                 120 * (2 * made::lattice((int)std::floor(a / 6.5), (int)std::floor(b / 6.5), 4) - 1);
        }
        cell[j * 320 + i] = (uint16_t)(sum / 4);
      }
  }
  return cell[y / 2 * 320 + x / 2];
}

// A wall of patches that moves across the picture, a known way a frame: every working picture's corners are counted
// (POINTS), the tracks through it are recorded (TRACKS) and go the way the wall goes, and what they did together is the
// picture's own motion (TRACKS_RESIDUAL); the recording's whole frames through the stages again give tracks too.
void test_the_tracks() {
  constexpr double kStep = 3;  // px of the working picture a frame
  VisionRig r(32u << 20, [](uint32_t x, uint32_t y, uint32_t seq) { return wall(x, y, seq, kStep); });
  r.start();
  r.run_ms(3300);
  const std::vector<Rec> rs = ram_records(r.mind.recorder().flight());
  uint32_t frames = 0, points = 0, tracks = 0, residuals = 0, with_motion = 0, went = 0, held = 0, last = 0, marked = 0;
  std::map<uint16_t, std::pair<uint16_t, uint16_t>> at;  // each track in the picture before
  static Replay again;
  uint32_t tracked = 0, tracked_n = 0;
  for (const Rec& x : rs) {
    again.feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    if (const vision::Followed* f = again.tracked()) tracked++, tracked_n += f->tracks.n;
    frames += x.kind == KILO_WALK_RECORD_FRAME;
    if (x.kind == KILO_WALK_RECORD_POINTS) {
      const kilo_rec_points_t p = as<kilo_rec_points_t>(x.payload);
      points++;
      CHECKF(p.say == KILO_TRACKS_SAY_OK && p.level > 80 && p.level < 170 && (p.blur == 0 || (p.blur == 0xFFFF && points <= 2)), "%u: say %u, level %u, blur %u", (unsigned)p.seq, p.say, p.level, p.blur);
    } else if (x.kind == KILO_WALK_RECORD_TRACKS) {
      const kilo_rec_tracks_t t = as<kilo_rec_tracks_t>(x.payload);
      tracks++;
      CHECK(t.say == KILO_TRACKS_SAY_OK && (last == 0 || t.seq == last + 1));
      last = t.seq;
      if (tracks > 6) CHECKF(t.n >= 60, "%u: %u tracks", (unsigned)t.seq, t.n);
      std::map<uint16_t, std::pair<uint16_t, uint16_t>> now;
      for (unsigned i = 0; i < t.n; i++) {
        now[t.id[i]] = {t.x[i], t.y[i]};
        const auto was = at.find(t.id[i]);
        if (was == at.end()) continue;
        held++;
        went += std::abs(t.x[i] - was->second.first - kStep * 16) <= 6 && std::abs(t.y[i] - was->second.second + kStep * 8) <= 6;
      }
      at = now;
    } else if (x.kind == KILO_WALK_RECORD_TRACKS_RESIDUAL) {
      const kilo_rec_tracks_residual_t o = as<kilo_rec_tracks_residual_t>(x.payload);
      residuals++;
      // (he stands and the gyro says so: a wall that moves by itself is marked, every track of it)
      if (o.flags & KILO_TRACKS_FLAGS_TURN && o.tracks > 40) marked += o.moved * 10 >= o.tracks * 9;
      if (!(o.flags & KILO_TRACKS_FLAGS_MOTION)) continue;
      with_motion++;
      CHECKF(std::abs(o.x) <= 80 && std::abs(o.y) <= 80 && std::abs(o.roll) <= 100 && o.agreeing >= 30 && o.agreeing * 10 >= o.tracks * 8, "%u: %d %d px/256, %d deg/256, %u of %u agree",
             (unsigned)o.seq, o.x, o.y, o.roll, o.agreeing, o.tracks);
    }
  }
  CHECKF(frames >= 45 && points == frames && tracks == frames && residuals == frames, "%u frames: %u POINTS, %u TRACKS, %u TRACKS_RESIDUAL", (unsigned)frames,
         (unsigned)points, (unsigned)tracks, (unsigned)residuals);
  CHECKF(with_motion >= frames - 12 && held > 2000 && went * 100 >= held * 95 && marked >= frames / 2,
         "%u held to MOTION; %u of %u track steps went with the wall; marked as moving by itself in %u pictures", (unsigned)with_motion, (unsigned)went,
         (unsigned)held, (unsigned)marked);
  // (one working picture a second)
  CHECKF(tracked == (frames + 14) / 15 && tracked_n >= 30 * tracked, "the recording's working pictures through the stages again: %u, %u tracks", (unsigned)tracked, (unsigned)tracked_n);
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
  CHECKF(frames >= 175 && timings == 8 * frames - 3 + raw && small == frames && raw == 3, "%u frames, %u timings, %zu, %zu",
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

// What sight's core had no room for from the loop is counted and said, once for a loss: the pictures' check lacks it.
void test_what_sight_did_not_get() {
  VisionRig r;
  r.start();
  r.run_ms(1000);
  constexpr uint32_t kMany = 400;
  uint32_t room = 0;
  for (uint32_t i = 0; i < kMany; i++) r.vision.heard(cross::Sample());
  r.run_ms(100);
  const ShedSaid heard = shed_said(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_RX);
  room = kMany - heard.count;
  CHECKF(heard.why == KILO_SHED_WHY_SIGHT && heard.records == 1 && room >= 200 && room <= 256, "%u lost of %u", heard.count, kMany);
  CHECK(shed_said(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_TX).records == 0);
}

// Sight in use: the one switch for the pictures a person could look at. By default it is off, and neither the working picture
// nor the whole frame is recorded; a mode asks for it through the request path; it goes off by itself when he is put into
// maintenance, and is refused there. What sight makes of the pictures is recorded either way.
void test_sight_in_use() {
  VisionRig r(64u << 20, made::pattern, false);
  r.start();
  r.run_ms(6000);
  const auto recs = [&r] { return ram_records(r.mind.recorder().flight()); };
  const auto looked = [&] { return pictures(recs(), KILO_WALK_RECORD_HALF).size() + pictures(recs(), KILO_WALK_RECORD_RAW).size(); };
  CHECKF(looked() == 0 && !r.mind.kilo().now.sight.in_use(), "%zu pictures recorded with sight not in use", looked());
  CHECK(pictures(recs(), KILO_WALK_RECORD_REDUCED).size() > 60 && count_kind(recs(), KILO_WALK_RECORD_TRACKS) > 60);
  CHECK(r.vision.ledger().stage(KILO_STAGE_RAW_PACK).runs == 0);
  // a mode asks for it
  const char* why = r.mind.sight_wanted(true);
  CHECKF(why == nullptr && r.mind.kilo().now.sight.by == KILO_SIGHT_USE_MODE, "%s", why != nullptr ? why : "");
  r.run_ms(11000);
  const size_t halves = pictures(recs(), KILO_WALK_RECORD_HALF).size(), raws = pictures(recs(), KILO_WALK_RECORD_RAW).size();
  CHECKF(halves >= 10 && halves <= 12 && raws >= 2 && raws <= 3, "%zu working pictures and %zu whole frames in 11 s", halves, raws);
  // a session beside it: every working picture; its end leaves the mode's use
  CHECK(r.mind.sight_session(1).on == 1 && r.mind.kilo().now.sight.by == (KILO_SIGHT_USE_MODE | KILO_SIGHT_USE_SESSION));
  r.run_ms(2000);
  CHECK(pictures(recs(), KILO_WALK_RECORD_HALF).size() >= halves + 28);
  CHECK(r.mind.sight_session(0).on == 0 && r.mind.kilo().now.sight.by == KILO_SIGHT_USE_MODE);
  CHECK(r.mind.sight_wanted(false) == nullptr && !r.mind.kilo().now.sight.in_use());
  r.run_ms(1000);
  size_t from = looked();
  r.run_ms(6000);
  CHECKF(looked() == from, "%zu pictures after the mode let go", looked() - from);
  // maintenance: off by itself, and refused
  CHECK(r.mind.sight_wanted(true) == nullptr);
  kilo_host_maintenance_status_t m = {};
  CHECK(r.mind.maintenance(1, &m) == nullptr && !r.mind.kilo().now.sight.in_use());
  CHECK(r.mind.sight_wanted(true) != nullptr && !r.mind.kilo().now.sight.in_use());
  std::vector<std::pair<uint8_t, uint8_t>> said;
  for (const auto& u : all<kilo_rec_sight_use_t>(recs(), KILO_WALK_RECORD_SIGHT_USE)) said.push_back({u.v.by, u.v.why});
  const std::vector<std::pair<uint8_t, uint8_t>> want = {
      {KILO_SIGHT_USE_MODE, KILO_SIGHT_SESSION_EVENT_BEGAN}, {KILO_SIGHT_USE_MODE | KILO_SIGHT_USE_SESSION, KILO_SIGHT_SESSION_EVENT_BEGAN},
      {KILO_SIGHT_USE_MODE, KILO_SIGHT_SESSION_EVENT_ASKED}, {0, KILO_SIGHT_SESSION_EVENT_ASKED},
      {KILO_SIGHT_USE_MODE, KILO_SIGHT_SESSION_EVENT_BEGAN}, {0, KILO_SIGHT_SESSION_EVENT_MAINTENANCE}};
  CHECK(said == want);
  size_t asked = 0, refused = 0;
  for (const auto& q : all<kilo_rec_request_t>(recs(), KILO_WALK_RECORD_REQUEST))
    if (q.v.what == KILO_REQUEST_WHAT_SIGHT_USE) asked++, refused += !q.v.accepted;
  CHECKF(asked == 4 && refused == 1, "%zu asked through the request path, %zu refused", asked, refused);
}

// C7 pressed while he is limp, as he is after every start: sight is refused then (no picture of him lying there), and the
// exploring mode asks for it again once he is up, so the pictures a person could look at are recorded while he explores.
void test_c7_from_limp_has_sight_in_use_once_he_is_up() {
  VisionRig r(64u << 20, made::pattern, false);
  r.body.mode = KILO_MODE_LIMP;
  r.start();
  r.run_ms(3000);
  const auto recs = [&r] { return ram_records(r.mind.recorder().flight()); };
  const auto looked = [&] { return pictures(recs(), KILO_WALK_RECORD_HALF).size(); };
  CHECK(r.mind.kilo().now.owner.limp() && !r.mind.kilo().now.sight.in_use());
  r.key(0xE2);  // C7
  r.run_ms(200);
  CHECK(r.mind.exploring() && !r.mind.kilo().now.sight.in_use() && looked() == 0);
  CHECK(r.until_posture(KILO_POSTURE_STAND, 20000));
  r.run_ms(8000);
  CHECKF(r.mind.exploring() && r.mind.kilo().now.sight.by == KILO_SIGHT_USE_MODE && looked() >= 5, "exploring %d, sight in use by %u, %zu working pictures recorded",
         (int)r.mind.exploring(), r.mind.kilo().now.sight.by, looked());
  size_t asked = 0, refused_limp = 0, accepted = 0;
  for (const auto& q : all<kilo_rec_request_t>(recs(), KILO_WALK_RECORD_REQUEST))
    if (q.v.what == KILO_REQUEST_WHAT_SIGHT_USE) asked++, refused_limp += !q.v.accepted && q.v.reason == KILO_KEY_REASON_LIMP, accepted += q.v.accepted;
  // asked as the mode began (refused: limp) and again when he was no longer limp: no more often than what he is changed
  CHECKF(refused_limp == 1 && accepted == 1 && asked <= 4, "%zu asked: %zu refused for limp, %zu accepted", asked, refused_limp, accepted);
  const auto uses = all<kilo_rec_sight_use_t>(recs(), KILO_WALK_RECORD_SIGHT_USE);
  CHECK(uses.size() == 1 && uses[0].v.by == KILO_SIGHT_USE_MODE);
  // another key ends the mode, and its use of sight with it
  r.key(0x02);  // B6
  r.run_ms(500);
  CHECK(!r.mind.exploring() && !r.mind.kilo().now.sight.in_use());
}

// A sight session: every working picture is recorded until it has had its time, was ended or he is put into maintenance; it goes
// through the one request path, is refused where it cannot be, and moves nothing.
void test_a_sight_session() {
  VisionRig r(256u << 20, made::pattern, false);
  const uint32_t lasts = (uint32_t)a_body().numbers.loops.sight.session_s;
  r.start();
  r.run_ms(3000);
  const auto recs = [&r] { return ram_records(r.mind.recorder().flight()); };
  const auto halves = [&] { return pictures(recs(), KILO_WALK_RECORD_HALF).size(); };
  const size_t asks = all<kilo_rec_request_t>(recs(), KILO_WALK_RECORD_REQUEST).size();
  CHECK(r.mind.sight_session(2).on == 0);
  kilo_host_sight_session_status_t st = r.mind.sight_session(1);
  CHECKF(st.on == 1 && st.left_s == lasts && st.why == KILO_KEY_REASON_NONE, "on %u, %u s left", st.on, st.left_s);
  size_t from = halves();
  r.run_ms(4000);
  st = r.mind.sight_session(2);
  CHECKF(halves() - from >= 58 && st.left_s == lasts - 4 && st.pictures >= 58, "%zu in 4 s, %u said", halves() - from, (unsigned)st.pictures);
  CHECK(r.mind.sight_session(0).on == 0);
  r.run_ms(500);
  from = halves();
  r.run_ms(4000);
  CHECKF(halves() == from, "none after it: %zu in 4 s", halves() - from);
  // by itself
  r.mind.sight_session(1);
  r.run_ms(lasts * 1000 + 100);
  CHECK(r.mind.sight_session(2).on == 0);
  // maintenance ends it and refuses another
  r.mind.sight_session(1);
  r.run_ms(1000);
  kilo_host_maintenance_status_t m = {};
  CHECK(r.mind.maintenance(1, &m) == nullptr);
  st = r.mind.sight_session(2);
  CHECK(st.on == 0);
  st = r.mind.sight_session(1);
  CHECK(st.on == 0 && st.why == KILO_KEY_REASON_MAINTENANCE);
  const std::vector<Rec> rs = recs();
  std::vector<uint8_t> events;
  for (const auto& e : all<kilo_rec_sight_session_t>(rs, KILO_WALK_RECORD_SIGHT_SESSION)) {
    events.push_back(e.v.event);
    if (e.v.event == KILO_SIGHT_SESSION_EVENT_TIME) CHECKF(e.v.for_s == lasts && e.v.pictures >= lasts * 15 - 2, "%u s, %u pictures", e.v.for_s, (unsigned)e.v.pictures);
  }
  const std::vector<uint8_t> want = {KILO_SIGHT_SESSION_EVENT_BEGAN, KILO_SIGHT_SESSION_EVENT_ASKED, KILO_SIGHT_SESSION_EVENT_BEGAN,
                                     KILO_SIGHT_SESSION_EVENT_TIME, KILO_SIGHT_SESSION_EVENT_BEGAN, KILO_SIGHT_SESSION_EVENT_MAINTENANCE};
  CHECK(events == want);
  size_t sessions = 0, refused = 0;
  const auto asked = all<kilo_rec_request_t>(rs, KILO_WALK_RECORD_REQUEST);
  for (size_t i = asks; i < asked.size(); i++)
    if (asked[i].v.what == KILO_REQUEST_WHAT_SIGHT) sessions++, refused += !asked[i].v.accepted;
  CHECKF(sessions == 5 && refused == 1, "%zu asked, %zu refused", sessions, refused);
  CHECK(shed_said(rs, KILO_WALK_RECORD_HALF).records == 0);
}

// Sight is no more in use, and cannot be put to use, while he is limp or asleep: a session and a mode's use are refused then,
// and end when he goes so.
void test_no_sight_limp_or_asleep() {
  for (const uint8_t how : {KILO_ACTIVITY_LIMP, KILO_ACTIVITY_ASLEEP}) {
    const bool limp = how == KILO_ACTIVITY_LIMP;
    const uint8_t reason = limp ? KILO_KEY_REASON_LIMP : KILO_KEY_REASON_ASLEEP, ends = limp ? KILO_SIGHT_SESSION_EVENT_LIMP : KILO_SIGHT_SESSION_EVENT_ASLEEP;
    VisionRig r(64u << 20, made::pattern, false);
    r.start();
    r.run_ms(3000);
    const auto recs = [&r] { return ram_records(r.mind.recorder().flight()); };
    const auto looked = [&] { return pictures(recs(), KILO_WALK_RECORD_HALF).size() + pictures(recs(), KILO_WALK_RECORD_RAW).size(); };
    CHECK(r.mind.sight_wanted(true) == nullptr && r.mind.sight_session(1).on == 1);
    r.run_ms(1000);
    // (asleep with his servos on: light sleep says each pass whether he is, so the test says it before each thing it asks)
    const auto dozes = [&] { if (!limp) r.mind.requests().mode(KILO_ACTIVITY_ASLEEP, true, KILO_REQUEST_ASKER_SLEEP); };
    if (limp) CHECK(r.mind.requests().ask(request::Request::goal(request::Asker::Sleep, KILO_POSTURE_LIMP, request::Check::Limp)).accepted);
    dozes();
    r.run_ms(limp ? 1000 : 4);
    CHECK(!r.mind.kilo().now.sight.in_use() && r.mind.sight_session(2).on == 0);
    r.run_ms(500);  // (the picture under way)
    const size_t before = looked();
    dozes();
    const kilo_host_sight_session_status_t st = r.mind.sight_session(1);
    CHECKF(st.on == 0 && st.why == reason, "%s: on %u, why %u", kilo_activity_name(how), st.on, st.why);
    CHECK(r.mind.sight_wanted(true) != nullptr);
    r.run_ms(2000);
    CHECKF(looked() == before && !r.mind.kilo().now.sight.in_use(), "%s: %zu pictures", kilo_activity_name(how), looked() - before);
    const auto sessions = all<kilo_rec_sight_session_t>(recs(), KILO_WALK_RECORD_SIGHT_SESSION);
    const auto uses = all<kilo_rec_sight_use_t>(recs(), KILO_WALK_RECORD_SIGHT_USE);
    CHECK(sessions.size() == 2 && sessions.back().v.event == ends && uses.back().v.by == 0 && uses.back().v.why == ends);
    size_t refused = 0;
    for (const auto& q : all<kilo_rec_request_t>(recs(), KILO_WALK_RECORD_REQUEST))
      if (q.v.what == KILO_REQUEST_WHAT_SIGHT || q.v.what == KILO_REQUEST_WHAT_SIGHT_USE) refused += !q.v.accepted && q.v.reason == reason;
    CHECKF(refused == 2, "%zu refused", refused);
  }
}

// A fault on sight's core or the estimator's is that core's own: it is said once, held in his state, and all else goes on as it
// would have: the board is sent the same, a key does what it says, the recording goes on.
void test_a_core_that_fails() {
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> sent[2];
  for (int with = 0; with < 2; with++) {
    VisionRig r(64u << 20, made::pattern, false);
    Order map(r.body.clock, r.mind.kilo().body);
    r.mind.attach_map(map, false);
    r.start();
    r.run_ms(3000);
    const auto recs = [&r] { return ram_records(r.mind.recorder().flight()); };
    CHECK(r.mind.sight_session(1).on == 1 && r.mind.kilo().around->here.any && r.mind.kilo().now.sight.failed == 0);
    Order::fails = with ? &map : nullptr;  // the estimator's, in a stage
    r.run_ms(1000);
    Order::fails = nullptr;
    if (with) {
      CHECK(r.mind.kilo().now.sight.failed == KILO_SIGHT_PART_PLACING && !r.mind.kilo().around->here.any && map.idle());
      CHECK((r.mind.map_asked(0).flags & KILO_MAP_STATUS_RUNS) == 0 && r.mind.sight_session(2).on == 1);
      r.vision.fault(KILO_CORE_FAULT_KIND_UNDEFINED, 0x8200);  // and sight's, between two
    }
    r.run_ms(500);
    r.key(0x90);  // C5: the calibration pose
    r.run_ms(3000);
    r.key(0x02);  // B6: up again
    r.run_ms(8000);
    if (with) {
      CHECK(r.mind.kilo().now.sight.failed == (KILO_SIGHT_PART_SEEING | KILO_SIGHT_PART_PLACING) && r.vision.idle());
      CHECK(!r.mind.kilo().now.sight.in_use() && r.mind.sight_session(1).why == KILO_KEY_REASON_CORE_FAILED && r.mind.sight_wanted(true) != nullptr);
      const auto faults = all<kilo_rec_core_fault_t>(recs(), KILO_WALK_RECORD_CORE_FAULT);
      CHECKF(faults.size() == 2, "%zu said", faults.size());
      if (faults.size() == 2) {
        const kilo_rec_core_fault_t &a = faults[0].v, &b = faults[1].v;
        CHECK(a.core == 3 && a.kind == KILO_CORE_FAULT_KIND_DATA && a.stage == KILO_STAGE_HALF && a.pc == 0x8124 && a.at == 0xDEAD0000u && a.lr == 0x9000);
        CHECK(b.core == 2 && b.kind == KILO_CORE_FAULT_KIND_UNDEFINED && b.stage == stream::Runner::kNoStage && b.pc == 0x8200);
        size_t after = 0;
        for (const Rec& x : recs()) after += x.kind == KILO_WALK_RECORD_FRAME && x.t_us > faults[1].t_us + 100000;
        CHECKF(after == 0, "%zu pictures looked at after it", after);
      }
      CHECK(all<kilo_rec_sight_session_t>(recs(), KILO_WALK_RECORD_SIGHT_SESSION).back().v.event == KILO_SIGHT_SESSION_EVENT_FAILED);
      CHECK(shed_said(recs(), KILO_WALK_RECORD_RX).records == 0);  // (what it cannot take is let go, not counted as lost)
    }
    check_body_whole(recs());
    for (const Sent& s : r.body.sent) sent[with].push_back({s.type, s.payload});
  }
  CHECKF(sent[0] == sent[1], "%zu frames, %zu with both cores gone", sent[0].size(), sent[1].size());
}

// A turn of a worker's work that does not end: the loop sees it, says it, and waits for it no longer.
void test_a_core_that_hangs() {
  struct Stuck final : stream::Worker {
    using stream::Worker::Worker;
    Stuck(Clock& c, const state::Body& b) : Worker(c, b, KILO_SHED_WHY_MAP, 3) {}
    std::function<void()> turn;
    int turns = 0;
    bool work(bool) override {
      turns++;
      if (turn) turn();
      return false;
    }
  };
  FakeClock clock;
  Stuck w(clock, a_body());
  const uint64_t hang = (uint64_t)a_body().numbers.loops.sight.hang_ms * 1000u;
  clock.t = 1000;
  // turns that end, however long the loop looks away, are none
  for (int i = 0; i < 5; i++) {
    w.step();
    clock.t += hang * 2;
    CHECK(!w.look(clock.t) && !w.failed());
  }
  int said = 0;
  w.turn = [&] {  // (the loop's passes while the other core is in its turn)
    for (int i = 0; i <= 12; i++, clock.t += hang / 10) said += w.look(clock.t);
  };
  w.step();
  CHECKF(said == 1 && w.failed() && w.idle(), "said %d times", said);
  CHECK(w.fallen().kind == KILO_CORE_FAULT_KIND_HUNG && w.fallen().core == 3 && w.fallen().ms >= hang / 1000 && w.fallen().ms < hang / 800);
  const int turns = w.turns;
  CHECK(!w.step() && w.turns == turns && !w.look(clock.t));  // (it came back: its core does nothing any more)
  w.fault(KILO_CORE_FAULT_KIND_DATA, 1);
  CHECK(w.fallen().kind == KILO_CORE_FAULT_KIND_HUNG);  // the first is kept
}

// Nothing of a session moves him: up to its end the board is sent what it was sent without one.
void test_a_session_moves_nothing() {
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> sent[2];
  for (int with = 0; with < 2; with++) {
    VisionRig r;
    r.start();
    r.run_ms(3000);
    if (with) CHECK(r.mind.sight_session(1).on == 1);
    r.run_ms(5000);
    for (const Sent& s : r.body.sent) sent[with].push_back({s.type, s.payload});
  }
  CHECKF(sent[0] == sent[1], "%zu frames, %zu with a session", sent[0].size(), sent[1].size());
}

// The estimator's worker: a picture's tracks wait until the body's streams have come as far as the picture, its stage then has
// them up to that moment and no further, each picture once and in order; what it makes is there for everybody, and its times
// are in the recording.
void test_the_estimators_worker() {
  VisionRig r;
  Order map(r.body.clock, r.mind.kilo().body);
  r.mind.attach_map(map, false);
  CHECK(r.mind.kilo().around != nullptr && !r.mind.kilo().around->here.any);
  r.start();
  // sight's worker hands it every picture's tracks, each once and in order
  r.run_ms(1500);
  CHECKF(map.runs.size() >= 18, "%zu pictures' tracks from sight's worker in 1.5 s", map.runs.size());
  for (size_t i = 1; i < map.runs.size(); i++) CHECK(map.runs[i].frame == map.runs[i - 1].frame + 1 && map.runs[i].t_us > map.runs[i - 1].t_us);
  // from here the test hands them over itself
  r.vision.hands_to(nullptr);
  r.run_ms(200);
  const size_t from_sight = map.runs.size();
  map.runs.clear();
  uint32_t handed = 0, late = 0;
  std::vector<uint64_t> stamps;
  for (; handed < 60; handed++) {
    vision::Tracks t = {};
    t.frame = 100 + handed;
    // a picture is handed over some way after it came, as sight's core takes its time; now and then the body is behind it
    const uint64_t stamp = r.body.clock.t - (handed % 7 == 0 ? 0 : 30000);
    late += handed % 7 == 0;
    stamps.push_back(stamp);
    map.hand(t, stamp, 66667);
    r.run_ms(68);
  }
  r.run_ms(200);
  CHECKF(map.runs.size() == handed, "%zu runs of %u", map.runs.size(), handed);
  uint32_t reading = 0;
  for (size_t i = 0; i < map.runs.size(); i++) {
    const Order::Run& x = map.runs[i];
    CHECK(x.frame == 100 + i && x.t_us == stamps[i]);
    CHECKF(x.sample_us >= (int64_t)x.t_us && x.sample_before_us < (int64_t)x.t_us, "picture %zu at %lld: samples to %lld, before it %lld", i,
           (long long)x.t_us, (long long)x.sample_us, (long long)x.sample_before_us);
    CHECK(x.reading >= reading);
    reading = x.reading;
  }
  CHECK(late > 5 && reading > 100);
  const state::Around& around = *r.mind.kilo().around;
  CHECKF(around.here.any && around.here.frame == 99 + handed && around.here.x == handed + from_sight, "the newest: %u, made of the one before each time: %.0f",
         (unsigned)around.here.frame, around.here.x);
  size_t times = 0;
  for (const auto& t : all<kilo_rec_timing_t>(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_TIMING))
    times += t.v.stage == KILO_STAGE_HALF && t.v.seq >= 100 && t.v.result == KILO_STAGE_RESULT_RAN && t.v.took_us == 0;
  CHECKF(times >= handed, "%zu of its times recorded", times);
  // the body silent: a picture is not kept waiting for ever
  r.body.telemetry_on = r.body.imu_raw = false;
  vision::Tracks t = {};
  t.frame = 500;
  map.hand(t, r.body.clock.t + 1000, 66667);
  r.run_ms(50);
  CHECK(map.runs.back().frame != 500);
  r.run_ms(100);
  CHECK(map.runs.back().frame == 500);
  // no room: counted and said, the pictures it has kept whole; closed, it takes no more
  for (uint32_t i = 0; i < 12; i++) t.frame = 600 + i, map.hand(t, r.body.clock.t, 66667);
  r.run_ms(100);
  const ShedSaid lost = shed_said(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_FRAME);
  CHECKF(lost.why == KILO_SHED_WHY_MAP && lost.count == 4 && map.runs.back().frame == 607, "%u lost, the last run %u", (unsigned)lost.count, (unsigned)map.runs.back().frame);
  map.close();
  const size_t runs = map.runs.size();
  map.hand(t, r.body.clock.t, 66667);
  r.run_ms(300);
  CHECK(map.runs.size() == runs && map.idle());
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
  ShedSaid raw = shed_said(rs, KILO_WALK_RECORD_RAW), half = shed_said(rs, KILO_WALK_RECORD_HALF), small = shed_said(rs, KILO_WALK_RECORD_REDUCED);
  CHECK(raw.why == KILO_SHED_WHY_RAM && half.why == KILO_SHED_WHY_RAM && small.why == KILO_SHED_WHY_RAM);
  CHECKF(raw.first_us < half.first_us && half.first_us < small.first_us, "the whole frames go first, then the working pictures");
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
  explicit CardVisionRig(FakeCard& c, uint32_t ram = 32u << 20, made::MadeCamera::Paint paint = made::pattern)
      : VisionRig(ram, std::move(paint)), card(c), core(hand, c, body.clock), saver(body.clock, mind.log(), mind.recorder(), mind.log(), c, hand) {
    c.set_clock(body.clock);
    c.write_us = 33000;  // a block, as the Pi's bench measured it
    card_core = &core;
    mind.attach_saver(saver);
  }
  std::vector<Rec> on_card(uint32_t boot) { return on(card.files, boot); }
  // The records of a boot in what a card holds (or held: FakeCard::on_open).
  static std::vector<Rec> on(const std::map<std::string, std::vector<uint8_t>>& files, uint32_t boot) {
    std::vector<Rec> out;
    char pre[32];
    std::snprintf(pre, sizeof pre, "kilorec/b%05u-s", (unsigned)boot);
    for (const auto& kv : files) {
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
  {  // as he is by default, awake and sight not in use: no picture a person could look at, and the card keeps up
    FakeCard card;
    CardVisionRig r(card, 16u << 20);
    r.vision.use(false);
    r.start();
    r.run_ms(20000);
    const std::vector<Rec> rs = r.on_card(1);
    CHECK(r.mind.recorder().shed(KILO_WALK_RECORD_RAW) == 0 && r.mind.recorder().shed(KILO_WALK_RECORD_REDUCED) == 0);
    CHECKF(pictures(rs, KILO_WALK_RECORD_RAW).empty() && pictures(rs, KILO_WALK_RECORD_HALF).empty() && pictures(rs, KILO_WALK_RECORD_REDUCED).size() > 250 &&
               count_kind(rs, KILO_WALK_RECORD_TRACKS) > 250, "%zu whole frames, %zu working pictures on the card", pictures(rs, KILO_WALK_RECORD_RAW).size(),
           pictures(rs, KILO_WALK_RECORD_HALF).size());
    CHECKF(r.saver.behind_max_s() <= 2 && r.saver.cap() == (512ull - KILO_HOST_RECORD_CARD_RESERVE_MB) << 20,
           "%u s behind, room for %u MB", (unsigned)r.saver.behind_max_s(), (unsigned)(r.saver.cap() >> 20));
  }
  // with sight in use: the working picture once a second and a whole frame every five
  FakeCard card;
  CardVisionRig r(card, 16u << 20);
  r.start();
  r.run_ms(20000);
  CHECK(r.mind.recorder().shed(KILO_WALK_RECORD_RAW) == 0 && r.mind.recorder().shed(KILO_WALK_RECORD_REDUCED) == 0);
  CHECKF(r.saver.behind_max_s() <= 4, "%u s behind", (unsigned)r.saver.behind_max_s());
  r.core.extra_us = 60000000;  // one call that takes a minute
  r.run_ms(1500);
  r.core.extra_us = 0;
  r.run_ms(110000);
  std::vector<Rec> rs = r.on_card(1);
  ShedSaid raw = shed_said(rs, KILO_WALK_RECORD_RAW);
  CHECKF(raw.count > 0 && raw.why == KILO_SHED_WHY_RAM && raw.last_why == KILO_SHED_WHY_RECORDED_AGAIN, "%u shed, last %u",
         (unsigned)raw.count, raw.last_why);
  check_body_whole(rs);
}

// The estimator's worker with a hand on its landmarks: standing before a wall he moves the camera nowhere, so no point he
// follows gets a distance, and keyframes with no landmark placed are no map (nothing of them is saved or loaded). The
// tests of the map's file need a map: the landmarks he follows are given one distance, as a step aside would give them.
struct Placing final : map::Worker {
  using map::Worker::Worker;
  void picture(const Seen& seen) override {
    map::Worker::picture(seen);
    for (map::Landmark& l : estimate_.landmark)
      if (l.used() && !l.placed() && l.track != map::kNoTrack) l.rho = 1.0f / 800, l.var = l.rho * l.rho / 100, l.flags |= map::Landmark::kPlaced | map::Landmark::kTell;
  }
};

// A boot with a card and the estimator, before a wall.
struct Boot : CardVisionRig {
  std::unique_ptr<Placing> map;
  // (a wall that stands still before him: corners to follow, and a keyframe of them)
  // own_core: nobody steps the estimator's worker but the test (on the Pi: its core).
  explicit Boot(FakeCard& c, bool own_core = false)
      : CardVisionRig(c, 64u << 20, [](uint32_t x, uint32_t y, uint32_t seq) { return wall(x, y, seq, 0); }), map(new Placing(body.clock, mind.kilo().body)) {
    mind.attach_map(*map, own_core);
  }
  std::vector<uint8_t> files() {
    std::vector<uint8_t> out;
    for (const auto& f : all<kilo_rec_map_file_t>(ram_records(mind.recorder().flight()), KILO_WALK_RECORD_MAP_FILE)) out.push_back(f.v.event);
    return out;
  }
};
constexpr const char* kFile = "kilomap/map.kmap";
constexpr const char* kNew = "kilomap/map.new";
constexpr const char* kSetAside = "kilomap/map.aside";

// The map on the card: a file of its own beside the recordings. It is written as he is put into maintenance, read at the
// next start, set aside when it is not one he loads, and removed when he is asked to forget it; MAP_FILE says each.
void test_the_map_on_the_card() {
  FakeCard card;
  size_t recordings = 0;
  {
    Boot r(card);
    r.start();
    r.run_ms(8000);
    CHECK(card.files.count(kFile) == 0);
    kilo_host_map_status_t st = r.mind.map_asked(0);
    int wheres = 0, no_view = 0, no_body = 0;
    for (const auto& w : all<kilo_rec_where_t>(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE))
      wheres++, no_view += (w.v.flags & KILO_WHERE_FLAGS_NO_VIEW) != 0, no_body += (w.v.flags & KILO_WHERE_FLAGS_NO_BODY) != 0;
    CHECKF((st.flags & KILO_MAP_STATUS_BEGUN) != 0 && st.began == KILO_MAP_FILE_EVENT_NONE && st.keys >= 1 && st.saves == 0,
           "%u keyframes, %u landmarks, flags %02x; %d pictures, the camera's place unknown in %d, nothing of the body in %d", st.keys, st.landmarks, st.flags, wheres,
           no_view, no_body);
    // what is around him is there for everything above: where he is, by the estimator, a picture or two old
    const state::Around& around = *r.mind.kilo().around;
    CHECKF(around.here.any && !around.here.lost && around.here.frame > 60 && std::fabs(around.here.x) < 5 && std::fabs(around.here.heading) < 1,
           "around: any %d, lost %d, picture %u, at %.1f mm", around.here.any, around.here.lost, (unsigned)around.here.frame, around.here.x);
    kilo_host_maintenance_status_t m = {};
    CHECK(r.mind.maintenance(1, &m) == nullptr);
    r.run_ms(4000);
    CHECK(card.files.count(kFile) == 1 && card.files.count("kilomap/map.new") == 0);
    const map::Stored s = map::stored(card.files[kFile].data(), (uint32_t)card.files[kFile].size());
    st = r.mind.map_asked(0);
    CHECKF(s.event == KILO_MAP_FILE_EVENT_LOADED && s.keys >= 1 && st.saves >= 1 && st.saved_bytes == card.files[kFile].size() && st.failed == 0,
           "%u keyframes in %zu bytes, saved %u times", s.keys, card.files[kFile].size(), st.saves);
    const std::vector<uint8_t> said = r.files();
    CHECK(said.size() >= 2 && said[0] == KILO_MAP_FILE_EVENT_NONE && said.back() == KILO_MAP_FILE_EVENT_SAVED);
    for (const auto& kv : card.files) recordings += kv.first.compare(0, 8, "kilorec/") == 0;
    CHECK(recordings > 0);
  }
  const std::vector<uint8_t> kept = card.files[kFile];
  if (kept.empty()) return;
  card.power_cut();  // (he is switched off: a recording's file the card still had open is as far as it was written)
  {  // the next boot begins with it, and forgets it when asked
    Boot r(card);
    r.start();
    r.run_ms(6000);
    kilo_host_map_status_t st = r.mind.map_asked(0);
    CHECKF(st.began == KILO_MAP_FILE_EVENT_LOADED && st.keys >= 1 && !r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_LOADED, "began %u with %u keyframes",
           st.began, st.keys);
    CHECK(card.files[kFile] == kept || map::stored(card.files[kFile].data(), (uint32_t)card.files[kFile].size()).event == KILO_MAP_FILE_EVENT_LOADED);
    r.mind.map_asked(1);
    r.run_ms(3000);
    const std::vector<uint8_t> said = r.files();
    CHECK(std::count(said.begin(), said.end(), (uint8_t)KILO_MAP_FILE_EVENT_CLEARED) == 1);
  }
  {  // one that is damaged is set aside, and he begins with none
    card.power_cut();
    card.files[kFile] = kept;
    card.files[kFile][kept.size() / 2] ^= 0x40;
    Boot r(card);
    r.start();
    r.run_ms(5000);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_DAMAGED && r.mind.map_asked(0).began == KILO_MAP_FILE_EVENT_DAMAGED);
    CHECK(card.files.count("kilomap/map.aside") == 1 && card.files["kilomap/map.aside"].size() == kept.size());
  }
}

// What a power-off, a file that lies, a card that is not there and a map forgotten while it is saved leave of the map.
void test_the_map_goes_no_way_unsaid() {
  // (the card quick: the map waits for the blocks to be saved, and they are not what this is about)
  FakeCard card;
  std::vector<uint8_t> kept;
  {
    const auto own = std::make_unique<Boot>(card);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(8000);
    kilo_host_maintenance_status_t m = {};
    CHECK(r.mind.maintenance(1, &m) == nullptr);
    r.run_ms(4000);
    kept = card.files[kFile];
  }
  CHECK(!kept.empty());
  if (kept.empty()) return;
  const auto of_a_card = [](std::map<std::string, std::vector<uint8_t>> files, FakeCard* c) { c->files = std::move(files); };
  {  // the power went between the remove of the old one and the rename of the new: the new one is his map
    FakeCard c;
    of_a_card({{kNew, kept}}, &c);
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_LOADED && c.files.count(kNew) == 0 && c.files[kFile] == kept);
  }
  {  // ... one half written, and none beside it: damaged, set aside
    FakeCard c;
    of_a_card({{kNew, {kept.begin(), kept.begin() + (long)kept.size() / 2}}}, &c);
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_DAMAGED && c.files.count(kSetAside) == 1 && c.files.count(kFile) == 0);
  }
  {  // both there: the old one is loaded
    FakeCard c;
    of_a_card({{kFile, kept}, {kNew, {1, 2, 3}}}, &c);
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_LOADED);
  }
  {  // whole by its header and its CRC, and it says what cannot be (a scale of 0): as any damaged one
    FakeCard c;
    std::vector<uint8_t> lies = kept;
    constexpr size_t kScale = 8 + 2 * 5 + 4 + 4 + 4;
    for (size_t i = 0; i < 8; i++) lies[kScale + i] = 0;
    CHECK(map::stored(lies.data(), (uint32_t)lies.size()).event == KILO_MAP_FILE_EVENT_LOADED);
    of_a_card({{kFile, lies}}, &c);
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_DAMAGED && r.mind.map_asked(0).began == KILO_MAP_FILE_EVENT_DAMAGED);
    CHECK(c.files[kSetAside] == lies);
  }
  {  // no card: he begins without one and says so; one that comes later has its map read, and he begins anew with it
    FakeCard c;
    of_a_card({{kFile, kept}}, &c);
    c.present = false;
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(12000);
    CHECK(r.files() == std::vector<uint8_t>{KILO_MAP_FILE_EVENT_NO_CARD} && r.mind.map_asked(0).keys >= 1);
    CHECK(count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE) > 20);
    c.present = true;
    r.run_ms(6000);
    const map::Stored was = map::stored(kept.data(), (uint32_t)kept.size());
    CHECKF(r.files() == (std::vector<uint8_t>{KILO_MAP_FILE_EVENT_NO_CARD, KILO_MAP_FILE_EVENT_LOADED}) && r.mind.map_asked(0).began == KILO_MAP_FILE_EVENT_LOADED &&
               r.map->estimate().loaded.keys == was.keys,
           "%zu MAP_FILE records, the last %u; began %u; %u keyframes of the card's %u", r.files().size(), r.files().empty() ? 255 : r.files().back(), r.mind.map_asked(0).began,
           r.map->estimate().loaded.keys, was.keys);
    CHECKF(c.files.count(kSetAside) == 0 && c.files[kFile] == kept, "set aside: %zu; the card's file is as it was: %d", c.files.count(kSetAside), (int)(c.files[kFile] == kept));
    // ... and the pictures go on with it: where he is is said again
    const size_t wheres = count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE);
    r.run_ms(3000);
    CHECK(count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE) > wheres + 20);
    kilo_host_maintenance_status_t m = {};
    CHECK(r.mind.maintenance(1, &m) == nullptr);
    r.run_ms(6000);
    const map::Stored now = map::stored(c.files[kFile].data(), (uint32_t)c.files[kFile].size());
    CHECKF(r.files().back() == KILO_MAP_FILE_EVENT_SAVED && now.event == KILO_MAP_FILE_EVENT_LOADED && now.keys >= was.keys && c.files.count(kSetAside) == 0,
           "the last said %u; %u keyframes on the card (%u before)", r.files().back(), now.keys, was.keys);
  }
  {  // forgotten while it is on its way to the card: nothing of it stays, and no map is said to be saved that is not
    FakeCard c;
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(8000);
    r.mind.map_asked(2);
    for (int i = 0; i < 4000 && !(r.saver.map_saving() && c.files.count(kNew) == 1); i++) r.run_ms(1);
    CHECK(r.saver.map_saving());
    r.mind.map_asked(1);
    r.run_ms(1500);
    const std::vector<uint8_t> said = r.files();
    CHECK(std::count(said.begin(), said.end(), (uint8_t)KILO_MAP_FILE_EVENT_CLEARED) == 1);
    CHECK(std::count(said.begin(), said.end(), (uint8_t)KILO_MAP_FILE_EVENT_SAVED) == (long)r.mind.map_asked(0).saves);
    // the next map is saved as any: what the card has is what was said last
    r.run_ms(4000);
    kilo_host_maintenance_status_t m = {};
    CHECK(r.mind.maintenance(1, &m) == nullptr);
    r.run_ms(4000);
    const auto files = all<kilo_rec_map_file_t>(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_MAP_FILE);
    CHECK(!files.empty() && files.back().v.event == KILO_MAP_FILE_EVENT_SAVED && c.files.count(kFile) == 1 && c.files.count(kNew) == 0);
    if (c.files.count(kFile) == 1) CHECK(files.back().v.crc == map::stored(c.files[kFile].data(), (uint32_t)c.files[kFile].size()).crc);
  }
  {  // forgotten with a half-saved one beside it: neither comes back at the next start
    FakeCard c;
    of_a_card({{kFile, kept}, {kNew, kept}}, &c);
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    r.mind.map_asked(1);
    r.run_ms(3000);
    CHECKF(c.files.count(kNew) == 0, "%zu bytes; %zu under its name, saving %d", c.files[kNew].size(), c.files[kFile].size(), (int)r.saver.map_saving());
  }
}

// A map saved by a boot before a wall, as the card's file has it.
std::vector<uint8_t> a_map_saved() {
  FakeCard card;
  const auto own = std::make_unique<Boot>(card);
  Boot& r = *own;
  r.card.write_us = 1000;
  r.start();
  r.run_ms(8000);
  kilo_host_maintenance_status_t m = {};
  CHECK(r.mind.maintenance(1, &m) == nullptr);
  r.run_ms(4000);
  const std::vector<uint8_t> kept = card.files[kFile];
  CHECK(map::stored(kept.data(), (uint32_t)kept.size()).event == KILO_MAP_FILE_EVENT_LOADED);
  return kept;
}

// Nothing about the map's file keeps him from starting, and a start that ends in it leaves on the card how far it got.
void test_a_start_does_not_hang_on_the_map() {
  const std::vector<uint8_t> kept = a_map_saved();
  if (kept.empty()) return;
  const char* kLog = "kilorec/b00001.log";
  {  // when the map's file is first touched, the card already has this boot's log and its recording, which says the map is next
    FakeCard c;
    c.files[kFile] = kept;
    std::map<std::string, std::vector<uint8_t>> then;
    int opens = 0;
    c.on_open = [&](const char* path) {
      if (std::string(path) == kFile && opens++ == 0) then = c.files;
    };
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(5000);
    const std::vector<Rec> recs = CardVisionRig::on(then, 1);
    int next = 0;
    for (const auto& x : all<kilo_rec_card_t>(recs, KILO_WALK_RECORD_CARD)) next += x.v.event == KILO_CARD_EVENT_MAP_NEXT;
    CHECKF(opens >= 1 && then.count(kLog) == 1 && !then[kLog].empty() && next == 1 && count_kind(recs, KILO_WALK_RECORD_MAP_FILE) == 0,
           "the map's file opened %d times; before the first the card had %zu bytes of the boot's log, %zu records of it, MAP_NEXT %d times", opens,
           then.count(kLog) == 1 ? then[kLog].size() : 0, recs.size(), next);
    CHECK(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_LOADED && !r.saver.map_due());
  }
  {  // the estimator's core stops with the file in its hands: the file is set aside and said, and everything else goes on
    FakeCard c;
    c.files[kFile] = kept;
    const auto own = std::make_unique<Boot>(c, true);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    for (int i = 0; i < 8000 && !(r.saver.scanned() && !r.saver.map_due()); i++) r.run_ms(1);
    CHECK(r.saver.scanned() && !r.saver.map_due() && r.map->began() == 0xFF);
    r.map->fault(KILO_CORE_FAULT_KIND_DATA, 0x1234, 0x5678, 0x9abc);
    r.run_ms(2000);
    const size_t log = c.files[kLog].size();
    const size_t heard = count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_RX);
    r.run_ms(3000);
    CHECK(r.files() == std::vector<uint8_t>{KILO_MAP_FILE_EVENT_LOAD_FAILED} && r.mind.map_asked(0).began == KILO_MAP_FILE_EVENT_LOAD_FAILED);
    CHECKF(c.files.count(kFile) == 0 && c.files[kSetAside] == kept, "%zu bytes set aside", c.files[kSetAside].size());
    CHECK(r.mind.kilo().now.sight.failed == KILO_SIGHT_PART_PLACING && count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_CORE_FAULT) == 1);
    CHECKF(count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_RX) > heard + 100 && c.files[kLog].size() >= log && r.saver.errors() == 0,
           "%zu frames of the body recorded after it", count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_RX) - heard);
  }
  {  // ... stopped before the file came to it: the file had no part in that and stays
    FakeCard c;
    c.files[kFile] = kept;
    const auto own = std::make_unique<Boot>(c, true);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.map->fault(KILO_CORE_FAULT_KIND_NOT_STARTED);
    r.start();
    r.run_ms(5000);
    CHECK(r.files().empty() && c.files[kFile] == kept && c.files.count(kSetAside) == 0 && !r.saver.map_due());
  }
  // The card has his map and does not open it, or does not read it whole: he begins with none, it is said as not whole
  // and set aside as it is, and the map he then makes and saves does not take the place of a file nobody read.
  for (const bool opens : {false, true}) {
    FakeCard c;
    c.files[kFile] = kept;
    (opens ? c.fail_read : c.fail_open) = kFile;
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(8000);
    CHECKF(!r.files().empty() && r.files()[0] == KILO_MAP_FILE_EVENT_DAMAGED && r.mind.map_asked(0).began == KILO_MAP_FILE_EVENT_DAMAGED, "a map that %s: he says %u",
           opens ? "is not read whole" : "does not open", r.files().empty() ? 255u : (unsigned)r.files()[0]);
    CHECKF(c.files.count(kSetAside) == 1 && c.files[kSetAside] == kept, "%zu bytes set aside of %zu", c.files.count(kSetAside) ? c.files[kSetAside].size() : 0, kept.size());
    // ... and through a save of his own map of this boot
    kilo_host_maintenance_status_t m = {};
    CHECK(r.mind.maintenance(1, &m) == nullptr);
    r.run_ms(4000);
    CHECK(c.files[kSetAside] == kept && r.mind.kilo().now.sight.failed == 0);
  }
  {  // a card that takes no save: the map is waited for no longer than a card is, and he begins without it
    FakeCard c;
    c.files[kFile] = kept;
    c.fail_writes = 1 << 30;
    int opens = 0;
    c.on_open = [&](const char* path) { opens += std::string(path) == kFile; };
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(12000);
    CHECK(r.files() == std::vector<uint8_t>{KILO_MAP_FILE_EVENT_NO_CARD} && opens == 0 && c.files[kFile] == kept);
    CHECK(count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE) > 20);
  }
}

// His own maps, when whoever runs the test names them: every .kmap in the directory $KILO_TEST_MAPS (a fetch backs his
// maps up in ~/kilo-logs/maps, never in the repository) is one he starts with: taken in or set aside, said either way,
// and the boot's files are on the card. With the variable not set nothing of the machine it runs on is read: the suite
// goes by made files alone, and gives the same result on every machine. Asked for and no map found there: that fails.
void test_the_maps_backed_up() {
  const char* named = std::getenv("KILO_TEST_MAPS");
  if (named == nullptr || named[0] == 0) return;
  const std::string dir = named;
  std::map<uint32_t, std::vector<uint8_t>> maps;  // by their CRC: each once
  if (DIR* d = opendir(dir.c_str())) {
    while (const dirent* e = readdir(d)) {
      const std::string name = e->d_name;
      if (name.size() < 5 || name.compare(name.size() - 5, 5, ".kmap") != 0) continue;
      std::ifstream in(dir + "/" + name, std::ios::binary);
      std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      if (!bytes.empty()) maps[map::stored(bytes.data(), (uint32_t)bytes.size()).crc] = bytes;
    }
    closedir(d);
  }
  CHECKF(!maps.empty(), "no .kmap in %s (KILO_TEST_MAPS)", dir.c_str());
  for (const auto& kv : maps) {
    const std::vector<uint8_t>& file = kv.second;
    const map::Stored s = map::stored(file.data(), (uint32_t)file.size());
    FakeCard c;
    c.files[kFile] = file;
    const auto own = std::make_unique<Boot>(c);
    Boot& r = *own;
    r.card.write_us = 1000;
    r.start();
    r.run_ms(6000);
    const std::vector<uint8_t> said = r.files();
    const kilo_host_map_status_t st = r.mind.map_asked(0);
    std::printf("  a map backed up: version %u, %u keyframes, %u landmarks, %s, %u bytes: he says %u; then %u keyframes, %u cells known\n", s.version, s.keys,
                s.landmarks, s.grid ? "a grid" : "no grid", s.bytes, said.empty() ? 255 : said[0], st.keys, st.known);
    // (keyframes with no landmark placed are no map: he begins with none, and the file stays until his next map takes its name)
    const uint8_t begins = s.event == KILO_MAP_FILE_EVENT_LOADED && s.landmarks == 0 ? (uint8_t)KILO_MAP_FILE_EVENT_NONE : s.event;
    CHECK(!said.empty() && said[0] == begins && st.began == begins);
    CHECK(s.event == KILO_MAP_FILE_EVENT_LOADED ? c.files.count(kSetAside) == 0 : c.files[kSetAside] == file);
    CHECK(c.files.count("kilorec/b00001.log") == 1 && !r.on_card(1).empty() && r.mind.kilo().now.sight.failed == 0);
    CHECK(count_kind(ram_records(r.mind.recorder().flight()), KILO_WALK_RECORD_WHERE) > 20);
  }
}

// A card nearly full of a boot nobody has fetched: no picture is written over it, the body's records go on; the
// same card with that boot fetched (bN.known) takes pictures.
void test_card_full() {
  for (bool known : {false, true}) {
    FakeCard card;
    card.files["kilorec/b00007-s0000000.krc"] = std::vector<uint8_t>(19400000);  // (room for the first moment's pictures)
    if (known) card.files["kilorec/b7.known"] = {};
    CardVisionRig r(card);
    r.saver.set_cap(20000000);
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

int main(int argc, char**) {
  if (argc > 1) {  // (one test by itself, while working on it)
    test_the_map_on_the_card();
    test_the_map_goes_no_way_unsaid();
    test_a_start_does_not_hang_on_the_map();
    test_the_maps_backed_up();
    return report("test_vision");
  }
  test_runner();
  test_every();
  test_reduce();
  test_the_streams();
  test_no_pictures_in_maintenance();
  test_the_picture_moves();
  test_the_tracks();
  test_while_the_board_is_flashed();
  test_no_camera();
  test_what_sight_did_not_get();
  test_sight_in_use();
  test_c7_from_limp_has_sight_in_use_once_he_is_up();
  test_a_sight_session();
  test_no_sight_limp_or_asleep();
  test_a_core_that_fails();
  test_a_core_that_hangs();
  test_a_session_moves_nothing();
  test_the_estimators_worker();
  test_ram_shedding();
  test_card();
  test_card_full();
  test_the_map_on_the_card();
  test_the_map_goes_no_way_unsaid();
  test_a_start_does_not_hang_on_the_map();
  test_the_maps_backed_up();
  std::printf("  sizeof(Worker) %zu B\n", sizeof(vision::Worker));
  return report("vision");
}
