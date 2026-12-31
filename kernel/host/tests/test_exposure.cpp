// The sensor's registers through the worker (vision/worker.h, camera/sensor.h), as recorded: EXPOSURE, the exposure and the
// gain as read, the first answer and every change once; EXPOSURE_SET, what came of each write. A sensor that takes the
// mind's setting reads it back and is the mind's from then on; one that refuses, reads back otherwise or is not to be set
// keeps its own automatics, and the recording says which; one that stops answering is said once; one too slow for the frame
// rate is not asked; and no recorded picture is lost for the asking.
#include <algorithm>
#include <memory>
#include <vector>
#include "camera/sensor.h"
#include "made_pictures.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "vision/worker.h"

using namespace kilo;

namespace {

using Exposures = std::vector<Found<kilo_rec_exposure_t>>;
using Sets = std::vector<Found<kilo_rec_exposure_set_t>>;
constexpr uint32_t kOwnFrames = made::MadeCamera::kOwnFrames;  // the made automatics choose anew this often
constexpr uint8_t kByHand = camera::sensor::kExposureByHand | camera::sensor::kGainByHand;

// The worker and a recorder, no mind: a frame a step, 15 a second.
struct Sight {
  FakeClock clock;
  CaptureLog log;
  FakeSerial serial;
  SerialLink link{serial, clock, log};
  record::Recorder rec{clock, link};
  std::vector<uint8_t> mem = std::vector<uint8_t>(32u << 20);
  state::Body body;
  bool lit = false;  // its pictures go by how the sensor is set: the pattern, brighter with the exposure and the gain
  made::MadeCamera camera{clock, true, [this](uint32_t x, uint32_t y, uint32_t seq) {
                            if (!lit) return made::pattern(x, y, seq);
                            if (seq != painted) painted = seq, light = camera.made(seq).lines_q4 / 16.0 * camera.made(seq).gain_q4 / 16.0 / 3000;
                            const double v = made::pattern(x, y, 0) * light;
                            return (uint16_t)(v > 1023 ? 1023 : v);
                          }};
  uint32_t painted = 0;
  double light = 0;
  std::unique_ptr<vision::Worker> worker;
  explicit Sight(const ModelNumbers& n = ModelNumbers()) : body(MindRig::kFreshPack, n) {
    rec.attach(mem.data(), (uint32_t)mem.size(), 0, clock.now_us());
    worker = std::make_unique<vision::Worker>(clock, camera, body);
  }
  void frames(uint32_t n) {
    for (uint32_t i = 0; i < n * 17; i++) {  // 4 ms a pass
      clock.advance_ms(4);
      worker->step();
      worker->record(rec, clock.now_us(), 0, 0);
    }
  }
  std::vector<Rec> records() { return ram_records(rec.flight()); }
};

size_t with(const Sets& s, uint8_t result) {
  size_t n = 0;
  for (const auto& x : s) n += x.v.result == result;
  return n;
}

// A sensor whose registers do not take writes: its automatics stay, every change of theirs is recorded once, and the
// recording says the mind tried [loops.light] tries times and gave up.
void test_refused_keeps_its_own() {
  Sight s;
  s.frames(4 * kOwnFrames);
  const std::vector<Rec> rs = s.records();
  const Exposures es = all<kilo_rec_exposure_t>(rs, KILO_WALK_RECORD_EXPOSURE);
  const Sets sets = all<kilo_rec_exposure_set_t>(rs, KILO_WALK_RECORD_EXPOSURE_SET);
  const size_t frames = count_kind(rs, KILO_WALK_RECORD_FRAME);
  CHECKF(es.size() == 5, "%zu", es.size());  // the first, and at 30, 60, 90 and 120 frames
  for (size_t i = 0; i < es.size(); i++) {
    const camera::Exposure want = s.camera.own(es[i].v.seq);
    CHECKF(es[i].v.lines == want.lines_q4 && es[i].v.gain == want.gain_q4 && es[i].v.line_ns == vision::line_ns(s.body), "frame %u",
           (unsigned)es[i].v.seq);
    CHECKF(es[i].v.seq == (i == 0 ? 1 : i * kOwnFrames), "frame %u", (unsigned)es[i].v.seq);
    CHECK(es[i].v.asked_us <= es[i].t_us && es[i].t_us - es[i].v.asked_us < 20000);
  }
  const uint32_t tries = (uint32_t)s.body.numbers.loops.light.tries;
  CHECKF(sets.size() == tries + 1 && with(sets, KILO_EXPOSE_RESULT_REFUSED) == tries && sets.back().v.result == KILO_EXPOSE_RESULT_GAVE_UP &&
             sets.back().v.by_hand == 0 && sets.back().v.tries == tries,
         "%zu sets", sets.size());
  CHECK(s.worker->control() == KILO_EXPOSE_RESULT_GAVE_UP && s.camera.writes == 0);
  CHECKF(frames >= 118 && count_kind(rs, KILO_WALK_RECORD_SHED) == 0, "%zu frames", frames);
}

// One that takes them: the first write is read back as asked, by hand; EXPOSURE has what EXPOSE asked; the frame's length is
// the model's.
void test_taken_is_the_minds() {
  Sight s;
  s.camera.takes = s.lit = true;
  s.frames(40);
  const std::vector<Rec> rs = s.records();
  const Sets sets = all<kilo_rec_exposure_set_t>(rs, KILO_WALK_RECORD_EXPOSURE_SET);
  const auto asks = all<kilo_rec_expose_t>(rs, KILO_WALK_RECORD_EXPOSE);
  const Exposures es = all<kilo_rec_exposure_t>(rs, KILO_WALK_RECORD_EXPOSURE);
  CHECKF(!sets.empty() && with(sets, KILO_EXPOSE_RESULT_SET) == sets.size(), "%zu sets", sets.size());
  for (const auto& x : sets)
    CHECKF(x.v.by_hand == kByHand && x.v.frame_lines % (uint32_t)s.body.numbers.model.camera.frame_lines == 0 && x.v.tries == 0,
           "frame %u: by hand %u, %u lines", (unsigned)x.v.seq, x.v.by_hand, x.v.frame_lines);
  CHECK(s.worker->control() == KILO_EXPOSE_RESULT_SET && s.camera.writes > 0 && !asks.empty());
  // each setting read back is the one asked last before it
  for (const auto& e : es) {
    if (e.v.seq < sets.front().v.seq) continue;
    const kilo_rec_expose_t* asked = nullptr;
    for (const auto& a : asks)
      if (a.v.seq <= e.v.seq) asked = &a.v;
    CHECKF(asked != nullptr && asked->lines == e.v.lines && asked->gain == e.v.gain, "frame %u", (unsigned)e.v.seq);
  }
  CHECK(count_kind(rs, KILO_WALK_RECORD_SIGHT_LIGHT) >= 38 && count_kind(rs, KILO_WALK_RECORD_SHED) == 0);
}

// One whose registers are not what the mind takes them for: read back otherwise, so many times, and its automatics are on again.
void test_read_back_otherwise() {
  Sight s;
  s.camera.takes = s.camera.garbles = true;
  s.frames(40);
  const Sets sets = all<kilo_rec_exposure_set_t>(s.records(), KILO_WALK_RECORD_EXPOSURE_SET);
  const uint32_t tries = (uint32_t)s.body.numbers.loops.light.tries;
  // (the switch to by hand alone is taken; then each setting lands as another)
  CHECKF(sets.size() == tries + 2 && sets[0].v.result == KILO_EXPOSE_RESULT_SET && with(sets, KILO_EXPOSE_RESULT_DIFFERS) == tries &&
             sets.back().v.result == KILO_EXPOSE_RESULT_GAVE_UP && sets.back().v.by_hand == 0,
         "%zu sets", sets.size());
  CHECK(s.worker->control() == KILO_EXPOSE_RESULT_GAVE_UP);
  const uint32_t writes = s.camera.writes;
  s.frames(20);
  CHECK(s.camera.writes == writes);  // nothing more is written
}

// One that takes every setting, and whose pictures stay as they were whatever is set: after [loops.light] deaf_changes
// steps that did not show, its automatics are on again.
void test_pictures_that_do_not_answer() {
  Sight s;
  s.camera.takes = true;
  s.frames(60);
  const Sets sets = all<kilo_rec_exposure_set_t>(s.records(), KILO_WALK_RECORD_EXPOSURE_SET);
  const auto left = all<kilo_rec_light_residual_t>(s.records(), KILO_WALK_RECORD_LIGHT_RESIDUAL);
  CHECKF(sets.size() >= 3 && with(sets, KILO_EXPOSE_RESULT_SET) == sets.size() - 1 && sets.back().v.result == KILO_EXPOSE_RESULT_GAVE_UP &&
             sets.back().v.by_hand == 0 && sets.back().v.tries == 0,
         "%zu sets", sets.size());
  int deaf = 0;
  for (const auto& l : left) deaf = std::max(deaf, (int)l.v.deaf);
  // (the frame is its own length again: his pictures would come at a half or a quarter of the rate for the rest of the boot)
  CHECKF(sets.back().v.frame_lines == s.body.numbers.model.camera.frame_lines, "given back with a frame of %u lines", (unsigned)sets.back().v.frame_lines);
  CHECKF(deaf >= s.body.numbers.loops.light.deaf_changes && s.worker->control() == KILO_EXPOSE_RESULT_GAVE_UP, "%d not answered", deaf);
  const uint32_t writes = s.camera.writes;
  s.frames(20);
  CHECK(s.camera.writes == writes);
}

// The model says the mind is not to set it: nothing is written, and that is said once.
void test_left_to_itself() {
  ModelNumbers n;
  n.loops.light.control = 0;
  Sight s(n);
  s.camera.takes = true;
  s.frames(40);
  const std::vector<Rec> rs = s.records();
  const Sets sets = all<kilo_rec_exposure_set_t>(rs, KILO_WALK_RECORD_EXPOSURE_SET);
  CHECKF(sets.size() == 1 && sets[0].v.result == KILO_EXPOSE_RESULT_OWN_LEFT && sets[0].v.by_hand == 0, "%zu sets", sets.size());
  CHECK(s.camera.writes == 0 && s.worker->control() == KILO_EXPOSE_RESULT_OWN_LEFT);
  CHECK(count_kind(rs, KILO_WALK_RECORD_EXPOSE) > 0);  // (what it would ask is still said)
}

void test_no_answer() {
  Sight s;
  s.camera.own = [](uint32_t seq) {
    camera::Exposure e;
    if (seq < 10 || seq >= 20) e.lines_q4 = 4800, e.gain_q4 = 32;
    return e;
  };
  s.frames(40);
  const Exposures es = all<kilo_rec_exposure_t>(s.records(), KILO_WALK_RECORD_EXPOSURE);
  CHECKF(es.size() == 3 && es[1].v.seq == 10 && es[1].v.lines == 0 && es[1].v.gain == 0 && es[2].v.seq == 20 && es[2].v.lines == 4800,
         "%zu", es.size());
}

void test_not_when_there_is_no_time() {
  ModelNumbers n;
  n.loops.sight.exposure_us = 70000;  // longer than a frame lasts
  Sight s(n);
  s.camera.takes = true;
  s.frames(20);
  const std::vector<Rec> rs = s.records();
  CHECK(count_kind(rs, KILO_WALK_RECORD_EXPOSURE) == 0 && count_kind(rs, KILO_WALK_RECORD_EXPOSURE_SET) == 0 && s.camera.writes == 0 &&
        count_kind(rs, KILO_WALK_RECORD_FRAME) >= 18);
}

// The bus runs out of time in the middle: nothing hangs, the write counts as refused, and the next frame tries again.
void test_bus_out_of_time() {
  ModelNumbers n;
  n.loops.sight.exposure_us = 600;  // five registers' worth
  Sight s(n);
  s.camera.takes = true;
  s.frames(20);
  const std::vector<Rec> rs = s.records();
  const Exposures es = all<kilo_rec_exposure_t>(rs, KILO_WALK_RECORD_EXPOSURE);
  CHECKF(es.size() == 1 && es[0].v.lines == 0, "%zu", es.size());  // it never read all nine
  CHECK(count_kind(rs, KILO_WALK_RECORD_FRAME) >= 18 && s.worker->control() == KILO_EXPOSE_RESULT_SET);
}

}  // namespace

int main() {
  test_refused_keeps_its_own();
  test_taken_is_the_minds();
  test_read_back_otherwise();
  test_pictures_that_do_not_answer();
  test_left_to_itself();
  test_no_answer();
  test_not_when_there_is_no_time();
  test_bus_out_of_time();
  return report("exposure");
}
