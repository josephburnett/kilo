// How the camera's sensor exposes, as recorded (EXPOSURE): the first answer and every change of it, with the frame it
// was asked after, never one twice; a sensor that stops answering is said once; one too slow for the frame rate is not
// asked; and no recorded picture is lost for the asking.
#include <memory>
#include <vector>
#include "made_pictures.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "vision/worker.h"

using namespace kilo;

namespace {

using Exposures = std::vector<Found<kilo_rec_exposure_t>>;

// The worker and a recorder, no mind: a frame a step, 15 a second.
struct Sight {
  FakeClock clock;
  CaptureLog log;
  FakeSerial serial;
  SerialLink link{serial, clock, log};
  record::Recorder rec{clock, link};
  std::vector<uint8_t> mem = std::vector<uint8_t>(32u << 20);
  state::Body body;
  made::MadeCamera camera{clock, true};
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

void test_each_change_once() {
  Sight s;
  s.frames(4 * made::MadeCamera::kExposedFrames);
  const std::vector<Rec> rs = s.records();
  const Exposures es = all<kilo_rec_exposure_t>(rs, KILO_WALK_RECORD_EXPOSURE);
  const size_t frames = count_kind(rs, KILO_WALK_RECORD_FRAME);
  CHECKF(es.size() == 5, "%zu", es.size());  // the first, and at 30, 60, 90 and 120 frames
  for (size_t i = 0; i < es.size(); i++) {
    const camera::Exposure want = s.camera.exposes(es[i].v.seq);
    CHECKF(es[i].v.lines == want.lines_q4 && es[i].v.gain == want.gain_q4 && es[i].v.line_ns == want.line_ns, "frame %u",
           (unsigned)es[i].v.seq);
    CHECKF(es[i].v.seq == (i == 0 ? 1 : i * made::MadeCamera::kExposedFrames), "frame %u", (unsigned)es[i].v.seq);
    CHECK(es[i].v.asked_us <= es[i].t_us && es[i].t_us - es[i].v.asked_us < 20000);
  }
  CHECKF(frames >= 118 && count_kind(rs, KILO_WALK_RECORD_SHED) == 0, "%zu frames", frames);
}

void test_no_answer() {
  Sight s;
  s.camera.exposes = [](uint32_t seq) { return seq < 10 || seq >= 20 ? camera::Exposure{4800, 32, 31749} : camera::Exposure(); };
  s.frames(40);
  const Exposures es = all<kilo_rec_exposure_t>(s.records(), KILO_WALK_RECORD_EXPOSURE);
  CHECKF(es.size() == 3 && es[1].v.seq == 10 && es[1].v.lines == 0 && es[1].v.gain == 0 && es[2].v.seq == 20 && es[2].v.lines == 4800,
         "%zu", es.size());
}

void test_not_when_there_is_no_time() {
  ModelNumbers n;
  n.loops.sight.exposure_us = 70000;  // longer than a frame lasts
  Sight s(n);
  s.frames(20);
  const std::vector<Rec> rs = s.records();
  CHECK(count_kind(rs, KILO_WALK_RECORD_EXPOSURE) == 0 && count_kind(rs, KILO_WALK_RECORD_FRAME) >= 18);
}

}  // namespace

int main() {
  test_each_change_once();
  test_no_answer();
  test_not_when_there_is_no_time();
  return report("exposure");
}
