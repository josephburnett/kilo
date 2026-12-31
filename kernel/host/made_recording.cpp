#include "made_recording.h"
#include <math.h>
#include <stdio.h>
#include <memory>
#include "core/replay.h"
#include "made_pictures.h"
#include "map/worker.h"
#include "record/recorder.h"
#include "vision/worker.h"

namespace made {

using namespace kilo;

namespace {
struct Set final : Clock {
  uint64_t t = 0;
  uint64_t now_us() override { return t; }
};
struct Nobody final : Serial, Log {
  int32_t read(uint8_t*, uint32_t) override { return 0; }
  int32_t write(const uint8_t*, uint32_t n) override { return (int32_t)n; }
  uint32_t tx_free() override { return 4096; }
  bool set_baud(uint32_t) override { return true; }
  void write(LogLevel, const char*) override {}
};
}  // namespace

std::string Which::mark() const { return "made scene=" + scene + " seed=" + std::to_string(seed) + " seen=" + (his ? "his" : "exact"); }

bool Which::of(const std::string& mark, Which* out) {
  char name[24], seen[8];
  unsigned s;
  if (sscanf(mark.c_str(), "made scene=%23s seed=%u seen=%7s", name, &s, seen) != 3) return false;
  *out = {name, s, std::string(seen) == "his"};
  return true;
}

bool Which::make(const state::Body& body, Made* out) const {
  const Seeing seeing = his ? Seeing::his(body) : Seeing();
  return named(scene, seed, body, out, nullptr, &seeing);
}

std::vector<uint8_t> recording_of(const Which& which, const state::Body& body, bool session) {
  Made m;
  if (!which.make(body, &m)) return {};
  How how;
  how.session = session;
  return recording_of(m, which.mark(), body, how);
}

std::vector<uint8_t> recording_of(Made& m, const std::string& mark, const state::Body& body, const How& how) {
  Set clock;
  clock.t = (uint64_t)Run::kBegins;
  Nobody nobody;
  SerialLink link(nobody, clock, nobody);
  record::Recorder rec(clock, link);
  std::vector<uint8_t> mem(256u << 20);
  rec.attach(mem.data(), (uint32_t)mem.size(), 0, 0);
  rec.flight().append(KILO_WALK_RECORD_MARK, clock.t, mark.data(), (uint32_t)mark.size());

  Scene& scene = *m.scene;
  MadeCamera camera(clock, true, [&scene, &how](uint32_t x, uint32_t y, uint32_t seq) {
    return seq >= how.dark_from && seq <= how.dark_to && how.dark_to != 0 ? (uint16_t)0 : scene.pixels(seq)[y * kilo::camera::kWidth + x];
  });
  // (its registers are read only: its pictures are the scene's, exposed as the scene says, whatever is asked)
  const double exposed_lines = scene.seeing().exposure_ms * 1000 / body.numbers.model.camera.line_us;
  const double own_gain = how.own_gain;
  camera.own = [=](uint32_t) {
    kilo::camera::Exposure e;
    e.lines_q4 = (uint32_t)lround(16 * exposed_lines) + 1, e.gain_q4 = (uint16_t)lround(16 * own_gain);
    return e;
  };
  if (how.sets) {
    camera.takes = true;
    const double line_ms = body.numbers.model.camera.line_us / 1000;
    scene.shot_by([&camera, line_ms](uint32_t seq) {
      const kilo::camera::Exposure e = camera.made(seq);
      return Shot{camera.end_us(seq), e.lines_q4 / 16.0 * line_ms, e.gain_q4 / 16.0};
    });
  }
  const auto vision = std::make_unique<vision::Worker>(clock, camera, body);
  const auto map = std::make_unique<map::Worker>(clock, body);
  const auto body_said = std::make_unique<Replay>(body.numbers);  // the board's clock and what follows of it, as the mind has them
  body_said->tells(vision.get());
  body_said->tells(map.get());
  vision->hands_to(map.get());
  map->begin(how.map != nullptr ? how.map->data() : nullptr, how.map != nullptr ? (uint32_t)how.map->size() : 0);
  map->step();
  if (how.session) vision->use(true), vision->session(rec, true, clock.t);

  size_t next = 0;
  const std::vector<Record>& records = m.run->records();
  constexpr int64_t kPass = 2000;
  for (int64_t t = Run::kBegins; t < m.run->to_us() + 200000; t += kPass) {
    for (; next < records.size() && records[next].t_us <= t; next++) {
      const Record& r = records[next];
      const uint8_t* p = (const uint8_t*)r.payload.data();
      const uint32_t n = (uint32_t)r.payload.size();
      clock.t = (uint64_t)std::max<int64_t>(r.t_us, (int64_t)clock.t);
      rec.on_frame(r.kind == KILO_WALK_RECORD_TX, p[0], p[1], p + 2, (uint8_t)(n - 2), clock.t);
      body_said->feed(r.kind, clock.t, p, n);
    }
    clock.t = (uint64_t)t;
    if (how.blind) continue;
    if (t <= m.run->to_us()) vision->step();
    map->step();
    vision->record(rec, clock.t, rec.flight().next_seq(), 0);
    map->record(rec, clock.t);
  }
  if (how.map_after != nullptr) {
    uint32_t n = 0;
    map->saved();  // (whatever it packed on the way)
    map->save_now();
    for (int i = 0; i < 4 && map->to_save(&n) == nullptr; i++) map->step();
    const uint8_t* file = map->to_save(&n);
    how.map_after->assign(file, file + n);
    map->record(rec, clock.t);
  }
  const record::FlightStore& f = rec.flight();
  std::vector<uint8_t> out;
  for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) out.insert(out.end(), f.block(s), f.block(s) + f.used(s));
  return out;
}

}  // namespace made
