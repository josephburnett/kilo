// The library's call for how the loops' bounds stand to what the loops leave over (learn.h kl_bounds; learn/bound.h): a
// recording run through the mind's own stages, each residual gathered by the bounds it is held to.
#include <stdio.h>
#include <map>
#include <string>
#include "learn.h"
#include "learn/bound.h"
#include "learn/held.h"
#include "over.h"
#include "record/plays.h"

using namespace kilo;
using namespace kilo::learn;

namespace {
struct Residuals {
  std::map<std::string, Values> of;
  void add(const char* name, double v) { of[name].push_back(v); }
};

Residuals left_over(const recording::Recording& r) {
  Residuals out;
  const std::vector<recording::Span> serviced = recording::maintenance(r);
  const BoardPostures postures(r);
  over_records(r, [&](const Replay& over, bool reading) {
    const Replay::Checked& c = over.checked();
    if (c.clock != nullptr && c.clock->due) out.add("board late", c.clock->record().late_max_us / 1000.0);
    if (c.tilt != nullptr && c.tilt->residual.flags & KILO_TILT_FLAGS_GYRO)
      out.add("tilt off the gyro", c.tilt->residual.pitch / 256.0), out.add("tilt off the gyro", c.tilt->residual.roll / 256.0);
    if (c.tilt != nullptr && c.tilt->residual.flags & KILO_TILT_FLAGS_GRAVITY)
      out.add("tilt off gravity", c.tilt->residual.gravity_pitch / 256.0), out.add("tilt off gravity", c.tilt->residual.gravity_roll / 256.0);
    if (!reading) return;
    const int64_t t = (int64_t)over.reading().heard_us;
    for (const recording::Span& s : serviced)
      if (t >= s.from_us && (s.to_us == recording::kNoTime || t < s.to_us)) return;  // (worked on, or on the charger)
    if (over.pack_residual().any) out.add("pack off", over.pack_residual().off_mv);
    if (over.reading().failed()) return;
    const kilo_rec_posture_error_t e = state::posture_error_record(over.reading(), over.sensed());
    // (the posture he is in and his servos hold: limp he lies as he fell)
    if (e.against == (uint8_t)over.sensed().is() && over.sensed().upright() && (over.reading().t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) != 0) {
      // (against the attitude his board held the posture at)
      double pitch = 0, roll = 0;
      postures.attitude(t, over.sensed().where(), &pitch, &roll);
      const PitchRoll<double> off = tilt_off_deg(over.reading().t.pitch / 16.0, over.reading().t.roll / 16.0, pitch, roll);
      if (e.has_pitch) out.add("posture off", off.pitch);
      out.add("posture off", off.roll);
    }
    const perception::TouchResidual& touch = over.touch_residual();
    if (touch.due && touch.second.readings != 0) {
      out.add("touch tilt", touch.second.tilt / 16.0), out.add("touch moved", touch.second.moved / 16.0);
      out.add("touch jolt", touch.second.jolt / 16.0), out.add("touch turns", touch.second.turns), out.add("touch rock", touch.second.rock / 16.0);
    }
  });
  for (const recording::Watched& w : recording::watched(r))
    for (int a = 0; a < 2; a++)
      if (w.predicted[a]) out.add(w.move == KILO_WATCH_MOVE_WALK ? "walk off" : "play off", w.off[a] / 16.0);
  return out;
}

struct Bound {
  const char *number, *of, *what;
  double at;
};
std::vector<Bound> bounds() {
  static const ModelNumbers numbers;
  const auto& n = numbers.loops;
  return {
      {"loops.percepts.tilt_deg", "touch tilt", "seconds his own doing did not move him", n.percepts.tilt_deg},
      {"loops.percepts.pickup_deg", "touch moved", "seconds his own doing did not move him", n.percepts.pickup_deg},
      {"loops.percepts.tap_min_deg", "touch jolt", "seconds his own doing did not move him", n.percepts.tap_min_deg},
      {"loops.percepts.startle_deg", "touch jolt", "seconds his own doing did not move him", n.percepts.startle_deg},
      {"loops.percepts.startle_rate_dps", "touch turns", "seconds his own doing did not move him", n.percepts.startle_rate_dps},
      {"loops.percepts.pet_min_deg", "touch rock", "seconds his own doing did not move him", n.percepts.pet_min_deg},
      {"loops.card.pack_off_mv", "pack off", "readings of the pack", (double)n.card.pack_off_mv},
      {"loops.posture.model_error_deg", "posture off", "readings of an axis in a posture held", n.posture.model_error_deg},
      {"loops.cross.disagree_tilt_deg", "tilt off the gyro", "readings of an axis he turned about", n.cross.disagree_tilt_deg},
      {"loops.cross.disagree_gravity_deg", "tilt off gravity", "readings of an axis while he was still", n.cross.disagree_gravity_deg},
      {"loops.cross.disagree_late_ms", "board late", "seconds, the latest reading of each", n.cross.disagree_late_ms},
      {"loops.walk.gate_deg", "walk off", "readings of an axis in a walk", n.walk.gate_deg},
      {"loops.walk.catch_deg", "walk off", "readings of an axis in a walk", n.walk.catch_deg},
      {"loops.watch.losing_band_deg", "play off", "readings of an axis in a play", n.watch.losing_band_deg},
  };
}
}  // namespace

extern "C" int kl_bounds(const void* r, kl_bound* o, int cap) {
  const Residuals left = left_over(*static_cast<const recording::Recording*>(r));
  int n = 0;
  for (const Bound& b : bounds()) {
    const auto of = left.of.find(b.of);
    if (of == left.of.end()) continue;
    const Stands s = stands(of->second, b.at);
    if (n++ >= cap) continue;
    kl_bound& x = o[n - 1];
    x = {};
    snprintf(x.number, sizeof x.number, "%s", b.number);
    snprintf(x.what, sizeof x.what, "%s", b.what);
    x.n = s.n, x.past = s.past, x.usual = rounded(s.usual, 2), x.most = rounded(s.most, 2);
  }
  return n;
}
