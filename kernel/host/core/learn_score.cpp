// The library's calls for the gains and the waits scored (learn.h kl_tries, kl_scored; learn/score.h): a recording run through
// the mind's own stages with each value of a number that is tried, and what the number's residual then comes to.
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <map>
#include <memory>
#include "learn.h"
#include "learn/score.h"
#include "numbers.h"
#include "over.h"
#include "perception/stillness.h"
#include "util/angle.h"
#include "record/plays.h"

using namespace kilo;
using namespace kilo::learn;

namespace {
constexpr int kValues = sizeof kSpec.loops.score.tried / sizeof kSpec.loops.score.tried[0];
static_assert(kValues == kKlTried);

struct Sum {
  LeftOver all;
  void add(double off) { all.square += off * off, all.n++; }
};
// What a residual comes to about its own middle: the offset is another number's.
struct AboutMiddle {
  double sum = 0, square = 0, n = 0;
  void add(double v) { sum += v, square += v * v, n++; }
  LeftOver left() const { return n > 1 ? LeftOver{square - sum * sum / n, n} : LeftOver(); }
};

// ---- the residuals ---------------------------------------------------------------------------------------------------------
// The pack's reading less what the model expects of it: of the pack and the body the draws are of, outside maintenance.
LeftOver pack_off(const recording::Recording& r, const ModelNumbers& n) {
  Sum s;
  const std::vector<recording::Span> serviced = recording::maintenance(r);
  over_records(r, [&](const Replay& over, bool reading) {
    const int64_t t = (int64_t)over.reading().heard_us;
    if (reading && over.pack_residual().any && std::none_of(serviced.begin(), serviced.end(), [t](const recording::Span& x) { return x.has(t); }))
      s.add(over.pack_residual().off_mv);
  }, INT64_MAX, n);
  return s.all;
}
// A still reading of the gyro less the offset learned before it.
LeftOver offset_off(const recording::Recording& r, const ModelNumbers& n) {
  Sum s;
  double before = NAN;
  over_records(r, [&](const Replay& over, bool reading) {
    if (!reading || over.reading().failed()) return;
    const double yaw = over.reading().t.rate_yaw / 16.0;
    if (!isnan(before) && over.reading().t.mode == KILO_MODE_IDLE && over.sensed().still.still(perception::Still::Level) &&
        fabs(yaw - before) <= n.loops.heading.offset_turn_dps)
      s.add(yaw - before);
    before = over.offset().known() ? over.offset().bias() : NAN;
  }, INT64_MAX, n);
  return s.all;
}
// The seconds whose jolt is past a tap's bound though his own doing is not taken to have moved him in them: 1 each, else 0 (its
// size would be a hand's). A wait too short for a move of his own to be over shows as more of them.
LeftOver touch_off(const recording::Recording& r, const ModelNumbers& n) {
  Sum s;
  over_records(r, [&](const Replay& over, bool reading) {
    const perception::TouchResidual& t = over.touch_residual();
    if (reading && !over.reading().failed() && t.due && t.second.readings != 0) s.add(t.second.jolt / 16.0 > n.loops.percepts.tap_min_deg);
  }, INT64_MAX, n);
  return s.all;
}
// The attitude against gravity in the first minute of a start, once it is believed.
LeftOver settle_off(const recording::Recording& r, const ModelNumbers& n) {
  Sum s;
  over_records(r, [&](const Replay& over, bool) {
    const cross::Tilt* t = over.checked().tilt;
    if (t != nullptr && t->residual.flags & KILO_TILT_FLAGS_GRAVITY) s.add(t->residual.gravity_roll / 256.0), s.add(t->residual.gravity_pitch / 256.0);
  }, r.first_us() + 60000000, n);
  return s.all;
}
// His attitude in a walk less the sway's, each walk's middle taken off.
LeftOver sway_off(const recording::Recording& r, const ModelNumbers& n) {
  std::map<uint32_t, AboutMiddle> of[2];
  recording::each_sway(r, n, [&](uint32_t run, const state::Reading& reading, const engine::Sway& s) {
    of[0][run].add(wrap_a16(reading.t.roll - s.at[0]) / 16.0), of[1][run].add(wrap_a16(reading.t.pitch - s.at[1]) / 16.0);
  });
  LeftOver all;
  for (const auto& axis : of)
    for (const auto& [run, m] : axis) all.square += m.left().square, all.n += m.left().n;
  return all;
}
// How far off the plan's feet he is less the running mean of that before the reading.
LeftOver lean_off(const recording::Recording& r, const ModelNumbers& n) {
  const auto body = std::make_unique<state::Body>(power::MoveTable{nullptr, 0, 0}, n);
  Sum s;
  uint32_t of = 0;
  engine::Lean lean;
  recording::each_sway(r, n, [&](uint32_t run, const state::Reading& reading, const engine::Sway& sway) {
    if (run != of) lean = engine::Lean(), of = run;
    const engine::Lean before = lean;
    engine::walk_lean(*body, reading, sway, before, &lean);
    for (int a = 0; a < 2 && before.n > 0; a++) s.add(lean.err[a] + lean.offset[a] - before.offset[a]);
  });
  return s.all;
}

// Whether the recording has what the number is about: else every value leaves the same, and the stages need not be run.
bool sent(const recording::Recording& r, uint8_t msg) {
  for (const recording::Item& i : r.items())
    if (i.kind == KILO_WALK_RECORD_TX && i.msg == msg) return true;
  return false;
}
bool any(const recording::Recording&) { return true; }
bool his(const recording::Recording& r) { return r.body() == KILO_BODY; }
bool walks(const recording::Recording& r) { return !r.of<kilo_walk_plan_t>(KILO_WALK_RECORD_PLAN).empty(); }
bool postures(const recording::Recording& r) { return sent(r, KILO_MSG_SET_POSTURE); }
bool looks(const recording::Recording& r) { return sent(r, KILO_MSG_SET_HEAD); }
bool played(const recording::Recording& r) { return !recording::plays(r).empty(); }
bool moves(const recording::Recording& r) { return postures(r) || looks(r) || played(r); }

struct Subject {
  const char *number, *of, *unit;
  Wants wants;
  bool (*there)(const recording::Recording&);
  LeftOver (*leaves)(const recording::Recording&, const ModelNumbers&);
};
constexpr Subject kSubjects[] = {
    {"loops.battery.follow_s", "readings of the pack", "mV", Wants::Least, his, pack_off},
    {"loops.heading.offset_step", "still readings of the gyro", "deg/s", Wants::Least, any, offset_off},
    {"loops.percepts.posture_move_s", "seconds his own doing did not move him (the root of the share past a tap's bound)", "", Wants::Shortest, postures, touch_off},
    {"loops.percepts.look_move_s", "seconds his own doing did not move him (the root of the share past a tap's bound)", "", Wants::Shortest, looks, touch_off},
    {"loops.percepts.trick_move_s", "seconds his own doing did not move him (the root of the share past a tap's bound)", "", Wants::Shortest, played, touch_off},
    {"loops.percepts.settle_s", "seconds his own doing did not move him (the root of the share past a tap's bound)", "", Wants::Shortest, moves, touch_off},
    {"sources.gyro.attitude_settle_ms", "readings of an axis against gravity in a start's first minute", "deg", Wants::Shortest, any, settle_off},
    {"loops.walk.error_offset_s", "readings of an axis in a walk", "deg", Wants::Least, walks, lean_off},
    {"model.sway.leg_stiffness_g_s2", "readings of an axis in a walk", "deg", Wants::Least, walks, sway_off},
    {"model.sway.leg_damping_g_s", "readings of an axis in a walk", "deg", Wants::Least, walks, sway_off},
};

// The model's numbers with that one times so much.
ModelNumbers with(const char* number, double times, double* is) {
  ModelNumbers n;
  char why[160];
  n.each([&](const char* key, auto& v) {
    if constexpr (std::is_arithmetic_v<std::remove_reference_t<decltype(v)>>)
      if (strcmp(key, number) == 0) *is = (double)v * times;
  });
  set_number(&n, number, *is, why);
  return n;
}
}  // namespace

extern "C" int kl_tries(const void* h, kl_tried* o, int cap) {
  const recording::Recording& r = *static_cast<const recording::Recording*>(h);
  int n = 0;
  std::map<decltype(Subject::leaves), LeftOver> as_is;  // with the model's own value the numbers that share a residual share a run
  for (const Subject& s : kSubjects) {
    if (!s.there(r)) continue;
    kl_tried x = {};
    snprintf(x.number, sizeof x.number, "%s", s.number), snprintf(x.of, sizeof x.of, "%s", s.of), snprintf(x.unit, sizeof x.unit, "%s", s.unit);
    x.shortest = s.wants == Wants::Shortest, x.values = kValues;
    bool some = false;
    for (int i = 0; i < kValues; i++) {
      const ModelNumbers other = with(s.number, learn::numbers().loops.score.tried[i], &x.at[i]);
      const auto known = learn::numbers().loops.score.tried[i] == 1 ? as_is.find(s.leaves) : as_is.end();
      const LeftOver l = known != as_is.end() ? known->second : s.leaves(r, other);
      if (learn::numbers().loops.score.tried[i] == 1) as_is[s.leaves] = l;
      x.square[i] = l.square, x.n[i] = l.n, some = some || l.n > 0;
      if (l.n == 0 && s.wants == Wants::Least) break;  // (nothing of it in this recording)
    }
    if (some && n++ < cap) o[n - 1] = x;
  }
  return n;
}

extern "C" void kl_scored(const kl_tried* boots, int n, double told, kl_scored_says* o) {
  std::vector<std::vector<LeftOver>> all;
  size_t model = 0;
  for (int i = 0; i < n; i++) {
    all.emplace_back();
    for (int v = 0; v < boots[i].values; v++) {
      all.back().push_back({boots[i].square[v], boots[i].n[v]});
      if (fabs(boots[i].at[v] - told) < fabs(boots[i].at[model] - told)) model = (size_t)v;
    }
  }
  const Scored s = scored(all, model, n > 0 && boots[0].shortest ? Wants::Shortest : Wants::Least);
  *o = {s.boots, s.few, s.edge, s.prefers, s.n, s.best >= 0 ? boots[0].at[s.best] : NAN, s.told, s.left,
        {s.held.boots, s.held.left_out, s.held.left_out_sd, s.held.told, s.held.nothing}};
}
