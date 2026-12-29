// walk: a recorded walk as the fits read it: what the plan sent for each tick of the body, what the body read at it,
// and what the walk was set to. The laptop's only: learn/ is not in the Pi's image (kernel/host/Makefile).
//
// Reads PLAN, POSE (FEET in protocol 2), TELEMETRY, SET_HEAD, SET_POSTURE and the walk's own records of the run's span.
#ifndef KILO_MIND_LEARN_WALK_H
#define KILO_MIND_LEARN_WALK_H
#include <functional>
#include <map>
#include <string>
#include <vector>
#include "engine/sway.h"
#include "record/plays.h"
#include "record/reader.h"

namespace kilo {
namespace learn {

using recording::At;
using recording::Recording;
using recording::Run;

// What the plan sent for a tick, as the POSE the board takes today: the legs (LF RF RB LB) as feet (mm) or joint angles,
// what stands, and the attitude it predicts (deg).
struct Sent {
  int64_t t_us, tick;
  kilo_pose_t pose;
  bool foot(int leg) const { return !(pose.flags >> leg & 1); }
  bool four_feet() const { return foot(0) && foot(1) && foot(2) && foot(3); }
  double x(int leg) const { return pose.leg[2 * leg] / 4.0; }
  uint8_t support() const { return pose.support; }
  double pitch() const { return pose.pitch / 16.0; }
  double roll() const { return pose.roll / 16.0; }
};
struct Read {
  int64_t t_us, tick;
  kilo_telemetry_t t;
};
// What the plan walked with from a tick on (WALK_TIMING); walking false: from there it stopped (WALK_STOP).
struct Setting {
  int64_t tick;
  bool walking;
  kilo_rec_walk_timing_t v;
  std::string gait, pending;
  double speed() const { return v.speed / 10.0; }
  double speed_set() const { return v.speed_set / 10.0; }
  double steer() const { return v.steer / 100.0; }
  double period_ms() const { return v.period / 10.0; }
};

// A tick of the body: what was planned for it, what was sent and what he read at it, each if it is there.
struct Tick {
  const kilo_walk_plan_t* plan = nullptr;
  const Sent* sent = nullptr;
  const Read* read = nullptr;
  bool planned() const { return sent != nullptr || plan != nullptr; }
  // As sent (the attitude clamped to the field's range), else as planned. TELEMETRY's deg.
  uint8_t support() const { return sent != nullptr ? sent->support() : plan->support; }
  double pitch() const { return sent != nullptr ? sent->pitch() : plan->pitch / 16.0; }
  double roll() const { return sent != nullptr ? sent->roll() : plan->roll / 16.0; }
};

struct Walk {
  Walk(const Recording& rec, const Run& run) : Walk(rec, run, recording::span_of(rec, run)) {}
  Walk(const Recording& rec, const Run& run, const recording::Span& span);
  const Recording& r;
  Run run;
  recording::Span span;            // the run's records, with what came just before and after
  std::vector<At<kilo_walk_plan_t>> plans;
  std::vector<Read> read;          // every TELEMETRY; ticks are counted on past the body's 16 bits
  std::vector<Sent> sent;          // every stream frame, in the order sent
  std::vector<Setting> settings;   // by tick

  // What the body had for each tick: a tick planned again was sent again, and the last one plays.
  std::map<int64_t, Sent> feet() const;
  // Every tick from the first planned to the last planned or read that has a plan or a reading. They point into this.
  std::map<int64_t, Tick> ticks() const;
  bool in(int64_t t_us) const { return t_us >= span.from_us && t_us <= span.to_us; }
  // The tick nearest `near` whose low 16 bits are these.
  static int64_t unwrap(int64_t raw, int64_t near) { return near + ((raw - near + 0x8000) & 0xFFFF) - 0x8000; }
  // The walk's records of a kind.
  template <class T>
  std::vector<At<T>> of(uint8_t kind) const {
    std::vector<At<T>> out;
    for (const At<T>& x : r.of<T>(kind))
      if (x.v.run == run.id && in(x.t_us)) out.push_back(x);
    return out;
  }
};

// How far the feet on the floor pushed him from one tick to the next, as Kilo reckons it (engine/sway.h push_of); a leg
// sent as joint angles is no foot.
engine::Push push_between(const Sent& before, const Sent& s);

// Each tick of the walk with how the model has him sway then (engine/sway.h), by the feet as they were sent and m's numbers;
// nothing where the plan has said none for longer than the board plays ahead.
void each_sway(const Walk& w, const planner::BodyModel& m, const std::function<void(int64_t, const Tick&, const engine::Sway&)>& each);

// How far the plan had pushed the body forward by each tick (mm).
std::map<int64_t, double> pushed(const std::map<int64_t, Sent>& feet);

}  // namespace learn
}  // namespace kilo

#endif
