#include "learn/walk.h"
#include "link/consts.h"
#include "engine/heading.h"
#include <math.h>
#include <algorithm>
#include "state/reading.h"

namespace kilo {
namespace learn {

using recording::Item;

namespace {

// A FEET of protocol 2 as a POSE: whole mm, the head left to the posture.
kilo_pose_t pose_of(const kilo_old_feet_t& f) {
  kilo_pose_t p = {};
  p.epoch = f.epoch, p.tick = f.tick, p.support = f.support, p.pitch = f.pitch, p.roll = f.roll;
  for (int i = 0; i < 4; i++) p.leg[2 * i] = (int16_t)(f.x_mm[i] * 4), p.leg[2 * i + 1] = (int16_t)(f.z_mm[i] * 4);
  for (int i = 0; i < 3; i++) p.head[i] = INT16_MIN;
  return p;
}

}  // namespace

Walk::Walk(const Recording& rec, const Run& of_run, const recording::Span& of_span) : r(rec), run(of_run), span(of_span) {
  for (const auto& p : r.of<kilo_walk_plan_t>(KILO_WALK_RECORD_PLAN))
    if (in(p.t_us)) plans.push_back(p);
  const int64_t planned = plans.empty() ? -1 : plans.front().v.tick;
  int64_t last = planned;
  for (const Item& i : r.items()) {
    if (!in(i.t_us) || (i.flags & Item::kMade)) continue;
    const bool old = i.flags & Item::kOld;
    if (i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_TELEMETRY && !old) {
      const auto t = r.as<kilo_telemetry_t>(i);
      last = last < 0 ? t.tick : unwrap(t.tick, last);
      if (!state::sensor_failed(t)) read.push_back({i.t_us, last, t});  // (a frozen attitude says nothing of the walk)
    } else if (i.kind == KILO_WALK_RECORD_TX && i.msg == KILO_MSG_POSE) {
      const kilo_pose_t p = old ? pose_of(r.as<kilo_old_feet_t>(i)) : r.as<kilo_pose_t>(i);
      sent.push_back({i.t_us, last < 0 ? p.tick : unwrap(p.tick, last), p});
    }
  }
  const int64_t near = planned >= 0 ? planned : read.empty() ? 0 : read.front().tick;
  for (const auto& t : of<kilo_rec_walk_timing_t>(KILO_WALK_RECORD_WALK_TIMING))
    settings.push_back({unwrap(t.v.tick, near), true, t.v, std::string(r.text(*t.item, 0)), std::string(r.text(*t.item, 1))});
  for (const auto& t : of<kilo_rec_walk_stop_t>(KILO_WALK_RECORD_WALK_STOP))
    settings.push_back({unwrap(t.v.tick, near), false, {}, "", ""});
  std::stable_sort(settings.begin(), settings.end(), [](const Setting& a, const Setting& b) { return a.tick < b.tick; });
}

std::map<int64_t, Sent> Walk::feet() const {
  std::map<int64_t, Sent> out;
  for (const Sent& s : sent) out[s.tick] = s;
  return out;
}

std::map<int64_t, Tick> Walk::ticks() const {
  std::map<int64_t, Tick> out;
  if (plans.empty()) return out;
  for (const auto& p : plans) out[p.v.tick].plan = &p.v;
  const int64_t first = out.begin()->first;
  for (const Read& x : read)
    if (x.tick >= first) out[x.tick].read = &x;
  for (const Sent& s : sent) {
    const auto at = out.find(s.tick);
    if (at != out.end()) at->second.sent = &s;
  }
  return out;
}

engine::Push push_between(const Sent& before, const Sent& s) {
  int16_t x[2][4];
  uint8_t down[2] = {before.support(), s.support()};
  const Sent* at[2] = {&before, &s};
  for (int k = 0; k < 2; k++)
    for (int leg = 0; leg < 4; leg++) {
      x[k][leg] = at[k]->pose.leg[2 * leg];
      if (!at[k]->foot(leg)) down[k] &= (uint8_t)~(1u << leg);  // (joint angles say no foot)
    }
  return engine::push_of(x[0], down[0], x[1], down[1]);
}

void each_sway(const Walk& w, const planner::BodyModel& m, const std::function<void(int64_t, const Tick&, const engine::Sway&)>& each) {
  engine::Sway sway;
  int64_t swayed = 0;  // the tick of that sway
  int gait = 0;
  bool turning = false;
  size_t set = 0;
  for (const auto& [tick, t] : w.ticks()) {
    for (; set < w.settings.size() && w.settings[set].tick <= tick; set++) {
      if (!w.settings[set].walking) continue;
      const engine::Gait* g = engine::find_gait(w.settings[set].gait.c_str());
      gait = engine::gait_index(g != nullptr ? *g : engine::default_gait());
      turning = engine::motion_of((engine::Direction)w.settings[set].v.direction) == engine::Motion::Turn;
    }
    if (t.plan != nullptr && t.sent != nullptr && t.sent->four_feet()) {
      engine::TickPlan now = {};
      now.tick = (uint32_t)tick, now.support = t.plan->support, now.lifting = t.plan->lifting;
      now.pitch = from_a16((float)t.plan->pitch), now.roll = from_a16((float)t.plan->roll);
      for (int leg = 0; leg < 4; leg++) now.xq[leg] = t.sent->pose.leg[2 * leg], now.zq[leg] = t.sent->pose.leg[2 * leg + 1];
      const engine::Sway before = sway;
      engine::sway(m, now, gait, turning, before, &sway);
      swayed = tick;
    }
    if (sway.any && tick - swayed <= KILO_POSE_LOOKAHEAD_TICKS) each(tick, t, sway);
  }
}

std::map<int64_t, double> pushed(const std::map<int64_t, Sent>& feet) {
  std::map<int64_t, double> out;
  double x = 0;
  const Sent* before = nullptr;
  for (const auto& [tick, s] : feet) {
    if (before != nullptr && tick == before->tick + 1) x += push_between(*before, s).mean;
    out[tick] = x;
    before = &s;
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
