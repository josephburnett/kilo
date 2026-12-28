#include "learn/walk.h"
#include <math.h>
#include <algorithm>
#include "engine/heading.h"
#include "perception/stillness.h"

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
      read.push_back({i.t_us, last, t});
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

double gyro_offset(const Walk& w) {
  const int64_t begin = w.plans.empty() ? w.span.to_us : w.plans.front().t_us;
  engine::GyroBias bias;
  perception::Stillness still{ModelNumbers()};
  for (const auto& t : w.r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY)) {
    if (t.t_us >= begin) break;
    still.on_telemetry((uint64_t)t.t_us, t.v);
    // (a walk's own readings are not the offset's; the others' are not still, or not IDLE)
    if (t.v.mode != KILO_MODE_STREAM) bias.add(t.v.rate_yaw / (planner::real)16, still.still(perception::Still::Level) && t.v.mode == KILO_MODE_IDLE);
  }
  if (bias.known()) return bias.bias();
  for (const auto& h : w.of<kilo_rec_walk_heading_t>(KILO_WALK_RECORD_WALK_HEADING))
    if (h.v.offset_known) return h.v.gyro_offset / 1000.0;
  return NAN;
}

std::map<int64_t, double> pushed(const std::map<int64_t, Sent>& feet) {
  std::map<int64_t, double> out;
  double x = 0;
  const Sent* before = nullptr;
  for (const auto& [tick, s] : feet) {
    if (before != nullptr && tick == before->tick + 1) {
      double sum = 0;
      int n = 0;
      for (int i = 0; i < 4; i++)
        if (s.support() & before->support() & (1 << i)) sum += before->x(i) - s.x(i), n++;
      if (n > 0) x += sum / n;
    }
    out[tick] = x;
    before = &s;
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
