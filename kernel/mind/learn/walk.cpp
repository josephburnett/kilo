#include "learn/walk.h"
#include <algorithm>

namespace kilo {
namespace learn {

using recording::Item;

namespace {

Sent of_pose(int64_t t_us, int64_t tick, const kilo_pose_t& p) {
  Sent s = {t_us, tick, {}, {}, {}, p.support, p.pitch / 16.0, p.roll / 16.0};
  for (int i = 0; i < 4; i++) s.foot[i] = !(p.flags >> i & 1), s.x[i] = p.leg[2 * i] / 4.0, s.z[i] = p.leg[2 * i + 1] / 4.0;
  return s;
}

Sent of_feet(int64_t t_us, int64_t tick, const kilo_old_feet_t& p) {
  Sent s = {t_us, tick, {true, true, true, true}, {}, {}, p.support, p.pitch / 16.0, p.roll / 16.0};
  for (int i = 0; i < 4; i++) s.x[i] = p.x_mm[i], s.z[i] = p.z_mm[i];
  return s;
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
      const kilo_pose_t p = old ? kilo_pose_t() : r.as<kilo_pose_t>(i);
      const kilo_old_feet_t f = old ? r.as<kilo_old_feet_t>(i) : kilo_old_feet_t();
      const uint16_t raw = old ? f.tick : p.tick;
      const int64_t tick = last < 0 ? raw : unwrap(raw, last);
      sent.push_back(old ? of_feet(i.t_us, tick, f) : of_pose(i.t_us, tick, p));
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

std::map<int64_t, double> pushed(const std::map<int64_t, Sent>& feet) {
  std::map<int64_t, double> out;
  double x = 0;
  const Sent* before = nullptr;
  for (const auto& [tick, s] : feet) {
    if (before != nullptr && tick == before->tick + 1) {
      double sum = 0;
      int n = 0;
      for (int i = 0; i < 4; i++)
        if (s.support & before->support & (1 << i)) sum += before->x[i] - s.x[i], n++;
      if (n > 0) x += sum / n;
    }
    out[tick] = x;
    before = &s;
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
