#include "learn/segment.h"
#include <algorithm>

namespace kilo {
namespace learn {

namespace {
constexpr uint8_t kJoints = 0xF;  // POSE flags: every leg as joint angles
constexpr uint8_t kPoseFlags = kJoints | KILO_POSE_FLAGS_FALL_OK | KILO_POSE_FLAGS_EASE;

// The gaits it walked with, each once, in the order they came; the long trot is the trot.
std::string gaits(const Walk& w) {
  std::vector<std::pair<int64_t, std::string>> said;
  for (const auto& t : w.of<kilo_rec_walk_timing_t>(KILO_WALK_RECORD_WALK_TIMING)) said.push_back({t.t_us, std::string(w.r.text(*t.item, 0))});
  for (const auto& g : w.of<kilo_rec_walk_goal_t>(KILO_WALK_RECORD_WALK_GOAL))
    if (g.v.step == KILO_WALK_GOAL_STEP_CHANGE) said.push_back({g.t_us, std::string(w.r.text(*g.item, 0))});
  std::sort(said.begin(), said.end());
  std::vector<std::string> once;
  for (auto& [t, g] : said) {
    if (g == "longtrot") g = "trot";
    if (std::find(once.begin(), once.end(), g) == once.end()) once.push_back(g);
  }
  std::string out;
  for (const std::string& g : once) out += (out.empty() ? "" : "+") + g;
  return out.empty() ? "?" : out;
}
}  // namespace

bool segment_of(const Recording& r, const Run& run, bool tricks, int min_ticks, Segment* out) {
  *out = Segment();
  const Walk w(r, run);
  // (the self-measurement is a run of the trick's kind, and streams four feet a tick as a walk does)
  const bool measures = !w.of<kilo_rec_measure_begin_t>(KILO_WALK_RECORD_MEASURE_BEGIN).empty();
  const bool trick = run.kind == KILO_RUN_KIND_TRICK && !measures;
  if (trick && !tricks) return false;
  for (const Sent& s : w.sent) {
    if ((s.pose.flags & kJoints) != (trick ? kJoints : 0)) continue;
    kilo_pose_t& key = out->keys[s.tick] = s.pose;
    key.flags &= kPoseFlags;  // (a flag of protocol 3.0's, which the board refuses a key for: what it asked for, the
                              // correction, is here as recorded)
  }
  if (out->keys.empty()) return false;
  const int64_t first = out->keys.begin()->first;
  std::map<int64_t, const kilo_telemetry_t*> read;
  for (const Read& x : w.read) read[x.tick] = &x.t;
  int64_t streamed = INT64_MAX, last = INT64_MIN;
  int counted = 0;
  for (const auto& [tick, t] : read) {
    if (t->mode != KILO_MODE_STREAM) continue;
    streamed = std::min(streamed, tick), last = tick;
    counted += trick ? tick >= first : out->keys.count(tick) != 0;
  }
  if (last == INT64_MIN || counted < min_ticks) return false;
  out->from = trick ? std::min(first, streamed) : first;  // (a trick's from its start: the way to its first key too)
  Segment::At now;
  for (int64_t k = out->from; k <= last; k++) {
    const auto x = read.find(k);
    now.pitch = now.roll = NAN;
    if (x != read.end()) {
      const kilo_telemetry_t& t = *x->second;
      now.corr_pitch = t.corr_pitch / 16.0, now.corr_roll = t.corr_roll / 16.0;
      if (t.mode == KILO_MODE_STREAM) now.pitch = t.pitch / 16.0, now.roll = t.roll / 16.0;
    }
    out->ticks.push_back(now);
  }
  out->what = measures ? "measure" : gaits(w);
  if (trick) {
    out->what = "trick:?";
    for (const recording::Play& p : recording::plays(r))
      if (p.run == run.id) out->what = "trick:" + p.trick;
  }
  for (const auto& s : w.of<kilo_rec_measure_step_t>(KILO_WALK_RECORD_MEASURE_STEP))
    out->steps.push_back({(int)(uint16_t)(s.v.tick - out->from), std::string(r.text(*s.item, 0)), std::string(r.text(*s.item, 1))});
  return true;
}

}  // namespace learn
}  // namespace kilo
