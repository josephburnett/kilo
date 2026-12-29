#include "learn/segment.h"
#include <algorithm>
#include <map>
#include "learn/held.h"

namespace kilo {
namespace learn {

namespace {
constexpr uint8_t kJoints = 0xF;  // POSE flags: every leg as joint angles
constexpr double kTickUs = KILO_TICK_MS * 1000.0;
constexpr int kGapTicks = 10;
constexpr int64_t kKeyBeforeUs = 100000;  // a play's first keys are sent this long before its start at most

// The span of a play, from where the board last held a posture before it: until then he is where the keys of the plays
// before it put him. (Not past a walk or a gap, where that is not known: then it is by how he reads.)
recording::Span since_posture(const Recording& r, recording::Span span, int64_t play_us) {
  int64_t from = play_us - kKeyBeforeUs, later = play_us;
  const auto& items = r.items();
  for (size_t i = items.size(); i-- > 0;) {
    const recording::Item& x = items[i];
    if (x.t_us >= play_us - kKeyBeforeUs || (x.flags & (recording::Item::kMade | recording::Item::kOld))) continue;
    if (x.kind == KILO_WALK_RECORD_TX && x.msg == KILO_MSG_POSE && !(r.as<kilo_pose_t>(x).flags & kJoints)) break;
    if (x.kind == KILO_WALK_RECORD_TX && x.msg == KILO_MSG_POSE) from = x.t_us;
    if (x.kind != KILO_WALK_RECORD_RX || x.msg != KILO_MSG_TELEMETRY) continue;
    if (r.as<kilo_telemetry_t>(x).mode != KILO_MODE_STREAM || later - x.t_us > kGapTicks * KILO_TICK_MS * 1000) break;
    later = from = x.t_us;
  }
  span.from_us = from;
  return span;
}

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

int64_t began(const recording::Play& p) { return p.play_us != recording::kNoTime ? p.play_us : p.begin_us; }

// play: the trick's (null: a walk's or the self-measurement's).
bool segment(const Walk& w, const recording::Play* play, bool trick, int min_ticks, Segment* out) {
  *out = Segment();
  const auto ours = [&](const Sent& s) { return (s.pose.flags & kJoints) == (trick ? kJoints : 0); };
  std::map<int64_t, Segment::Key> by_tick;
  for (const Sent& s : w.sent) {
    if (!ours(s)) continue;
    by_tick[s.tick] = {NAN, s.tick, s.pose};
  }
  if (by_tick.empty()) return false;
  int64_t first = by_tick.begin()->first;
  std::map<int64_t, const Read*> read;
  for (const Read& x : w.read) read[x.tick] = &x;
  if (trick) {
    // when each was sent, in ticks: by the last reading that had come
    for (const Sent& s : w.sent) {
      if (!ours(s)) continue;
      const Read* before = nullptr;
      for (const Read& x : w.read)
        if (x.t_us <= s.t_us) before = &x;
      const double at = before != nullptr ? (double)before->tick + (double)(s.t_us - before->t_us) / kTickUs : (double)s.tick;
      out->keys.push_back({at, s.tick, s.pose});
    }
    first = std::min(first, (int64_t)ceil(out->keys.front().at_s));
    int64_t before = INT64_MIN;
    for (auto x = read.lower_bound(first); x != read.end(); ++x) {
      if (before != INT64_MIN && x->first - before > kGapTicks) {
        read.erase(x, read.end());
        break;
      }
      before = x->first;
    }
  } else {
    for (const auto& [tick, k] : by_tick) out->keys.push_back(k);
  }
  int64_t streamed = INT64_MAX, last = INT64_MIN;
  int counted = 0;
  for (const auto& [tick, x] : read) {
    if (x->t.mode != KILO_MODE_STREAM) continue;
    streamed = std::min(streamed, tick), last = tick;
    counted += trick ? tick >= first : by_tick.count(tick) != 0;
  }
  if (last == INT64_MIN || counted < min_ticks) return false;
  out->from = trick ? std::min(first, streamed) : first;  // (a play's from its start: the way to its first key too)
  for (Segment::Key& k : out->keys) k.at_s = (k.at_s - (double)out->from) * kTickUs / 1e6;
  Segment::At now;
  for (int64_t k = out->from; k <= last; k++) {
    const auto x = read.find(k);
    now.pitch = now.roll = now.ref_pitch = now.ref_roll = NAN;
    if (x != read.end()) {
      const kilo_telemetry_t& t = x->second->t;
      now.corr_pitch = t.corr_pitch / 16.0, now.corr_roll = t.corr_roll / 16.0;
      if (t.mode == KILO_MODE_STREAM) {
        now.pitch = t.pitch / 16.0, now.roll = t.roll / 16.0;
        now.ref_pitch = t.ref_pitch / 16.0, now.ref_roll = t.ref_roll / 16.0;
      }
    }
    // (what he read in the play before is not this one's)
    if (x != read.end() && play != nullptr && x->second->t_us < began(*play)) now.pitch = now.roll = now.ref_pitch = now.ref_roll = NAN;
    out->ticks.push_back(now);
  }
  if (trick) {
    out->what = "trick:" + (play != nullptr ? play->trick : "?");
    out->lying = play != nullptr && play->get_up;
    out->start = out->lying ? KILO_POSTURE_REST : KILO_POSTURE_STAND;
    for (auto x = read.lower_bound(out->from); !out->lying && x != read.end(); x = read.end())
      out->start = BoardPostures(w.r).nearest(x->second->t_us, -x->second->t.pitch / 16.0, x->second->t.roll / 16.0);
  } else {
    out->what = gaits(w);
  }
  return true;
}

bool played(const Recording& r, const Run& run, const recording::Play& play, int min_ticks, Segment* out) {
  return segment(Walk(r, run, since_posture(r, recording::span_of(r, run), began(play))), &play, true, min_ticks, out);
}
}  // namespace

bool segment_of(const Recording& r, const Run& run, bool tricks, int min_ticks, Segment* out) {
  const Walk w(r, run);
  // (the self-measurement is a run of the trick's kind, and streams four feet a tick as a walk does)
  const bool measures = !w.of<kilo_rec_measure_begin_t>(KILO_WALK_RECORD_MEASURE_BEGIN).empty();
  const bool trick = run.kind == KILO_RUN_KIND_TRICK && !measures;
  if (trick && !tricks) return false;
  std::vector<recording::Play> plays;
  if (trick) plays = recording::plays(r);
  const recording::Play* play = nullptr;
  for (const recording::Play& p : plays)
    if (p.run == run.id) play = &p;
  if (play != nullptr) return played(r, run, *play, min_ticks, out);
  if (!segment(w, play, trick, min_ticks, out)) return false;
  if (measures) out->what = "measure";
  for (const auto& s : w.of<kilo_rec_measure_step_t>(KILO_WALK_RECORD_MEASURE_STEP))
    out->steps.push_back({(int)(uint16_t)(s.v.tick - out->from), std::string(r.text(*s.item, 0)), std::string(r.text(*s.item, 1))});
  return true;
}

bool segment_of(const Recording& r, const recording::Play& play, int min_ticks, Segment* out) {
  const Run run = {play.run, KILO_RUN_KIND_TRICK, play.begin_us, play.end_us};
  return played(r, run, play, min_ticks, out);
}

}  // namespace learn
}  // namespace kilo
