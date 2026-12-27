#include "record/plays.h"
#include <stdlib.h>
#include <algorithm>
#include "proto/kilo_names.h"
#include "record/old_text.h"

namespace kilo {
namespace recording {

std::vector<Run> runs(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Run> out;
  for (const Item& i : r.items()) {
    if (i.kind != KILO_WALK_RECORD_RUN || i.t_us < lo || i.t_us > hi) continue;
    const auto m = r.as<kilo_run_mark_t>(i);
    auto it = std::find_if(out.begin(), out.end(), [&](const Run& x) { return x.id == m.id; });
    if (it == out.end()) it = out.insert(out.end(), Run{m.id, m.kind});
    if (m.event == KILO_RUN_EVENT_BEGIN) it->begin_us = i.t_us;
    if (m.event == KILO_RUN_EVENT_END) it->end_us = i.t_us;
  }
  return out;
}

namespace {

std::string mode_name(uint8_t v) {
  if (v == 0xFF) return {};
  const char* n = kilo_mode_name(v);
  return n[0] == '?' ? std::to_string(v) : n;
}

int32_t some(uint32_t v) { return v != 0 ? (int32_t)v : -1; }

std::vector<Play> plays_from_records(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Play> out;
  std::vector<size_t> open;  // the plays begun and not ended (one a run)
  auto of_run = [&](uint32_t run) {
    return std::find_if(open.begin(), open.end(), [&](size_t k) { return out[k].run == run; });
  };
  for (const Item& i : r.items()) {
    if (i.t_us < lo || i.t_us > hi) continue;
    if (i.kind == KILO_WALK_RECORD_PLAY_BEGIN) {
      const auto b = r.as<kilo_rec_play_begin_t>(i);
      Play p;
      p.trick = r.text(i, 0);
      p.run = b.run;
      p.begin_us = i.t_us;
      p.speed = some(b.speed);
      p.mirror = b.mirror != 0;
      p.design = some(b.design);
      p.by = b.by;
      p.battery_mv = some(b.battery_mv);
      p.mode = mode_name(b.mode);
      const auto had = of_run(b.run);
      if (had != open.end()) open.erase(had);
      open.push_back(out.size());
      out.push_back(p);
      continue;
    }
    if (i.kind != KILO_WALK_RECORD_PLAY_STOP && i.kind != KILO_WALK_RECORD_PLAY_VERDICT &&
        i.kind != KILO_WALK_RECORD_PLAY_END)
      continue;
    const auto k = of_run(r.as<uint32_t>(i));  // (each of the three starts with the run)
    if (k == open.end()) continue;
    Play& p = out[*k];
    if (i.kind == KILO_WALK_RECORD_PLAY_STOP) {
      const auto s = r.as<kilo_rec_play_stop_t>(i);
      p.stop_us = i.t_us;
      p.stop_cause = s.cause;
      p.stop_why = r.text(i, 1);
      if (s.cause == KILO_STOP_CAUSE_WATCH) p.watch_stop_us = i.t_us;
      p.landing = s.landing;
      if (s.landing) p.land_from = s.land_from, p.land_to = s.land_to;
    } else if (i.kind == KILO_WALK_RECORD_PLAY_VERDICT) {
      p.verdict = r.as<kilo_rec_play_verdict_t>(i);
      p.has_verdict = true;
    } else {
      const auto e = r.as<kilo_rec_play_end_t>(i);
      p.end_us = i.t_us;
      p.reason = kilo_play_end_name(e.reason);
      p.why = r.text(i, 1);
      p.end_battery_mv = some(e.battery_mv);
      p.elapsed_ms = (int32_t)e.elapsed_ms;
      p.expected_ticks = (int32_t)e.expected_ticks;
      open.erase(k);
    }
  }
  // the start on the body: the "play" MARK, and the tick its keys count from
  for (Play& p : out) {
    const int64_t end = p.end_us != kNoTime ? p.end_us : p.begin_us + 60000000;
    for (const Item& i : r.items()) {
      if (i.t_us > end || i.t_us > hi) break;
      if (i.kind != KILO_WALK_RECORD_MARK || i.t_us < p.begin_us || i.t_us < lo) continue;
      const std::string_view line = r.chars(i);
      if (line.substr(0, line.find(' ')) != "play") continue;
      const std::string tick(parse_mark(line).get("tick"));
      p.play_us = i.t_us;
      if (!tick.empty()) p.base_tick = atoi(tick.c_str());
      break;
    }
    if (p.run == 0 && p.play_us == kNoTime) p.play_us = p.begin_us;
  }
  return out;
}

}  // namespace

std::vector<SleepChange> sleeps(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<SleepChange> recorded, said;
  bool activity = false, was = false;
  for (const Item& i : r.items()) {
    if (i.t_us < lo || i.t_us > hi) continue;
    if (i.kind == KILO_WALK_RECORD_ACTIVITY) {
      activity = true;
      const bool now = (r.as<kilo_now_activity_t>(i).flags & KILO_ACTIVITY_FLAGS_ASLEEP) != 0;
      if (now != was) recorded.push_back({i.t_us, now});
      was = now;
    } else if (i.kind == KILO_WALK_RECORD_LOG) {
      const std::string_view line = r.chars(i, 1);
      if (line.substr(0, 20) == "power: light sleep (") said.push_back({i.t_us, true});
      if (line.substr(0, 14) == "power: awake (") said.push_back({i.t_us, false});
    }
  }
  return activity ? recorded : said;
}

std::vector<Play> plays(const Recording& r, int64_t lo, int64_t hi) {
  return r.typed() ? plays_from_records(r, lo, hi) : plays_from_text(r, lo, hi);
}

}  // namespace recording
}  // namespace kilo
