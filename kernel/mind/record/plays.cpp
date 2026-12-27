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

constexpr int64_t kNearUs = 1000000;  // a tick is 16 bits: a record names the reading of about its own time

template <class T>
const T* of_tick(const std::vector<At<T>>& v, uint16_t tick, int64_t lo, int64_t hi) {
  auto it = std::lower_bound(v.begin(), v.end(), lo, [](const At<T>& a, int64_t t) { return a.t_us < t; });
  for (; it != v.end() && it->t_us <= hi; ++it)
    if (it->v.tick == tick) return &it->v;
  return nullptr;
}

// VERDICT as PLAY_VERDICT's fields; the worst reading's own numbers from the TELEMETRY and the EXPECTED it names.
kilo_rec_play_verdict_t verdict_of(const kilo_rec_verdict_t& v, const kilo_telemetry_t* t, const kilo_rec_expected_t* e) {
  kilo_rec_play_verdict_t o = Play::none();
  o.run = v.run, o.off_balance = v.off_balance, o.refused = v.refused != KILO_MOVE_CHECK_NONE, o.reached = v.reached;
  o.has_worst = v.has_worst && t != nullptr && e != nullptr;
  if (o.has_worst) {
    o.worst = (int16_t)abs(v.worst), o.worst_roll_axis = v.worst_axis == 0;
    o.worst_frame = v.worst_frame, o.worst_at_ms = v.worst_at_ms;
    o.roll = t->roll, o.model_roll = e->roll, o.nose_up = (int16_t)-t->pitch, o.model_nose_up = (int16_t)-e->pitch;
  }
  o.predicted = v.loaded, o.adapted = v.adapted, o.load_joint = v.load_joint, o.load_frame = v.load_frame;
  o.load = v.load, o.over = v.over, o.margin = v.margin;
  return o;
}

int32_t some(uint32_t v) { return v != 0 ? (int32_t)v : -1; }

std::vector<Play> plays_from_records(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Play> out;
  std::vector<size_t> open;  // the plays begun and not ended (one a run)
  const auto expected = r.of<kilo_rec_expected_t>(KILO_WALK_RECORD_EXPECTED);
  const auto tel = expected.empty() ? std::vector<At<kilo_telemetry_t>>() : r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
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
        i.kind != KILO_WALK_RECORD_VERDICT && i.kind != KILO_WALK_RECORD_PLAY_END)
      continue;
    const auto k = of_run(r.as<uint32_t>(i));  // (each of them starts with the run)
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
    } else if (i.kind == KILO_WALK_RECORD_VERDICT) {
      const auto v = r.as<kilo_rec_verdict_t>(i);
      p.verdict = verdict_of(v, of_tick(tel, v.worst_tick, p.begin_us, i.t_us), of_tick(expected, v.worst_tick, p.begin_us, i.t_us));
      p.has_verdict = true;
      p.refused_by = v.refused;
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

std::vector<Watched> watched(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Watched> out;
  for (const auto& x : r.of<kilo_rec_watch_t>(KILO_WALK_RECORD_WATCH)) {
    const auto& w = x.v;
    const auto on = [&](uint8_t f) { return (w.flags & f) != 0; };
    if (x.t_us < lo || x.t_us > hi) continue;
    out.push_back({x.t_us, w.tick, w.watch_ms, w.frame, {w.roll_model, (int16_t)-w.nose_model}, {w.ahead_roll, w.ahead_pitch},
                   {w.room_roll, w.room_pitch}, {on(KILO_WATCH_FLAGS_ROLL_MODELLED), true},
                   {on(KILO_WATCH_FLAGS_TAKES_ROLL), on(KILO_WATCH_FLAGS_TAKES_PITCH)}, on(KILO_WATCH_FLAGS_WATCHED),
                   on(KILO_WATCH_FLAGS_PAST), on(KILO_WATCH_FLAGS_OWN_BAND), w.over, -1, KILO_WATCH_RULE_NONE, 0});
  }
  const auto judged = r.of<kilo_rec_judged_t>(KILO_WALK_RECORD_JUDGED);
  for (const auto& x : r.of<kilo_rec_expected_t>(KILO_WALK_RECORD_EXPECTED)) {
    const auto& e = x.v;
    if (x.t_us < lo || x.t_us > hi || e.move != KILO_WATCH_MOVE_PLAY) continue;
    Watched w{x.t_us, e.tick, e.at_ms, e.frame, {e.roll, e.pitch}, {0, 0}, {0, 0},
              {(e.flags & KILO_EXPECTED_FLAGS_ROLL) != 0, (e.flags & KILO_EXPECTED_FLAGS_PITCH) != 0}, {false, false},
              false, false, false, 0, KILO_WATCH_ACTION_NONE, KILO_WATCH_RULE_NONE, 0};
    if (const auto* j = of_tick(judged, e.tick, x.t_us, x.t_us + kNearUs)) {
      const auto on = [&](uint8_t f) { return (j->flags & f) != 0; };
      w.ahead[0] = j->ahead_roll, w.ahead[1] = j->ahead_pitch, w.room[0] = j->room_roll, w.room[1] = j->room_pitch;
      w.takes[0] = on(KILO_JUDGED_FLAGS_TAKES_ROLL), w.takes[1] = on(KILO_JUDGED_FLAGS_TAKES_PITCH);
      w.watched = on(KILO_JUDGED_FLAGS_WATCHED), w.past = on(KILO_JUDGED_FLAGS_PAST), w.own_band = on(KILO_JUDGED_FLAGS_GET_UP);
      w.over = j->over, w.action = j->action, w.rule = j->rule, w.axis = j->axis;
    }
    out.push_back(w);
  }
  return out;
}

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
