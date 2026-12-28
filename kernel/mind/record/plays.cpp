#include "record/plays.h"
#include <stdlib.h>
#include <algorithm>
#include <map>
#include <memory>
#include "engine/heading.h"
#include "engine/pop.h"
#include "engine/sway.h"
#include "learn/walk.h"
#include "proto/kilo_names.h"
#include "record/old_text.h"
#include "state/kilo.h"
#include "tricks/model.h"
#include "watch/records.h"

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

std::vector<PackState> pack_states(const Recording& r) {
  std::vector<PackState> out;
  for (const auto& p : r.of<kilo_rec_pack_state_t>(KILO_WALK_RECORD_PACK_STATE)) out.push_back({p.t_us, p.v});
  for (const auto& b : r.of<kilo_rec_battery_t>(KILO_WALK_RECORD_BATTERY)) out.push_back({b.t_us, {b.v.level, b.v.tired, b.v.rested_mv}});
  return out;
}

std::vector<PlayedFrame> played_frames(const Recording& r, const Play& play, int64_t lo, int64_t hi) {
  std::vector<PlayedFrame> each;
  const uint8_t speed = play.speed > 0 ? (uint8_t)play.speed : tricks::kSpeedUnity;
  if (play.run == 0) return each;
  for (const auto& f : r.of<kilo_rec_play_frame_t>(KILO_WALK_RECORD_PLAY_FRAME)) {
    if (f.v.run != play.run || f.t_us < lo || f.t_us > hi || f.v.frame != each.size()) continue;
    const std::string_view name = r.text(*f.item, 0);
    each.push_back({f.v.frame, name.empty() ? "frame " + std::to_string(f.v.frame) : std::string(name),
                    (int32_t)tricks::phase_ticks(f.v.dur, speed), (int32_t)tricks::phase_ticks(f.v.hold, speed)});
  }
  size_t from = 0, to = 0, plays = 1;
  for (const auto& p : r.of<kilo_rec_play_start_t>(KILO_WALK_RECORD_PLAY_START))
    if (p.v.run == play.run) from = p.v.loop_start, to = p.v.loop_end, plays = p.v.repeats == tricks::kRepeatForever ? 1 : std::max<size_t>(1, p.v.repeats);
  if (from > to || to >= each.size()) return each;
  std::vector<PlayedFrame> out(each.begin(), each.begin() + (long)to + 1);
  for (size_t k = 1; k < plays && out.size() <= watch::kMaxSegments; k++)
    out.insert(out.end(), each.begin() + (long)from, each.begin() + (long)to + 1);
  out.insert(out.end(), each.begin() + (long)to + 1, each.end());
  return out;
}

namespace {

std::string mode_name(uint8_t v) {
  if (v == 0xFF) return {};
  const char* n = kilo_mode_name(v);
  return n[0] == '?' ? std::to_string(v) : n;
}

constexpr int64_t kStartUs = 150000;  // a play's path is said at its start, this much before at most
constexpr int64_t kNearUs = 1000000;  // a tick is 16 bits: a record names the reading of about its own time
constexpr int64_t kBodyFromUs = KILO_LOOP_CARD_BODY_FROM_MS * 1000ll;

template <class T>
const T* of_tick(const std::vector<At<T>>& v, uint16_t tick, int64_t lo, int64_t hi) {
  auto it = std::lower_bound(v.begin(), v.end(), lo, [](const At<T>& a, int64_t t) { return a.t_us < t; });
  for (; it != v.end() && it->t_us <= hi; ++it)
    if (it->v.tick == tick) return &it->v;
  return nullptr;
}

Verdict verdict_of(const kilo_rec_verdict_t& v, const kilo_telemetry_t* t, const kilo_rec_expected_t* e) {
  Verdict o;
  o.off_balance = v.off_balance, o.refused = v.refused != KILO_MOVE_CHECK_NONE, o.refused_by = v.refused, o.reached = v.reached;
  o.has_worst = v.has_worst;
  o.found = v.has_worst && t != nullptr && e != nullptr;
  o.worst = v.worst, o.worst_axis = v.worst_axis, o.worst_frame = v.worst_frame, o.worst_at_ms = v.worst_at_ms;
  if (o.found) {
    o.measured[watch::kRoll] = t->roll, o.measured[watch::kPitch] = t->pitch;
    o.model[watch::kRoll] = e->roll, o.model[watch::kPitch] = e->pitch;
  }
  o.loaded = v.loaded, o.adapted = v.adapted, o.load_joint = v.load_joint;
  if (v.loaded) o.load_frame = v.load_frame;
  o.load = v.load, o.over = v.over, o.margin = v.margin;
  o.limit = v.limit, o.limit_group = v.limit_group, o.limit_held = v.limit_held, o.limit_gave = v.limit_gave;
  o.limit_level = v.limit_level, o.limit_asks = v.limit_asks;
  return o;
}

Verdict verdict_of(const kilo_rec_play_verdict_t& v) {
  Verdict o;
  o.off_balance = v.off_balance, o.refused = v.refused, o.reached = v.reached;
  o.has_worst = o.found = v.has_worst;
  o.worst = v.worst, o.worst_axis = v.worst_roll_axis ? watch::kRoll : watch::kPitch;
  o.worst_frame = v.worst_frame, o.worst_at_ms = v.worst_at_ms;
  o.measured[watch::kRoll] = v.roll, o.measured[watch::kPitch] = (int16_t)-v.nose_up;
  o.model[watch::kRoll] = v.model_roll, o.model[watch::kPitch] = (int16_t)-v.model_nose_up;
  o.loaded = v.predicted, o.adapted = v.adapted, o.load_joint = v.load_joint;
  if (v.predicted) o.load_frame = v.load_frame;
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
      p.verdict = verdict_of(r.as<kilo_rec_play_verdict_t>(i));
      p.has_verdict = true;
    } else if (i.kind == KILO_WALK_RECORD_VERDICT) {
      const auto v = r.as<kilo_rec_verdict_t>(i);
      p.verdict = verdict_of(v, of_tick(tel, v.worst_tick, p.begin_us, i.t_us), of_tick(expected, v.worst_tick, p.begin_us, i.t_us));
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
  // the start on the body, and the tick its keys count from
  for (Play& p : out) {
    for (const Item& i : r.items()) {
      if (i.kind != KILO_WALK_RECORD_PLAY_START || i.t_us < p.begin_us) continue;
      const auto s = r.as<kilo_rec_play_start_t>(i);
      if (i.t_us > hi || (p.end_us != kNoTime && i.t_us > p.end_us)) break;
      if (s.run != p.run) continue;
      p.play_us = i.t_us;
      if (r.facts() || s.tick != 0) p.base_tick = s.tick;  // (an older mind did not always say it)
      break;
    }
    if (p.run == 0 && p.play_us == kNoTime) p.play_us = p.begin_us;
  }
  return out;
}

}  // namespace

namespace {

// The older recordings' readings (WATCH, PLAN) through the watch's own stage, one after the other.
struct Residuals {
  state::Body body{power::MoveTable{nullptr, 0, 0}};
  watch::Residual had;
  watch::Expected before;

  // The reading against e, its rate the change since the one before it where e has none.
  void next(const kilo_telemetry_t& t, watch::Expected e, const watch::At& at, bool rated, Watched* w) {
    if (at.us() <= had.us) had = watch::Residual();  // another move
    if (!rated && had.any)
      for (int a = 0; a < 2; a++) e.rate[a] = (float)wrap_a16(e.at[a] - before.at[a]) * 1e6f / (float)(at.us() - had.us);
    state::Reading reading;
    reading.t = t;
    watch::Residual now;
    watch::residual(body, at, reading, e, had, &now);
    had = now, before = e;
    for (int a = 0; a < 2; a++) w->off[a] = now.off[a], w->rate[a] = (float)now.rate[a], w->grown[a] = now.grown[a];
  }
};

void old_plays(const Recording& r, const std::vector<At<kilo_telemetry_t>>& tel, int64_t lo, int64_t hi, std::vector<Watched>* out) {
  const auto recs = r.of<kilo_rec_watch_t>(KILO_WALK_RECORD_WATCH);
  if (recs.empty()) return;
  auto stage = std::make_unique<Residuals>();
  for (const auto& x : recs) {
    const auto& v = x.v;
    const auto on = [&](uint8_t f) { return (v.flags & f) != 0; };
    if (x.t_us < lo || x.t_us > hi) continue;
    Watched w{};
    w.t_us = x.t_us, w.move = KILO_WATCH_MOVE_PLAY, w.tick = v.tick, w.at_ms = v.watch_ms, w.frame = v.frame;
    w.expected[0] = v.roll_model, w.expected[1] = (int16_t)-v.nose_model;
    w.ahead[0] = v.ahead_roll, w.ahead[1] = v.ahead_pitch, w.room[0] = v.room_roll, w.room[1] = v.room_pitch;
    w.predicted[0] = on(KILO_WATCH_FLAGS_ROLL_MODELLED), w.predicted[1] = true;
    w.takes[0] = on(KILO_WATCH_FLAGS_TAKES_ROLL), w.takes[1] = on(KILO_WATCH_FLAGS_TAKES_PITCH);
    w.watched = on(KILO_WATCH_FLAGS_WATCHED), w.past = on(KILO_WATCH_FLAGS_PAST), w.own_band = on(KILO_WATCH_FLAGS_OWN_BAND);
    w.over = v.over;
    w.action = -1;
    if (const kilo_telemetry_t* t = of_tick(tel, v.tick, x.t_us - kNearUs, x.t_us)) {
      watch::Expected e;
      e.any = true;
      for (int a = 0; a < 2; a++) e.at[a] = w.expected[a], e.predicted[a] = w.predicted[a];
      w.support = t->support;
      watch::At at;
      at.tick = v.tick, at.ms = v.watch_ms;
      stage->next(*t, e, at, false, &w);
      out->push_back(w);
    }
  }
}

// What the watch makes of a reading, for whichever records say it.
void judged_as(const kilo_rec_judged_t& j, Watched* w) {
  const auto on = [&](uint8_t f) { return (j.flags & f) != 0; };
  w->ahead[0] = j.ahead_roll, w->ahead[1] = j.ahead_pitch, w->room[0] = j.room_roll, w->room[1] = j.room_pitch;
  w->takes[0] = on(KILO_JUDGED_FLAGS_TAKES_ROLL), w->takes[1] = on(KILO_JUDGED_FLAGS_TAKES_PITCH);
  w->watched = on(KILO_JUDGED_FLAGS_WATCHED), w->past = on(KILO_JUDGED_FLAGS_PAST), w->own_band = on(KILO_JUDGED_FLAGS_GET_UP);
  w->losing = on(KILO_JUDGED_FLAGS_LOSING);
  w->over = j.over, w->action = j.action, w->rule = j.rule, w->axis = j.axis;
}

// The walks of a recording from before the watch followed them, gone over as the walker does now (engine/walker.cpp):
// each reading through the watch's stages against its tick's sway. What they say is today's model's, not his mind's: action -1.
void old_walks(const Recording& r, int64_t lo, int64_t hi, std::vector<Watched>* out) {
  if (r.of<kilo_walk_plan_t>(KILO_WALK_RECORD_PLAN).empty()) return;
  const auto body = std::make_unique<state::Body>(power::MoveTable{nullptr, 0, 0});
  auto path = std::make_unique<watch::Path>();
  uint32_t of = 0;
  bool any = false;
  int64_t tick = 0;  // since the walk's first reading
  uint16_t last = 0;
  watch::Expected e;
  watch::Residual d;
  watch::Judged j;
  each_sway(r, ModelNumbers(), [&](uint32_t run, const state::Reading& reading, const engine::Sway& sway) {
    if (run != of || !any) engine::walk_path(path.get()), e = {}, d = {}, j = {}, tick = 0, of = run, any = true;
    else tick += (uint16_t)(reading.t.tick - last);
    last = reading.t.tick;
    engine::walk_on(sway, path.get());
    watch::At at;
    at.tick = reading.t.tick, at.ms = (uint32_t)tick * KILO_TICK_MS;
    const watch::Expected e0 = e;
    const watch::Residual d0 = d;
    const watch::Judged j0 = j;
    watch::expect(*body, *path, at, reading, e0, &e);
    watch::residual(*body, at, reading, e, d0, &d);
    watch::judge(*body, *path, at, reading, e, d, j0, &j);
    if ((int64_t)reading.heard_us < lo || (int64_t)reading.heard_us > hi) return;
    Watched x{};
    judged_as(watch::judged_record(at, j), &x);
    x.t_us = (int64_t)reading.heard_us, x.move = KILO_WATCH_MOVE_WALK, x.tick = at.tick, x.at_ms = at.ms;
    x.support = reading.t.support;
    x.action = -1;
    for (int a = 0; a < 2; a++)
      x.predicted[a] = e.predicted[a], x.expected[a] = e.at[a], x.off[a] = d.off[a], x.rate[a] = (float)d.rate[a], x.grown[a] = d.grown[a];
    out->push_back(x);
  });
}

}  // namespace

void each_sway(const Recording& r, const ModelNumbers& n, const std::function<void(uint32_t, const state::Reading&, const engine::Sway&)>& each) {
  const auto body = std::make_unique<state::Body>(power::MoveTable{nullptr, 0, 0}, n);
  for (const Run& run : runs(r)) {
    if (run.kind != KILO_RUN_KIND_WALK || run.begin_us == kNoTime) continue;
    const learn::Walk w(r, run);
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
        engine::sway(*body, now, gait, turning, before, &sway);
        swayed = tick;
      }
      if (t.read == nullptr || t.read->t.mode != KILO_MODE_STREAM || !sway.any || tick - swayed > KILO_POSE_LOOKAHEAD_TICKS) continue;
      state::Reading reading;
      reading.t = t.read->t, reading.heard_us = (uint64_t)t.read->t_us;
      each(run.id, reading, sway);
    }
  }
}

std::vector<Watched> watched(const Recording& r, int64_t lo, int64_t hi, int* lost) {
  std::vector<Watched> out;
  const auto tel = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  const auto expected = r.of<kilo_rec_expected_t>(KILO_WALK_RECORD_EXPECTED);
  old_plays(r, tel, lo, hi, &out);
  if (expected.empty()) {
    old_walks(r, lo, hi, &out);
    std::stable_sort(out.begin(), out.end(), [](const Watched& a, const Watched& b) { return a.t_us < b.t_us; });
  }
  const auto residuals = r.of<kilo_rec_residual_t>(KILO_WALK_RECORD_RESIDUAL);
  const auto judged = r.of<kilo_rec_judged_t>(KILO_WALK_RECORD_JUDGED);
  if (lost != nullptr) {
    *lost = 0;
    for (const auto& x : residuals) *lost += of_tick(expected, x.v.tick, x.t_us - kNearUs, x.t_us) == nullptr;
    for (const auto& x : judged) *lost += of_tick(expected, x.v.tick, x.t_us - kNearUs, x.t_us) == nullptr;
  }
  auto stage = std::make_unique<Residuals>();
  const bool grown_said = !r.of<kilo_rec_path_t>(KILO_WALK_RECORD_PATH).empty();
  for (const Item& i : r.items()) {
    if (i.kind != KILO_WALK_RECORD_EXPECTED || i.t_us < lo || i.t_us > hi) continue;
    const auto e = r.as<kilo_rec_expected_t>(i);
    Watched w{};
    w.t_us = i.t_us, w.move = e.move, w.tick = e.tick, w.at_ms = e.at_ms, w.frame = e.frame;
    w.expected[0] = e.roll, w.expected[1] = e.pitch;
    w.predicted[0] = (e.flags & KILO_EXPECTED_FLAGS_ROLL) != 0, w.predicted[1] = (e.flags & KILO_EXPECTED_FLAGS_PITCH) != 0;
    const watch::At at = watch::at_of(e);
    const auto* t = of_tick(tel, e.tick, i.t_us - kNearUs, i.t_us);
    if (t != nullptr) {
      w.support = t->support;
      watch::Expected is;
      is.any = true;
      for (int a = 0; a < 2; a++) is.at[a] = w.expected[a], is.predicted[a] = w.predicted[a];
      if (!grown_said) stage->next(*t, is, at, false, &w);
    }
    const auto* d = of_tick(residuals, e.tick, i.t_us, i.t_us + kNearUs);
    if (d == nullptr) {
      if (lost != nullptr) ++*lost;
      continue;
    }
    w.off[0] = d->roll, w.off[1] = d->pitch;
    w.rate[0] = d->rate_roll, w.rate[1] = d->rate_pitch;
    if (grown_said) w.grown[0] = d->grown_roll, w.grown[1] = d->grown_pitch;
    if (const auto* j = of_tick(judged, e.tick, i.t_us, i.t_us + kNearUs)) judged_as(*j, &w);
    out.push_back(w);
  }
  return out;
}

namespace {
template <class Is>
std::vector<Span> spans(const Recording& r, int64_t lo, int64_t hi, Is is) {
  std::vector<Span> out;
  bool was = false;
  for (const auto& a : r.of<kilo_now_activity_t>(KILO_WALK_RECORD_ACTIVITY)) {
    if (a.t_us < lo || a.t_us > hi) continue;
    const bool now = is(a.v);
    if (now && !was) out.push_back({a.t_us, kNoTime});
    if (!now && was) out.back().to_us = a.t_us;
    was = now;
  }
  return out;
}
}  // namespace

std::vector<Span> sleeps(const Recording& r, int64_t lo, int64_t hi) {
  return spans(r, lo, hi, [](const kilo_now_activity_t& a) { return (a.flags & KILO_ACTIVITY_FLAGS_ASLEEP) != 0; });
}
std::vector<Span> maintenance(const Recording& r, int64_t lo, int64_t hi) {
  return spans(r, lo, hi, [](const kilo_now_activity_t& a) { return a.holder == KILO_ACTIVITY_MAINTENANCE; });
}
std::vector<Span> maintenance_not_limp(const Recording& r) {
  return spans(r, INT64_MIN, INT64_MAX, [](const kilo_now_activity_t& a) {
    return a.holder == KILO_ACTIVITY_MAINTENANCE && !(a.flags & KILO_ACTIVITY_FLAGS_LIMP);
  });
}

std::vector<Play> plays(const Recording& r, int64_t lo, int64_t hi) {
  std::vector<Play> out = r.typed() ? plays_from_records(r, lo, hi) : plays_from_text(r, lo, hi);
  for (Play& p : out) {
    p.get_up = p.trick == engine::kPopName || old_get_up(p.trick);
    if (p.design > 0) continue;
    // A mind that did not say it: design 1, but the rear-up on the hind feet and the tail (it gathers first) is 2.
    p.design = 1;
    if (p.trick == "rear_up")
      for (const Item& i : r.items())
        if (i.kind == KILO_WALK_RECORD_PLAY_FRAME && r.as<kilo_rec_play_frame_t>(i).run == p.run && r.text(i, 0) == "gather") p.design = 2;
  }
  return out;
}

Span span_of(const Recording& r, const Run& run) {
  const int64_t from = run.begin_us != kNoTime ? run.begin_us - KILO_HOST_WALK_PREROLL_MS * 1000ll : r.first_us();
  return {std::max(from, r.first_us()), run.end_us != kNoTime ? run.end_us + KILO_HOST_WALK_POSTROLL_MS * 1000ll : r.last_us()};
}

Turn turn_of(const Recording& r, const Run& walk) {
  Turn out;
  if (walk.begin_us == kNoTime) return out;
  double offset = 0;
  for (const auto& h : r.of<kilo_rec_walk_heading_t>(KILO_WALK_RECORD_WALK_HEADING)) {
    if (h.v.run != walk.id) continue;
    out.offset_known = h.v.offset_known;
    if (out.offset_known) offset = h.v.gyro_offset / 1000.0;
    break;
  }
  const int64_t end = walk.end_us != kNoTime ? walk.end_us : r.last_us();
  int64_t before = kNoTime;
  for (const auto& t : r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY)) {
    if (t.t_us < walk.begin_us || t.t_us > end) continue;
    if (before != kNoTime) out.deg += (t.v.rate_yaw / 16.0 - offset) * (double)(t.t_us - before) / 1e6;
    before = t.t_us;
  }
  return out;
}

std::vector<BodyMove> body_moves(const Recording& r) {
  struct Span {
    int64_t from, to;
  };
  std::vector<Span> busy;
  for (const Play& p : plays(r)) {
    if (p.play_us == kNoTime) continue;
    const int64_t end = p.end_us != kNoTime ? p.end_us : p.play_us;
    busy.push_back({p.play_us - kBodyFromUs, end - KILO_LOOP_CARD_BODY_PLAY_MS * 1000ll});
  }
  for (const Run& w : runs(r)) {
    if (w.kind != KILO_RUN_KIND_WALK || w.begin_us == kNoTime) continue;
    const int64_t end = w.end_us != kNoTime ? w.end_us : w.begin_us;
    busy.push_back({w.begin_us - kBodyFromUs, end + KILO_LOOP_CARD_BODY_WALK_MS * 1000ll});
  }
  const auto tel = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
  std::vector<BodyMove> out;
  int asked = -1;
  int64_t asked_us = kNoTime;
  for (const auto& p : r.of<kilo_set_posture_t>(KILO_WALK_RECORD_TX, KILO_MSG_SET_POSTURE)) {
    if (std::any_of(busy.begin(), busy.end(), [&](const Span& b) { return p.t_us >= b.from && p.t_us <= b.to; })) continue;
    const bool again = asked == p.v.posture && p.t_us - asked_us < KILO_LOOP_CARD_BODY_AGAIN_MS * 1000ll;
    asked = p.v.posture, asked_us = p.t_us;
    if (again) continue;
    BodyMove m{p.t_us, p.t_us + KILO_LOOP_CARD_BODY_MS * 1000ll, p.v.posture, p.v.transition_ticks, {}, {}};
    for (const Span& b : busy)
      if (b.from > p.t_us) m.until_us = std::min(m.until_us, b.from);
    const kilo_telemetry_t *first = nullptr, *last = nullptr;
    for (const auto& t : tel) {
      if (t.t_us < p.t_us - kBodyFromUs || t.t_us > m.until_us) continue;
      if (first == nullptr) first = &t.v;
      last = &t.v;
    }
    if (first == nullptr) continue;
    m.from[watch::kRoll] = first->roll, m.from[watch::kPitch] = first->pitch;
    m.to[watch::kRoll] = last->roll, m.to[watch::kPitch] = last->pitch;
    const int moved = std::max(abs(m.to[0] - m.from[0]), abs(m.to[1] - m.from[1]));
    if (moved >= KILO_LOOP_CARD_BODY_DEG * 16) out.push_back(m);
  }
  return out;
}

}  // namespace recording
}  // namespace kilo
