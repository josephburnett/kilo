// The library's calls for what the recordings teach (kernel/mind/learn): learn.h.
#include "learn.h"
#include <stdio.h>
#include <string.h>
#include "learn/numbers.h"
#include "learn/segment.h"
#include "learn/stages.h"
#include "learn/travel.h"
#include "learn/walk_error.h"
#include "learn/wall.h"
#include "numbers.h"
#include "over.h"

using namespace kilo;
using namespace kilo::learn;

static_assert(kKlLeft == (int)Left::kCount && kKlTerms == (int)Term::kCount);

namespace {
const Recording& rec(const void* r) { return *static_cast<const Recording*>(r); }
const planner::BodyModel& body_of(const void* b) { return *static_cast<const planner::BodyModel*>(b); }

template <int N>
void say(char (&to)[N], const std::string& s) {
  snprintf(to, N, "%s", s.c_str());
}

const Run* find(const std::vector<Run>& runs, uint32_t id) {
  for (const Run& r : runs)
    if (r.id == id) return &r;
  return nullptr;
}

// Of a list the caller has room for cap of: its place for the next, or nowhere.
template <class T>
struct Room {
  T* at;
  int cap, n = 0;
  void add(const T& v) {
    if (n++ < cap) at[n - 1] = v;
  }
};

// The range at each reading, as the mind's state estimate makes it.
std::vector<Sighted> sighted(const Recording& r) {
  std::vector<Sighted> out;
  over_readings(r, [&](const Replay& over) {
    const perception::Range& x = over.sensed().range;
    out.push_back({(int64_t)over.reading().heard_us, x.last(), x.renewed(), x.mm()});
  });
  return out;
}

Stretch stretch_of(const kl_stretch& x) {
  Stretch s;
  s.boot = x.boot, s.rested_mv = x.rested_mv, s.clocked = x.clocked, s.gait = x.gait, s.direction = (uint8_t)x.direction;
  s.speed = x.speed, s.steer = x.steer, s.period_ms = x.period_ms, s.swing_ticks = x.swing_ticks, s.from_s = x.from_s;
  s.seconds = x.seconds, s.low_mv = x.low_mv, s.offset = x.offset, s.yaw = x.yaw, s.wheels = x.wheels;
  s.roll_swing = x.roll_swing, s.roll_swing_plan = x.roll_swing_plan, s.nose_swing = x.nose_swing, s.nose_swing_plan = x.nose_swing_plan;
  s.corr_roll = x.corr_roll, s.corr_nose = x.corr_nose;
  return s;
}
std::vector<Stretch> stretches_in(const kl_stretch* s, int n) {
  std::vector<Stretch> out;
  for (int i = 0; i < n; i++) out.push_back(stretch_of(s[i]));
  return out;
}
std::vector<WalkReading> walk_in(const kl_walk_reading* w, int n) {
  std::vector<WalkReading> out;
  for (int i = 0; i < n; i++) out.push_back({w[i].tick, w[i].pitch, w[i].roll, w[i].ref_pitch, w[i].ref_roll, w[i].corr_pitch, w[i].corr_roll});
  return out;
}
kl_trend trend_of(const Trend& t) {
  return {t.line.slope, t.line.at0, t.line.any ? t.line.rms : NAN, t.slope_sd, t.at0_sd};
}
}  // namespace

extern "C" {

int kl_go_by(const char* const* names, const double* values, int n, char* why, int cap) {
  LearnNumbers to;
  char said[160] = "";
  const bool ok = set_numbers(&to, names, values, n, said);
  if (ok) go_by(to);
  snprintf(why, (size_t)cap, "%s", said);
  return ok;
}

void* kl_learner_new(const char* text) {
  auto* l = new Learner;
  l->read(text);
  return l;
}
void kl_learner_free(void* learner) { delete static_cast<Learner*>(learner); }
void kl_learner_now(void* learner, int what, const char* name, const char* value) { static_cast<Learner*>(learner)->now((Input)what, name, value); }
int kl_learner_due(const void* learner, const char* stage, uint32_t boot, char* why, int cap) {
  const streams::Learning* s = find_stage(stage);
  std::string said;
  const bool due = s != nullptr && static_cast<const Learner*>(learner)->due(*s, boot, &said);
  snprintf(why, (size_t)cap, "%s", said.c_str());
  return due;
}
void kl_learner_made(void* learner, const char* stage, uint32_t boot) {
  if (const streams::Learning* s = find_stage(stage); s != nullptr) static_cast<Learner*>(learner)->made(*s, boot);
}
int kl_learner_text(const void* learner, char* o, int cap) {
  const std::string t = static_cast<const Learner*>(learner)->text();
  if (cap > 0) snprintf(o, (size_t)cap, "%s", t.c_str());
  return (int)t.size();
}

int kl_wall_walk(const void* h, const void* body, uint32_t run, int taped, kl_wall* o, kl_wall_stretch* s, int cap) {
  const std::vector<Run> all = recording::runs(rec(h));
  const Run* of = find(all, run);
  WallWalk w;
  if (of == nullptr) return -1;
  const Walk walk(rec(h), *of);
  if (!wall_walk(walk, sighted(rec(h)), offset_before(walk), body_of(body), taped != 0, &w)) return -1;
  *o = {};
  say(o->gait, w.gait);
  o->speed_set = w.speed_set, o->seconds = w.seconds, o->cycles = w.cycles;
  o->steered = w.steered, o->readings = w.readings, o->used = w.used, o->no_wall = (int32_t)w.no_wall;
  for (int i = 0; i < kKlLeft; i++) o->left[i] = w.left[i];
  for (int i = 0; i < kKlTerms; i++) o->err[i] = w.err[i];
  o->one_gait = says_ground(w);
  o->noise = w.noise, o->fit_rms = w.fit_rms;
  o->start = w.start.mm, o->start_still = w.start.still, o->start_n = w.start.n;
  o->end = w.end.mm, o->end_still = w.end.still, o->end_n = w.end.n;
  o->travel = w.travel, o->travel_err = w.travel_err;
  o->commanded = w.commanded, o->commanded_speed = w.commanded_speed;
  o->ground = w.ground, o->ground_err = w.ground_err, o->fit_ground = w.fit_ground, o->fit_ground_se = w.fit_ground_se;
  o->mind_pushed = w.mind_pushed, o->mind_travel = w.mind_travel, o->mind_ground = w.mind_ground;
  o->offset_known = w.offset_known, o->offset = w.offset, o->heading = w.heading, o->heading_err = w.heading_err;
  o->drift = w.drift, o->pitch_corr = w.pitch_corr, o->heading_corr = w.heading_corr;
  for (int i = 0; i < (int)w.stretches.size() && i < cap; i++) {
    const AtSpeed& a = w.stretches[(size_t)i];
    kl_wall_stretch& x = s[i];
    x = {};
    say(x.gait, a.gait);
    x.speed_set = a.speed_set, x.steer = a.steer, x.period_ms = a.period_ms, x.from_s = a.from_s, x.to_s = a.to_s, x.n = a.n;
    x.speed = a.speed, x.speed_se = a.speed_se, x.feet = a.feet, x.per_cycle = a.per_cycle, x.feet_per_cycle = a.feet_per_cycle;
  }
  return (int)w.stretches.size();
}

const char* kl_left_name(int why) { return why >= 0 ? left_name((Left)why) : nullptr; }
const char* kl_term_name(int term) { return term >= 0 ? term_name((Term)term) : nullptr; }

int kl_ticks(const void* h, int64_t lo, int64_t hi, kl_tick* o, int cap) {
  Room<kl_tick> room{o, cap};
  const Walk w(rec(h), Run{}, {lo, hi});
  for (const auto& [tick, t] : w.ticks()) {
    kl_tick x{tick, recording::kNoTime, recording::kNoTime, -1, -1, -1, -1, -1, -1, -1, NAN, NAN, NAN, NAN, NAN,
              NAN,  NAN,                NAN,                NAN, NAN, NAN, NAN, NAN};
    if (t.planned()) x.support = t.support(), x.pred_pitch = t.pitch(), x.pred_roll = t.roll();
    if (t.sent != nullptr) x.sent_us = t.sent->t_us;
    if (t.plan != nullptr) {
      x.lifting = t.plan->lifting, x.plan_pitch = t.plan->plan_pitch / 16.0, x.plan_roll = t.plan->plan_roll / 16.0;
      x.margin = t.plan->margin == INT16_MIN ? NAN : t.plan->margin / 10.0;
    }
    if (t.read != nullptr) {
      const kilo_telemetry_t& r = t.read->t;
      x.read_us = t.read->t_us, x.mode = r.mode, x.stands = r.support, x.pose_queued = r.pose_queued;
      x.held = (r.flags & KILO_TELEMETRY_FLAGS_BALANCE_HELD) != 0, x.balance = (r.flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE) != 0;
      x.pitch = r.pitch / 16.0, x.roll = r.roll / 16.0, x.ref_pitch = r.ref_pitch / 16.0, x.ref_roll = r.ref_roll / 16.0;
      x.corr_pitch = r.corr_pitch / 16.0, x.corr_roll = r.corr_roll / 16.0;
      x.rate_pitch = r.rate_pitch / 16.0, x.rate_roll = r.rate_roll / 16.0;
    }
    room.add(x);
  }
  return room.n;
}

int kl_walk_error_of(const void* body, const kl_walk_reading* walk, int n, kl_walk_error* o) {
  WalkError e;
  if (!walk_error(body_of(body), walk_in(walk, n), &e)) return 0;
  *o = {e.samples, e.offset_pitch, e.offset_roll, e.lag_ms, e.corr, e.spike, e.corr_pitch, e.corr_roll};
  return 1;
}
int kl_walk_lag(const void* body, const kl_walk_reading* walk, int n, int max_ticks, double* ticks, double* corr) {
  const Likest l = walk_lag(body_of(body), walk_in(walk, n), 0, max_ticks);
  *ticks = l.at, *corr = l.corr;
  return !isnan(l.at);
}

int kl_stretches(const void* h, const void* body, uint32_t run, kl_stretch* o, int cap) {
  const std::vector<Run> all = recording::runs(rec(h));
  const Run* of = find(all, run);
  Room<kl_stretch> room{o, cap};
  if (of == nullptr) return 0;
  const Walk walk(rec(h), *of);
  for (const Stretch& s : stretches_of(walk, offset_before(walk), body_of(body))) {
    kl_stretch x{};
    say(x.gait, s.gait);
    x.boot = s.boot, x.rested_mv = s.rested_mv, x.clocked = s.clocked, x.direction = s.direction;
    x.speed = s.speed, x.steer = s.steer, x.period_ms = s.period_ms, x.swing_ticks = s.swing_ticks, x.from_s = s.from_s;
    x.seconds = s.seconds, x.low_mv = s.low_mv, x.offset = s.offset, x.yaw = s.yaw, x.wheels = s.wheels;
    x.roll_swing = s.roll_swing, x.roll_swing_plan = s.roll_swing_plan, x.nose_swing = s.nose_swing, x.nose_swing_plan = s.nose_swing_plan;
    x.corr_roll = s.corr_roll, x.corr_nose = s.corr_nose;
    room.add(x);
  }
  return room.n;
}

double kl_model_yaw(const void* body, const char* gait, int turn, double wheels) {
  return model_yaw(body_of(body), gait, turn ? Motion::Turn : Motion::Straight, wheels);
}
double kl_own_yaw(const void* body, const kl_stretch* s) { return own_yaw(body_of(body), stretch_of(*s)); }

int kl_turnings(const void* body, const kl_stretch* s, int n, kl_turning* o, int cap, kl_boot_own* boots, int boots_cap) {
  Room<kl_turning> room{o, cap};
  Room<kl_boot_own> own{boots, boots_cap};
  for (const Turning& t : turning(stretches_in(s, n), body_of(body))) {
    kl_turning x{};
    say(x.gait, engine::kGaitTable[t.gait].name);
    x.turn = t.motion == Motion::Turn, x.stretches = t.stretches, x.unclocked = t.unclocked;
    x.boots_at = own.n, x.n_boots = (int32_t)t.boots.size();
    for (const Turning::Boot& b : t.boots) own.add({b.boot, b.own});
    x.seconds = t.seconds, x.wheels_least = t.wheels_least, x.wheels_most = t.wheels_most;
    x.own = t.own, x.own_sd = t.own_sd, x.own_tol = t.own_tol, x.share_tol = t.share_tol, x.off = t.off, x.off_rms = t.off_rms;
    x.by_wheels = trend_of(t.by_wheels), x.by_speed = trend_of(t.by_speed), x.by_pack = trend_of(t.by_pack);
    room.add(x);
  }
  return room.n;
}

void kl_turning_held_out(const void* body, const kl_stretch* s, int n, const char* gait, int turn, kl_held_out* o) {
  const engine::Gait* g = engine::find_gait(gait);
  const HeldOut h = g == nullptr ? HeldOut() : turning_held_out(stretches_in(s, n), body_of(body), (int)(g - engine::kGaitTable), turn != 0 ? Motion::Turn : Motion::Straight);
  *o = {h.boots, h.left_out, h.left_out_sd, h.told, h.nothing};
}
int kl_rocks(const kl_stretch* s, int n, kl_rock* o, int cap, uint32_t* boots, int boots_cap) {
  Room<kl_rock> room{o, cap};
  Room<uint32_t> list{boots, boots_cap};
  for (const Rock& r : rocks(stretches_in(s, n))) {
    kl_rock x{};
    say(x.gait, r.gait);
    x.clocked = r.clocked, x.stretches = r.stretches, x.boots_at = list.n, x.n_boots = (int32_t)r.boots.size();
    for (uint32_t b : r.boots) list.add(b);
    x.speed = r.speed, x.seconds = r.seconds, x.roll = r.roll, x.roll_plan = r.roll_plan, x.nose = r.nose, x.nose_plan = r.nose_plan;
    room.add(x);
  }
  return room.n;
}

int kl_ground_counts(double commanded_mm, double ground_err) { return ground_counts(commanded_mm, ground_err); }
void kl_ground_of(const double* counted, int n, kl_ground* o) {
  const Ground g = ground(Values(counted, counted + n));
  *o = {g.n, g.mean, g.sd};
}

static void* said_of(const Segment& s, kl_segment* o) {
  *o = {};
  say(o->what, s.what);
  o->k0 = s.from, o->n_keys = (int32_t)s.keys.size(), o->n_ticks = (int32_t)s.ticks.size(), o->n_steps = (int32_t)s.steps.size();
  o->start = s.start, o->lying = s.lying;
  return new Segment(s);
}
void* kl_segment_of(const void* h, uint32_t run, int tricks, int min_ticks, kl_segment* o) {
  const std::vector<Run> all = recording::runs(rec(h));
  const Run* of = find(all, run);
  Segment s;
  return of != nullptr && segment_of(rec(h), *of, tricks != 0, min_ticks, &s) ? said_of(s, o) : nullptr;
}
void* kl_segment_of_play(const void* h, int64_t play_us, int min_ticks, kl_segment* o) {
  Segment s;
  for (const recording::Play& p : recording::plays(rec(h)))
    if (p.run == 0 && p.play_us == play_us && segment_of(rec(h), p, min_ticks, &s)) return said_of(s, o);
  return nullptr;
}
void kl_segment_read(const void* segment, kcd_key* keys, kl_segment_tick* ticks, kl_segment_step* steps) {
  const Segment& s = *static_cast<const Segment*>(segment);
  for (const Segment::Key& of : s.keys) {
    kcd_key& k = *keys++;
    k = {of.at_s, of.tick, {}, {}, of.pose.pitch, of.pose.roll, of.pose.flags, of.pose.support};
    memcpy(k.leg, of.pose.leg, sizeof k.leg);
    memcpy(k.head, of.pose.head, sizeof k.head);
  }
  for (const Segment::At& t : s.ticks) *ticks++ = {t.pitch, t.roll, t.corr_pitch, t.corr_roll, t.ref_pitch, t.ref_roll};
  for (const Segment::Step& x : s.steps) {
    steps->at = x.at;
    say(steps->experiment, x.experiment);
    say(steps->phase, x.phase);
    steps++;
  }
}
void kl_segment_free(void* segment) { delete static_cast<Segment*>(segment); }

}  // extern "C"
