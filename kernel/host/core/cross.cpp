// The library's calls for his sources against each other: cross.h.
#include "cross.h"
#include <math.h>
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <stdio.h>
#include <string.h>
#include "learn/floor.h"
#include "learn/gathered.h"
#include "learn/lag.h"
#include "learn/neck.h"
#include "proto/kilo_names.h"
#include "replay.h"

using namespace kilo;

namespace {
template <int N>
void say(char (&to)[N], const char* s) {
  snprintf(to, N, "%s", s);
}
const recording::Recording& rec(const void* r) { return *static_cast<const recording::Recording*>(r); }

// How the pictures moved, by the mind's stage, in a recording that has them and no MOTION.
std::vector<kilo_rec_motion_t> motions(const recording::Recording& r) {
  std::vector<kilo_rec_motion_t> out;
  bool pictures = false;
  for (const recording::Item& i : r.items()) {
    if (i.kind == KILO_WALK_RECORD_MOTION) return {};
    pictures = pictures || i.kind == KILO_WALK_RECORD_REDUCED;
  }
  if (!pictures) return out;
  const auto run = std::make_unique<Replay>();
  for (const recording::Item& i : r.items()) {
    if (i.kind != KILO_WALK_RECORD_REDUCED && i.kind != KILO_WALK_RECORD_FRAME) continue;
    run->feed(i.kind, (uint64_t)i.t_us, r.payload(i), i.len);
    if (const vision::SelfMotionResult* m = run->moved()) out.push_back(m->motion);
  }
  return out;
}
}  // namespace

extern "C" {

int kl_lags(const void* r, kl_lag* o, int cap) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  int n = 0;
  for (const learn::Pair& p : learn::pairs(rec(r), *body, motions(rec(r)))) {
    if (n++ >= cap) continue;
    const learn::Lag l = learn::lag_of(p, body->numbers);
    kl_lag& x = o[n - 1];
    x = {};
    say(x.name, p.name), say(x.source, p.source), say(x.against, p.against), say(x.unit, p.unit);
    x.told_ms = p.told_ms, x.n = l.n, x.parts = l.parts, x.lag_ms = l.lag_ms, x.pm_ms = l.pm_ms, x.corr = l.corr, x.scale = l.scale;
    x.offset = l.offset, x.noise = l.noise, x.moved = l.moved, x.worst = l.worst, x.worst_at_s = l.worst_at_s;
  }
  return n;
}

int kl_neck_of(const void* r, int motions_only, int steady_only, const double* with, kl_neck* o) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const learn::NeckSeen seen = learn::neck_seen(rec(r), *body, motions_only != 0, steady_only != 0);
  const learn::NeckFit f = learn::neck_fit(*body, seen);
  *o = {};
  o->by_points = seen.by_points, o->pairs = (int32_t)seen.pairs.size(), o->stretches = seen.stretches;
  o->pan_deg = seen.pan_deg, o->tilt_deg = seen.tilt_deg, o->any = f.any, o->rounds = f.rounds, o->far_mm = seen.far_mm, o->off_axis = f.off_axis;
  const learn::NeckFit h = learn::neck_fit(*body, seen, true);
  for (int k = 0; k < learn::Neck::kNumbers; k++) o->is[k] = f.is[k], o->sd[k] = f.sd[k], o->held[k] = h.is[k], o->held_sd[k] = h.sd[k];
  o->left_held_deg = h.left_deg;
  o->moved_deg = f.moved_deg, o->left_deg = f.left_deg, o->left_plain_deg = f.left_plain_deg, o->left_with_deg = NAN;
  if (with != nullptr) {
    learn::Neck k;
    for (int i = 0; i < learn::Neck::kNumbers; i++) k[i] = with[i];
    o->left_with_deg = learn::neck_leaves(*body, seen, k);
  }
  o->tied[0] = f.tied[0], o->tied[1] = f.tied[1], o->tied_by = f.tied_by;
  return 1;
}

int kl_neck_pairs(const void* r, int motions_only, int steady_only, const double* with, kl_neck_pair* o, int cap) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const learn::NeckSeen seen = learn::neck_seen(rec(r), *body, motions_only != 0, steady_only != 0);
  learn::Neck k;
  for (int i = 0; i < learn::Neck::kNumbers; i++) k[i] = with[i];
  const std::vector<learn::NeckSaid> said = learn::neck_says(*body, seen, k);
  for (size_t i = 0; i < said.size() && (int)i < cap; i++) {
    const learn::NeckPair& p = seen.pairs[i];
    o[i] = {p.to_us / 1e6, p.stretch, {said[i].from.pan, said[i].to.pan}, {said[i].from.tilt, said[i].to.tilt}, {p.seen[0], p.seen[1], p.seen[2]},
            {said[i].turn[0], said[i].turn[1], said[i].turn[2]}};
  }
  return (int)said.size();
}

int kl_floor_of(const void* r, const double* with, kl_floor* o) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const learn::Gathered g(rec(r), *body);
  const learn::FloorSeen seen = learn::floor_seen(g);
  const learn::FloorFit f = learn::floor_fit(*body, seen);
  *o = {};
  o->looked = seen.looked, o->readings = (int32_t)seen.heard.size(), o->looks = seen.looks, o->down_lo = seen.down_lo, o->down_hi = seen.down_hi;
  o->any = f.any, o->told_answer = f.told_answer;
  o->is[0] = f.is.answer, o->is[1] = f.is.late, o->sd[0] = f.sd.answer, o->sd[1] = f.sd.late;
  o->under = f.under, o->over = f.over, o->left_mm = f.left_mm, o->left_model_mm = f.left_model_mm, o->tied = f.tied;
  o->left_with_mm = with != nullptr ? learn::floor_leaves(*body, seen, {with[0], with[1]}) : NAN;
  return 1;
}

int kl_floor_heard_of(const void* r, const double* with, kl_floor_heard* o, int cap) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const learn::Gathered g(rec(r), *body);
  const learn::FloorSeen seen = learn::floor_seen(g);
  const learn::FloorRule rule = with != nullptr ? learn::FloorRule{with[0], with[1]} : learn::FloorRule::of(body->numbers);
  int n = 0;
  for (const learn::FloorHeard& h : seen.heard) {
    if (n++ >= cap) continue;
    o[n - 1] = {h.at_us / 1e6, h.mm, h.down, h.high, state::floor_reads(*body, h.down, h.high, rule.answer, rule.late), h.look};
  }
  return n;
}

int kl_quiets(const void* r, kl_quiet* o, int cap) {
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  int n = 0;
  for (const learn::Quiet& q : learn::quiets(rec(r), *body)) {
    if (n++ >= cap) continue;
    kl_quiet& x = o[n - 1];
    x = {};
    say(x.name, q.name), say(x.source, q.source), say(x.unit, q.unit);
    x.n = q.n, x.middle = q.middle, x.noise = q.noise;
  }
  return n;
}

int kl_gravities(const void* p, kl_gravity* o, int cap) {
  const recording::Recording& r = rec(p);
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const auto& gyro = body->numbers.sources.gyro;
  const intent::Estimator which(*body, body->numbers);
  struct Row {
    std::vector<double> off, g, zeroed, accel[3];
    int over = 0;
  };
  std::map<std::string, Row> rows;
  cross::BoardClock clock;
  state::Reading reading;
  for (const recording::Item& i : r.items()) {
    if (i.kind != KILO_WALK_RECORD_RX) continue;
    if (i.msg == KILO_MSG_TELEMETRY) {
      reading.heard_us = (uint64_t)i.t_us, reading.count++, reading.t = r.as<kilo_telemetry_t>(i);
      cross::board_clock(*body, reading, &clock);
      continue;
    }
    cross::Sample s[KILO_IMU_SAMPLES_MAX];
    if (i.msg != KILO_MSG_IMU_RAW || reading.count == 0 || cross::samples_of(body->numbers, r.payload(i), i.len, clock, s) == 0) continue;
    // (the newest, of the same tick; a sensor that has started long since, and nothing turns)
    const double still = body->numbers.loops.still.level_dps;
    if (s[0].tick != clock.clock.tick() || (double)s[0].tick * KILO_TICK_MS < 2 * gyro.attitude_settle_ms) continue;
    if (fabs(s[0].rate[0]) >= still || fabs(s[0].rate[1]) >= still || fabs(s[0].rate[2]) >= still) continue;
    const double pitch = reading.t.pitch / 16.0, roll = reading.t.roll / 16.0;
    cross::Gravity off;
    const bool agrees = cross::gravity_agrees(body->numbers, s[0].accel, pitch, roll, &off);
    intent::State down;
    const std::string lies = which.attitude_class(reading.t.pitch, reading.t.roll, &down) ? kilo_estimate_state_name((uint8_t)down)
                             : fabs(roll) > 15 ? "LEANED" : pitch > 10 ? "NOSE_DOWN" : pitch < -10 ? "NOSE_UP" : "LEVEL";
    Row& w = rows[lies];
    w.over += !agrees;
    w.off.push_back(std::max(fabs(off.pitch), fabs(off.roll)));
    w.g.push_back(off.g);
    double z = 0;
    for (int k = 0; k < 3; k++) w.accel[k].push_back(s[0].accel[k]), z += pow(s[0].accel[k] - gyro.accel_offset_counts[k] / gyro.counts_per_g, 2);
    w.zeroed.push_back(sqrt(z));
  }
  const auto at = [](std::vector<double>& v, double q) {
    std::sort(v.begin(), v.end());
    return v[(size_t)(q * (double)(v.size() - 1) + 0.5)];
  };
  int n = 0;
  for (auto& [lies, w] : rows) {
    if (n++ >= cap) continue;
    kl_gravity& x = o[n - 1];
    x = {};
    say(x.lies, lies.c_str());
    x.n = (int32_t)w.off.size(), x.over = w.over;
    x.off_deg = at(w.off, 0.5), x.off_p99_deg = at(w.off, 0.99), x.off_worst_deg = w.off.back();
    x.g = at(w.g, 0.5), x.zeroed_g = at(w.zeroed, 0.5);
    for (int k = 0; k < 3; k++) x.accel[k] = at(w.accel[k], 0.5);
  }
  return n;
}

int kc_replay_checked(const kc_replay* r, int k, uint8_t* out, int cap, int* bytes) {
  const Replay::Checked& c = r->run.checked();
  const auto give = [&](int kind, const auto& rec) {
    if (k-- != 0) return 0;
    *bytes = (int)sizeof rec;
    if (*bytes <= cap) memcpy(out, &rec, sizeof rec);
    return kind;
  };
  int kind = 0;
  if (kind == 0 && c.clock != nullptr && c.clock->due) kind = give(KILO_WALK_RECORD_BOARD_CLOCK, c.clock->record());
  if (kind == 0 && c.settle != nullptr) kind = give(KILO_WALK_RECORD_SETTLED, c.settle->record);
  if (kind == 0 && c.tilt != nullptr && c.tilt->gyro) kind = give(KILO_WALK_RECORD_TILT_EXPECTED, c.tilt->expected);
  if (kind == 0 && c.tilt != nullptr) kind = give(KILO_WALK_RECORD_TILT_RESIDUAL, c.tilt->residual);
  if (kind == 0 && c.landing != nullptr) kind = give(KILO_WALK_RECORD_HARD_LANDING, c.landing->record);
  if (kind == 0 && c.joints != nullptr) kind = give(KILO_WALK_RECORD_JOINTS_EXPECTED, c.joints->expected);
  if (kind == 0 && c.joints != nullptr) kind = give(KILO_WALK_RECORD_JOINTS_RESIDUAL, c.joints->residual);
  if (kind == 0 && c.sight != nullptr) kind = give(KILO_WALK_RECORD_SIGHT_EXPECTED, c.sight->expected);
  if (kind == 0 && c.sight != nullptr && c.sight->seen) kind = give(KILO_WALK_RECORD_SIGHT_RESIDUAL, c.sight->residual);
  return kind;
}

}  // extern "C"
