// The library's calls for his sources against each other: cross.h.
#include "cross.h"
#include <memory>
#include <stdio.h>
#include <string.h>
#include "learn/lag.h"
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
  if (kind == 0 && c.tilt != nullptr && c.tilt->gyro) kind = give(KILO_WALK_RECORD_TILT_EXPECTED, c.tilt->expected);
  if (kind == 0 && c.tilt != nullptr) kind = give(KILO_WALK_RECORD_TILT_RESIDUAL, c.tilt->residual);
  if (kind == 0 && c.joints != nullptr) kind = give(KILO_WALK_RECORD_JOINTS_EXPECTED, c.joints->expected);
  if (kind == 0 && c.joints != nullptr) kind = give(KILO_WALK_RECORD_JOINTS_RESIDUAL, c.joints->residual);
  if (kind == 0 && c.sight != nullptr) kind = give(KILO_WALK_RECORD_SIGHT_EXPECTED, c.sight->expected);
  if (kind == 0 && c.sight != nullptr && c.sight->seen) kind = give(KILO_WALK_RECORD_SIGHT_RESIDUAL, c.sight->residual);
  return kind;
}

}  // extern "C"
