// The library's calls for the model judged and fitted by the dynamics (kernel/mind/learn/fit.h): learn.h's kcd_ part, on
// the double-precision model (exact.cpp).
#include <stdio.h>
#include <string.h>
#include "learn.h"
#include "learn/fit.h"
#include "numbers.h"

using namespace kilo::learn;
using kilo::sim::kJoints;
using kilo::sim::Row;

namespace {
struct Runs {
  Evaluator e;
  explicit Runs(int threads) : e(threads) {}
};
const Evaluator& runs(const void* h) { return static_cast<const Runs*>(h)->e; }
const BodyModel& body_of(const void* b) { return *static_cast<const BodyModel*>(b); }

Attitudes attitudes(const double* v, int n) {
  Attitudes out;
  for (int i = 0; i < n; i++) out.push_back({v[2 * i], v[2 * i + 1]});
  return out;
}

void say(const Known& k, kcd_known* o, kcd_best* parts, int cap) {
  *o = {k.middle, k.pm, (int32_t)k.parts.size()};
  for (int i = 0; i < o->parts && i < cap; i++) parts[i] = {k.parts[(size_t)i].part, k.parts[(size_t)i].value};
}
}  // namespace

extern "C" {

int kcd_go_by(const char* const* names, const double* values, int n) {
  LearnNumbers to;
  char why[160];
  const bool ok = kilo::set_numbers(&to, names, values, n, why);
  if (ok) go_by(to);
  return ok;
}

void* kcd_runs_new(int threads) { return new Runs(threads); }
void kcd_runs_free(void* h) { delete static_cast<Runs*>(h); }
void kcd_runs_add(void* h, uint32_t boot, const double* start, const double* lay, const double* sent, const double* read, int n) {
  Played p;
  p.boot = boot;
  for (int k = 0; k < kJoints; k++) p.start.joint[k] = (int16_t)lrint(start[k] * 16);
  if (lay != nullptr) p.lying = true, p.start.at[kilo::state::kPitch] = (int16_t)lrint(lay[0] * 16), p.start.at[kilo::state::kRoll] = (int16_t)lrint(lay[1] * 16);
  p.sent.resize((size_t)n);
  for (int i = 0; i < n; i++) memcpy(p.sent[(size_t)i].a, sent + i * kJoints, sizeof p.sent[0].a);
  p.read = attitudes(read, n);
  static_cast<Runs*>(h)->e.runs.push_back(p);
}
void kcd_predict(const void* h, const void* body, double* out) {
  const auto all = runs(h).predict({body_of(body)});
  for (const Attitudes& run : all[0])
    for (const Attitude& a : run) *out++ = a.pitch, *out++ = a.roll;
}
void kcd_score(const double* read, const double* predicted, int n, double most_deg, kcd_score_says* o) {
  const Score s = score(residuals(attitudes(read, n), attitudes(predicted, n), most_deg));
  *o = {s.n, s.rms[0], s.rms[1], s.bias[0], s.bias[1], s.shape[0], s.shape[1]};
}
void kcd_total(const kcd_score_says* runs, int n, kcd_score_says* o) {
  std::vector<Score> all((size_t)n);
  for (int i = 0; i < n; i++) all[(size_t)i].n = runs[i].n, all[(size_t)i].rms[0] = runs[i].rms_pitch, all[(size_t)i].rms[1] = runs[i].rms_roll, all[(size_t)i].bias[0] = runs[i].bias_pitch, all[(size_t)i].bias[1] = runs[i].bias_roll;
  const Score t = total(all);
  *o = {t.n, t.rms[0], t.rms[1], t.bias[0], t.bias[1], t.shape[0], t.shape[1]};
}

int kcd_part_of(uint32_t boot, uint32_t run) { return (int)part_of(boot, run); }
int kcd_param(int i, kcd_param_says* o) {
  const Param* all;
  if (i < 0 || i >= params(&all)) return 0;
  *o = {};
  snprintf(o->name, sizeof o->name, "%s", all[i].name);
  snprintf(o->what, sizeof o->what, "%s", all[i].what);
  o->step = all[i].step, o->least = all[i].least, o->most = all[i].most;
  return 1;
}
double kcd_value_of(const void* body, int param) { return value_of(body_of(body), param); }
double kcd_tried(const void* body, int param, int i) {
  static_assert(sizeof numbers().loops.score.tried_steps / sizeof numbers().loops.score.tried_steps[0] == kKlTried);
  const Param* all;
  params(&all);
  return value_of(body_of(body), param) + numbers().loops.score.tried_steps[i] * all[param].step;
}
void kcd_set_value(void* body, int param, double v) { set_value(static_cast<BodyModel*>(body), param, v); }

void kcd_fit(const void* h, const void* body, const int32_t* numbers, int n, int rounds, kcd_round_fn say, double* start, double* values,
             double* cost0, double* cost) {
  const Fitted f = fit(runs(h), body_of(body), std::vector<int>(numbers, numbers + n), rounds,
                       [say](int round, double now, double from, const Values& v) {
                         if (say != nullptr) say(round, now, from, v.data());
                       });
  for (int i = 0; i < n; i++) start[i] = f.start[(size_t)i], values[i] = f.values[(size_t)i];
  *cost0 = f.cost0, *cost = f.cost;
}
void kcd_known_by_boots(const void* h, const void* body, int param, const double* at, int n, kcd_known* o, kcd_best* parts, int cap) {
  say(by_boots(runs(h), body_of(body), param, Values(at, at + n)), o, parts, cap);
}
void kcd_known_by_blocks(const void* h, const void* body, int param, kcd_known* o, kcd_best* parts, int cap) {
  say(by_blocks(runs(h), body_of(body), param), o, parts, cap);
}
int kcd_differs(double was, double found, double pm) { return differs(was, found, pm); }
void kcd_share_give(double* sag, double* give) { share_give(sag, give); }

void kcd_swing(const int32_t* side, const double* roll, int n, kcd_swing_says* o) {
  const Swing s = swing(std::vector<int>(side, side + n), Values(roll, roll + n));
  *o = {s.pairs, s.sign, s.diff, s.pm};
}

}  // extern "C"
