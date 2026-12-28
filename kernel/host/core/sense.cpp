// The library's calls for what the mind makes of the body's reports (core.h): the detectors over a log, on what
// the stage state_estimate makes of it, and what the states are called.
#include <stdio.h>
#include <string.h>
#include "core.h"
#include "intent/estimate.h"
#include "perception/percepts.h"
#include "replay.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"

using namespace kilo;

namespace {

// What an event's a, b and c are (perception/events.h).
struct ValueNames {
  const char* name[3];
};
ValueNames value_names(perception::Percept p) {
  using perception::Percept;
  switch (p) {
    case Percept::Near:
    case Percept::Clear: return {{"distance_mm", "", ""}};
    case Percept::Approaching: return {{"distance_mm", "speed_mm_s", ""}};
    case Percept::Tilted:
    case Percept::Level:
    case Percept::PickedUp:
    case Percept::PutDown: return {{"pitch", "roll", ""}};
    case Percept::Tap: return {{"onset", "peak_deg", "duration_s"}};
    case Percept::Pet: return {{"pp_deg", "strokes", ""}};
    case Percept::Startle: return {{"delta_deg", "rate_dps", ""}};
    case Percept::Count: break;
  }
  return {{"", "", ""}};
}

int16_t a16(double deg) { return (int16_t)planner::round_i((planner::real)(deg * 16)); }

void put(const perception::PerceptEvent& e, kc_percept* o) {
  *o = {};
  o->t = e.t;
  snprintf(o->name, sizeof o->name, "%s", perception::percept_name(e.kind));
  snprintf(o->note, sizeof o->note, "%s",
           e.no_echo ? "no_echo" : e.servos_powered ? "servos_powered" : perception::tilt_direction_name(e.direction));
  const ValueNames names = value_names(e.kind);
  const double v[3] = {e.a, e.b, e.c};
  const bool startle = e.kind == perception::Percept::Startle;
  const bool has[3] = {!e.no_echo && (!startle || e.has_a), !startle || e.has_b, true};
  for (int i = 0; i < 3; i++) {
    if (!has[i]) continue;
    o->value[i] = v[i];
    snprintf(o->value_name + 16 * i, 16, "%s", names.name[i]);
  }
}

}  // namespace

extern "C" {

int kc_replay_felt(const kc_replay* r, kc_percept* out, int max) {
  if (!r->run.felt()) return 0;
  const perception::PerceptEvents& ev = r->run.percepts().events();
  for (int j = 0; j < ev.n && j < max; j++) put(ev.e[j], &out[j]);
  return ev.n;
}

int kc_replay_touched(const kc_replay* r, uint8_t* expected, uint8_t* residual, uint8_t* percepts, int max, int* second) {
  if (!r->run.felt()) return -1;
  const uint16_t tick = r->run.reading().t.tick;
  const kilo_rec_touch_expected_t e = r->run.touch_expected().record(tick);
  memcpy(expected, &e, sizeof e);
  memcpy(residual, &r->run.touch_residual().second, sizeof(kilo_rec_touch_residual_t));
  *second = r->run.touch_residual().due ? 1 : 0;
  const int n = r->run.percepts().events().n;
  for (int i = 0; i < n && i < max; i++) {
    const kilo_rec_percept_t p = r->run.percepts().record(i, tick);
    memcpy(percepts + (size_t)i * sizeof p, &p, sizeof p);
  }
  return n;
}

int kc_percepts(const kc_sensed* in, int n, kc_percept* out, int max) {
  const state::Body body(power::spec_moves());
  state::Sensed sensed(body, body.numbers);
  perception::TouchExpected expected;
  perception::TouchResidual residual;
  perception::Percepts p;
  const state::Prior prior = {};  // (what was asked and what was commanded, such a log does not say; a recording: kc_replay_felt)
  const state::Sent sent;
  const perception::OwnMove own;
  bool marks_fresh = false;       // the board has been seen to say which readings are new
  int k = 0;
  for (int i = 0; i < n; i++) {
    const kc_sensed& r = in[i];
    const uint16_t flags = r.flags >= 0 ? (uint16_t)r.flags : (uint16_t)KILO_TELEMETRY_FLAGS_SERVOS_POWERED;
    marks_fresh = marks_fresh || (flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0;
    state::Reading reading;
    reading.at_us = reading.heard_us = (uint64_t)(r.t * 1e6 + 0.5);
    reading.settled = true;  // (when its board started is not known)
    reading.count = (uint32_t)i + 1;
    kilo_telemetry_t& m = reading.t;
    m = {};
    m.pitch = a16(r.pitch);
    m.roll = a16(r.roll);
    if (r.has_rates != 0) m.rate_pitch = a16(r.rates[0]), m.rate_roll = a16(r.rates[1]), m.rate_yaw = a16(r.rates[2]);
    m.dist_mm = r.dist_mm > 0 ? (uint16_t)r.dist_mm : (uint16_t)0;
    m.flags = (uint16_t)(flags | (marks_fresh ? 0 : KILO_TELEMETRY_FLAGS_DIST_FRESH));
    m.mode = r.mode >= 0 ? (uint8_t)r.mode : (uint8_t)KILO_MODE_IDLE;
    streams::StateEstimate::run(body, reading, prior, sent, &sensed);
    streams::TouchExpect::run(body, reading, sensed, own, p, &expected);
    streams::TouchResidual::run(body, reading, sensed, expected, &residual);
    streams::Percepts::run(body, reading, sensed, expected, residual, &p);
    const perception::PerceptEvents& ev = p.events();
    for (int j = 0; j < ev.n; j++, k++)
      if (k < max) put(ev.e[j], &out[k]);
  }
  return k;
}

int kc_classify(const kc_body* b, int pitch, int roll, int asked, int before) {
  const intent::Estimator est(*b, ModelNumbers());
  return (int)est.classify((int16_t)pitch, (int16_t)roll, (intent::Cmd)asked, (intent::State)before).state;
}

const char* kc_state_name(int s) { return s >= 0 && s < intent::kStates ? intent::state_name((intent::State)s) : nullptr; }
const char* kc_asked_name(int a) {
  return a >= 0 && a <= (int)intent::Cmd::Limp ? intent::cmd_name((intent::Cmd)a) : nullptr;
}
int kc_asked_by_posture(int posture) { return (int)intent::cmd_of_posture((uint8_t)posture); }
int kc_state_meant(int asked) {
  if ((intent::Cmd)asked == intent::Cmd::Limp) return (int)intent::State::Resting;
  for (intent::State s : intent::kGoalStates)
    if (intent::cmd_of_posture(intent::posture_of(s)) == (intent::Cmd)asked) return (int)s;
  return -1;
}
}  // extern "C"
