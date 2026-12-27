// The library's calls for what the mind makes of the body's reports (core.h): the walk's errors, the
// detectors, the state estimate, and the self-measurement's script.
#include <stdio.h>
#include "core.h"
#include "intent/estimate.h"
#include "measure/script.h"
#include "perception/percepts.h"
#include "planner/errors.h"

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

int kc_walk_error(const kc_error_sample* in, int n, kc_error* out) {
  static_assert(sizeof(kc_error_sample) == sizeof(planner::ErrorSample) &&
                    offsetof(kc_error_sample, corr_roll) == offsetof(planner::ErrorSample, cr) &&
                    offsetof(kc_error_sample, ref_pitch) == offsetof(planner::ErrorSample, rp),
                "a kc_error_sample is an ErrorSample");
  planner::ErrorEstimate e = {};
  *out = {};
  if (!planner::estimate_errors((const planner::ErrorSample*)in, n, &e)) return 0;
  *out = {e.samples, e.has_lag, e.offset_pitch_deg, e.offset_roll_deg, e.lag_ms, e.lag_quality, e.spike_deg,
          e.corr_pitch_deg, e.corr_roll_deg};
  return 1;
}

int kc_percepts(const kc_body* b, const kc_reading* in, int n, kc_percept* out, int max) {
  perception::Percepts p;
  perception::Stillness still(*b);
  perception::Range range;  // (where the floor is in view the recording does not say: every reading counts)
  bool marks_fresh = false;  // the board has been seen to say which readings are new
  int k = 0;
  for (int i = 0; i < n; i++) {
    const kc_reading& r = in[i];
    perception::Sample s = {};
    s.t = r.t;
    s.pitch = r.pitch;
    s.roll = r.roll;
    s.has_rates = r.has_rates != 0;
    for (int j = 0; j < 3; j++) s.rates[j] = r.rates[j];
    s.mode = r.mode;
    s.has_flags = r.flags >= 0;
    s.flags = s.has_flags ? (uint16_t)r.flags : (uint16_t)0;
    const bool fresh = (s.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0;
    marks_fresh = marks_fresh || fresh;
    range.feed(r.t, r.dist_mm > 0 ? (uint16_t)r.dist_mm : (uint16_t)0, fresh || !marks_fresh, 0);
    kilo_telemetry_t m = {};
    m.pitch = a16(r.pitch);
    m.roll = a16(r.roll);
    m.rate_pitch = a16(s.rates[0]);
    m.rate_roll = a16(s.rates[1]);
    m.rate_yaw = a16(s.rates[2]);
    still.on_telemetry((uint64_t)(r.t * 1e6 + 0.5), m);
    const perception::PerceptEvents& ev = p.update(s, range, still);
    for (int j = 0; j < ev.n; j++, k++)
      if (k < max) put(ev.e[j], &out[k]);
  }
  return k;
}

void kc_states(const kc_body* b, const kc_seen* in, int n, kc_state* out) {
  intent::Estimator est{intent::Table(*b)};
  perception::Stillness still(*b);
  for (int i = 0; i < n; i++) {
    const kc_seen& s = in[i];
    kilo_telemetry_t m = {};
    m.pitch = s.pitch;
    m.roll = s.roll;
    m.rate_pitch = s.rate_pitch;
    m.rate_roll = s.rate_roll;
    m.rate_yaw = s.rate_yaw;
    still.on_telemetry(s.t_us, m);
    const bool changed = est.feed({s.t_us, s.pitch, s.roll, still.for_us(perception::Still::Rest, s.t_us), s.mode,
                                   (intent::Cmd)s.asked});
    const intent::Estimate& e = est.estimate();
    out[i] = {(uint8_t)e.state, e.confidence, changed, est.settled(), e.err_pitch, e.err_roll};
  }
}

void kc_classify(const kc_body* b, int pitch, int roll, int asked, int before, kc_state* out) {
  const intent::Answer a = intent::classify((int16_t)pitch, (int16_t)roll, (intent::Cmd)asked, (intent::State)before,
                                            intent::Table(*b));
  *out = {(uint8_t)a.state, a.confidence, 0, 1, a.err_pitch, a.err_roll};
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

int kc_measure_script(const kc_body* b, const int* exp, const int* seen, int n_tips, int late, kc_measure_tick* out,
                      int max) {
  measure::Script s;
  uint8_t support = 0xF;
  uint32_t told = 0;  // bits: the tips told
  int n = 0;
  for (;; n++) {
    for (int i = 0; i < n_tips; i++)
      if (!(told >> i & 1) && !s.done() && s.step().exp == exp[i] && seen[i] + late <= (int)s.tick()) {
        s.tip((uint32_t)seen[i]);
        told |= 1u << i;
        break;
      }
    measure::Pose p;
    bool first;
    if (!s.next(&p, &first)) return n;
    planner::real xs[4], zs[4];
    for (int k = 0; k < 4; k++) {
      xs[k] = p.x[k];
      zs[k] = p.z[k];
    }
    const planner::Attitude a = measure::rigid_rest(*b, xs, zs, support, &support);
    if (n >= max) continue;
    kc_measure_tick& o = out[n];
    o = {};
    o.step = s.step_index();
    o.first = first;
    o.has_head = p.has_head;
    for (int k = 0; k < 4; k++) {
      o.x[k] = p.x[k];
      o.z[k] = p.z[k];
    }
    for (int k = 0; k < 3; k++) o.head[k] = p.head[k];
    o.pitch = a.pitch;
    o.roll = a.roll;
    o.support = support;
  }
}
}
