// The trick dynamics and the rigid check (kernel/mind/sim) for the laptop, on the double-precision model (exact.cpp).
#include <math.h>
#include <string.h>
#include <algorithm>
#include <cmath>
#include "board_loop.h"
#include "core.h"
#include "measure/script.h"
#include "sim/dynamics.h"
#include "sim/rigid.h"

using namespace kilo;
using namespace kilo::sim;
static_assert(kKcSimPoints == kSimPoints && kKcSimFrame == kJoints + 3);

extern "C" {
const char* kcd_point_name(int p) { return sim::point_name(p); }

void* kcd_play(const void* b, const kcd_play_ask* a, const double* frames, int n, void* board) {
  Params p(*(const BodyModel*)b, a->lying != 0);
  memcpy(p.mu, a->mu, sizeof p.mu);
  memcpy(p.offset_deg, a->offset_deg, sizeof p.offset_deg);
  Ask ask;
  for (int i = 0; i < n; i++) {
    const double* r = frames + i * kKcSimFrame;
    Frame f;
    memcpy(f.ang, r, sizeof f.ang);
    f.dur = (int)r[kJoints];
    f.hold = (int)r[kJoints + 1];
    f.easing = (int)r[kJoints + 2];
    ask.frames.push_back(f);
  }
  memcpy(ask.start, a->start, sizeof ask.start);
  memcpy(ask.end, a->end, sizeof ask.end);
  ask.settle_s = a->settle_s;
  ask.stop_tick = a->stop_tick;
  ask.stop_ticks = a->stop_ticks;
  ask.t_end = a->t_end;
  ask.R0 = a->from_R ? (const double(*)[3])a->R : nullptr;
  for (int i = 0; i < a->n_gates; i++)
    ask.gates.push_back({(uint8_t)a->gate_frame[i], (uint8_t)a->gate_kind[i], (int16_t)lrint(a->gate_past_deg[i] * 16),
                         (uint16_t)a->gate_lead_ms[i], (uint8_t)a->gate_max_ticks[i], (uint8_t)p.m.righting.still_readings});
  ask.gate_mirror = a->gate_mirror != 0;
  ask.tripod = a->tripod;
  if (board != nullptr) ask.board = BoardLoop::in_play, ask.board_ctx = board;
  return new Played(play(p, ask));
}

namespace {
struct Standing {
  Params p;
  World w;
  V3 from;
  Standing(const BodyModel& b, const double* start, const double* mu) : p(b), w(p, start), from(w.is.at) {
    memcpy(p.mu, mu, sizeof p.mu);
  }
};
}  // namespace

void* kcd_world(const void* b, const double* start, const double* mu) {
  return new Standing(*(const BodyModel*)b, start, mu);
}
void kcd_world_free(void* world) { delete (Standing*)world; }
void kcd_world_tick(void* world, const double* joints, kcd_world_says* out) {
  World& w = ((Standing*)world)->w;
  Row r;
  memcpy(r.a, joints, sizeof r.a);
  w.reach(&r);
  w.sent.push_back(r);
  auto heading = [&w] { return planner::degrees(std::atan2(w.is.R[1][0], w.is.R[0][0])); };
  const sim::Imu was = w.imu();
  const double from = heading();
  for (int i = 0; i < World::kTickSteps; i++) w.step();
  const sim::Imu reads = w.imu();
  double turned = std::remainder(heading() - from, 360.0);
  out->pitch = -reads.nose_up;
  out->roll = reads.roll;
  // the rates as means over the tick: the gyro is filtered, and a step's own is the contacts' chatter
  out->rate_pitch = (was.nose_up - reads.nose_up) * 1000 / KILO_TICK_MS;
  out->rate_roll = (reads.roll - was.roll) * 1000 / KILO_TICK_MS;
  out->rate_yaw = turned * 1000 / KILO_TICK_MS;
  out->heading += turned;
  out->x = w.is.at.x - ((Standing*)world)->from.x;
  out->y = w.is.at.y - ((Standing*)world)->from.y;
}

int kcd_measure_script(const void* b, kcd_measure_tick* out, int max) {
  measure::Script s(*(const BodyModel*)b);
  measure::Pose p;
  uint8_t support = 0xF;
  bool first;
  int n = 0;
  for (; s.next(&p, &first); n++) {
    if (out == nullptr || n >= max) continue;
    kcd_measure_tick& t = out[n];
    real x[4], z[4];
    for (int k = 0; k < 4; k++) {
      x[k] = t.x[k] = p.x[k];
      z[k] = t.z[k] = p.z[k];
    }
    planner::Attitude a = measure::rigid_rest(*(const BodyModel*)b, x, z, support, &support);
    t.step = s.step_index();
    t.has_head = p.has_head;
    std::copy(p.head, p.head + 3, t.head);
    t.support = support;
    t.pitch = a.pitch;
    t.roll = a.roll;
  }
  return n;
}
const char* kcd_measure_step(const void* b, int step, int phase) {
  const measure::Script s(*(const BodyModel*)b);
  if (step < 0 || step >= s.steps()) return "";
  return phase ? s.at(step).phase : measure::kExperimentTable[s.at(step).exp].name;
}

void kcd_free(void* played) { delete (Played*)played; }

void kcd_played(const void* played, kcd_played_says* o) {
  const Played& p = *(const Played*)played;
  o->fell_t = p.fell_t;
  o->over_t = p.over_t;
  o->over_what = p.over_what;
  o->n_events = (int32_t)p.events.size();
  memcpy(o->slid, p.slid, sizeof o->slid);
  memcpy(o->torque, p.torque, sizeof o->torque);
  memcpy(o->torque_t, p.torque_t, sizeof o->torque_t);
}

const void* kcd_column(const void* played, const char* name, int* n) {
  const Played& p = *(const Played*)played;
  const struct {
    const char* name;
    const std::vector<double>& v;
  } cols[] = {{"t", p.t},       {"nose_up", p.nose_up}, {"roll", p.roll}, {"load", p.load}, {"clear", p.clear},
              {"grip", p.grip}, {"up", p.up},           {"gyro", p.gyro}, {"servo", p.servo}};
  for (const auto& c : cols)
    if (strcmp(c.name, name) == 0) {
      *n = (int)c.v.size();
      return c.v.data();
    }
  if (strcmp(name, "frame") == 0) {
    *n = (int)p.frame.size();
    return p.frame.data();
  }
  if (strcmp(name, "contacts") == 0) {
    *n = (int)p.contacts.size();
    return p.contacts.data();
  }
  *n = 0;
  return nullptr;
}

double kcd_turn_rate(double nose_up, double roll, const double* rates) {
  return turn_rate({nose_up, roll, rates[0], rates[1], rates[2]});
}
const char* kcd_band(int i, void* body, double* foot_mu) { return band(i, (BodyModel*)body, foot_mu); }
int kcd_moments(const void* played, kcd_moment* out, int cap) {
  const auto& at = ((const Played*)played)->at;
  for (int i = 0; i < cap && i < (int)at.size(); i++) {
    const state::Moment& m = at[(size_t)i];
    out[i] = {m.at[state::kPitch] / 16.0, m.at[state::kRoll] / 16.0, {}, m.support};
    for (int k = 0; k < kJoints; k++) out[i].joints[k] = m.joint[k] / 16.0;
  }
  return (int)at.size();
}

void kcd_event_at(const void* played, int i, kcd_event* o) {
  const Event& e = ((const Played*)played)->events[(size_t)i];
  *o = {e.t, e.gone, e.added, e.kind, e.gate, e.how, e.waited_ticks};
}

void kcd_rigid(const void* b, int servos, const double* poses, int n, kcd_rigid_says* o) {
  std::vector<engine::Joints> p((size_t)n);
  memcpy(p.data(), poses, sizeof(engine::Joints) * p.size());
  RigidCheck c = rigid_check(*(const BodyModel*)b, (engine::Servos)servos, p);
  *o = {c.along.margin,   c.along.share_margin, c.along.drop, c.along.roll_max, c.along.pitch_lo,
        c.along.pitch_hi, c.along.load_hi,      c.head_mm,    c.along.contacts, c.along.samples};
}

void kcd_orientation(double pitch, double roll, double* R) {
  engine::Rest r;
  engine::orientation_of(pitch, roll, &r);
  memcpy(R, r.R, sizeof r.R);
}

void kcd_stance_joints(const void* b, double* joints) {
  const auto& m = *(const planner::BodyModel*)b;
  memcpy(joints, engine::stance_joints(m, m.stance_height(m.stance_h_256)).a, sizeof(double) * kJoints);
}

uint64_t kcd_shape(const void* b, int lying, const double* joints, double* points, double* com, double* inertia) {
  Shape s;
  shape(Params(*(const BodyModel*)b, lying != 0), joints, &s);
  for (int i = 0; i < kSimPoints; i++) {
    const double row[4] = {s.p[i].x, s.p[i].y, s.p[i].z, s.r[i]};
    memcpy(points + 4 * i, row, sizeof row);
  }
  memcpy(com, &s.c, sizeof s.c);
  memcpy(inertia, s.I, sizeof s.I);
  return s.on;
}
}  // extern "C"
