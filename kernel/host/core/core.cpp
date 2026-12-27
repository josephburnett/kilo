#include "core.h"
#include <stdio.h>
#include <string.h>
#include <memory>
#include "core/replay.h"
#include "engine/heading.h"
#include "engine/paw.h"
#include "engine/pee.h"
#include "engine/pop.h"
#include "engine/posture.h"
#include "engine/predict.h"
#include "engine/rear.h"
#include "engine/rest.h"
#include "engine/skill.h"
#include "engine/solve.h"
#include "engine/stretch.h"
#include "engine/work.h"
#include "fields.h"

using namespace kilo;
using namespace kilo::engine;

static_assert(kKcFrames == tricks::kMaxFrames && kKcAngles == kKcFrames * kJoints, "core.h's trick is the player's");
static_assert(std::is_same_v<real, float>, "the library is the Pi's arithmetic");

// ---- the structs, described -----------------------------------------------------------------------
namespace {

KC_DESCRIBE(kc_walk_ask, KC_WALK_ASK)
KC_DESCRIBE(kc_tick, KC_TICK)
KC_DESCRIBE(kc_walk_stats, KC_WALK_STATS)
KC_DESCRIBE(kc_trick, KC_TRICK)
KC_DESCRIBE(kc_lean, KC_LEAN)
KC_DESCRIBE(kc_stretch_says, KC_STRETCH)
KC_DESCRIBE(kc_posture_says, KC_POSTURE)
KC_DESCRIBE(kc_pop_says, KC_POP)
KC_DESCRIBE(kc_rear_says, KC_REAR)
KC_DESCRIBE(kc_prediction, KC_PREDICTION)
KC_DESCRIBE(kc_tripod_says, KC_TRIPOD)
KC_DESCRIBE(kc_rest_says, KC_REST)
KC_DESCRIBE(kc_along, KC_ALONG)
KC_DESCRIBE(kc_stages_says, KC_STAGES)

#include "body_fields.h"
#define S(member) KC_MEMBER(Gait, #member, member)
const kc_field kGait[] = {S(swing_ticks), S(cycle_ticks), S(stride_mm), S(step_h_mm), S(body_h_256), S(margin_mm),
                          S(default_mm_s), S(stride_slew_mm), S(cycle_max_ticks), S(roll_max_deg), S(roll_cost)};
#undef S
#define S(member) KC_MEMBER(SolverConfig, #member, member)
const kc_field kSolver[] = {S(dx_max_mm), S(dx_step_mm), S(roll_step_deg), S(smooth), S(smooth2), S(lean_tol_mm),
                            S(gate_deg), S(hold_max), S(catch_deg), S(lean)};
#undef S

const kc_struct kStructs[] = {
    kc::described<BodyModel>("body", kBody), kc::described<Gait>("gait", kGait), kc::described<SolverConfig>("solver", kSolver),
    KC_DESCRIBED(kc_walk_ask), KC_DESCRIBED(kc_tick), KC_DESCRIBED(kc_walk_stats), KC_DESCRIBED(kc_trick), KC_DESCRIBED(kc_lean), KC_DESCRIBED(kc_stretch_says), KC_DESCRIBED(kc_posture_says),
    KC_DESCRIBED(kc_pop_says), KC_DESCRIBED(kc_rear_says), KC_DESCRIBED(kc_prediction), KC_DESCRIBED(kc_tripod_says), KC_DESCRIBED(kc_rest_says), KC_DESCRIBED(kc_along), KC_DESCRIBED(kc_stages_says),
};
constexpr int kNStructs = sizeof kStructs / sizeof kStructs[0];

// ---- a trick, in and out --------------------------------------------------------------------------
template <int N>
void say(char (&to)[N], const char* text) {
  snprintf(to, N, "%s", text != nullptr ? text : "");
}

void put(const tricks::Trick& t, kc_trick* o) {
  *o = {};
  o->n = t.n_frames;
  for (int i = 0; i < t.n_frames; i++) {
    o->dur[i] = t.frames[i].dur;
    o->hold[i] = t.frames[i].hold;
    o->flags[i] = t.frames[i].flags;
    memcpy(&o->ang[i * kJoints], t.frames[i].ang, kJoints);
  }
  o->loop_start = t.loop_start;
  o->loop_end = t.loop_end;
  o->repeats = t.repeats;
  o->end_posture = t.end_posture;
  o->exp_roll = t.exp_roll;
  o->exp_pitch = t.exp_pitch;
  o->stop_ticks = t.stop_ticks;
  o->fall_ok = (t.flags & tricks::kTrickFallOk) != 0;
  o->watch_from = t.watch_from;
  o->watch_until = t.watch_until;
  o->n_gates = t.n_gates;
  for (int i = 0; i < t.n_gates; i++) {
    o->gate_frame[i] = t.gates[i].frame;
    o->gate_kind[i] = t.gates[i].kind;
    o->gate_past_a16[i] = t.gates[i].past_a16;
    o->gate_lead_ms[i] = t.gates[i].lead_ms;
    o->gate_max_ticks[i] = t.gates[i].max_ticks;
  }
}

Joints joints_of(const float* a) {
  Joints j;
  for (int k = 0; k < kJoints; k++) j.a[k] = a[k];
  return j;
}

template <class T>
int lean(const T& w, bool made, kc_trick* t, kc_lean* says) {
  *says = {};
  say(says->why, w.why());
  if (!made) return 0;
  says->lean_dx = w.lean_dx();
  says->lean_roll = w.lean_roll();
  says->margin = w.margin();
  put(w.trick(), t);
  return 1;
}

void put_along(const Along& a, kc_along* o) {
  *o = {a.margin, a.share_margin, a.drop, a.contacts, a.roll_max, a.pitch_lo, a.pitch_hi, a.load_hi, a.load_joint,
        a.samples, a.over};
}

}  // namespace

struct kc_walk {
  kc_walk(const kc_body& b, const SolverConfig& cfg) : body(b), solver(body, cfg) {}
  BodyModel body;
  Solver solver;
  HeadingHold hold;
  Gait own = {};
  bool holding = false;
};

struct kc_replay {
  explicit kc_replay(const kilo::ModelNumbers& n) : run(n) {}
  kilo::Replay run;
};

namespace {
int says_of(const kc_replay* r, bool ran, kc_stages_says* o) {
  if (!ran) return 0;
  const kilo::state::Sensed& s = r->run.sensed();
  const kilo_now_battery_t& b = r->run.battery().now();
  *o = {};
  o->at_us = r->run.reading().at_us;
  o->state = (uint8_t)s.is();
  o->resting = (uint8_t)s.estimator.resting();
  o->confidence = s.estimator.estimate().confidence;
  o->down = s.down();
  o->reflex = s.reflex;
  o->ahead = (uint8_t)s.range.ahead();
  o->stand = (uint8_t)s.range.stand();
  o->still_us = s.still.for_us(kilo::perception::Still::Rest, o->at_us);
  o->range_mm = s.range.has() ? s.range.mm() : 0;
  o->floor_mm = s.floor_mm;
  o->level = b.level;
  o->tired = b.tired;
  o->board_low = b.board_low;
  o->board_critical = b.board_critical;
  o->rested_mv = b.rested_mv;
  o->need_mv = b.need_mv;
  return 1;
}
}  // namespace

extern "C" {

// ---- a recording through the stages
kc_replay* kc_replay_new(const char* const* names, const double* values, int n, char why[160]) {
  kilo::ModelNumbers numbers;
  for (int i = 0; i < n; i++) {
    bool found = false;
    numbers.each([&](const char* name, auto& v) {
      if (strcmp(name, names[i]) != 0) return;
      if constexpr (std::is_arithmetic_v<std::remove_reference_t<decltype(v)>>) {
        v = (std::remove_reference_t<decltype(v)>)values[i];
        found = true;
      }
    });
    if (!found) {
      snprintf(why, 160, "the model has no number %s", names[i]);
      return nullptr;
    }
  }
  return new kc_replay(numbers);
}
void kc_replay_free(kc_replay* r) { delete r; }
int kc_replay_feed(kc_replay* r, int kind, uint64_t t_us, const uint8_t* data, int n, kc_stages_says* says) {
  return says_of(r, r->run.feed((uint8_t)kind, t_us, data, (uint32_t)n), says);
}
int kc_replay_finish(kc_replay* r, kc_stages_says* says) { return says_of(r, r->run.finish(), says); }
int kc_replay_moved(const kc_replay* r, uint8_t* motion, uint8_t* blocks) {
  const kilo::vision::SelfMotionResult* m = r->run.moved();
  if (m == nullptr) return 0;
  kilo_rec_blocks_t b;
  record_of(*m, &b);
  memcpy(motion, &m->motion, sizeof m->motion);
  memcpy(blocks, &b, sizeof b);
  return 1;
}

int kc_struct_count() { return kNStructs + kcd_struct_count(); }
const kc_struct* kc_struct_at(int i) { return i < kNStructs ? &kStructs[i] : kcd_struct_at(i - kNStructs); }
int kc_model_frozen() {
#ifdef KILO_MODEL_FROZEN
  return 1;
#else
  return 0;
#endif
}
int kc_find_gait(const char* name) {
  const Gait* g = find_gait(name);
  return g == nullptr ? -1 : (int)(g - kGaitTable);
}
int kc_find_direction(const char* name) {
  Direction d;
  return find_direction(name, &d) ? (int)d : -1;
}
const char* kc_point_name(int p) { return p >= 0 && p < kPoints ? point_name(p) : nullptr; }

void kc_body_init(kc_body* b) { *b = BodyModel(); }
void kc_gait(int i, void* gait) { *(Gait*)gait = kGaitTable[i]; }
void kc_solver(void* cfg) { *(SolverConfig*)cfg = SolverConfig(); }
// ---- the walks
kc_walk* kc_walk_new(const kc_body* b, const kc_walk_ask* ask, const void* gait_numbers, const void* solver) {
  if (ask->gait < 0 || ask->gait >= kGaits || ask->dir < 0 || ask->dir > (int)Direction::March) return nullptr;
  kc_walk* w = new kc_walk(*b, solver != nullptr ? *(const SolverConfig*)solver : SolverConfig());
  w->own = gait_numbers != nullptr ? *(const Gait*)gait_numbers : kGaitTable[ask->gait];
  w->solver.start(gait_numbers != nullptr ? w->own : kGaitTable[ask->gait], (Direction)ask->dir, ask->speed, 0, -1,
                  ask->steer);
  w->holding = ask->hold != 0;
  w->hold.start(ask->learned_dps);
  return w;
}
void kc_walk_free(kc_walk* w) { delete w; }
void kc_walk_speed(kc_walk* w, float v) { w->solver.set_speed(v); }
void kc_walk_steer(kc_walk* w, float v) { w->solver.set_steer(v); }
void kc_walk_dir(kc_walk* w, int d) { w->solver.set_direction((Direction)d); }
void kc_walk_gait(kc_walk* w, int g) { w->solver.set_gait(kGaitTable[g]); }
void kc_walk_stop(kc_walk* w) { w->solver.stop(); }
void kc_walk_halt(kc_walk* w) { w->solver.halt(); }
int kc_walk_next(kc_walk* w, const float* yaw, int n, kc_tick* o) {
  if (w->solver.done()) return 0;
  if (w->holding) {
    for (int i = 0; i < n; i++) w->hold.add(yaw[i], engine::kTickS);
    w->hold.apply(w->solver);
  }
  const TickPlan& p = w->solver.next();
  o->tick = p.tick;
  o->support = p.support;
  o->lifting = p.lifting;
  memcpy(o->xq, p.xq, sizeof o->xq);
  memcpy(o->zq, p.zq, sizeof o->zq);
  o->pitch = p.pitch;
  o->roll = p.roll;
  o->plan_pitch = p.plan_pitch;
  o->plan_roll = p.plan_roll;
  o->margin = p.margin;
  o->lean_dx = p.lean_dx;
  o->lean_roll = p.lean_roll;
  o->trim = w->hold.trim();
  o->heading = w->hold.heading();
  o->learned = w->hold.learned();
  o->plan_dps = w->hold.plan_dps();
  return 1;
}
void kc_walk_stats_of(const kc_walk* w, kc_walk_stats* o) {
  const SolverStats& s = w->solver.stats();
  *o = {s.holds, s.catches, s.waits, s.min_margin, w->solver.done() ? (int32_t)w->solver.tick() : -1};
}

// ---- the engine's moves
int kc_paw_wash(const kc_body* b, float tempo, int strokes, int from, kc_trick* t, kc_lean* says) {
  auto w = std::make_unique<PawWash>();
  PawGoal g;
  g.tempo = tempo;
  g.strokes = strokes;
  g.from = (uint8_t)from;
  return lean(*w, w->build(*b, g), t, says);
}
int kc_pee(const kc_body* b, float tempo, int twitches, int from, kc_trick* t, kc_lean* says) {
  auto w = std::make_unique<Pee>();
  PeeGoal g;
  g.tempo = tempo;
  g.twitches = twitches;
  g.from = (uint8_t)from;
  return lean(*w, w->build(*b, g), t, says);
}
int kc_stretch(const kc_body* b, float tempo, float depth, int from, kc_trick* t, kc_stretch_says* says) {
  auto s = std::make_unique<Stretch>();
  StretchGoal g;
  g.tempo = tempo;
  g.depth = depth;
  g.from = (uint8_t)from;
  bool made = s->build(*b, g);
  *says = {};
  say(says->why, s->why());
  if (!made) return 0;
  says->margin = s->margin();
  says->pitch = s->pitch();
  says->shake_from = s->shake_from();
  put(s->trick(), t);
  return 1;
}
int kc_posture(const kc_body* b, const float* from, int to, float tempo, kc_trick* t, kc_posture_says* says) {
  auto mv = std::make_unique<PostureMove>();
  PostureGoal g;
  g.posture = (uint8_t)to;
  g.tempo = tempo;
  bool made = mv->build(*b, joints_of(from), g);
  *says = {};
  say(says->why, mv->why());
  says->margin = mv->margin();
  if (!made) return 0;
  says->direct = mv->direct_margin();
  says->via = mv->via();
  says->stages = mv->stages();
  says->refused = mv->way().refused;
  say(says->plan, mv->plan_text());
  put(mv->trick(), t);
  return 1;
}
int kc_pop(const kc_body* b, int left, float windup, float lie_pitch, float lie_roll, kc_trick* t, kc_pop_says* o) {
  auto p = std::make_unique<Pop>();
  PopGoal g;
  g.left = left != 0;
  g.windup = windup;
  bool made = p->build(*b, g, lie_pitch, lie_roll);
  *o = {};
  say(o->why, p->why());
  if (!made) return 0;
  o->mirror = p->mirror();
  o->throw_ticks = p->throw_ticks();
  o->head_clear = p->head_clear_mm();
  o->lead_ms = p->lead_ms();
  o->lie_pitch = p->lie_pitch();
  o->lie_roll = p->lie_roll();
  const tricks::TrickLoad& l = p->load();
  o->load_kgcm = l.kgcm;
  o->load_joint = l.joint;
  o->load_frame = l.frame;
  o->over_s = l.over_s;
  for (int i = 0; i < kPopFrames; i++) {
    o->pitch[i] = p->pitch(i);
    o->roll[i] = p->roll(i);
    o->support[i] = p->support(i);
  }
  put(p->trick(), t);
  return 1;
}
int kc_rear(const kc_body* b, float tempo, float pitch_max, int paw, kc_trick* t, kc_rear_says* o) {
  auto r = std::make_unique<Rear>();
  RearGoal g;
  g.tempo = tempo;
  if (pitch_max >= 0) g.pitch_max = pitch_max;
  g.paw = paw != 0;
  uint32_t steps0 = work().rest_steps;
  bool made = r->build(*b, g);
  *o = {};
  o->rest_steps = work().rest_steps - steps0;
  say(o->why, r->why());
  if (!made) return 0;
  const RearStand& s = r->stand();
  o->top_frame = r->top_frame();
  o->down_frame = r->down_frame();
  o->pitch = s.pitch;
  o->top_margin = s.margin;
  o->sh = s.sh_kgcm;
  o->kn = s.kn_kgcm;
  o->tail_kgcm = s.tail_kgcm;
  o->tail_g = s.tail_g;
  o->paw = s.paw_mm;
  o->reach = s.reach_mm;
  o->nose = s.nose_mm;
  o->hip = s.hip_mm;
  o->stand_sh = s.sh;
  o->stand_kn = s.kn;
  o->gather_sh = s.gather_sh;
  o->gather_kn = s.gather_kn;
  o->gather_pitch = s.gather_pitch;
  o->gather_margin = s.gather_margin;
  o->gather_kgcm = s.gather_kgcm;
  o->settle_pitch = s.settle_pitch;
  o->room = s.room_deg;
  o->room_kn = s.room_kn_deg;
  o->back = s.back_deg;
  o->cap = rear_pitch_cap(*b);
  o->load_peak = r->load_peak();
  o->load_joint = r->load_joint();
  say(o->load_at, r->load_where());
  o->over_up = r->over_up_s();
  o->over_down = r->over_down_s();
  o->hold = b->hold_kgcm;
  o->hold_over = b->hold_over_s;
  o->edge = r->edge();
  say(o->edge_at, r->edge_where());
  o->drop = r->drop();
  say(o->drop_at, r->drop_where());
  o->stop_margin = r->stop_margin();
  o->stop_drop = r->stop_drop();
  say(o->stop_at, r->stop_where());
  o->pawed = r->pawed();
  o->crouch_pitch = r->crouch_pitch();
  o->crouch_shank = r->crouch_shank_mm();
  o->crouch_sh = r->crouch_sh_kgcm();
  o->crouch_kn = r->crouch_kn_kgcm();
  for (int i = 0; i < r->trick().n_frames; i++) {
    snprintf(&o->names[i * 16], 16, "%s", r->frame_name(i));
    o->predicted[i] = r->predicted(i);
    o->land[i] = r->landing(i);
    o->frame_load[i] = r->frame_load(i);
  }
  put(r->trick(), t);
  return 1;
}
int kc_skill(const kc_body* b, const char* name, int at, kc_trick* t, char why[160]) {
  auto s = std::make_unique<Skills>();
  bool made = s->build(*b, name, Use::Laptop, at < 0 ? kOwnPosture : (uint8_t)at);
  snprintf(why, 160, "%s", !made && s->why() != nullptr ? s->why() : "");
  if (made) put(s->trick(), t);
  return made;
}

// ---- the predictor and the rest finder
int kc_predict(const kc_body* b, const kc_trick* t, const float* from, int mirror, kc_prediction* o) {
  *o = {};
  if (t->n < 1 || t->n > kKcFrames) return 0;
  static thread_local tricks::Keyframe kf[tricks::kMaxFrames];
  for (int i = 0; i < t->n; i++) {
    kf[i].dur = t->dur[i] < 1 ? 1 : t->dur[i];
    kf[i].hold = t->hold[i];
    kf[i].flags = t->flags[i];
    memcpy(kf[i].ang, &t->ang[i * kJoints], kJoints);
  }
  tricks::Trick trick = {};
  trick.name = "given";
  trick.legacy = "";
  trick.n_frames = (uint8_t)t->n;
  trick.loop_start = (uint8_t)t->loop_start;
  trick.loop_end = (uint8_t)t->loop_end;
  trick.repeats = (uint8_t)t->repeats;
  trick.end_posture = (uint8_t)t->end_posture;
  trick.frames = kf;
  Joints start;
  if (from != nullptr) start = joints_of(from);
  auto p = std::make_unique<Predictor>();
  uint32_t before = work().rest_steps;
  if (!p->build(*b, trick, mirror != 0, from != nullptr ? &start : nullptr)) return 0;
  const Prediction& r = p->result();
  o->n = r.n;
  o->tips = r.tips;
  o->tip_frame = r.tip_frame;
  o->tip_model = r.tip_model;
  o->rocks = r.rocks;
  o->rock_frame = r.rock_frame;
  o->drop = r.drop;
  o->margin = r.margin;
  o->margin_frame = r.margin_frame;
  o->edge = r.edge;
  o->edge_frame = r.edge_frame;
  o->spread = r.spread;
  o->spread_frame = r.spread_frame;
  o->load_kgcm = r.load_kgcm;
  o->load_joint = r.load_joint;
  o->load_frame = r.load_frame;
  o->over_s = r.over_s;
  o->steps = work().rest_steps - before;
  for (int f = 0; f < r.n; f++) {
    o->pitch[f] = r.pitch[f] / 16.0f;
    o->roll[f] = r.roll[f] / 16.0f;
    o->wide[f] = r.wide[f] / 16.0f;
    o->four_feet[f] = r.four_feet[f];
    o->tripod[f] = r.tripod[f];
    o->support[f] = r.support[f];
    for (int w = 0; w < 4; w++) o->room[f * 4 + w] = r.room[f][w] / 16.0f;
    o->knot_u[f] = r.knot_u[f] / 255.0f;
    o->knot_pitch[f] = r.knot_pitch[f] / 16.0f;
    o->knot_roll[f] = r.knot_roll[f] / 16.0f;
  }
  say(o->why, r.why);
  say(o->rock_why, r.rock_why);
  return 1;
}
void kc_tripod(const kc_body* b, const float* joints, kc_tripod_says* o) {
  Joints j = joints_of(joints);
  Tripod t = tripod(*b, j);
  *o = {t.pitch, t.hip_h, t.foot_x, t.com_x, t.tail_x, t.feet_g, t.tail_g, t.sh_kgcm, t.kn_kgcm, t.fwd_mm, t.back_mm,
        t.paw_mm, t.nose_mm, t.given_pitch, tripod_room_deg(*b, j)};
}
void kc_rest(const kc_body* b, int servos, const float* joints, const float* from_R, kc_rest_says* o) {
  Joints j = joints_of(joints);
  Servos s = (Servos)servos;
  Rest from = {};
  if (from_R != nullptr) memcpy(from.R, from_R, sizeof from.R);
  Rest r = rest(*b, s, j, from_R != nullptr ? &from : nullptr);
  *o = {};
  memcpy(o->R, r.R, sizeof o->R);
  o->pitch = r.pitch;
  o->roll = r.roll;
  o->margin = r.margin;
  o->contacts = r.contacts;
  o->topples = r.topples;
  o->drop = r.drop;
  o->com_h = r.com_h;
  o->support_margin = support_margin(*b, s, j, r);
  o->tel_pitch = telemetry_pitch(*b, r);
  o->tel_roll = telemetry_roll(*b, r);
  LegLoad h = leg_load(*b, s, j, r, false), f = leg_load(*b, s, j, r, true);
  o->hind[0] = h.feet_g;
  o->hind[1] = h.sh_kgcm;
  o->hind[2] = h.kn_kgcm;
  o->front[0] = f.feet_g;
  o->front[1] = f.sh_kgcm;
  o->front[2] = f.kn_kgcm;
  o->clear = f.clear_mm;
}
void kc_follow(const kc_body* b, int servos, const float* a, const float* to, float* R, float deg, kc_along* o) {
  Rest cur = {};
  memcpy(cur.R, R, sizeof cur.R);
  Along al;
  follow(*b, (Servos)servos, joints_of(a), joints_of(to), &cur, &al, deg);
  memcpy(R, cur.R, sizeof cur.R);
  put_along(al, o);
}
void kc_points(const kc_body* b, int servos, const float* joints, float* xyz, float* radius, float* com_out) {
  V3 p[kPoints];
  Joints j = joints_of(joints);
  body_points(*b, (Servos)servos, j, p, radius);
  for (int i = 0; i < kPoints; i++) {
    xyz[3 * i] = p[i].x;
    xyz[3 * i + 1] = p[i].y;
    xyz[3 * i + 2] = p[i].z;
  }
  V3 c = com(*b, (Servos)servos, j);
  com_out[0] = c.x;
  com_out[1] = c.y;
  com_out[2] = c.z;
}
float kc_head_clear(const kc_body* b, const float* joints) { return head_clear_mm(*b, joints_of(joints)); }

}  // extern "C"
