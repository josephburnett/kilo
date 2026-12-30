#include "core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <memory>
#include <vector>
#include "core/numbers.h"
#include "core/replay.h"
#include "engine/check.h"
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
#include "learn/numbers.h"
#include "limits/limits.h"
#include "vision/follow.h"
#include "vision/points.h"
#include "vision/stages.h"

using namespace kilo;
using namespace kilo::engine;

static_assert(kKcFrames == tricks::kMaxFrames && kKcAngles == kKcFrames * kJoints, "core.h's trick is the player's");
static_assert(sizeof(ServoLoad) == kKcPast * sizeof(float), "core.h's load is the engine's");
static_assert(std::is_same_v<real, float>, "the library is the Pi's arithmetic");

namespace {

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
        a.samples};
}

}  // namespace

struct kc_walk {
  explicit kc_walk(const kc_body& b) : body(b), solver(body), hold(body) {}
  BodyModel body;
  Solver solver;
  HeadingHold hold;
  engine::Sway sway;
  bool holding = false;
};

namespace {
int says_of(const kc_replay* r, bool ran, kc_stages_says* o) {
  if (!ran) return 0;
  const kilo::state::Sensed& s = r->run.sensed();
  const kilo::power::PackNow& b = r->run.battery().now();
  *o = {};
  const kilo::intent::Estimate& e = s.estimator.estimate();
  o->at_us = r->run.reading().at_us;
  o->count = r->run.reading().count;
  o->mode = r->run.reading().t.mode;
  o->asked = r->run.prior().asked;
  o->state = (uint8_t)s.is();
  o->resting = (uint8_t)s.estimator.resting();
  o->confidence = e.confidence;
  o->changed = s.estimator.changes() != 0 && e.since_us == o->at_us;
  o->settled = s.estimator.settled();
  o->err_pitch = e.err_pitch;
  o->err_roll = e.err_roll;
  o->down = s.down();
  o->reflex = s.reflex;
  o->ahead = (uint8_t)s.range.ahead();
  o->stand = (uint8_t)s.range.stand();
  o->still_level = s.still.still(kilo::perception::Still::Level);
  o->still_held = s.still.still(kilo::perception::Still::Held);
  o->still_us = s.still.for_us(kilo::perception::Still::Rest, o->at_us);
  o->range_mm = s.range.has() ? s.range.mm() : 0;
  o->floor_mm = s.floor_mm;
  const kilo_rec_approach_t a = kilo::state::approach_record(r->run.reading(), s);
  static_assert(sizeof a == sizeof o->approach, "core.h's rec_approach");
  memcpy(o->approach, &a, sizeof a);
  const kilo_rec_still_t still = kilo::state::still_record(r->run.reading(), s);
  static_assert(sizeof still == sizeof o->still, "core.h's rec_still");
  memcpy(o->still, &still, sizeof still);
  const kilo_rec_range_t range = kilo::state::range_record(r->run.reading(), s);
  static_assert(sizeof range == sizeof o->range, "core.h's rec_range");
  memcpy(o->range, &range, sizeof range);
  o->has_pack = r->run.pack_expected().any;
  const kilo_rec_pack_expected_t pack = kilo::power::expected_record(r->run.pack_expected());
  static_assert(sizeof pack == sizeof o->pack_expected, "core.h's rec_pack_expected");
  memcpy(o->pack_expected, &pack, sizeof pack);
  const kilo_rec_pack_residual_t off = kilo::power::residual_record(r->run.pack_expected(), r->run.pack_residual());
  static_assert(sizeof off == sizeof o->pack_residual, "core.h's rec_pack_residual");
  memcpy(o->pack_residual, &off, sizeof off);
  const kilo_rec_posture_error_t error = kilo::state::posture_error_record(r->run.reading(), s);
  static_assert(sizeof error == sizeof o->error, "core.h's rec_posture_error");
  memcpy(o->error, &error, sizeof error);
  const kilo_rec_board_down_t down = kilo::state::board_down_record(r->run.reading(), s);
  static_assert(sizeof down == sizeof o->board_down, "core.h's rec_board_down");
  memcpy(o->board_down, &down, sizeof down);
  o->level = b.level;
  o->tired = b.tired;
  o->board_low = b.board_low;
  o->board_critical = b.board_critical;
  o->rested_mv = b.rested_mv;
  o->need_mv = r->run.battery().marks().need_mv;
  return 1;
}
}  // namespace

extern "C" {

// ---- the corners of one whole frame
int kc_frame_points(const char* const* names, const double* values, int n, char why[160], const uint16_t* px, int width, int height,
                    uint32_t seq, double gain, uint16_t* x, uint16_t* y, uint16_t* score, int* say, int* level, double* least, uint8_t* working_out) {
  kilo::ModelNumbers numbers;
  why[0] = 0;
  if (!kilo::set_numbers(&numbers, names, values, n, *(char(*)[160])why)) return -1;
  const kilo::state::Body body(kilo::power::spec_moves(), numbers);
  kilo::camera::Frame f = {};
  f.pixels = px, f.stride = (uint32_t)width, f.width = (uint16_t)width, f.height = (uint16_t)height, f.seq = seq;
  // (no tracks yet, nothing heard of the body: the picture as it is, at the gain the sensor had)
  static kilo::vision::Working working;
  static kilo::vision::PointsWork work;
  static const kilo::vision::Followed none = kilo::vision::Followed();
  kilo::vision::Points points;
  kilo::vision::half(body, f, &working);
  kilo::vision::Light light;
  static const kilo::vision::Working no_picture = {};
  kilo::camera::Exposure registers;
  if (gain > 0) registers.lines_q4 = 16, registers.gain_q4 = (uint16_t)(gain * 16 + 0.5), registers.line_ns = kilo::vision::line_ns(body);
  kilo::vision::light(body, working, no_picture, kilo::cross::Samples(), kilo::state::Sent(), registers, &light);
  kilo::vision::points(body, working, none, kilo::cross::Samples(), kilo::state::Sent(), light, work, &points);
  *say = (int)points.say, *level = points.level;
  if (least != nullptr) *least = kilo::vision::corner_least(body, light);
  if (points.say == kilo::vision::TracksSay::NO_PICTURE) return -1;
  if (working_out != nullptr) memcpy(working_out, working.px, sizeof working.px);
  for (int i = 0; i < points.n; i++) x[i] = points.of[i].x, y[i] = points.of[i].y, score[i] = points.of[i].score;
  return points.n;
}

// ---- a recording through the stages
kc_replay* kc_replay_new(const char* const* names, const double* values, int n, char why[160]) {
  kilo::ModelNumbers numbers;
  if (!kilo::set_numbers(&numbers, names, values, n, *(char(*)[160])why)) return nullptr;
  return new kc_replay(numbers);
}
int kc_numbers_ok(const char* const* names, const double* values, int n, char why[160]) {
  kilo::ModelNumbers numbers;
  return kilo::set_numbers(&numbers, names, values, n, *(char(*)[160])why);
}
void kc_replay_free(kc_replay* r) { delete r; }
int kc_replay_feed(kc_replay* r, int kind, uint64_t t_us, const uint8_t* data, int n, kc_stages_says* says) {
  const bool ran = r->run.feed((uint8_t)kind, t_us, data, (uint32_t)n);
  if (r->mapped != nullptr) r->mapped->feed((uint8_t)kind, t_us, data, (uint32_t)n);
  return says_of(r, ran, says);
}
int kc_replay_finish(kc_replay* r, kc_stages_says* says) {
  if (r->mapped != nullptr) r->mapped->finish();
  return says_of(r, r->run.finish(), says);
}
int kc_replay_maps(kc_replay* r, const uint8_t* file, int n) {
  r->mapped = std::make_unique<kilo::Mapped>(r->run.body());
  r->run.tells(r->mapped->worker());
  return n > 0 ? r->mapped->begin_with(file, (uint32_t)n) : 1;
}
int kc_replay_mapped(const kc_replay* r, int k, uint8_t* out, int cap, int* bytes) {
  if (r->mapped == nullptr || k < 0 || k >= (int)r->mapped->made().size()) return 0;
  const kilo::stream::Note& n = r->mapped->made()[(size_t)k];
  *bytes = n.len;
  if (n.len <= cap) memcpy(out, n.data, n.len);
  return n.kind;
}
int kc_map_file(const uint8_t* file, int n, kc_map_file_says* out) {
  const kilo::map::Stored s = kilo::map::stored(file, n > 0 ? (uint32_t)n : 0);
  *out = {s.event, s.version, s.keys, s.landmarks, s.bytes, s.crc};
  return s.event == KILO_MAP_FILE_EVENT_LOADED;
}
int kc_replay_moved(const kc_replay* r, uint8_t* motion, uint8_t* blocks) {
  const kilo::vision::SelfMotionResult* m = r->run.moved();
  if (m == nullptr) return 0;
  kilo_rec_blocks_t b;
  record_of(*m, &b);
  memcpy(motion, &m->motion, sizeof m->motion);
  memcpy(blocks, &b, sizeof b);
  return 1;
}

int kc_replay_tracked(const kc_replay* r, uint8_t* points, uint8_t* tracks, uint8_t* residual, uint8_t* light, uint8_t* expose) {
  const kilo::vision::Followed* f = r->run.tracked();
  if (f == nullptr) return 0;
  const kilo::vision::Points& p = r->run.pointed();
  kilo_rec_sight_light_t lit;
  kilo_rec_expose_t ask;
  record_of(r->run.lit(), &lit);
  record_of(r->run.lit(), &ask);
  memcpy(light, &lit, sizeof lit);
  memcpy(expose, &ask, sizeof ask);
  const kilo_rec_points_t said = {p.seq, (uint8_t)p.say, p.n, p.level, p.blur};
  kilo_rec_tracks_t t;
  record_of(*f, &t);
  memcpy(points, &said, sizeof said);
  memcpy(tracks, &t, sizeof t);
  memcpy(residual, &r->run.tracks_off().residual, sizeof(kilo_rec_tracks_residual_t));
  return 1;
}

int kc_replay_owner(const kc_replay* r, kc_owner* o) {
  const kilo::state::Owner& w = r->run.owner();
  const kilo_now_activity_t a = w.now();
  *o = {};
  o->holder = a.holder, o->asker = a.asker, o->flags = a.flags;
  o->started = w.started(), o->turns = r->run.turns(), o->ruled = r->run.ruled();
  o->reason = w.ruling().reason;
  snprintf(o->name, sizeof o->name, "%s", w.name());
  snprintf(o->why, sizeof o->why, "%s", w.ruling().why != nullptr ? w.ruling().why : "");
  return r->run.told();
}

int kc_replay_watched(const kc_replay* r, uint8_t* expected, uint8_t* residual, uint8_t* judged) {
  const kilo::Replay::Watched* w = r->run.watched();
  if (w == nullptr) return 0;
  memcpy(expected, &w->e, sizeof w->e);
  memcpy(residual, &w->r, sizeof w->r);
  memcpy(judged, &w->j, sizeof w->j);
  return 1;
}
int kc_replay_walked(const kc_replay* r, uint8_t* lean, uint8_t* heading, uint8_t* plan, uint8_t* sway, uint8_t* offset) {
  const kilo::Replay::Walked& w = r->run.walked();
  if (w.lean) memcpy(lean, &w.l, sizeof w.l);
  if (w.heading) memcpy(heading, &w.h, sizeof w.h);
  if (w.tick) memcpy(plan, &w.p, sizeof w.p), memcpy(sway, &w.s, sizeof w.s);
  if (w.offset) memcpy(offset, &w.o, sizeof w.o);
  return (w.lean ? 1 : 0) | (w.heading ? 2 : 0) | (w.tick ? 4 : 0) | (w.offset ? 8 : 0);
}
float kc_servo_s(const kc_body* b) { return (float)kilo::watch::servo_us(*b) / 1e6f; }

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
// ---- the walks
kc_walk* kc_walk_new(const kc_body* b, const kc_walk_ask* ask) {
  if (ask->gait < 0 || ask->gait >= kGaits || ask->dir < 0 || ask->dir > (int)Direction::March) return nullptr;
  kc_walk* w = new kc_walk(*b);
  w->solver.start(kGaitTable[ask->gait], (Direction)ask->dir, ask->speed, 0, -1,
                  ask->steer);
  w->holding = ask->hold != 0;
  const Motion mo = motion_of((Direction)ask->dir);
  (mo == Motion::Turn ? w->body.turn_yaw_dps : w->body.yaw_dps)[gait_index(w->solver.gait())] = ask->learned_dps;
  w->hold = HeadingHold(w->body);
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
    w->solver.set_trim(w->hold.trim());
  }
  const TickPlan& p = w->solver.next(&w->sway);
  const engine::Sway before = w->sway;
  engine::sway(w->solver, before, &w->sway);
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
  says->least_bad = mv->way().least_bad;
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
  const Prediction& l = p->prediction();
  o->load_kgcm = l.load_kgcm;
  o->load_joint = l.load_joint;
  o->load_frame = l.load_frame;
  memcpy(o->past_s, l.load.past_s, sizeof o->past_s);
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
  o->edge = r->edge();
  say(o->edge_at, r->edge_where());
  o->drop = r->drop();
  say(o->drop_at, r->drop_where());
  o->misses = s.misses;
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
  bool made = s->build(*b, name, at < 0 ? kOwnPosture : (uint8_t)at);
  snprintf(why, 160, "%s", !made && s->why() != nullptr ? s->why() : "");
  if (made) put(s->trick(), t);
  return made;
}

// ---- the predictor and the rest finder
void kc_balance(const char* move, int from, int tips, int in_a_corner, kc_limit_says* o) {
  const tricks::MoveId is = tricks::move_of(move);
  const limits::Verdict v = limits::balance(limits::spec_evidence(learn::numbers()), is.move, is.design, (uint8_t)from, tips != 0, in_a_corner != 0);
  *o = {v.says, v.group, v.held, v.gave, v.thin(), 0, 0};
}
int kc_expected(int balance_says, int load_says, int goes_over) {
  limits::Verdict balance, load;
  balance.says = (uint8_t)balance_says, load.says = (uint8_t)load_says;
  return engine::expected(balance, load, goes_over != 0);
}
const char* kc_move_of(const char* played, int* design, int* known) {
  const tricks::MoveId is = tricks::move_of(played);
  *design = is.design, *known = is.known;
  return is.move;
}
void kc_limit(const kc_body* b, const float* past_s, const kc_load_row* rows, int n, kc_limit_says* o) {
  ServoLoad asks;
  memcpy(asks.past_s, past_s, sizeof asks.past_s);
  limits::Evidence e = limits::spec_evidence(learn::numbers());
  std::vector<limits::LoadRow> given;
  for (int i = 0; i < n; i++) {
    limits::LoadRow r = {"given", (uint8_t)rows[i].group, (uint8_t)rows[i].gave, (uint16_t)rows[i].plays, 0, 0, {}};
    for (int l = 0; l < kKcLevels; l++) r.past_cs[l] = (uint16_t)planner::round_i(rows[i].past_s[l] * 100);
    given.push_back(r);
  }
  if (n >= 0) e.loads = given.data(), e.n_loads = (uint32_t)n;
  const limits::Verdict v = limits::load(e, asks, b->probe_step_s);
  *o = {v.says, v.group, v.held, v.gave, v.thin(), v.kgcm, v.asks_s};
}

namespace {
// A trick given from outside, its frames in kf. False: it has none, or too many.
bool given_trick(const kc_trick* t, tricks::Keyframe kf[tricks::kMaxFrames], tricks::Trick* out) {
  if (t->n < 1 || t->n > kKcFrames) return false;
  for (int i = 0; i < t->n; i++) {
    kf[i].dur = t->dur[i] < 1 ? 1 : t->dur[i];
    kf[i].hold = t->hold[i];
    kf[i].flags = t->flags[i];
    memcpy(kf[i].ang, &t->ang[i * kJoints], kJoints);
  }
  tricks::Trick& trick = *out;
  trick = {};
  trick.name = "given";
  trick.legacy = "";
  trick.n_frames = (uint8_t)t->n;
  trick.loop_start = (uint8_t)t->loop_start;
  trick.loop_end = (uint8_t)t->loop_end;
  trick.repeats = (uint8_t)t->repeats;
  trick.end_posture = (uint8_t)t->end_posture;
  trick.frames = kf;
  return true;
}
}  // namespace

int kc_predict(const kc_body* b, const kc_trick* t, const float* from, int mirror, kc_prediction* o) {
  *o = {};
  tricks::Keyframe kf[tricks::kMaxFrames];
  tricks::Trick trick;
  if (!given_trick(t, kf, &trick)) return 0;
  state::Moment start;
  if (from != nullptr) set_joints(joints_of(from), &start);
  auto p = std::make_unique<Predictor>();
  uint32_t before = work().rest_steps;
  if (!p->build(*b, trick, mirror != 0, from != nullptr ? &start : nullptr)) return 0;
  const Prediction& r = p->result();
  o->n = r.n;
  o->tips = r.tips;
  o->tip_frame = r.tip.frame;
  o->tip_model = r.tip.model;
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
  memcpy(o->past_s, r.load.past_s, sizeof o->past_s);
  o->steps = work().rest_steps - before;
  for (int f = 0; f < r.n; f++) {
    const state::Moment& at = r.at[f];
    o->pitch[f] = at.at[state::kPitch] / 16.0f;
    o->roll[f] = at.at[state::kRoll] / 16.0f;
    o->wide[f] = r.wide[f] / 16.0f;
    o->four_feet[f] = r.four_feet[f];
    o->tripod[f] = r.tripod[f];
    o->support[f] = at.support;
    for (int w = 0; w < 4; w++) o->room[f * 4 + w] = at.room[w / 2][w % 2] / 16.0f;
    o->knot_u[f] = r.knot_u[f] / 255.0f;
    o->knot_pitch[f] = r.knot_pitch[f] / 16.0f;
    o->knot_roll[f] = r.knot_roll[f] / 16.0f;
  }
  say(o->why, r.why);
  say(o->rock_why, r.rock_why);
  return 1;
}
int kc_keys(const kc_trick* t, const float* pitch, const float* roll, const uint8_t* support, void* keys, int32_t* at, int cap) {
  tricks::Keyframe kf[tricks::kMaxFrames];
  tricks::Trick trick;
  if (!given_trick(t, kf, &trick)) return 0;
  tricks::KeySeq seq(trick);
  tricks::TrickKey key;
  int n = 0;
  for (; n < cap && seq.next(&key); n++) {
    state::Moment m;
    for (int k = 0; k < kJoints; k++) m.joint[k] = tricks::trick_angle(trick, key.frame, (uint8_t)k, false);
    m.at[state::kPitch] = (int16_t)planner::round_i(pitch[key.frame] * 16);
    m.at[state::kRoll] = (int16_t)planner::round_i(roll[key.frame] * 16);
    m.support = support[key.frame];
    ((kilo_pose_t*)keys)[n] = state::pose_key(m, 0, 0, key.ease == tricks::kCosine ? KILO_POSE_FLAGS_EASE : 0);
    at[n] = (int32_t)key.at;
  }
  return n;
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
