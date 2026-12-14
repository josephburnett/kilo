// engine-judge: one walk planned tick by tick, no body, printed for the judge
// (mind/tests/enginejudge.py plays it on the virtual body's RockingPhysics).
//
//   engine-judge --gait walk|trot|crawl [--speed MM_S] [--dir forward|back|left|right|march]
//                [--steer S] [--ticks N] [--at TICK:CMD]... [--set KEY=VALUE]...
//
//   engine-judge --trick paw_wash [--tempo T] [--strokes N] [--from stand|sit]
//   engine-judge --trick stretch [--from stand|sit] [--tempo T] [--depth D]
//   engine-judge --trick pop [--left 0|1] [--windup W] [--pan-sign S] [--set czpN=V] [--pitch P --roll R]
//   engine-judge --trick pee [--tempo T] [--twitches N] [--from stand|sit] [--mirror 0|1] [--set KEY=V]...
//   engine-judge --trick rear [--tempo T] [--pitch-max P] [--paw 0|1] [--set com_dx=V]...
//   engine-judge --tripod A0 .. A10 [--set KEY=V]...
//   engine-judge --posture FROM TO [--tempo T] [--set KEY=VALUE]...
//   engine-judge --rest asked|eeprom|reseated A0 .. A10
//   engine-judge --predict NAME|- [--from stand|sit|rest] [--mirror 0|1] [--set KEY=VALUE]...
//
// prints the trick the engine makes (engine/paw.h): "trick lean_dx D lean_roll R margin M repeats N
// loop A B end STAND", then per frame "frame dur hold flags pan tilt tail sh_LF sh_RF sh_RB sh_LB kn_LF ..
// kn_LB" (degrees), then "guard frame lo hi roll" (a16).
//
// --trick stretch prints "trick margin M pitch P shake_from F end stand|sit", then the frames.
// --trick pop prints "trick pop mirror M throw_ticks T head_clear C lead_ms L", "lie ...", per frame "attitude I
// pitch P roll R support S" (the model's TELEMETRY attitude and the key's support bits, as built), the frames (over his right
// side: the player mirrors them for the left; each angle what the servo that plays it reaches), then
// "gate FRAME KIND PAST_A16 LEAD_MS MAX_TICKS".
// --trick rear prints "trick rear_up top F" and the stand (engine/rear.h RearStand: TELEMETRY nose up, margin,
// the hind servos' and the tail servo's loads, what the tail tip carries, the paws' heights folded and
// stretched, the muzzle's, the hips', the stand's, the gather's and the settle's), the most any leg servo
// carries along the move (kg cm, its joint, where), the seconds past [model.servo] hold_kgcm up and down,
// the least share margin along the move (Along::share_margin), the largest topple, the least margin and
// largest topple on a stop's way down, the crouch; "watch ..." (the path watch: band, from frame, pitch
// and rate limits, roll, the tail's trim); the frames; then per frame "pose I NAME predicted P land L load
// K" (TELEMETRY nose up at its end, its landing frame, the most a leg servo carries in its move). --tripod
// prints the hind feet and tail tripod's statics of those joint angles (the design). --set changes the model for a study (com_dx, com_dz, tail_len, tail_droop, haunch_z, rear_x, hip_r, tripod_lean).
// --posture prints the move the engine makes (engine/posture.h) from FROM (stand, sit, rest, or eleven
// joint angles a0,..,a10) to TO (stand, sit, rest): "posture margin M direct D via V stages N exp P R
// refused K plan TEXT" (K: the better ways set aside because the predictor says they tip him), then the
// frames as for a trick, or "no posture move: WHY" (exit 1).
// --rest prints where the rest finder (engine/rest.h) puts the body for those joint angles (degrees,
// canonical order; --from P: starting pitched P nose up): "rest pitch P roll R margin M com_h H topples T
// telemetry TP TR contacts NAME.. hind G g SH KN front G g SH KN clear C" (engine/rest.h leg_load: each
// pair's share of his weight and each of its servos' load in kg cm; the front paws' clearance).
//
// --set changes the solver's config (SolverConfig's fields) or the gait's (margin, roll_max, roll_cost,
// swing, cycle) for a study.
//
// --hold OWN: the heading hold (engine/heading.h) in the loop, starting from this own turn (deg/s, + left),
// with the yaw the body reads coming in on stdin: before each tick one line "y [DPS ...]", each DPS one
// TELEMETRY's yaw rate (less the gyro's offset, + left) for 20 ms, as the walker hands them to the hold;
// each tick's line then ends with "trim T heading H learned L plan R" (L the own turn learned, deg/s; R
// the turn the plan asks, deg/s: 0 straight, the model's turning in place). The tests' closed loop
// (mind/tests/test_heading.py) plays the virtual body against it.
//
// CMD: speed=V, steer=S, dir=D, gait=G, stop, halt. Each line printed:
//   tick support lifting x0 z0 x1 z1 x2 z2 x3 z3 pitch roll plan_pitch plan_roll margin lean_dx lean_roll
// feet in quarter millimetres (the POSE's units), angles in degrees, the margin in mm;
// then "stats holds H catches C waits W min_margin M", and "done TICK" once the planned stop is over.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "engine/heading.h"
#include "engine/paw.h"
#include "engine/pee.h"
#include "engine/pop.h"
#include "engine/rear.h"
#include "engine/work.h"
#include "engine/posture.h"
#include "engine/predict.h"
#include "engine/skill.h"
#include "engine/stretch.h"
#include "engine/solve.h"

using namespace kilo;
using namespace kilo::engine;

namespace {

struct At {
  int tick;
  char cmd[32];
};

int usage() {
  fprintf(stderr, "usage: engine-judge --gait G [--speed V] [--dir D] [--steer S] [--ticks N] [--at T:CMD]...\n");
  return 64;
}

void apply(Solver& s, const char* cmd) {
  if (!strcmp(cmd, "stop")) return s.stop();
  if (!strcmp(cmd, "halt")) return s.halt();
  const char* eq = strchr(cmd, '=');
  if (eq == nullptr) return;
  const char* v = eq + 1;
  if (!strncmp(cmd, "speed", 5)) s.set_speed((real)atof(v));
  else if (!strncmp(cmd, "steer", 5)) s.set_steer((real)atof(v));
  else if (!strncmp(cmd, "dir", 3)) {
    Direction d;
    if (find_direction(v, &d)) s.set_direction(d);
  } else if (!strncmp(cmd, "gait", 4)) {
    const Gait* g = find_gait(v);
    if (g != nullptr) s.set_gait(*g);
  }
}

}  // namespace

void print_frames(const tricks::Trick& t);
uint8_t posture_code(const char* s);

int trick(int argc, char** argv) {
  PawGoal g;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--tempo")) g.tempo = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--strokes")) g.strokes = atoi(argv[i + 1]);
    else if (!strcmp(argv[i], "--from")) g.from = posture_code(argv[i + 1]);
  }
  static PawWash w;
  if (!w.build(planner::BodyModel(), g)) {
    fprintf(stderr, "engine-judge: no paw wash: %s\n", w.why());
    return 1;
  }
  const tricks::Trick& t = w.trick();
  printf("trick lean_dx %.3f lean_roll %.3f margin %.3f repeats %u loop %u %u\n", (double)w.lean_dx(),
         (double)w.lean_roll(), (double)w.margin(), (unsigned)t.repeats, (unsigned)t.loop_start, (unsigned)t.loop_end);
  print_frames(t);
  return 0;
}

void print_frames(const tricks::Trick& t) {
  for (int i = 0; i < t.n_frames; i++) {
    const tricks::Keyframe& f = t.frames[i];
    printf("frame %u %u %u", (unsigned)f.dur, (unsigned)f.hold, (unsigned)f.flags);
    for (int k = 0; k < (int)KILO_JOINT_COUNT; k++) printf(" %d", (int)f.ang[k]);
    printf("\n");
  }
}

bool parse_joints(const char* s, Joints* j) {
  if (!strcmp(s, "stand")) return posture_joints(KILO_POSTURE_STAND, j);
  if (!strcmp(s, "sit")) return posture_joints(KILO_POSTURE_SIT, j);
  if (!strcmp(s, "rest")) return posture_joints(KILO_POSTURE_REST, j);
  for (int k = 0; k < kJoints; k++) {
    char* end = nullptr;
    j->a[k] = (real)strtod(s, &end);
    if (end == s) return false;
    s = *end == ',' ? end + 1 : end;
  }
  return true;
}

uint8_t posture_code(const char* s) {
  return !strcmp(s, "stand") ? KILO_POSTURE_STAND : !strcmp(s, "sit") ? KILO_POSTURE_SIT
         : !strcmp(s, "rest") ? KILO_POSTURE_REST : 0;
}

void model_set(planner::BodyModel* m, const char* kv);

int posture(int argc, char** argv) {
  if (argc < 3) return usage();
  Joints from;
  PostureGoal g;
  g.posture = posture_code(argv[2]);
  if (!parse_joints(argv[1], &from) || g.posture == 0) return usage();
  planner::BodyModel m;
  for (int i = 3; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--tempo")) g.tempo = (real)atof(argv[i + 1]);
    if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
  }
  static PostureMove mv;
  if (!mv.build(m, from, g)) {
    printf("no posture move: %s (margin %.3f)\n", mv.why(), (double)mv.margin());
    return 1;
  }
  const tricks::Trick& t = mv.trick();
  printf("posture margin %.3f direct %.3f via %s stages %d exp %d %d refused %d plan %s\n", (double)mv.margin(),
         (double)mv.direct_margin(), mv.via() ? posture_word(mv.via()) : "-", mv.stages(), (int)t.exp_pitch,
         (int)t.exp_roll, mv.way().refused, mv.plan_text());
  print_frames(t);
  return 0;
}

void model_set(planner::BodyModel* m, const char* kv);

int rest_of(int argc, char** argv) {
  if (argc < 2 + kJoints) return usage();
  Servos s = !strcmp(argv[1], "asked") ? Servos::Asked : !strcmp(argv[1], "reseated") ? Servos::Reseated
                                                                                      : Servos::Eeprom;
  Joints j;
  for (int k = 0; k < kJoints; k++) j.a[k] = (real)atof(argv[2 + k]);
  planner::BodyModel m;
  Rest from = {};
  bool pitched = false;
  for (int i = 2 + kJoints; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
    if (!strcmp(argv[i], "--from")) {  // start pitched this far nose up (level side to side)
      real p = planner::radians((real)atof(argv[i + 1]));
      real sn = planner::m_sin(p), c = planner::m_cos(p);
      from.R[0][0] = c;
      from.R[0][2] = -sn;
      from.R[1][1] = 1;
      from.R[2][0] = sn;
      from.R[2][2] = c;
      pitched = true;
    }
  }
  Rest r = rest(m, s, j, pitched ? &from : nullptr);
  printf("rest pitch %.4f roll %.4f margin %.4f com_h %.3f topples %d telemetry %.3f %.3f contacts", (double)r.pitch,
         (double)r.roll, (double)r.margin, (double)r.com_h, r.topples, (double)telemetry_pitch(m, r),
         (double)telemetry_roll(m, r));
  for (int p = 0; p < kPoints; p++)
    if (r.contacts >> p & 1) printf(" %s", point_name(p));
  LegLoad hl = leg_load(m, s, j, r, false), fl = leg_load(m, s, j, r, true);
  printf(" hind %.1f g %.3f %.3f front %.1f g %.3f %.3f clear %.1f\n", (double)hl.feet_g, (double)hl.sh_kgcm,
         (double)hl.kn_kgcm, (double)fl.feet_g, (double)fl.sh_kgcm, (double)fl.kn_kgcm, (double)fl.clear_mm);
  return 0;
}

int stretch(int argc, char** argv) {
  StretchGoal g;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--tempo")) g.tempo = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--depth")) g.depth = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--from")) g.from = posture_code(argv[i + 1]);
  }
  static Stretch s;
  if (!s.build(planner::BodyModel(), g)) {
    fprintf(stderr, "engine-judge: no stretch: %s\n", s.why());
    return 1;
  }
  printf("trick margin %.3f pitch %.3f shake_from %d end %s\n", (double)s.margin(), (double)s.pitch(), s.shake_from(),
         posture_word(s.trick().end_posture));
  print_frames(s.trick());
  return 0;
}

void print_prediction(const tricks::Trick& t, const Joints* from, const planner::BodyModel& m, bool mirror);
void model_set(planner::BodyModel* m, const char* kv);

// --trick pee: "trick pee lean_dx D lean_roll R margin M repeats N loop A B end stand|sit", the frames, then
// the one predictor's view of it from where it starts ("predict ..." and "frame ..." as --predict prints).
int pee(int argc, char** argv) {
  PeeGoal g;
  planner::BodyModel m;
  bool mirror = false;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--tempo")) g.tempo = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--twitches")) g.twitches = atoi(argv[i + 1]);
    else if (!strcmp(argv[i], "--from")) g.from = posture_code(argv[i + 1]);
    else if (!strcmp(argv[i], "--mirror")) mirror = atoi(argv[i + 1]) != 0;
    else if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
  }
  static Pee p;
  if (!p.build(planner::BodyModel(), g)) {
    fprintf(stderr, "engine-judge: no pee: %s\n", p.why());
    return 1;
  }
  const tricks::Trick& t = p.trick();
  printf("trick pee lean_dx %.3f lean_roll %.3f margin %.3f repeats %u loop %u %u end %s\n", (double)p.lean_dx(),
         (double)p.lean_roll(), (double)p.margin(), (unsigned)t.repeats, (unsigned)t.loop_start, (unsigned)t.loop_end,
         posture_word(t.end_posture));
  print_frames(t);
  Joints from;
  bool have = posture_joints(g.from, &from);
  print_prediction(t, have ? &from : nullptr, m, mirror);
  return 0;
}

int pop(int argc, char** argv) {
  PopGoal g;
  planner::BodyModel m;
  real pitch = m.on_back_pitch_deg, roll = m.on_back_roll_deg;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--left")) g.left = atoi(argv[i + 1]) != 0;
    else if (!strcmp(argv[i], "--windup")) g.windup = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--pan-sign")) m.head.pan_sign = (real)atof(argv[i + 1]);  // a study: else the model's
    else if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);  // a study: czpN=V, a servo's zero
    else if (!strcmp(argv[i], "--pitch")) pitch = (real)atof(argv[i + 1]);  // where he lies (TELEMETRY)
    else if (!strcmp(argv[i], "--roll")) roll = (real)atof(argv[i + 1]);
  }
  static Pop p;
  if (!p.build(m, g, pitch, roll)) {
    fprintf(stderr, "engine-judge: no pop: %s\n", p.why());
    return 1;
  }
  printf("trick pop mirror %d throw_ticks %d head_clear %.3f lead_ms %d\n", p.mirror() ? 1 : 0, p.throw_ticks(),
         (double)p.head_clear_mm(), p.lead_ms());
  const tricks::TrickLoad& ld = p.load();
  printf("lie pitch %.2f roll %.2f load %.3f joint %u frame %u over_s %.3f\n", (double)p.lie_pitch(),
         (double)p.lie_roll(), (double)ld.kgcm, (unsigned)ld.joint, (unsigned)ld.frame, (double)ld.over_s);
  for (int i = 0; i < kPopFrames; i++)
    printf("attitude %d pitch %.2f roll %.2f support %u\n", i, (double)p.pitch(i), (double)p.roll(i),
           (unsigned)p.support(i));
  print_frames(p.trick());
  const tricks::Trick& t = p.trick();
  for (int i = 0; i < t.n_gates; i++)
    printf("gate %u %u %d %u %u\n", (unsigned)t.gates[i].frame, (unsigned)t.gates[i].kind, (int)t.gates[i].past_a16,
           (unsigned)t.gates[i].lead_ms, (unsigned)t.gates[i].max_ticks);
  return 0;
}

// a study's change to the model: com_dx=, com_dy=, com_dz=, tail_len=, tail_droop=, haunch_z=, rear_x=, hip_r=,
// tripod_lean= ([model.correction] tripod_lean_deg), czpN= (joint N's servo zero)
void model_set(planner::BodyModel* m, const char* kv) {
  const char* eq = strchr(kv, '=');
  if (eq == nullptr) return;
  real v = (real)atof(eq + 1);
  if (!strncmp(kv, "czp", 3)) {
    int id = atoi(kv + 3);
    if (id >= 0 && id < 16) m->czp[id] = v;
  } else if (!strncmp(kv, "com_dx", 6)) m->com_dx_mm = v;
  else if (!strncmp(kv, "com_dy", 6)) m->com_dy_mm = v;
  else if (!strncmp(kv, "com_dz", 6)) m->com_dz_mm = v;
  else if (!strncmp(kv, "tail_len", 8)) m->tail.len = v;
  else if (!strncmp(kv, "tail_droop", 10)) m->tail.droop_deg = v;
  else if (!strncmp(kv, "haunch_z", 8)) m->outline.haunch_z = v;
  else if (!strncmp(kv, "rear_x", 6)) m->outline.rear_x = v;
  else if (!strncmp(kv, "hip_r", 5)) m->outline.hip_r = v;
  else if (!strncmp(kv, "tripod_lean", 11)) m->tripod_lean_deg = v;
}

void print_tripod(const Tripod& t) {
  printf("pitch %.2f hip_h %.2f foot_x %.2f com_x %.2f tail_x %.2f feet_g %.1f tail_g %.1f sh %.3f kn %.3f fwd %.2f "
         "back %.2f paw %.2f nose %.2f given %.2f", (double)t.pitch, (double)t.hip_h, (double)t.foot_x, (double)t.com_x,
         (double)t.tail_x, (double)t.feet_g, (double)t.tail_g, (double)t.sh_kgcm, (double)t.kn_kgcm, (double)t.fwd_mm,
         (double)t.back_mm, (double)t.paw_mm, (double)t.nose_mm, (double)t.given_pitch);
}

int rear(int argc, char** argv) {
  RearGoal g;
  planner::BodyModel m;
  for (int i = 1; i + 1 < argc; i++) {
    if (!strcmp(argv[i], "--tempo")) g.tempo = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--pitch-max")) g.pitch_max = (real)atof(argv[i + 1]);
    else if (!strcmp(argv[i], "--paw")) g.paw = atoi(argv[i + 1]) != 0;
    else if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
  }
  static Rear r;
  uint32_t steps0 = work().rest_steps;
  bool built = r.build(m, g);
  uint32_t steps = work().rest_steps - steps0;
  if (!built) {
    printf("no rear-up: %s\n", r.why());
    for (int i = 0; i < Rear::kMaxFrames && r.frame_name(i) != nullptr; i++) {  // what was made before it failed
      printf("made %s", r.frame_name(i));
      for (int k = 0; k < kJoints; k++) printf(" %d", (int)r.pose(i).a[k]);
      printf("\n");
    }
    return 1;
  }
  const tricks::Trick& t = r.trick();
  const RearStand& st = r.stand();
  printf("trick rear_up top %d pitch %.2f top_margin %.2f sh %.3f kn %.3f tail_kgcm %.4f tail_g %.1f paw %.1f reach %.1f "
         "nose %.1f hip %.1f stand_sh %.0f stand_kn %.0f gather_sh %.0f gather_kn %.0f gather_pitch %.2f gather_margin %.2f "
         "gather_kgcm %.3f settle_pitch %.2f", r.top_frame(), (double)st.pitch, (double)st.margin, (double)st.sh_kgcm,
         (double)st.kn_kgcm, (double)st.tail_kgcm, (double)st.tail_g, (double)st.paw_mm, (double)st.reach_mm,
         (double)st.nose_mm, (double)st.hip_mm, (double)st.sh, (double)st.kn, (double)st.gather_sh, (double)st.gather_kn,
         (double)st.gather_pitch, (double)st.gather_margin, (double)st.gather_kgcm, (double)st.settle_pitch);
  printf(" room %.2f room_kn %.1f back %.2f cap %.1f", (double)st.room_deg, (double)st.room_kn_deg, (double)st.back_deg,
         (double)rear_pitch_cap(m));
  printf(" load_peak %.3f joint %d load_at %s over_up %.3f over_down %.3f hold %.2f hold_over %.2f", (double)r.load_peak(),
         r.load_joint(), r.load_where(), (double)r.over_up_s(), (double)r.over_down_s(), (double)m.hold_kgcm,
         (double)m.hold_over_s);
  printf(" edge %.2f edge_at %s drop %.1f drop_at %s stop_margin %.2f stop_drop %.1f stop_at %s pawed %d down %d", (double)r.edge(),
         r.edge_where(), (double)r.drop(), r.drop_where(), (double)r.stop_margin(), (double)r.stop_drop(), r.stop_where(),
         r.pawed() ? 1 : 0, r.down_frame());
  printf(" crouch_pitch %.2f crouch_shank %.1f crouch_sh %.3f crouch_kn %.3f\n", (double)r.crouch_pitch(),
         (double)r.crouch_shank_mm(), (double)r.crouch_sh_kgcm(), (double)r.crouch_kn_kgcm());
  printf("work rest_steps %u\n", (unsigned)steps);
  printf("watch from %u until %u stop_ticks %u\n", (unsigned)t.watch_from, (unsigned)t.watch_until,
         (unsigned)t.stop_ticks);
  print_frames(t);
  for (int i = 0; i < t.n_frames; i++)
    printf("pose %d %s predicted %.2f land %d load %.3f\n", i, r.frame_name(i), (double)r.predicted(i),
           (int)r.landing(i), (double)r.frame_load(i));
  // the predictor as the player asks it for the rear-up (its own path: the nominal model alone, from STAND):
  // per frame the support its key declares and the room each way (engine/predict.h)
  static Predictor pr;
  Joints from;
  if (posture_joints(KILO_POSTURE_STAND, &from) &&
      pr.ask(m, t, false, &from, false) == PlanState::Planning && pr.plan(kAllSteps) == PlanState::Ready) {
    const Prediction& p = pr.result();
    for (int i = 0; i < p.n; i++)
      printf("room %d %s support %u roll %.2f %.2f pitch %.2f %.2f\n", i, r.frame_name(i), (unsigned)p.support[i],
             p.room[i][0] / 16.0, p.room[i][1] / 16.0, p.room[i][2] / 16.0, p.room[i][3] / 16.0);
  }
  return 0;
}

int tripod_of(int argc, char** argv) {
  if (argc < 1 + kJoints) return usage();
  Joints j;
  for (int k = 0; k < kJoints; k++) j.a[k] = (real)atof(argv[1 + k]);
  planner::BodyModel m;
  for (int i = 1 + kJoints; i + 1 < argc; i += 2)
    if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
  printf("tripod ");
  print_tripod(tripod(m, j));
  printf(" room %.2f\n", (double)tripod_room_deg(m, j));
  return 0;
}

// --predict: what the one predictor (engine/predict.h) says a trick does, as the player will play it (NAME:
// one of the original's, engine/skill.h, made from --from's posture, else its own, for the laptop):
// "predict NAME n N tips 0|1 margin M at F spread S at F steps K load L joint J at F over_s S edge E at F rocks 0|1
// at F drop D why TEXT" (the servo load: the most a leg servo carries, kg cm, which canonical joint, in the move
// into which frame, and the seconds past [model.servo] hold_kgcm at 1x; rocks: a topple past kDropMaxMm or a
// corner in another stance, and "rock TEXT" on the next line says which), then per frame
// "frame F pitch P roll R wide W four_feet 0|1 knot U P R tripod 0|1 support S room R+ R- P+ P-" (TELEMETRY degrees; wide: the
// band's widening; knot: the move's bend, U of the way along (0: none) and the pitch and roll there; tripod: on
// the hind feet and the tail's tip only; support: the POSE support bits the key declares there; room: how far
// he can be tipped along the move each way before his centre of mass is over the edge, roll growing, falling,
// pitch growing, falling).
// NAME "-": the trick from stdin, as the laptop rebuilds one from the POSE keys a recording holds:
// "frames N" then N lines "dur hold flags a0 .. a10" (whole degrees, canonical order, -128 unchanged), and
// optionally before them "from a0 .. a10" (the pose he started in).
int predict(int argc, char** argv) {
  if (argc < 2) return usage();
  const tricks::Trick* t = nullptr;
  static tricks::Trick given;
  static tricks::Keyframe kf[tricks::kMaxFrames];
  Joints from;
  bool have_from = false;
  if (!strcmp(argv[1], "-")) {
    char word[16];
    int n = 0;
    while (scanf("%15s", word) == 1) {
      if (!strcmp(word, "from")) {
        for (int k = 0; k < kJoints; k++) {
          double a = 0;
          if (scanf("%lf", &a) != 1) return usage();
          from.a[k] = (real)a;
        }
        have_from = true;
      } else if (!strcmp(word, "frames")) {
        if (scanf("%d", &n) != 1 || n < 1 || n > tricks::kMaxFrames) return usage();
        for (int i = 0; i < n; i++) {
          int d, h, f, a[kJoints];
          if (scanf("%d %d %d", &d, &h, &f) != 3) return usage();
          for (int k = 0; k < kJoints; k++)
            if (scanf("%d", &a[k]) != 1) return usage();
          kf[i] = {};
          kf[i].dur = (uint8_t)(d < 1 ? 1 : d > 255 ? 255 : d);
          kf[i].hold = (uint8_t)(h < 0 ? 0 : h > 255 ? 255 : h);
          kf[i].flags = (uint8_t)f;
          for (int k = 0; k < kJoints; k++) kf[i].ang[k] = (int8_t)a[k];
        }
        break;
      }
    }
    if (n < 1) return usage();
    given = {};
    given.name = "given";
    given.legacy = "";
    given.n_frames = (uint8_t)n;
    given.frames = kf;
    t = &given;
  }
  planner::BodyModel m;
  bool mirror = false;
  uint8_t at = kOwnPosture;
  for (int i = 2; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--mirror")) mirror = atoi(argv[i + 1]) != 0;
    else if (!strcmp(argv[i], "--set")) model_set(&m, argv[i + 1]);
    else if (!strcmp(argv[i], "--from")) {
      at = posture_code(argv[i + 1]);
      have_from = posture_joints(at, &from);
    }
  }
  if (t == nullptr) {
    static Skills skills;
    if (!skills.build(m, argv[1], Use::Laptop, at)) {
      fprintf(stderr, "no trick %s: %s\n", argv[1], skills.why() != nullptr ? skills.why() : "?");
      return 2;
    }
    t = &skills.trick();
    if (!have_from) have_from = posture_joints(t->end_posture, &from);  // its own posture
  }
  print_prediction(*t, have_from ? &from : nullptr, m, mirror);
  // the trick itself, for the trick dynamics: "loop START END REPEATS end POSTURE" and "kf DUR HOLD FLAGS A0..A10"
  printf("loop %u %u %u end %u\n", (unsigned)t->loop_start, (unsigned)t->loop_end, (unsigned)t->repeats,
         (unsigned)t->end_posture);
  for (int i = 0; i < t->n_frames; i++) {
    const tricks::Keyframe& f = t->frames[i];
    printf("kf %u %u %u", (unsigned)f.dur, (unsigned)f.hold, (unsigned)f.flags);
    for (int k = 0; k < kJoints; k++) printf(" %d", (int)f.ang[k]);
    printf("\n");
  }
  return 0;
}

void print_prediction(const tricks::Trick& t, const Joints* from, const planner::BodyModel& m, bool mirror) {
  static Predictor p;
  uint32_t before = work().rest_steps;
  if (!p.build(m, t, mirror, from)) {
    printf("predict %s failed\n", t.name);
    return;
  }
  const Prediction& r = p.result();
  printf("predict %s n %d tips %d margin %.2f at %d spread %.2f at %d steps %u load %.3f joint %d at %d over_s %.2f "
         "edge %.2f at %d rocks %d at %d drop %.2f why %s\n",
         t.name, r.n, r.tips ? 1 : 0, (double)r.margin, r.margin_frame, (double)r.spread, r.spread_frame,
         (unsigned)(work().rest_steps - before), (double)r.load_kgcm, r.load_joint, r.load_frame, (double)r.over_s,
         (double)r.edge, r.edge_frame, r.rocks ? 1 : 0, r.rock_frame, (double)r.drop, r.why != nullptr ? r.why : "-");
  if (r.rocks) printf("rock %s\n", r.rock_why != nullptr ? r.rock_why : "-");
  for (int f = 0; f < r.n; f++)
    printf("frame %d pitch %.2f roll %.2f wide %.2f four_feet %d knot %.4f %.2f %.2f tripod %d support %u room %.2f %.2f "
           "%.2f %.2f\n",
           f, r.pitch[f] / 16.0, r.roll[f] / 16.0, r.wide[f] / 16.0, r.four_feet[f] ? 1 : 0, r.knot_u[f] / 255.0,
           r.knot_pitch[f] / 16.0, r.knot_roll[f] / 16.0, r.tripod[f] ? 1 : 0, (unsigned)r.support[f],
           r.room[f][0] / 16.0, r.room[f][1] / 16.0, r.room[f][2] / 16.0, r.room[f][3] / 16.0);
}

int main(int argc, char** argv) {
  if (argc >= 2 && !strcmp(argv[1], "--predict")) return predict(argc - 1, argv + 1);
  if (argc >= 2 && !strcmp(argv[1], "--tripod")) return tripod_of(argc - 1, argv + 1);
  if (argc >= 2 && !strcmp(argv[1], "--posture")) return posture(argc - 1, argv + 1);
  if (argc >= 2 && !strcmp(argv[1], "--rest")) return rest_of(argc - 1, argv + 1);
  if (argc >= 3 && !strcmp(argv[1], "--trick")) {
    if (!strcmp(argv[2], "stretch")) return stretch(argc - 2, argv + 2);
    if (!strcmp(argv[2], "pop")) return pop(argc - 2, argv + 2);
    if (!strcmp(argv[2], "pee")) return pee(argc - 2, argv + 2);
    if (!strcmp(argv[2], "rear")) return rear(argc - 2, argv + 2);
    if (strcmp(argv[2], "paw_wash")) return usage();
    return trick(argc - 2, argv + 2);
  }
  const Gait* gait = find_gait("walk");
  Direction dir = Direction::Forward;
  real speed = -1, steer = 0;
  int ticks = 600;
  static At ats[64];
  static Gait custom;
  SolverConfig cfg;
  bool have_custom = false;
  bool hold = false;
  real learned0 = 0;
  int n_at = 0;
  for (int i = 1; i < argc; i++) {
    const char* a = argv[i];
    const char* v = i + 1 < argc ? argv[i + 1] : nullptr;
    if (v == nullptr) return usage();
    if (!strcmp(a, "--gait")) {
      gait = find_gait(v);
      if (gait == nullptr) return usage();
    } else if (!strcmp(a, "--speed")) {
      speed = (real)atof(v);
    } else if (!strcmp(a, "--dir")) {
      if (!find_direction(v, &dir)) return usage();
    } else if (!strcmp(a, "--steer")) {
      steer = (real)atof(v);
    } else if (!strcmp(a, "--hold")) {
      hold = true;
      learned0 = (real)atof(v);
    } else if (!strcmp(a, "--ticks")) {
      ticks = atoi(v);
    } else if (!strcmp(a, "--set")) {
      if (!have_custom) {
        custom = *gait;
        have_custom = true;
      }
      const char* eq = strchr(v, '=');
      if (eq == nullptr) return usage();
      real x = (real)atof(eq + 1);
      size_t n = (size_t)(eq - v);
      if (!strncmp(v, "margin", n)) custom.margin_mm = x;
      else if (!strncmp(v, "roll_max", n)) custom.roll_max_deg = x;
      else if (!strncmp(v, "roll_cost", n)) custom.roll_cost = x;
      else if (!strncmp(v, "swing", n)) custom.swing_ticks = (int)x;
      else if (!strncmp(v, "cycle", n)) custom.cycle_ticks = x;
      else if (!strncmp(v, "dx_max", n)) cfg.dx_max_mm = x;
      else if (!strncmp(v, "dx_step", n)) cfg.dx_step_mm = x;
      else if (!strncmp(v, "roll_step", n)) cfg.roll_step_deg = x;
      else if (!strncmp(v, "smooth", n)) cfg.smooth = x;
      else if (!strncmp(v, "smooth2", n)) cfg.smooth2 = x;
      else if (!strncmp(v, "lean_tol", n)) cfg.lean_tol_mm = x;
      else if (!strncmp(v, "lean", n)) cfg.lean = x != 0;
      else return usage();
    } else if (!strcmp(a, "--at")) {
      if (n_at == 64) return usage();
      const char* c = strchr(v, ':');
      if (c == nullptr) return usage();
      ats[n_at].tick = atoi(v);
      snprintf(ats[n_at].cmd, sizeof ats[n_at].cmd, "%s", c + 1);
      n_at++;
    } else {
      return usage();
    }
    i++;
  }
  if (have_custom) gait = &custom;
  static const planner::BodyModel body;  // the one model as built
  static Solver s(body, cfg);
  s.start(*gait, dir, speed, 0, -1, steer);
  static HeadingHold h;
  h.start(learned0);
  char line[4096];
  for (int t = 0; t < ticks && !s.done(); t++) {
    for (int k = 0; k < n_at; k++)
      if (ats[k].tick == t) apply(s, ats[k].cmd);
    if (hold) {  // the readings since the last tick, then the trim for this one
      if (fgets(line, sizeof line, stdin) == nullptr) break;
      char* q = line[0] == 'y' ? line + 1 : line;
      for (;;) {
        char* end;
        double v = strtod(q, &end);
        if (end == q) break;
        h.add((real)v, engine::kTickS);
        q = end;
      }
      h.apply(s);
    }
    const TickPlan& p = s.next();
    printf("%u %u %u", (unsigned)p.tick, (unsigned)p.support, (unsigned)p.lifting);
    for (int leg = 0; leg < kLegs; leg++) printf(" %d %d", (int)p.xq[leg], (int)p.zq[leg]);
    printf(" %.4f %.4f %.4f %.4f %.3f %.3f %.3f", (double)p.pitch, (double)p.roll, (double)p.plan_pitch,
           (double)p.plan_roll, (double)p.margin, (double)p.lean_dx, (double)p.lean_roll);
    if (hold) {
      printf(" trim %.4f heading %.3f learned %.4f plan %.3f\n", (double)h.trim(), (double)h.heading(),
             (double)h.learned(), (double)h.plan_dps());
      fflush(stdout);
    } else {
      printf("\n");
    }
  }
  const SolverStats& st = s.stats();
  printf("stats holds %u catches %u waits %u min_margin %.3f\n", (unsigned)st.holds, (unsigned)st.catches,
         (unsigned)st.waits, (double)st.min_margin);
  if (s.done()) printf("done %u\n", (unsigned)s.tick());
  return 0;
}
