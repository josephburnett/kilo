// rest: how Kilo's rigid body comes to rest on flat ground for a set of joint
// angles: on which points (the feet, the knees, the haunches, the belly, the
// tail ...), at what pitch and roll, and how far the centre of mass is inside
// what carries him (step 3: what the engine needs to
// reason about sitting and lying, where the haunches and the belly may carry
// him, not only the feet). The tricks' checks (sim/rigid.h) and the state
// estimate's table use it too. Quasi-static and rigid: no inertia, no give of
// the legs, contacts that do not slide. Each leg's joints as the servos really
// reach them (BodyModel::reach: the joint limits and the pulse window of
// Kilo's calibration, which stops some joints short of what is asked). The body
// is set down on its lowest point and toppled about the support edge (or point)
// the centre of mass is outside of, by the angle that brings the next point
// down, until the centre of mass is over the support polygon.
//
// The points, body frame (x forward, y left, z up, mm, origin midway between
// the shoulder axles): the four feet (discs foot_r_mm), knees (knee_r_mm) and
// shoulder housings (hip_r_mm); the tail's tip; and the frame's outline
// ([model.outline], ESTIMATES but the top edges and the servos' housings, fitted
// to how he rolled on the floor): the haunches (the underside's rear corners),
// the belly (its front corners), the back's rear corners, the top edges (at the
// Pi's rear edge and over the front axles, top_half_width_mm out), the nose. No
// head: lying on his back the model has him 7 to 11 degrees nose-lower than
// Kilo lay (the dynamics have the head, sim/dynamics.h).
// Attitude here: pitch NOSE UP +, roll LEFT side down +; TELEMETRY
// reads telemetry_pitch()/telemetry_roll() (nose down +, with the IMU's
// offsets).
#ifndef KILO_MIND_ENGINE_REST_H
#define KILO_MIND_ENGINE_REST_H
#include <stdint.h>
#include "engine/servo_load.h"
#include "planner/model.h"
#include "proto/kilo_protocol.h"
#include "state/moment.h"

namespace kilo {
namespace tricks {
struct Trick;
}
namespace engine {

using planner::BodyModel;
using planner::kBuilt;
using planner::real;
using planner::V3;

// Joint angles in degrees, in the tricks' canonical order (tricks::Keyframe ang[]): head pan, head tilt,
// tail, the shoulders LF RF RB LB, the knees LF RF RB LB.
constexpr int kJoints = KILO_JOINT_COUNT;
struct Joints {
  real a[kJoints];
};
constexpr int kPan = 0, kTilt = 1, kTailJ = 2;
// A moment's joints in degrees (a head joint left to the board's posture: 0), and the other way.
Joints joints_of(const state::Moment& m);
void set_joints(const Joints& j, state::Moment* m);
// The same moment mirrored (LF <-> RF, RB <-> LB, the pan, the tail and the roll the other way).
state::Moment mirrored(const state::Moment& m);
inline int shoulder(int leg) { return 3 + leg; }
inline int knee(int leg) { return 7 + leg; }

// The points that may touch the floor (bit i of Rest::contacts).
enum Point : uint8_t {
  kFootLF = 0, kKneeLF = 4, kHipLF = 8,  // + leg (LF RF RB LB)
  kTailTip = 12,
  kHaunchL = 13, kHaunchR = 14,  // the underside's rear corners (rear_x, +-half_width, haunch_z)
  kBellyL = 15, kBellyR = 16,    // ...its front corners, under the front axles
  kBackL = 17, kBackR = 18,      // the top of the frame at the rear
  kPiL = 19, kPiR = 20,          // the Pi's rear edge, at its highest
  kNoseL = 21, kNoseR = 22,
  kTopL = 23, kTopR = 24,        // the Pi's top, over the front axles
  kPoints = 25,
};
constexpr uint32_t kFeet = 0xFu;
constexpr uint32_t kKnees = 0xF0u;
constexpr uint32_t kHaunches = (1u << kHaunchL) | (1u << kHaunchR);
constexpr uint32_t kBelly = (1u << kBellyL) | (1u << kBellyR);
constexpr uint32_t kTail = 1u << kTailTip;
// On the hind feet and the tail tip alone (the rear-up's stand): what leg_load counts his lean on.
constexpr uint32_t kHindTripod = (1u << (kFootLF + 2)) | (1u << (kFootLF + 3)) | kTail;
// What of contacts can push on the floor, as a POSE key's support (the feet LF RF RB LB and the tail's tip):
// what the board balances through. A knee, a haunch or the belly carries him but the board cannot push with it.
constexpr uint8_t support_bits(uint32_t contacts) {
  return (uint8_t)((contacts & kFeet) | ((contacts & kTail) ? KILO_SUPPORT_FLAGS_TAIL : 0u));
}
static_assert(KILO_SUPPORT_FLAGS_LF == 1u << kFootLF && KILO_SUPPORT_FLAGS_LB == 1u << (kFootLF + 3),
              "the support bits are the feet's contact bits");
// The one exception to "every key says what he stands on": the model has nothing on the floor that can push
// him toward the key's attitude (support_at below; a throw in flight, where there is no rest to find,
// engine/pop.h). The board then lets its corrections decay. A move states it per frame; it is never what a
// key says for want of a prediction (tricks/player.h refuses a move without one).
constexpr uint8_t kNothingPushes = 0;
// The same support played mirrored (LF <-> RF, RB <-> LB; the tail's tip stays).
constexpr uint8_t mirror_support(uint8_t s) {
  return (uint8_t)((s & ~0xFu) | ((s & 1u) << 1) | ((s >> 1) & 1u) | ((s & 4u) << 1) | ((s >> 1) & 4u));
}
// What may carry him in a posture and between postures: the feet, the knees, the haunches, the belly and
// the tail (not his back, the Pi, the nose or a shoulder).
constexpr uint32_t kMayCarry = kFeet | kKnees | kHaunches | kBelly | kTail;
// What he may rest on without having gone over (engine/predict.h, the verdict on every move): what may carry
// him, and the hind shoulders' housings, which come down beside the haunches when he sits back (the rear-up's
// "tall": the model sits him on them, and Kilo sat there in every play of it without going over). A front
// shoulder's housing, his back, the Pi, the nose or a top edge on the floor: he is on his side, back or nose.
constexpr uint32_t kHindHips = (1u << (kHipLF + 2)) | (1u << (kHipLF + 3));
constexpr uint32_t kNotOver = kMayCarry | kHindHips;
const char* point_name(int p);  // "lf_foot", "haunch_l"

// How far the servos go for a joint angle.
enum class Servos : uint8_t {
  Asked,       // every joint reaches what is asked within its limits
  Calibrated,  // ...and within its servo's pulse window, from Kilo's zeros (BodyModel::czp)
  Raw,         // the angle as it stands, no limit applied: a joint that gives under load (sim/dynamics.h)
};

struct Rest {
  real R[3][3];       // body -> world
  real pitch, roll;   // degrees: nose up +, left side down +
  real margin;        // mm: the centre of mass inside the support polygon (< 0: never at rest)
  uint32_t contacts;  // the points on the floor
  int topples;        // on the way here from the orientation started from
  real drop;          // mm: the furthest a point fell in one of those topples
  real com_h;         // mm: the centre of mass above the floor
};

// The tail's point frac of the way from its pivot to its tip at servo angle tail_deg (as applied), body frame.
V3 tail_at(const BodyModel& m, real tail_deg, real frac = 1);
// A leg's shoulder axle, knee and foot disc centre, body frame, at joints j (as the servos reach them).
void leg_at(const BodyModel& m, Servos s, const Joints& j, int leg, V3* hip, V3* knee, V3* foot);
// Every point that may touch the floor (Point), body frame, with its radius (mm), at joints j.
void body_points(const BodyModel& m, Servos s, const Joints& j, V3 p[kPoints], real r[kPoints]);
// The angle joint k (canonical) really goes to when asked for `a` (degrees).
real applied(const BodyModel& m, Servos s, int k, real a);
// The same for joint k of a trick's frame (canonical, as the trick is built) when the player plays it
// mirrored (kMirror's joint plays it; pan and tail negated) or not.
real applied_played(const BodyModel& m, Servos s, int k, real a, bool mirror);
// The joint a trick asks furthest past what it reaches (its limits and the end of its servo's travel:
// TELEMETRY.limited and EVENT JOINT_TRAVEL, known before a key is sent), played mirrored or not: the
// frame, the canonical joint that plays it, the angle asked and the one it reaches (as played). frame
// -1: none by more than kTravelSlackDeg (the frames' whole degrees).
constexpr real kTravelSlackDeg = kBuilt.loops.foresee.travel_slack_deg;
struct TravelCut {
  int frame = -1;
  int k = -1;
  real asked = 0, reached = 0;
};
TravelCut travel_cut(const BodyModel& m, Servos s, const tricks::Trick& t, bool mirror);
// His mass as lumps, body frame, at joints j (as the servos reach them): the frame (moved so that the whole
// robot's centre of mass moves by [model.correction] com_*), the battery, the Pi, each leg's upper and lower part
// (LF RF RB LB), the tail.
struct Lump {
  real g;
  V3 at;
};
constexpr int kLumps = 12;
constexpr int kLumpFrame = 0, kLumpLeg = 3, kLumpTail = 11;  // (kLumpLeg + 2 leg: its upper part, + 1 its lower)
void lumps(const BodyModel& m, Servos s, const Joints& j, Lump out[kLumps]);
// The centre of mass, body frame, at joints j (as the servos reach them).
V3 com(const BodyModel& m, Servos s, const Joints& j);
// The rest of pose j, starting from the orientation of `from` (null: level).
Rest rest(const BodyModel& m, Servos s, const Joints& j, const Rest* from = nullptr);
// What a pair of legs carries at rest r: the share of his weight on each foot and each servo's load (its
// foot's share times the foot's horizontal distance from the joint, kg cm). With more than three contacts
// statics alone cannot say how they share: each contact is taken as a spring of the same stiffness under a
// rigid body (the tail tip half as stiff), so the share is a plane over the floor, along the body and
// across it, that carries his weight at the centre of mass; a contact that would have to pull lifts off.
// So the foot on the side the centre of mass is toward carries more (a centre of mass aside, a lean, a paw
// lifted), and its servos with it. On the hind feet and the tail tip alone each hind foot carries the most
// it does with him leaned [model.correction] tripod_lean_deg toward it (he stands leaned that far either way;
// the rigid rest finder has him level). Points within 3 mm of the floor count as on it (the legs give that
// much under load). Feet off the floor carry nothing.
constexpr real kShareMm = kBuilt.loops.foresee.share_mm;  // a point this near the floor shares his weight (the legs give that much)
struct LegLoad {
  real feet_g = 0;                 // on both feet together (level)
  real foot_g[2] = {};             // on each (the most, leaned): the pair's first leg (LF or RB), its second
  real sh[2] = {}, kn[2] = {};     // each leg's shoulder and knee servo, kg cm (the same order)
  real sh_kgcm = 0, kn_kgcm = 0;   // the larger of the two shoulders' and of the two knees'
  int sh_leg = 0, kn_leg = 0;      // ...which leg's (planner::LF .. LB)
  real clear_mm = 0;               // the lowest of these legs' feet and knees above the floor
};
LegLoad leg_load(const BodyModel& m, Servos s, const Joints& j, const Rest& r, bool front);
// The servo load check every move can use: the most any leg servo carries at rest r, kg cm, and which
// joint (canonical index: shoulders 3..6, knees 7..10). BodyModel::hold_kgcm is
// what the planners keep a held pose under.
// How far the centre of mass is inside what carries him at rest r, counting what may carry him (feet, knees,
// haunches, belly, tail) within kShareMm of the floor as on it, as leg_load() does (mm; < 0: outside). The
// rigid rest finder stops toppling as soon as the centre of mass is inside three points, so standing square
// it may rest on three feet with the fourth a hair up and a margin of 2 mm to their triangle; on Kilo the
// fourth carries too (the legs give).
real support_margin(const BodyModel& m, Servos s, const Joints& j, const Rest& r);
// How far he can be tipped from rest r, each way, before his centre of mass is over the edge of what carries
// him (what support_margin() counts). Each way the centre of mass's ray along the floor (sideways for the roll,
// along him for the pitch) to the edge, d, at its height h above the floor gives the tip atan(d / h) about
// that edge (tip[]); turning him that far about the floor's axis gives the change TELEMETRY reads (deg[]: on
// the hind feet, nose up 68, a tip sideways reads as 2.5 times as much roll), so that it compares with the
// error the body reports. The ways, in this order: the roll growing (his left side down, the centre of mass to
// his left), the roll falling, the pitch growing (nose down), the pitch falling. 0 that way: the centre of mass
// is not inside (two points or fewer carry him, or it is outside). Rigid and quasi-static: a leg that gives
// (the hind legs on the stand) is not in it.
struct Room {
  real deg[4] = {};  // TELEMETRY degrees
  real tip[4] = {};  // the tip about the edge, degrees
};
Room tilt_room(const BodyModel& m, Servos s, const Joints& j, const Rest& r);
// Tipped kTipPastDeg past that edge (way: Room's order), he comes to rest on what he may rest on without
// having gone over (kNotOver; engine/predict.h's verdict): over that edge he lands (off the hind feet onto the
// front ones, three feet onto the fourth), not falls. Then his room that way runs on to the landing's own edge:
// how far the landing turns him that way plus the landing's room on (deg); -1 when he does not land. A
// rest() call's work.
constexpr real kTipPastDeg = kBuilt.loops.foresee.tip_past_deg;
real landed_room(const BodyModel& m, Servos s, const Joints& j, const Rest& r, const Room& room, int way);
WorstLoad worst_load(const BodyModel& m, Servos s, const Joints& j, const Rest& r);
// The same standing on all four feet under the shoulders at body height h (mm; STANCE's IK stand, a walk's
// stance): the load a walk starts from (the walker logs it at each start against hold_kgcm).
WorstLoad stance_load(const BodyModel& m, real h);
// A foot at (x, z) (mm, z down) under its shoulder as the leg's two joints (deg, as POSE and the board have them).
void leg_joints(const BodyModel& m, int leg, real x, real z, real* shoulder, real* knee);
// ... in whole degrees, a frame's; false: outside the leg's reach.
bool leg_degrees(const BodyModel& m, int leg, real x, real z, int* shoulder, int* knee);
// The other way: where the leg's joints (deg) put its foot.
void leg_foot(const BodyModel& m, int leg, real shoulder, real knee, real* x, real* z);
Joints stance_joints(const BodyModel& m, real h);  // that stand's joints
// TELEMETRY's pitch (nose DOWN +) and roll (right side up +) at rest r, degrees.
real telemetry_pitch(const BodyModel& m, const Rest& r);
real telemetry_roll(const BodyModel& m, const Rest& r);
// The same for any attitude, on his feet or not (the get-up, engine/pop.h): as the body's attitude.cpp
// reports it, the pitch reflected when he is upside down (on his back about +-180), the roll wrapped to
// -180..180; the IMU's offsets added before the reflection. On his feet: telemetry_pitch(), telemetry_roll().
void telemetry_any(const BodyModel& m, const Rest& r, real* pitch, real* roll);
// What a POSE key at rest r declares he stands on: what of the contacts can push (support_bits), where the
// wire carries the model's attitude there (telemetry_any within POSE's pitch +-90 and roll +-30 degrees: the
// board's reference). Past that (on his back, on a side, rolled far over: the key's attitude is cut to the
// wire's limit) the reference is not where he is, a foot on the floor would push him toward a wrong one, and
// the model says nothing can push: kNothingPushes. The predictor's (engine/predict.h) and the get-up's.
uint8_t support_at(const BodyModel& m, const Rest& r);
// A body orientation (Rest::R, for rest()'s `from`) whose up is what TELEMETRY's pitch and roll (degrees, as
// above) say; the heading free. rest() from it finds where he comes to rest lying there.
void orientation_of(real pitch, real roll, Rest* out);

// What a straight move in joint space does (the body's ease along it changes the timing, not the path).
// share_margin: the least support_margin() at the samples where he rests without a topple: how near the edge
// of what carries him the move takes him while it holds him (the rigid margin there can read near 0 where one
// of two supports takes over from the other, a foot lifting a hair as the tail lands; support_margin() counts
// both, as the load does). The one rule every move is judged by (engine/predict.h kEdgeMm): at least the
// centre of mass's uncertainty inside, else within what the model does not know he goes over that edge (the
// stand's first gather: 1.2 mm on the rigid model, rolled onto his back on the trick dynamics).
// The edge every move keeps (engine/predict.h, engine/rear.h): the centre of mass's uncertainty each way.
constexpr real kEdgeMm = kBuilt.loops.watch.com_uncertain_mm;
struct Along {
  real margin = 1e9f;    // the least margin
  // the least support_margin() where no topple moves him (above); where the rigid margin is kEdgeMm or more,
  // that (support_margin() is never less)
  real share_margin = 1e9f;
  real drop = 0;         // the largest single topple's drop
  uint32_t contacts = 0; // everything that touched
  real roll_max = 0;     // the largest |roll|
  real pitch_lo = 1e9f, pitch_hi = -1e9f;
  real load_hi = 0;      // the most any leg servo carries (worst_load), kg cm
  int load_joint = 0;    // ...which joint
  int samples = 0;       // of the load ...
  ServoLoad load;        // ... each counted as one second (load_over: the way taken in s seconds)
  void add(const Rest& r);
  void add_load(const WorstLoad& w);
  void load_over(real s, real times, ServoLoad* to) const {
    if (samples > 0) to->add(load, s * times / (real)samples);
  }
};
// From joints a to b, sampled every deg_per_sample degrees of the largest joint change (at least two
// samples), each rest from the one before (*cur in and out: the orientation carried). Adds to *along.
void follow(const BodyModel& m, Servos s, const Joints& a, const Joints& b, Rest* cur, Along* along,
            real deg_per_sample = 2);
// follow() a sample at a time (the planners do their work a slice per loop pass, engine/work.h): how many
// samples, and sample i of n (1..n).
int follow_samples(const BodyModel& m, Servos s, const Joints& a, const Joints& b, real deg_per_sample = 2);
void follow_sample(const BodyModel& m, Servos s, const Joints& a, const Joints& b, int i, int n, Rest* cur,
                   Along* along);

}  // namespace engine
}  // namespace kilo

#endif
