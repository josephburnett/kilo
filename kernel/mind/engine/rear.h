// rear: the rear-up as one continuous move made from the model (A1, KILO_REAR_UP):
// he sees something high up, gathers himself, rears up onto his hind feet with the tail as a prop, stretches
// up and bats at it, and comes down the way he went up, ending standing.
//
// The hind hips and knees open for as much height as the servos hold, sharing the load between them.
//
// The tail stays straight back (servo 0, kRearTail) the whole time: it is put down on the floor under him
// before any weight goes onto it and never swings across the floor. (A tail swung in from the side lands
// off centre and is dragged in: on the rigid model he stays level, 1.2 mm from the edge of what carries him,
// and on the trick dynamics he rolls over his left hind foot onto his back in every band.) With the tail
// centred nothing about the move depends on which side a negative tail angle swings it ([model.tail] sign,
// which is not measured).
//
// The frames (each pose found by a search on the model each time A1 is pressed; every move between them
// followed by the rest finder, engine/rest.h, a sample every 2 degrees of joint movement):
//   look     standing, the head comes up: he has seen it;
//   crouch   the rear comes down on all four feet, the hind feet under the knees,
//            the rear as low as that allows, the least load;
//   settle   the front legs push his chest up until the tail's tip is on the floor, centred under him, his
//            weight still on all four feet: the tail is placed, not loaded;
//   gather   quick: the hind hips and knees fold and the front legs reach straight down to the floor so that
//            his weight goes back over the triangle of the hind feet and the tail tip (the front feet still
//            touching): the centre of mass at least kRearSideMm inside that triangle once the paws lift;
//   rear     quick: the front paws fold up and the hind hips and knees open to the stand, held there;
//   stretch  both paws reach up and forward;
//   bat_l, bat_r  one paw swipes down and back up, then the other (each only where he still stands with it);
// and the way down, the way up backwards: lower (the paws reach down to the floor, the gather's pose), settle,
// crouch, STAND.
//
// The stand: every hind shoulder and knee angle (5 degree steps; the tail centred, the paws folded) whose
// rest is on the hind feet and the tail tip alone and that passes all of these:
//   - the centre of mass kRearSideMm inside the hind feet and the tail tip (along the body and across it), so
//     the tail tip carries his weight's share;
//   - nose up at most RearGoal.pitch_max (kRearPitchCap at most);
//   - every hind servo under hold_kgcm, each leg's as he stands leaned toward it (engine/rest.h leg_load: on
//     the hind feet and the tail tip alone he stood up to [model.correction] tripod_lean_deg off level, the
//     leg he leaned to carrying the more);
//   - room for the board's balance (body/src/core/stream.cpp tripod_leg) to take that lean back on either
//     side: each hind foot can be drawn up along the body by track_mm x sin(tripod_lean_deg) with its knee
//     and shoulder inside their limits and their servos' travel (Kilo's calibration). A hind knee folded
//     back near the end of its travel has none (the stand of shoulder 45, knee -110 leaves the left one
//     under a degree);
//   - the pitch watch (kRearPitchOverDeg past the stand) stops him before he goes over backward: he pitches
//     further than that about the tail tip before his centre of mass, kEdgeMm further back, is over it;
//   - the front paws kRearPawClearMm off the floor.
// Of those the one whose larger hind load (shoulder or knee) is the least, and of equal loads the one with the
// front paws highest: the stand the bones carry most of, the servos least likely to give way. The more upright
// the stand, the nearer the hips come over the feet and the less they carry, so the least-loaded stand is
// near the cap. When none passes the rear-up is refused ("no stand on the hind feet and the tail that the
// servos hold"). The gather: every hind pose whose rest with the paws folded is on the
// hind feet and the tail tip kRearSideMm inside, with the front legs (by the legs' own geometry, BodyModel::ik)
// reaching straight down to the floor under the front shoulders; tried by the least load once the paws fold,
// the first whose way from the settle and on to the stand passes the checks below.
//
// Checked on the model before he moves, the same for every move: only the feet and the tail tip touch the
// floor; no topple drops a point more than kDropMaxMm (the posture moves' limit: a rock onto a foot, not a
// fall); the centre of mass at least kEdgeMm inside what carries him wherever he rests (engine/predict.h:
// the one rule every move is judged by); the time any leg servo spends past hold_kgcm, over the whole trick
// as the player counts it, at most the model's hold_over_s (the servo gives way past it: the rule every move
// has); the front paws kRearPawClearMm off the floor on the stand; the head kRearHeadClearMm from the front
// legs; every joint inside what its servo reaches; every eased move long enough that its fastest moment stays
// inside the body's slew. Every stop's way down is followed too (Step::Stops).
//
// While it plays (tricks/model.h, the player): the nose up the model predicts along the path, and a stop when
// the measured leaves it by more than kRearTrackBandDeg (three readings in a row), rises faster than
// kRearRateMaxDps past the fastest rise the path itself plans, or passes the stand's by kRearPitchOverDeg;
// the roll past kRearRollMaxDeg. A stop before the settle is the straight line to STAND; from it on, the
// planned way down.
//
// The tail as a support, honestly: at servo 0 the floor's push on its tip goes through the servo's shaft
// ([model.tail] servo_kgcm), so the model has the tail servo holding next to nothing however much the tip
// carries (RearStand::tail_kgcm); what the tail's plastic and its mount take is not measured. The tip's share
// is engine/rest.h leg_load's (the tail half as stiff as a foot: an ESTIMATE).
//
// Made a slice at a time (engine/work.h): ask(), then plan() once a loop pass until Ready.
#ifndef KILO_MIND_ENGINE_REAR_H
#define KILO_MIND_ENGINE_REAR_H
#include <stdint.h>
#include "engine/posture.h"
#include "engine/predict.h"
#include "engine/rest.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

// The steepest stand (TELEMETRY nose up, the model's): the body's fall reflex on the tripod ([fall]
// tripod_pitch_deg) less the pitch watch past the stand (kRearPitchOverDeg) and kRearFallRoomDeg, so that the
// watch stops him before the reflex would. On Kilo the stand stood 4 deg under the model's (the legs' give)
// and the rise passed it by under 1 deg (the stand's three recorded plays). kRearFallRoomDeg: the watch
// stops on its second reading past its limit (TELEMETRY's 25 a second), the reflex on its sixth sample past
// its own (50 a second); 5 deg more is 55 ms at the rate watch's limit (kRearRateMaxDps), a margin chosen,
// not measured.
constexpr real kRearPitchOverDeg = 10, kRearFallRoomDeg = 5;
constexpr real kRearPitchCap = (real)KILO_FALL_TRIPOD_PITCH_DEG - kRearPitchOverDeg - kRearFallRoomDeg;
constexpr real kRearMinTop = 35;         // a stand lower than this is refused
constexpr real kRearTail = 0;            // the tail straight back, centred under him, in every frame
constexpr real kRearTuck[2] = {-15, 0};  // the paws folded up in front (shoulder, knee)
// "crouch": each hind foot at most this far (along the floor, either way) from under its knee: the shin
// upright, as a sitting animal's
constexpr real kRearShankMm = 5;
// The centre of mass inside the hind feet and the tail tip on the stand and the gather: 12 (at 8 the stand of
// shoulder 15, knee -60 had 9 mm; with the centre of mass 10 mm lower, the dynamics' com_dz-10 band, it sat
// 54.6 nose up on the hind feet alone, the tail tip under 5 g: at the forward edge; at 57 nose up 10 mm
// lower is 8 mm further forward, at 70 9.4)
constexpr real kRearSideMm = 12;
constexpr real kRearPawClearMm = 15, kRearHeadClearMm = 3;
constexpr real kRearStopRiseDeg = 4;
constexpr real kRearSlowDps = 60;        // the largest joint's speed on all four feet, at tempo 1
constexpr real kRearQuickDps = 450;      // ...while the hind legs carry more than they hold (gather, rear)
// ...and "lower", off the stand onto the front feet: slower, so that he does not pitch onto them (on the
// dynamics at 450, with a grippy floor, mu 1.0, the hind feet caught and he came down nose first to +4.6;
// from the stand near 70 nose up at 200, with the centre of mass 10 mm higher, the dynamics' com_dz+10
// band, the hind feet left the floor and he came down nose first to -4)
constexpr real kRearLowerDps = 180;
// Every eased move is at least long enough that its fastest moment (pi/2 x the mean speed, the cosine ease)
// stays inside the body's safety slew (BodyModel::slew_deg_per_tick): a quick move that asks a knee
// for 13 deg a tick at the middle is cut to 10 by the body, so the move runs later than its plan.
// The path band: 12 (a recorded play ran 8 deg ahead of its path; sinking back, the failure the band
// is for, goes 20 below).
constexpr real kRearTrackBandDeg = 12, kRearRateMaxDps = 90, kRearRollMaxDeg = 9;
constexpr real kRearReach[2] = {-50, 10};  // the stretch: a front leg forward and up, opened
constexpr int kRearStopTicks = 90;
constexpr int kRearTopHoldTicks = 50;
constexpr real kRearTempoMin = (real)0.5, kRearTempoMax = 2;

struct RearGoal {
  real tempo = 1;               // kRearTempoMin..Max: 2 twice as quick (the quick moves stay as quick)
  real pitch_max = kRearPitchCap;  // the stand's nose up at most (kRearMinTop..kRearPitchCap)
  bool paw = true;              // the stretch and the bats
};

// The tripod's statics (both hind legs alike: the right one's angles): the hind feet and the tail tip on
// the floor, nothing else. A model tool for the
// recordings of boots 20 and 21 (engine-judge --tripod, mind/tests/test_engine_rear.py).
struct Tripod {
  bool ok = false;
  real pitch = 0;                    // body nose up, degrees
  real hip_h = 0;                    // the hind axles above the floor
  real foot_x = 0, com_x = 0, tail_x = 0;  // ahead of the hind axles, along the floor
  real feet_g = 0, tail_g = 0;       // on both hind feet together, on the tail tip
  real sh_kgcm = 0, kn_kgcm = 0;     // each hind shoulder's and knee's servo
  real fwd_mm = 0, back_mm = 0;      // the centre of mass behind the feet, ahead of the tail tip
  real paw_mm = 0, nose_mm = 0;      // the front paws (feet and knees), the muzzle, above the floor
  real given_pitch = 0;              // the pitch with the hind servos giving under those loads (below)
};
// The legs give under load ([model.correction] sag_deg_per_kg_cm): each hind servo by sag x its load, the
// way that lowers the hips. given_pitch is the tripod's pitch then.
constexpr real kRearSagDegPerKgcm = (real)KILO_MODEL_CORRECTION_SAG_DEG_PER_KG_CM;
Tripod tripod(const BodyModel& m, const Joints& j);
// The lean (degrees, at most 20) the board's balance on the tripod can take back on pose j: how far it can
// draw the raised side's hind foot up (track_mm x sin of it) before that leg's knee or shoulder reaches its
// limit or the end of its servo's travel, the hind leg with the less room. The stand keeps at least
// [model.correction] tripod_lean_deg (Rear::stand_ok).
real tripod_room_deg(const BodyModel& m, const Joints& j);

// Where the rest finder has him on the stand, on his hind feet and the tail tip, and what carries him there;
// and the gather's and the settle's.
struct RearStand {
  real pitch = 0;               // TELEMETRY nose up
  real margin = 0;              // the centre of mass inside the hind feet and the tail tip, mm
  real sh_kgcm = 0, kn_kgcm = 0;  // each hind shoulder's and knee's servo
  real tail_kgcm = 0;           // the tail's servo: the tip's push about its axis
  real tail_g = 0;              // what the tail tip carries, g
  real paw_mm = 0;              // the front paws' height above the floor (folded)
  real reach_mm = 0;            // ...stretched up (0: no stretch)
  real nose_mm = 0;             // the muzzle's height above the floor
  real hip_mm = 0;              // the hind shoulder axles above the floor
  real room_deg = 0;            // the lean the board's balance can take back (the hind leg with the less room)
  real room_kn_deg = 0;         // ...how far a hind knee moves to take back tripod_lean_deg (the more of the two)
  real back_deg = 0;            // how far past the stand he pitches nose up before he goes over backward
  real sh = 0, kn = 0;          // the hind legs' angles there
  real gather_sh = 0, gather_kn = 0;  // the gather pose's hind legs
  real gather_pitch = 0;        // TELEMETRY nose up at the gather
  real gather_margin = 0;       // the centre of mass inside the hind feet and the tail tip there, the paws up
  real gather_kgcm = 0;         // the most a hind servo carries there with the paws up (before the rise)
  real settle_pitch = 0;        // TELEMETRY nose up at the settle (the tail put down)
};

class Rear {
 public:
  static constexpr int kMaxFrames = tricks::kMaxFrames;
  PlanState ask(const BodyModel& m, const RearGoal& g);
  PlanState plan(const BodyModel& m, uint32_t steps);
  PlanState state() const { return state_; }
  bool build(const BodyModel& m, const RearGoal& g);  // all at once (tools, tests)

  const tricks::Trick& trick() const { return trick_; }
  const char* why() const { return why_; }
  const RearStand& stand() const { return stand_; }
  int top_frame() const { return top_frame_; }        // "rear": onto the stand, held
  int down_frame() const { return down_frame_; }      // "lower": the way down's first
  real crouch_pitch() const { return crouch_pitch_; } // TELEMETRY nose up on "crouch"
  // Each hind foot ahead (+) of its knee along the floor at the crouch's rest, mm, and its servo loads.
  real crouch_shank_mm() const { return crouch_shank_; }
  real crouch_sh_kgcm() const { return crouch_sh_; }
  real crouch_kn_kgcm() const { return crouch_kn_; }
  // The fastest nose-up rise the path plans in the watched frames (the cosine ease's peak), deg/s.
  real rate_plan() const { return rate_plan_; }
  // The least Along::share_margin along the whole move (mm) and where; the largest topple (mm) and where.
  real edge() const { return edge_; }
  const char* edge_where() const { return frame_names_[edge_at_]; }
  real drop() const { return drop_; }
  const char* drop_where() const { return frame_names_[drop_at_]; }
  real stop_margin() const { return stop_margin_; }     // the least on any stop's way down
  const char* stop_where() const { return frame_names_[stop_at_]; }
  real stop_drop() const { return stop_drop_; }         // the largest topple on a stop's way down, mm
  uint8_t landing(int i) const { return land_[i]; }
  bool pawed() const { return pawed_; }
  const char* frame_name(int i) const { return frame_names_[i]; }
  real predicted(int i) const { return (real)track_[i] / 16; }  // TELEMETRY nose up at frame i's end
  const Joints& pose(int i) const { return poses_[i]; }
  // The servo loads the model predicts: the most any leg servo carries along the whole move (kg cm), which
  // joint (canonical index), in which frame; the seconds past hold_kgcm on the way up (to the stand's end),
  // on the way down, and in all (the rule: at most hold_over_s); and frame i's most.
  real load_peak() const { return load_peak_; }
  int load_joint() const { return load_joint_; }
  const char* load_where() const { return frame_names_[load_at_]; }
  real over_up_s() const { return over_s_[0]; }
  real over_down_s() const { return over_s_[1]; }
  real over_s() const { return over_s_[0] + over_s_[1]; }
  real frame_load(int i) const { return frame_load_[i]; }

 private:
  enum class Step : uint8_t { Crouch, Settle, SettlePath, Stand, Gather, GatherPath, Path, Stops };
  struct Cand {
    Joints j;
    Rest r;
    real score;
  };
  static constexpr int kKeep = 8;
  Cand cand_[kKeep] = {}, stands_[kKeep] = {};  // the settles or the gathers; the stands
  int n_cand_ = 0, n_stand_ = 0, ci_ = 0;
  static void keep(Cand* list, int* n, const Cand& c);  // into list by the least score (the kKeep best)
  PlanState fail(const char* why);
  PlanState fail_at(const char* why, int frame, real value);
  char why_buf_[112] = {};
  bool stand_ok(const BodyModel& m, const Joints& j, const Rest& r, RearStand* out) const;
  bool front_down(const BodyModel& m, const Joints& tucked, const Rest& r, Joints* out) const;
  void add(const char* name, const Joints& j, int dur, int hold, uint8_t flags);
  int move_ticks(const Joints& a, const Joints& b, real dps, int least) const;
  void frames();
  void finish();
  // a move followed a sample at a time from a to b (cur_ the rest it starts from); true once done (along_ and
  // cur_ hold the outcome)
  bool follow_step(const BodyModel& m, const Joints& a, const Joints& b);
  bool moved_ok(uint32_t may) const;  // along_: only `may` touched, no fall, never near an edge

  PlanState state_ = PlanState::None;
  Step step_ = Step::Crouch;
  RearGoal g_;
  const BodyModel* m_ = nullptr;
  int gi_ = 0;                // the searches' next grid point
  int seg_ = 0;               // a candidate's path check: which move
  // the crouch search's best: its pose, rest and loads
  Joints crouch_ = {};
  Rest crouch_rest_ = {};
  bool have_crouch_ = false;
  real crouch_pitch_ = 0, crouch_shank_ = 0, crouch_load_ = 0, crouch_sh_ = 0, crouch_kn_ = 0, rate_plan_ = 0;
  // the stand, the settle and the gather
  Joints stand_j_ = {}, settle_j_ = {}, gather_j_ = {};
  Rest stand_rest_ = {}, settle_rest_ = {}, gather_rest_ = {};
  bool have_stand_ = false;
  real stand_bin_ = 0, stand_load_ = 0;
  RearStand stand_ = {};
  // the frames as they are made
  int n_ = 0, top_frame_ = 0, down_frame_ = 0, settle_frame_ = 0;
  Joints poses_[kMaxFrames] = {};
  tricks::Keyframe kf_[kMaxFrames] = {};
  int16_t track_[kMaxFrames] = {};
  const char* frame_names_[kMaxFrames] = {};
  // the checks a sample at a time
  int fi_ = 0, si_ = 0, sn_ = 0;
  Rest cur_ = {};
  Rest rests_[kMaxFrames] = {};  // where the rest finder has him at each frame's end
  Along along_;
  real edge_ = 0, stop_margin_ = 0, stop_drop_ = 0, drop_ = 0;
  int edge_at_ = 0, drop_at_ = 0, stop_at_ = 0;
  uint8_t land_[kMaxFrames] = {};
  real load_peak_ = 0, over_s_[2] = {};
  int load_joint_ = 0, load_at_ = 0;
  real frame_load_[kMaxFrames] = {};
  bool pawed_ = false;
  Joints end_ = {};   // STAND's joints, where he ends
  tricks::Trick trick_ = {};
  const char* why_ = nullptr;
};

}  // namespace engine
}  // namespace kilo

#endif
