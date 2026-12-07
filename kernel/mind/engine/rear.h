// rear: the rear-up as one continuous move made from the model (docs/rear-up-trick.md; A1, KILO_REAR_UP):
// he sees something high up, gathers himself, rears up onto his hind feet with the tail as a prop, stretches
// up and bats at it, and comes down the way he went up, ending standing.
//
// The owner after boot 27 (2026-12-06): "the rear up trick does well, but he sits on his haunches. He should
// try to stand up after that! Rotate his rear hips and knees to get as much height as possible, and move the
// tail in to support. The whole point is that he sees something he wants high up, gathers himself and reaches
// up and stretches out to bat at it!"; and on the servos: "that's the idea behind using the knees and hips. To
// spread out the load."
//
// The tail stays straight back (servo 0, kRearTail) the whole time: it is put down on the floor under him
// before any weight goes onto it and never swings across the floor. The first stand (2026-12-06, not played)
// sat up on the haunches with the tail far aside and then swung it in under him as the hind legs folded: its
// tip landed off to one side and was dragged in; on the rigid model he stayed level, but 1.2 mm from the edge
// of what carried him, and on the trick dynamics he rolled over his left hind foot onto his back in every
// band. With the tail centred nothing about the move depends on which side a negative tail angle swings it
// ([model.tail] sign, which the owner's report contradicts).
//
// The frames (each pose found by a search on the model each time A1 is pressed; every move between them
// followed by the rest finder, engine/rest.h, a sample every 2 degrees of joint movement):
//   look     standing, the head comes up: he has seen it;
//   crouch   the rear comes down on all four feet, the hind feet under the knees (the owner after boot 25),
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
// rest is on the hind feet and the tail tip alone, the centre of mass kRearSideMm inside, nose up at most
// RearGoal.pitch_max, every hind servo under hold_kgcm: the highest by the front paws (to kRearHeightBinMm),
// and of those the one whose larger hind load (shoulder or knee) is the least: the hip and the knee share the
// load as evenly as that height allows. The gather: every hind pose whose rest with the paws folded is on the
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

constexpr real kRearPitchCap = 60;       // never higher (TELEMETRY nose up; the body's fall detector: 75)
constexpr real kRearMinTop = 35;         // a stand lower than this is refused
// The stand's nose up at most this (TELEMETRY; under kRearPitchCap by the rise's overshoot on the model)
constexpr real kRearStandPitchMax = 57;
constexpr real kRearTail = 0;            // the tail straight back, centred under him, in every frame
constexpr real kRearTuck[2] = {-15, 0};  // the paws folded up in front (shoulder, knee)
// "crouch": each hind foot at most this far (along the floor, either way) from under its knee: the shin
// upright, as a sitting animal's (the owner after boot 25: "directly under the knees")
constexpr real kRearShankMm = 5;
// The centre of mass inside the hind feet and the tail tip on the stand and the gather: 12 (at 8 the stand of
// shoulder 15, knee -60 had 9 mm; with the centre of mass 10 mm lower, the dynamics' com_dz-10 band, it sat
// 54.6 nose up on the hind feet alone, the tail tip under 5 g: at the forward edge; at 57 nose up 10 mm
// lower is 8 mm further forward)
constexpr real kRearSideMm = 12;
constexpr real kRearPawClearMm = 15, kRearHeadClearMm = 3;
constexpr real kRearStopRiseDeg = 4;
constexpr real kRearSlowDps = 60;        // the largest joint's speed on all four feet, at tempo 1
constexpr real kRearQuickDps = 450;      // ...while the hind legs carry more than they hold (gather, rear)
// ...and "lower", off the stand onto the front feet: slower, so that he does not pitch onto them (on the
// dynamics at 450, with a grippy floor, mu 1.0, the hind feet caught and he came down nose first to +4.6)
constexpr real kRearLowerDps = 225;
// Every eased move is at least long enough that its fastest moment (pi/2 x the mean speed, the cosine ease)
// stays inside the body's safety slew (BodyModel::slew_deg_per_tick): boot 22's quick moves asked the front
// knees for 13 deg a tick at the middle; the body cut them to 10, so the move ran later than its plan.
// The path band: 12 (boot 22 came out of "tall" 8 deg ahead of the path; sinking back, the failure the band
// is for, goes 20 below).
constexpr real kRearTrackBandDeg = 12, kRearRateMaxDps = 90, kRearPitchOverDeg = 10, kRearRollMaxDeg = 9;
constexpr real kRearReach[2] = {-50, 10};  // the stretch: a front leg forward and up, opened
constexpr int kRearStopTicks = 90;
constexpr int kRearTopHoldTicks = 50;
constexpr real kRearTempoMin = (real)0.5, kRearTempoMax = 2;
constexpr real kRearHeightBinMm = 5;

struct RearGoal {
  real tempo = 1;               // kRearTempoMin..Max: 2 twice as quick (the quick moves stay as quick)
  real pitch_max = kRearStandPitchMax;  // the stand's nose up at most (kRearMinTop..kRearPitchCap)
  bool paw = true;              // the stretch and the bats
};

// The tripod's statics (both hind legs alike: the right one's angles): the hind feet and the tail tip on
// the floor, nothing else. The design of 2026-12-01 stood on it; it stays as a model tool for the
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
