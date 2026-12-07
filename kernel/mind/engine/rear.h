// rear: the rear-up as one continuous move made from the model (docs/rear-up-trick.md; A1, KILO_REAR_UP).
//
// Kilo sits up like a cat: he crouches with his hind feet under his knees, pushes his chest up with his
// front legs, folds his front paws up and settles back onto his haunches (the underside's rear corners, and
// the hind shoulder servos' housings, the model's hip balls), his hind feet in front of them, the tail swung
// far aside and off the floor, as high as the model says his servos can hold; he holds there looking around
// (and pawing the air once if the margin allows) and comes down the way he went up, ending sitting. One
// smooth move (the owner, 2026-12-01: "see if you can do it without stages").
//
// Boot 25 (2026-12-04, docs/rear-up-trick-results.md): the owner: "the rear feet start too far back. Should
// be directly under the knees." The crouch had the hind knees folded to 45 with the shins nearly flat on
// the floor, the feet 50 mm behind the knees; in "tall" they ended 30 mm in front of them, so the feet
// swung some 90 mm forward under him while the front legs pushed him up. Now the crouch is found by a search
// too: the hind feet under the knees (kRearShankMm along the floor), the rear as low as that allows, the
// least load; "tall" is found from the crouch's rest. And the model was wrong at the rear: the plays sat
// 13 deg further back in "tall" and 8 at the top than the rest finder had them; the haunches are 24 mm
// higher than the battery's underside ([model.outline] haunch_z_mm), and what he sits on in "tall" is then
// the hind shoulder servos' housings ([model.outline] hip_r_mm), allowed here (kRearSet).
//
// Why this way and not the design of 2026-12-01 (boot 21: the hind legs gave way in every play; docs/rear-
// up-trick-results.md): a hind shoulder servo holds the body's weight times how far its centre of mass is
// in front of the hip, whatever the legs do, once nothing in front of the hips carries him (the moment of
// his weight about the hips; anything behind them, the tail or the haunches, only adds to it). That is
// small only when the body is pitched up so that the centre of mass is nearly over the hips. The old
// design lifted him with the hind legs from 11 degrees nose up, the hind feet 80 to 90 mm in front of the
// hips: each hind shoulder at 1.3 to 1.4 kg cm for two seconds. So now the front legs carry him as high as
// they reach (the sit, then "tall", about 30 degrees), and the hind legs take him only from there, quickly,
// to where they hold less than the model's hold_kgcm.
//
// The frames (the hind legs of the crouch, "tall" and the top found by a search on the model each time A1
// is pressed):
//   look    standing, the head comes up;
//   crouch  the rear comes down on all four feet, the hind feet under the knees (the search: kRearShankMm,
//           the lowest rear, the least load); the tail swings far aside (kRearTail);
//   tall    the front legs straighten and push the chest up; he sits back onto his rear (the haunches or
//           the hind servos' housings), the front feet still carrying kRearTallFrontShare, the fall back
//           onto the rear at most kRearRockMm (the least loaded such: candidates checked a sample at a time);
//   up      quick: the front paws fold up and the hind legs open to the top: the highest rest (up to
//           RearGoal.pitch_max) on his rear and hind feet where every leg servo holds at most hold_kgcm and
//           that "up" gets him to on his rear alone without a topple, held; look_l, look_r, look (the head
//           turns), paw, unpaw (the left paw bats once) if the margin allows.
// The way down: down (the hind legs back to tall's, the paws still up), drop (the front feet back on the
// floor, tall), sit (SIT).
//
// Checked on the model before he moves (the rest finder, engine/rest.h, a sample every 2 degrees of every
// move, and the servo loads, worst_load()): only the feet, knees, haunches, belly, hind servos' housings and
// tail touch; the
// centre of mass kRearSideMm inside what carries him at the top; no leg servo past kRearPeakFrac x
// hold_kgcm anywhere; the time any servo spends past hold_kgcm, summed over the move up (and again over the
// way down), at most kRearOverShare x hold_over_s; the front paws kRearPawClearMm off the floor at the top;
// the head kRearHeadClearMm from the front legs; every joint inside what its servo reaches; the tail tip
// kRearTailClearMm off the floor at every sample from the crouch on (and on every stop's way down). Every stop's
// way down is followed the same way: it may never pitch the nose up more than kRearStopRiseDeg past where
// it starts or SIT's.
//
// While it plays (tricks/model.h, the player): the nose up the model predicts along the path, and a stop
// when the measured leaves it by more than kRearTrackBandDeg (three readings in a row), rises faster than
// kRearRateMaxDps past the fastest rise the path itself plans (the cosine ease's peak of the quickest watched
// move: "up" rises 14 deg in 0.28 s, 80 deg/s at its peak by plan), or passes the top's by
// kRearPitchOverDeg; the roll past kRearRollMaxDeg. A stop before the paws fold is the straight line to SIT;
// after, the planned way down.
//
// The stand (2026-12-06, the owner after boot 27: "he sits on his haunches. He should try to stand up after
// that! Rotate his rear hips and knees to get as much height as possible, and move the tail in to support.
// The whole point is that he sees something he wants high up, gathers himself and reaches up and stretches
// out to bat at it!"; and "that's the idea behind using the knees and hips. To spread out the load."): from
// the top on his haunches he gathers (the tail swings in, straight back under him, kRearPropTail, while the
// hind legs fold to the gather pose: the haunches leave the floor and he is on his hind feet and the tail
// tip), rises (the hind hips and knees open to the stand), and there, on the hind feet and the tail tip
// alone, looks round and bats the air with one paw and then the other. The stand is found by a search on
// the model: every hind shoulder and knee angle (the tail centred, the paws up) whose rest is on the hind
// feet and the tail tip alone, the centre of mass kRearSideMm inside, nose up at most kRearStandPitchMax,
// every hind servo under hold_kgcm; the highest by the front paws' height (to kRearHeightBinMm), and of
// those the one whose largest hind servo load (shoulder or knee) is the least: the hip and the knee share
// the load as evenly as that height allows. The gather pose is the first (in kGatherSh/Kn order) whose two
// moves keep him on his rear (hind feet, haunches, hind servos, tail), topple him at most kRearRockMm, roll
// him at most kRearRollGatherDeg and load no servo past kRearPeakFrac x hold_kgcm. The way down is the way
// up backwards: the gather pose, the top on the haunches (the tail out aside again), tall, SIT, the last
// at the slow pace and held, so that the trick ends where the model has him (boot 27: it ended 15 deg above
// the model and the body's own SIT then dropped him from 56.6 to 27.2 deg in 10 ticks).
//
// The tail as a support, honestly: at servo 0 the floor's push on its tip goes through the servo's shaft
// ([model.tail] servo_kgcm), so the model has the tail servo holding next to nothing however much the tip
// carries (RearStand::tail_kgcm, the push's moment about the servo's axis); what the tail's plastic and its
// mount take is not measured. The tail's sign ([model.tail] sign, contradicted by the owner) does not
// matter at 0. The tail's push is shared with the hind feet as engine/rest.h leg_load shares it (the tail
// half as stiff as a foot: an ESTIMATE).
//
// Made a slice at a time (engine/work.h): ask(), then plan() once a loop pass until Ready.
#ifndef KILO_MIND_ENGINE_REAR_H
#define KILO_MIND_ENGINE_REAR_H
#include <stdint.h>
#include "engine/posture.h"
#include "engine/rest.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr real kRearPitchCap = 60;       // never higher (TELEMETRY nose up; the body's fall detector: 75)
constexpr real kRearMinTop = 35;         // a top lower than this is refused
// The top asked by default: with the tail off the floor the servos would hold him as high as 58 (the model),
// but boot 22 rocked 8 deg further back than the model in "tall": kept lower, at the least height whose way
// down still passes the load checks. Boot 25's third play sat still at +59.6 (the corrected model: +59.8):
// kept at 52 until a play shows the new move holds.
constexpr real kRearTopDeg = 52;
// The tail from the crouch on: swung far aside, its tip well off the floor in every pose of the move. Boot 22
// (2026-12-02, docs/rear-up-trick-results.md): with it aside as SIT has it (-60), both plays rolled right
// (-12.6 and -13.6 deg) the moment he rocked back onto his rear in "tall", 8 deg further back than the model's
// haunches allowed; the trick dynamics reproduce that roll only with the tip on the floor on his LEFT (it
// props up one side behind him). The owner, 2026-12-04: sitting (-60), his tail tip lies on HIS LEFT, which
// is that side (a report; [model.tail] sign still says +1, which it contradicts: protocol/spec.toml); and
// boot 25 put the rear corners 24 mm higher than they were ([model.outline] haunch_z_mm). So the tail is kept
// off the floor, a little further aside than boot 25's -90 (kRearTailClearMm, checked along every move on the corrected model) instead of being one more support on
// one side: the tail's tip on the floor on his left is what tipped him.
constexpr real kRearTail = -100;
constexpr real kRearTailClearMm = 25;  // the tail tip above the floor everywhere (boot 22: the rear went ~15 mm lower than the model's)
constexpr real kRearTallFront[2] = {35, 85};  // "tall": the front legs straight down, pushing the chest up
constexpr real kRearTuck[2] = {-15, 0};     // the paws folded up in front (shoulder, knee)
// "tall": the move to it from the crouch may topple him back onto his rear at most this far (the rest finder's
// drop, mm). From the crouch, the hind feet under the knees, no "tall" gets him onto his rear without a fall
// on the corrected model (every one tried: 21 mm and more); boot 25's fall (from the old crouch, 15 mm by
// the model of then) came at 170 to 230 deg/s and he took it without harm. So the least loaded "tall" whose
// fall is at most this.
constexpr real kRearRockMm = 25;
constexpr real kRearTallFrontShare = (real)0.2;  // on "tall" the front feet carry at least this share
// "crouch": each hind foot at most this far (along the floor, either way) from under its knee: the shin
// upright, as a sitting animal's (the owner after boot 25: "directly under the knees"; boot 25's crouch had
// them 50 mm behind)
constexpr real kRearShankMm = 5;
constexpr real kRearSideMm = 8;          // the centre of mass inside what carries him, at the top
constexpr real kRearPeakFrac = (real)1.35;    // no leg servo past this x hold_kgcm, anywhere
constexpr real kRearOverShare = (real)0.3;    // ...and past hold_kgcm for at most this x hold_over_s
constexpr real kRearPawClearMm = 15, kRearHeadClearMm = 3;
constexpr real kRearStopRiseDeg = 4;
constexpr real kRearSlowDps = 60;        // the largest joint's speed while the front feet carry him, at tempo 1
constexpr real kRearMidDps = 150;       // ...between crouch and tall, where he rocks onto his haunches
constexpr real kRearQuickDps = 450;      // ...and while the hind legs carry more than they hold (up, down)
// Every eased move is at least long enough that its fastest moment (pi/2 x the mean speed, the cosine ease)
// stays inside the body's safety slew (BodyModel::slew_deg_per_tick): boot 22's "up" and "down" asked the
// front knees for 85 deg in 10 ticks, 13 deg a tick at the middle; the body cut them to 10 (TELEMETRY.limited
// on both front legs), so the quick move ran later than its plan.
// the path band: 12 (boot 22 came out of "tall" 8 deg ahead of the path, the dynamics with its rear 10.4;
// sinking back, the failure the band is for, goes 20 below)
constexpr real kRearTrackBandDeg = 12, kRearRateMaxDps = 90, kRearPitchOverDeg = 10, kRearRollMaxDeg = 9;
// Boot 25's third play: the nose rose at 128 deg/s in "up" (the plan: 21.8 deg in 0.28 s, its peak 122)
// and he then sat still at the top for a second: the rise the plan asks for is not going over backward.
// The rate guard is kRearRateMaxDps past the path's own fastest planned rise (rate_plan()).
constexpr int kRearLookPan = 25;
constexpr real kRearPawShoulder = -50, kRearPawKnee = 10;  // the bat: the left front leg forward and open
constexpr int kRearStopTicks = 90;
constexpr int kRearTopHoldTicks = 50;
constexpr real kRearTempoMin = (real)0.5, kRearTempoMax = 2;
// The stand (above): the tail straight back, under him; nose up at most this at the stand (TELEMETRY; under
// kRearPitchCap by the rise's overshoot on the model, 2.3 deg); the height compared to this; the most roll
// on the gather; the top on the haunches held this long on the way (ticks, tempo 1).
constexpr real kRearPropTail = 0;
constexpr real kRearStandPitchMax = 57;
constexpr real kRearHeightBinMm = 5;
constexpr real kRearRollGatherDeg = 2;
constexpr int kRearHaunchHoldTicks = 10;

struct RearGoal {
  real tempo = 1;               // kRearTempoMin..Max: 2 twice as quick (the quick moves stay as quick)
  real pitch_max = kRearTopDeg;
  bool look = true, paw = true;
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

// Where the rest finder has him at the stand, on his hind feet and the tail tip, and what carries him there.
struct RearStand {
  real pitch = 0;               // TELEMETRY nose up
  real margin = 0;              // the centre of mass inside the hind feet and the tail tip, mm
  real sh_kgcm = 0, kn_kgcm = 0;  // each hind shoulder's and knee's servo
  real tail_kgcm = 0;           // the tail's servo: the tip's push about its axis
  real tail_g = 0;              // what the tail tip carries, g
  real paw_mm = 0;              // the front paws' height above the floor
  real paw_gain_mm = 0;         // ...above where they are at the top on the haunches
  real hip_mm = 0;              // the hind shoulder axles above the floor
  real sh = 0, kn = 0;          // the hind legs' angles there
  real gather_sh = 0, gather_kn = 0;  // the gather pose's
  real gather_pitch = 0;        // TELEMETRY nose up at the gather pose (he leans forward onto it)
  real tail_in = 0;             // the tail on the haunches before the gather: swung in as far as its tip stays kRearTailClearMm off the floor
  real gather_peak = 0;         // the most any leg servo carries on the gather and the rise, kg cm
};

// Where the rest finder has him at the top, and what his servos carry there.
struct RearTop {
  real pitch = 0;          // TELEMETRY nose up
  real margin = 0;         // the centre of mass inside what carries him, mm
  real sh_kgcm = 0, kn_kgcm = 0;  // each hind shoulder's and knee's servo
  real paw_mm = 0;         // the front paws and knees above the floor
  uint32_t contacts = 0;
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
  const RearTop& top() const { return top_; }          // on the haunches
  const RearStand& stand() const { return stand_; }    // on the hind feet and the tail: the highest
  bool standing() const { return standing_; }          // the stand is the top (else the haunches: why_no_stand())
  const char* why_no_stand() const { return stand_why_; }
  int haunch_frame() const { return haunch_frame_; }  // "up": on the haunches
  int top_frame() const { return top_frame_; }        // "rise": the stand
  real tall_pitch() const { return tall_pitch_; }     // TELEMETRY nose up on "tall"
  real crouch_pitch() const { return crouch_pitch_; } // ...on "crouch"
  // Each hind foot ahead (+) of its knee along the floor at the crouch's and tall's rests, mm.
  real crouch_shank_mm() const { return crouch_shank_; }
  real tall_shank_mm() const { return tall_shank_; }
  // The servo loads at the crouch and at tall (each hind shoulder's, each hind knee's), kg cm.
  real crouch_sh_kgcm() const { return crouch_sh_; }
  real crouch_kn_kgcm() const { return crouch_kn_; }
  real tall_sh_kgcm() const { return tall_sh_; }
  real tall_kn_kgcm() const { return tall_kn_; }
  // The fastest nose-up rise the path plans in the watched frames (the cosine ease's peak), deg/s.
  real rate_plan() const { return rate_plan_; }
  real margin() const { return margin_; }               // the least along the whole move, mm
  const char* margin_where() const { return frame_names_[margin_at_]; }
  real stop_margin() const { return stop_margin_; }     // the least on any stop's way down
  const char* stop_where() const { return frame_names_[stop_at_]; }
  uint8_t landing(int i) const { return land_[i]; }
  real stop_drop() const { return stop_drop_; }  // the largest topple on a stop's way down (quasi-static), mm
  const char* drop_where() const { return frame_names_[drop_at_]; }
  bool pawed() const { return pawed_; }
  const char* frame_name(int i) const { return frame_names_[i]; }
  real predicted(int i) const { return (real)track_[i] / 16; }  // TELEMETRY nose up at frame i's end
  const Joints& pose(int i) const { return poses_[i]; }
  // The servo loads the model predicts: the most any leg servo carries along the whole move (kg cm), which
  // joint (canonical index), in which frame; the seconds past hold_kgcm on the way up and on the way down;
  // and frame i's most.
  real load_peak() const { return load_peak_; }
  int load_joint() const { return load_joint_; }
  const char* load_where() const { return frame_names_[load_at_]; }
  real over_up_s() const { return over_s_[0]; }
  real over_down_s() const { return over_s_[1]; }
  real frame_load(int i) const { return frame_load_[i]; }
  // The largest single topple on the way up (the rest finder's drop, mm) and in which frame: the rock back
  // onto the haunches in "tall" is one (the centre of mass passes behind the hind feet before the haunches
  // reach the floor; boot 22: it came at 170 deg/s and went 8 deg past the model's pitch).
  real up_drop() const { return up_drop_; }
  const char* up_drop_where() const { return frame_names_[up_drop_at_]; }
  // The largest topple on the way down (mm) and where: the rock forward off the haunches onto the front feet
  // at the end ("sit"; boot 27 showed it: 56.6 to 27.2 deg in 10 ticks).
  real down_drop() const { return down_drop_; }
  const char* down_drop_where() const { return frame_names_[down_drop_at_]; }
  // The tail tip's least height above the floor along every move and every stop's way down, mm.
  real tail_clear() const { return tail_clear_; }

 private:
  enum class Step : uint8_t { Crouch, Tall, TallRock, Top, TopPath, Stand, Gather, Path, Stops };
  struct TallCand {
    Joints j;
    Rest r, rt;  // tall's rest from the crouch, and with the paws folded
    real load, pitch;
  };
  static constexpr int kTallKeep = 16;
  TallCand cand_[kTallKeep] = {};
  int n_cand_ = 0, ci_ = 0;
  real rock_best_ = 0;
  PlanState fail(const char* why);
  PlanState fail_at(const char* why, int frame, real value);
  char why_buf_[112] = {};
  Joints tucked(const Joints& hind) const;
  bool rear_only(uint32_t contacts) const;
  void add(const char* name, const Joints& j, int dur, int hold, uint8_t flags);
  int move_ticks(const Joints& a, const Joints& b, real dps, int least) const;
  void frames();
  void finish();

  PlanState state_ = PlanState::None;
  Step step_ = Step::Crouch;
  RearGoal g_;
  const BodyModel* m_ = nullptr;
  int gi_ = 0;                // the searches' next grid point
  // the crouch search's best: its pose, rest and loads
  Joints crouch_ = {};
  Rest crouch_rest_ = {};
  bool have_crouch_ = false;
  real crouch_pitch_ = 0, crouch_shank_ = 0, crouch_load_ = 0, crouch_sh_ = 0, crouch_kn_ = 0;
  real tall_shank_ = 0, tall_sh_ = 0, tall_kn_ = 0, rate_plan_ = 0;
  // the tall search's best: its hind legs, the load once the paws fold
  Joints tall_ = {};
  real tall_load_ = 0, tall_pitch_ = 0, tucked_pitch_ = 0;
  bool have_tall_ = false;
  Rest tucked_rest_ = {}, tall_rest_ = {};
  Joints top_j_ = {};
  RearTop top_ = {};
  bool have_top_ = false;
  Rest top_rest_ = {};       // the top's rest, reached from tall
  // the stand's search: the candidates (cand_), the gather tried for each, a sample at a time
  Joints stand_j_ = {}, gather_j_ = {}, top_in_j_ = {};  // top_in_j_: the top, the tail swung in as far as stays off the floor
  RearStand stand_ = {};
  int wi_ = 0, seg_ = 0;
  real over_fail_ = 0, over_least_ = 0;  // a gather tried that kept a servo past hold_kgcm too long (s)
  Rest gather_rest_ = {}, stand_rest_ = {};
  Along seg_along_[2];
  bool stand_ok(const BodyModel& m, const Joints& j, const Rest& r, RearStand* out) const;
  bool tail_props(int frame) const;
  void begin_path(const BodyModel& m);
  void no_stand(const BodyModel& m, const char* why);
  void frames_haunches();
  bool standing_ = false;
  char stand_why_[112] = {};
  // the frames as they are made
  int n_ = 0, top_frame_ = 0, down_frame_ = 0, haunch_frame_ = 0;
  Joints poses_[kMaxFrames] = {};
  tricks::Keyframe kf_[kMaxFrames] = {};
  int16_t track_[kMaxFrames] = {};
  const char* frame_names_[kMaxFrames] = {};
  // the checks a sample at a time
  int fi_ = 0, si_ = 0, sn_ = 0;
  Rest cur_ = {};
  Rest rests_[kMaxFrames] = {};  // where the rest finder has him at each frame's end
  Along along_;
  real margin_ = 0, stop_margin_ = 0, stop_drop_ = 0;
  int drop_at_ = 0;
  uint8_t land_[kMaxFrames] = {};
  int margin_at_ = 0, stop_at_ = 0;
  real load_peak_ = 0, over_s_[2] = {};
  int load_joint_ = 0, load_at_ = 0;
  real frame_load_[kMaxFrames] = {};
  real up_drop_ = 0, tail_clear_ = 0, down_drop_ = 0;
  int up_drop_at_ = 0, down_drop_at_ = 0;
  bool pawed_ = false;
  Joints sit_ = {};
  real sit_pitch_ = 0;
  tricks::Trick trick_ = {};
  const char* why_ = nullptr;
};

}  // namespace engine
}  // namespace kilo

#endif
