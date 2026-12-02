// rear: the rear-up as one continuous move made from the model (docs/rear-up-trick.md; A1, KILO_REAR_UP).
//
// Kilo sits up on a tripod, his two hind feet and the tip of his tail, the front paws folded up in front,
// as high as the model says he can, holds there looking around (and pawing the air once if the margin
// allows), and comes down the way he went up, ending sitting. One smooth move, no stops on the way (the
// owner, 2026-12-01: "see if you can do it without stages").
//
// The way up, each pose from the model each time it is asked for:
//   look    the head comes up;
//   crouch  the hind knees fold, the front legs push the body back;
//   back    he rocks back onto the haunches and the tail (boot 20: this and the paws held without a tip);
//   paw_l, paws   the front paws fold up, the left first;
//   rise1.. the hind legs lengthen: on the tripod, at pitches rising to the top, each pose solved so that
//           the centre of mass is kRearFwdMm behind the hind feet (the tail takes the rest);
//   top     the highest such pose that passes every check (below), held; look_l, look_r, look (the head
//           turns), paw, unpaw (the left paw bats forward once) if the margin allows.
// The way down: the tripod poses in reverse, settle (the paws pose: back on the haunches and the tail),
// drop (the paws on the floor), sit (SIT).
//
// The tripod (tripod()): with both hind legs alike, the pitch at which the hind feet's discs and the tail
// tip both touch the floor; the centre of mass between them; the loads on the feet and the tail by the
// lever rule; each hind leg's shoulder and knee servo carrying its foot's load times the foot's distance
// ahead of the joint. The tail at servo 0 is lowest and carries its load through its shaft, not round it
// (docs/rear-up-trick.md "The tail").
//
// The top is the highest pitch (from goal.pitch_max down, a degree at a time) where:
//   the centre of mass is at least kRearBackMm ahead of the tail tip (never over backward);
//   each hind servo carries at most kRearTorqueKgcm (boot 20: the hind legs let go of today's "up" pose,
//     whose shoulders the model has at 1.16 kg cm, after 0.4 s: docs/rear-up-trick-results.md);
//   the hind knees stay bent at least kRearKneeBendDeg and every joint kRearReachMarginDeg inside what its
//     servo reaches (Kilo's calibration with the right hind shoulder re-seated);
//   the front paws kRearPawClearMm and the muzzle kRearNoseClearMm above the floor, the head kRearHeadClearMm
//     from the front legs (engine/pop.h head_clear_mm);
//   the rest finder (engine/rest.h, rigid) puts him on exactly the hind feet and the tail tip, within
//     kRearPitchAgreeDeg of the tripod's pitch, the centre of mass kRearSideMm inside the triangle.
// Then every move of the whole trick is followed by the rest finder (only the feet, knees, haunches, belly
// and tail touch; the least margin and where, margin_where()), and so is the stop from the end of every
// frame (the trick player's straight line to SIT): it may never
// pitch the nose up more than kRearStopRiseDeg past where it starts or SIT's.
//
// While it plays (tricks/model.h, the player): the nose up the model predicts along the path, and a stop
// when the measured leaves it by more than kRearTrackBandDeg (three readings in a row), rises faster than
// kRearRateMaxDps, or passes the top's by kRearPitchOverDeg; the roll past kRearRollMaxDeg; the tail trimmed
// with the roll on the tripod frames (kRearTailTrim degrees of tail per degree, at most kRearTailTrimMaxDeg:
// its tip toward the side that sinks, unloading that hind leg; [model.tail] sign, NOT KNOWN). A stop is
// the straight line to SIT over kRearStopTicks: forward, onto the paws and the haunches.
// Every 0.2 s the player logs the nose up measured against the model's, the roll and the tail's trim.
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

constexpr real kRearPitchCap = 60;       // never asked higher (the body's fall detector: 75)
constexpr real kRearLowPitch = 22;       // the first tripod pose of the rise
constexpr real kRearStepDeg = 9;         // the rise's poses at most this far apart
constexpr real kRearFwdMm = 12;          // the centre of mass behind the hind feet on the tripod
constexpr real kRearBackMm = 25;         // ...and at least this far ahead of the tail tip
constexpr real kRearSideMm = 8;          // ...and this far inside the tripod (the rest finder)
constexpr real kRearTorqueKgcm = (real)1.35;  // a hind servo's load on the tripod, at most
constexpr real kRearKneeBendDeg = 25;
constexpr real kRearReachMarginDeg = 2;
constexpr real kRearPawClearMm = 15, kRearNoseClearMm = 20, kRearHeadClearMm = 3;
constexpr real kRearPitchAgreeDeg = 3;
constexpr real kRearStopRiseDeg = 4;
constexpr real kRearRiseDps = 30;        // the largest joint's speed on the tripod, at tempo 1
constexpr real kRearTrackBandDeg = 10, kRearRateMaxDps = 60, kRearPitchOverDeg = 10, kRearRollMaxDeg = 9;
constexpr int kRearTailTrim = 3, kRearTailTrimMaxDeg = 15;
constexpr int kRearLookPan = 25;
constexpr real kRearPawShoulder = -50, kRearPawKnee = 10;  // the bat: the left front leg forward and open
constexpr real kRearPawFwdMm = 6;        // ...only if the centre of mass stays this far behind the feet
constexpr int kRearStopTicks = 90;
constexpr int kRearTopHoldTicks = 50;
constexpr real kRearTempoMin = (real)0.5, kRearTempoMax = 2;
constexpr int kRearMaxRise = 5;

struct RearGoal {
  real tempo = 1;               // kRearTempoMin..Max: 2 twice as quick
  real pitch_max = kRearPitchCap;
  bool look = true, paw = true;
};

// The tripod's statics (both hind legs alike: the right one's angles).
struct Tripod {
  bool ok = false;
  real pitch = 0;                    // body nose up, degrees
  real hip_h = 0;                    // the hind axles above the floor
  real foot_x = 0, com_x = 0, tail_x = 0;  // ahead of the hind axles, along the floor
  real feet_g = 0, tail_g = 0;       // on both hind feet together, on the tail tip
  real sh_kgcm = 0, kn_kgcm = 0;     // each hind shoulder's and knee's servo
  real fwd_mm = 0, back_mm = 0;      // the centre of mass behind the feet, ahead of the tail tip
  real paw_mm = 0, nose_mm = 0;      // the front paws (feet and knees), the muzzle, above the floor
  real tail_kgcm = 0;                // the tail's servo with the tail trimmed kRearTailTrimMaxDeg aside
  real given_pitch = 0;              // the pitch with the hind servos giving under those loads (below)
};
// The legs give under load ([model.correction] sag_deg_per_kg_cm, fitted to the floor recordings): each
// hind servo by sag x its load, the way that lowers the hips. given_pitch is the tripod's pitch then: what
// the path watch predicts (boot 20's "up", TELEMETRY nose up: rigid 25.8, given 22.9, the trick dynamics
// 22.6, recorded 20.4 to 20.9 before the legs gave way).
constexpr real kRearSagDegPerKgcm = (real)KILO_MODEL_CORRECTION_SAG_DEG_PER_KG_CM;
Tripod tripod(const BodyModel& m, const Joints& j);

class Rear {
 public:
  static constexpr int kMaxFrames = tricks::kMaxFrames;
  PlanState ask(const BodyModel& m, const RearGoal& g);
  PlanState plan(const BodyModel& m, uint32_t steps);
  PlanState state() const { return state_; }
  bool build(const BodyModel& m, const RearGoal& g);  // all at once (tools, tests)
  // The tripod pose at pitch phi and why it is not the top (null: it may be), for the tools.
  const char* explain(const BodyModel& m, real phi, Joints* j, Tripod* t);

  const tricks::Trick& trick() const { return trick_; }
  const char* why() const { return why_; }
  const Tripod& top() const { return top_; }
  int top_frame() const { return top_frame_; }
  real margin() const { return margin_; }               // the least along the whole move, mm
  const char* margin_where() const { return frame_names_[margin_at_]; }
  real stop_margin() const { return stop_margin_; }     // the least on any stop's way down
  const char* stop_where() const { return frame_names_[stop_at_]; }
  real tripod_margin() const { return tri_margin_; }   // the least while on the tripod, mm
  const char* tripod_where() const { return frame_names_[tri_at_]; }
  uint8_t landing(int i) const { return land_[i]; }
  real stop_drop() const { return stop_drop_; }  // the largest topple on a stop's way down (quasi-static), mm
  const char* drop_where() const { return frame_names_[drop_at_]; }
  bool pawed() const { return pawed_; }
  const char* frame_name(int i) const { return frame_names_[i]; }
  real predicted(int i) const { return (real)track_[i] / 16; }  // TELEMETRY nose up at frame i's end
  const Joints& pose(int i) const { return poses_[i]; }

 private:
  enum class Step : uint8_t { Search, Path, Stops };
  PlanState fail(const char* why);
  PlanState fail_at(const char* why, int frame, real value);
  char why_buf_[112] = {};
  void frames();
  const char* check(const BodyModel& m, real phi, Joints* j, Tripod* t);
  bool tripod_at(const BodyModel& m, real phi, real fwd, const Joints& base, Joints* j);
  void add(const char* name, const Joints& j, int dur, int hold, uint8_t flags);
  void finish();

  PlanState state_ = PlanState::None;
  Step step_ = Step::Search;
  RearGoal g_;
  const BodyModel* m_ = nullptr;
  real phi_ = 0;              // the search's next pitch
  Joints top_j_ = {};
  Tripod top_ = {};
  // the frames as they are made
  int n_ = 0, top_frame_ = 0;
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
  real tri_margin_ = 0;
  int tri_at_ = 0;
  uint8_t land_[kMaxFrames] = {};
  int margin_at_ = 0, stop_at_ = 0;
  bool pawed_ = false;
  Joints sit_ = {};
  real sit_pitch_ = 0;
  tricks::Trick trick_ = {};
  const char* why_ = nullptr;
};

}  // namespace engine
}  // namespace kilo

#endif
