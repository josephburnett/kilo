// pee: the random mode's pee as a goal, made from the body model each
// time instead of the original Nybble's recorded keyframes, which tipped him over every time they played.
//
// Why the recording tipped him: its first row swings the right hind leg from standing straight
// up and forward (shoulder -30 to 85) while the other legs only start to move: the right hind foot leaves
// the floor with the weight still where standing put it, 2 mm inside the triangle of the other three feet
// (the rest finder, engine/predict.h), less than the model knows the centre of mass to (3 mm). With it 3 mm
// to the right the model has him over the left-hind/right-front diagonal onto the lifting foot and knee:
// roll -24, nose up 16 to 24; the recording: -23 and 23.
//
// What this one does, from STAND (or SIT: up to STAND first, and back down at the end), like a cat that
// leans away before it lifts the leg:
// 1. the weight onto the three feet that stay down: the least body shift fore and aft and roll (roll costing
//    kRollCost) that puts the centre of mass kPeeMarginMm inside the triangle of the two front feet and the
//    left hind foot, with the right hind already where it will be lifted; held until the servos have it;
// 2. the right hind foot just off the floor where it stood (kPeeOffMm), slowly, then up and out to the side
//    of his belly (the original's raised pose, kPeeShoulder and kPeeKnee): with the lean the right side is up,
//    so the leg shows lifted to the side; the head turned back toward it, the tail up;
// 3. held, the tail twitching `twitches` times (the loop);
// 4. the foot down where it was, the weight back, STAND (and SIT if he started sitting).
// The right hind leg; the player mirrors it for the left. The board's balance correction is off while the
// leg is up (three feet: it would push through the pivot); the player's watch (engine/predict.h) is the
// guard, and the predictor's corners (the centre of mass 3 mm off each way) must not tip him or the player
// refuses it (mind/tests/test_engine_tricks.py checks that it never does at any tempo).
// The tail cannot carry him here: standing, its tip is some 80 mm above the floor (the model), and swung
// down it would only touch behind the hind feet, outside the edge he would tip over.
#ifndef KILO_MIND_ENGINE_PEE_H
#define KILO_MIND_ENGINE_PEE_H
#include <stdint.h>
#include "engine/not_made.h"
#include "engine/gait.h"
#include "engine/posture.h"
#include "planner/model.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr real kPeeMarginMm = kBuilt.loops.pee.margin_mm;  // the weight inside the three feet while the leg is up: the paw's 7 and
                                   // the model's 3 mm of doubt about the centre of mass
constexpr int kPeeShoulder = kSpec.loops.pee.shoulder_deg;   // the lifted leg: the original's raised pose (its row 2), thigh forward and
constexpr int kPeeKnee = kSpec.loops.pee.knee_deg;        // up beside the belly, the lower leg straight out
constexpr real kPeeOffMm = kBuilt.loops.pee.off_mm;     // first just off the floor where it stood
constexpr int kPeeTail = kSpec.loops.pee.tail_deg;       // the tail up (degrees)
constexpr int kPeeTwitch = kSpec.loops.pee.twitch_deg;     // ...and twitching this much
constexpr int kPeePan = kSpec.loops.pee.pan_deg;       // the head turned back toward the leg (degrees; the player mirrors it)
constexpr real kPeeTempoMin = kBuilt.loops.pee.tempo_min;
constexpr real kPeeTempoMax = kBuilt.loops.pee.tempo_max;
constexpr int kPeeTwitchesMax = kSpec.loops.pee.twitches_max;

struct PeeGoal {
  real tempo = 1;           // 0.5..2: the trick's moves this many times as fast
  int twitches = 2;         // 1..kPeeTwitchesMax
  Start from;               // STAND or SIT: where he is and goes back to
};

class Pee {
 public:
  // The trick for the right hind leg; false (why()) when no lean within the limits keeps the weight
  // kPeeMarginMm inside the three feet, or a pose falls outside a leg's reach.
  bool build(const planner::BodyModel& m, const PeeGoal& g);
  const tricks::Trick& trick() const { return trick_; }
  const NotMade& not_made() const { return why_; }
  const char* why() const { return why_.words; }
  real lean_dx() const { return dx_; }      // the body's shift over its feet, mm forward
  real lean_roll() const { return roll_; }  // degrees
  real margin() const { return margin_; }   // the least margin with the leg up (the feet's model), mm

 private:
  static constexpr int kFrames = 10;
  tricks::Keyframe frames_[kFrames] = {};
  tricks::Trick trick_ = {};
  NotMade why_;
  real dx_ = 0, roll_ = 0, margin_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
