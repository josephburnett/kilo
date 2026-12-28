// paw: a trick as a goal: lift a front paw on three feet and wash the face with it.
//
// Not a recording: the trick is worked out from the body model each time it
// is asked for, at the tempo and the number of strokes asked, from STAND (or SIT):
// 1. the weight onto the three feet that stay down: the solver's weight
//    target (the centre of mass kMarginMm inside the triangle of the other
//    front foot and the two hind feet, with the paw already where it will be
//    lifted), by the smallest body shift fore and aft and roll that does it;
// 2. the paw off the floor where it stood (kPawOffMm), then up beside the
//    muzzle (kPawX, kPawZ from its shoulder) and
//    the head tilted down toward it, then a hold on three feet;
// 3. the strokes: the paw down the face and back up, the head nodding with it,
//    `strokes` times at the tempo (a loop of the trick);
// 4. the paw down where it was, the weight back, STAND.
// From SIT (the random mode sitting) he stands up first and sits back down after, the pee's way.
// The left paw; the player mirrors it for the right (TrickPlayer::start).
// The head's clearance from the paw (at least 10 mm, either way the pan
// turns) and the statics along the whole trick are checked on the laptop
// against the body model (mind/tests/test_engine_tricks.py, the checks of
// kilo.tricks.alive_set); no balance correction on three feet (the board's
// joint-space balance is off for these frames).
#ifndef KILO_MIND_ENGINE_PAW_H
#define KILO_MIND_ENGINE_PAW_H
#include <stdint.h>
#include "engine/not_made.h"
#include "engine/gait.h"
#include "engine/posture.h"
#include "planner/model.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr real kPawMarginMm = kBuilt.loops.wash_face.margin_mm;    // the weight inside the three feet while the paw is up (held, not walked: twice the walk's 3.5)
// The paw beside the muzzle (it cannot come closer than its leg's plane, 32 mm to the side of the
// head's middle: about 16 mm from the muzzle with the head straight, by the model's head; a
// search over the paw's point and the head's tilt in kilo.tricks.alive_set's head model).
constexpr real kPawX = kBuilt.loops.wash_face.paw_x_mm;         // the paw beside the muzzle: mm ahead of its shoulder ...
constexpr real kPawZ = kBuilt.loops.wash_face.paw_z_mm;         // ... and below it (the foot's centre): about as high as the cheek
constexpr real kStrokeMm = kBuilt.loops.wash_face.stroke_mm;      // a stroke takes it this much down the face, and back up
constexpr real kPawOffMm = kBuilt.loops.wash_face.off_mm;     // first the paw just off the floor where it stood (the weight leaves it slowly)
constexpr int kHeadTilt = kSpec.loops.wash_face.head_tilt_deg;     // the head tilted down to meet it (degrees; + lifts the nose)
constexpr int kNodDeg = kSpec.loops.wash_face.nod_deg;        // the head follows the paw down each stroke
constexpr real kPawTempoMin = kBuilt.loops.wash_face.tempo_min;
constexpr real kPawTempoMax = kBuilt.loops.wash_face.tempo_max;
constexpr int kPawStrokesMax = kSpec.loops.wash_face.strokes_max;

struct PawGoal {
  real tempo = 1;   // 0.5..2: the trick's moves this many times as fast
  int strokes = 3;  // 1..kPawStrokesMax
  Start from;       // STAND or SIT (up to STAND first, and back down after): where he is
};

class PawWash {
 public:
  // The trick for the left paw; false (why()) when no lean within the limits keeps the weight
  // kPawMarginMm inside the three feet, or a pose falls outside a joint's limits.
  bool build(const planner::BodyModel& m, const PawGoal& g);
  const tricks::Trick& trick() const { return trick_; }
  const NotMade& not_made() const { return why_; }
  const char* why() const { return why_.words; }
  real lean_dx() const { return dx_; }      // the body's shift over its feet, mm forward
  real lean_roll() const { return roll_; }  // degrees, right side up +
  real margin() const { return margin_; }   // the least margin with the paw up (and stroking), mm

 private:
  tricks::Keyframe frames_[9] = {};
  tricks::Trick trick_ = {};
  NotMade why_;
  real dx_ = 0, roll_ = 0, margin_ = 0;
};

}  // namespace engine
}  // namespace kilo

#endif
