// pop: getting up from his back or a side by a throw that uses momentum (docs/righting.md; engine step 5,
// "a get-up that reacts", docs/movement-engine.md).
//
// The only move ever seen to get Kilo up is the original firmware's `rc`
// (deleted with protocol 3): in the recorded falls on the floor it got him
// up 4 times of 6 (docs/righting-results.md). It is a throw, not a slow
// roll: from his back the legs of one side swing as fast as the servos go
// to lie flat along his body while the other side's legs go straight up and
// the head comes up from tucked; he rolls over that side at 150-300 deg/s
// and carries on to his feet as the legs come down into the standing pose.
// The two tries that failed were "caught" too early: the standing pose
// began while he was still 10-20 degrees short of his side, the legs
// underneath met the floor and he rolled back; in the four that worked it
// began at or past his side. The quasi-static roll that replaced rc (a slow
// kick from his back) turned him 31-33 degrees and stopped dead, 9 times of 9.
//
// The pop is rc's three poses, made here from the body model each time, with
// that knife edge closed by the IMU:
//   1. WIND (rc's first pose): the legs to the standing angles, the throwing
//      side's legs drawn the other way by `windup` (the front one back, the
//      hind one forward: a longer throw), its hind knee folded, the head
//      tucked and turned a little away from the throwing side. From a side
//      this rolls him onto his back (3 of 3 recorded). The player then waits
//      until he is still (gate kGateStill) before the throw.
//   2. THROW (rc's second pose), at the servos' full speed (the move lasts the
//      largest joint's travel at the body's safety slew, linear): the throwing
//      side's legs flat along his body, as far as their servos reach (front
//      forward, hind back), lower legs square to them; the other side's legs
//      straight up; the head level, turned further away. Then the player
//      holds this pose until the IMU says he will be within kPopCatchDeg of
//      upright through the throwing side by the time the catch's legs move
//      (the roll, its rate, and the servo's dead time plus the link's age:
//      gate kGateRollPast), or he stalls, or kPopCatchWaitTicks pass.
//   3. CATCH (rc's third pose): the standing pose, the head a little up, over
//      kPopCatchTicks. The trick ends in STAND.
// "Over his right side" is the trick as built; the player mirrors it for the
// left. The intent plays up to three tries (pop_plan: which side and how
// much wind-up, from where he lies and what the tries before did) and then
// lets him go limp.
//
// Checked here, each build: every angle inside the joint limits and the
// pulse window of Kilo's calibration (engine/rest.h applied()); the head
// clear of the front legs (the head's outline in [model.head], ESTIMATES,
// turned the way its pan_sign says, both ways when it is 0: then the turn
// comes down to what clears); the throw no faster than the safety slew. The dynamics (the roll, the servo loads) are
// judged on the laptop (mind/kilo/intent/pop.py, docs/righting-results.md).
// Behind KILO_RIGHTING: B1 only. What stops any trick stops it (the trick
// player's stop: STAND over kPopStopTicks, then the body's fall reflex lays
// him down): any key but B1, a laptop client taking the body, a posture
// someone else asks for without intents; the body's joint limits and
// safety slew apply to every pose, and SET_POSTURE LIMP still ends it.
#ifndef KILO_MIND_ENGINE_POP_H
#define KILO_MIND_ENGINE_POP_H
#include <stdint.h>
#include "engine/posture.h"
#include "engine/rest.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

constexpr int kPopTries = 3;
// rc's poses (canonical order, the throw over his right side). The throwing side's shoulders ask for more
// than the servos reach (rc's -99 and 115): applied() makes them what the pulse window and the limits allow.
constexpr int kPopPanWind = 30, kPopPanThrow = 62;   // the head turned away from the throwing side (rc's)
constexpr int kPopTiltWind = -74, kPopTiltThrow = 0, kPopTiltCatch = 17;
constexpr int kPopNearHindKneeWind = -59, kPopFarHindKneeWind = -31;
constexpr int kPopNearFrontShoulderThrow = -99, kPopNearHindShoulderThrow = 115;
constexpr int kPopNearFrontKneeThrow = 9, kPopNearHindKneeThrow = -9;
constexpr int kPopFarFrontThrow[2] = {-3, 81}, kPopFarHindThrow[2] = {0, -71};  // shoulder, knee: straight up
constexpr real kPopCockDeg = 30;       // windup 1: the throwing side's shoulders this much further back
constexpr int kPopWindTicks = 11, kPopWindHoldTicks = 30;  // rc's
constexpr int kPopStillWaitTicks = 25;  // ...then up to this long more for him to lie still
constexpr real kPopCatchDeg = 85;      // the catch starts once he will be this close to upright (side: 90)
constexpr int kPopLinkMs = 30;         // TELEMETRY's age and a key's way to the body
constexpr int kPopCatchWaitTicks = 40; // the throw held at most this long (rc held 25 after its move)
constexpr int kPopCatchTicks = 18;     // rc's
constexpr int kPopStopTicks = 25;      // stopped: to STAND over this
constexpr real kPopLegClearMm = 6;     // a front leg's half thickness beside its plane, and room

struct PopGoal {
  bool left = false;  // over his left side (the trick plays mirrored)
  real windup = 0;    // 0..1
};

// What the tries before this one did (the intent keeps it).
struct PopHistory {
  int n = 0;
  bool left[kPopTries] = {};
  int32_t best_a16[kPopTries] = {};  // the closest he came to upright through that side (roll_to_go_a16)
};

// How the get-up has done over each side ([0] his left, [1] his right): the tries, and how many got him up.
// The model's record ([model.getup], measured on the floor) plus the tries of this boot (the intent adds
// each one and logs the sum: "intent: get-up record").
struct PopRecord {
  int up[2] = {};
  int tries[2] = {};
  // this side's share of tries that got him up, each side starting from one up and one down (so a side
  // tried once is not yet "always" or "never")
  real odds(bool left) const {
    int i = left ? 0 : 1;
    return (real)(up[i] + 1) / (real)(tries[i] + 2);
  }
};
PopRecord pop_record(const BodyModel& m);  // the model's

// How far each side's throw can push ([0] over his left, [1] his right): the throwing hind shoulder's
// angle (rc's 115, back along his body) as that servo reaches it, from the calibration in the model
// ([model.servo]; the right hind re-seated). Kilo's: over his left 91.3 (joint 11, servo zero 82: the end
// of its travel), over his right 97.1. On the refitted lying simulator this stop decides the throw over
// his left (docs/righting-results.md 2026-12-01, simulation): reaching 97 it gets him up, stopping at 91.3
// it stalls at his side. A side whose push stops more than kPopReachTieDeg short is the weaker side.
struct PopReach {
  real hind[2] = {};
};
constexpr real kPopReachTieDeg = 1;
PopReach pop_reach(const BodyModel& m);

// The plan for the next try from where he lies: on_back, or on a side (lying_left: his left side down);
// roll_a16 his TELEMETRY roll now; reach how far each side's throw pushes; rec how each side has done.
// Try 1: lying on a side (the state estimate's ON_LEFT_SIDE / ON_RIGHT_SIDE: at least 60 degrees off his
// back), over that side: the only throw ever tried from a side (rc, 5 tries), and its first pose was seen
// to roll him onto his back first every time; the other side's from there was never tried, and if its
// first pose did not roll him over his back he would have 270 degrees to go. On his back (within 60
// degrees of it), over the side whose throw pushes further (reach: Kilo's right, 97.1 against 91.3); when
// both push as far, the side with the better record (rec.odds, measured: Kilo's right, 4 of 4 against 1
// of 4, which the reach explains); the side he leans to only when those are even too (rc's rule: boot
// 20's try 1 went over his left for a 3-degree lean and stalled). The full wind-up (on the fitted lying
// model it gets him up more often than rc's own: docs/righting-results.md). Try 2 over the other side,
// the full wind-up; try 3 over the side that came closer, rc's own wind-up (0: the pose seen to get him up
// on Kilo).
PopGoal pop_plan(bool on_back, bool lying_left, int16_t roll_a16, const PopHistory& h, const PopReach& reach,
                 const PopRecord& rec);

class Pop {
 public:
  bool build(const BodyModel& m, const PopGoal& g);
  const tricks::Trick& trick() const { return trick_; }
  bool mirror() const { return mirror_; }
  const char* why() const { return why_; }
  int throw_ticks() const { return throw_ticks_; }
  real head_clear_mm() const { return head_clear_; }  // the least, either way the pan may turn the head
  int lead_ms() const { return gates_[1].lead_ms; }
  const Joints& pose(int i) const { return pose_[i]; }  // wind, throw, catch (as built: over his right side)

 private:
  tricks::Keyframe frames_[3] = {};
  tricks::TrickGate gates_[2] = {};
  tricks::Trick trick_ = {};
  Joints pose_[3] = {};
  bool mirror_ = false;
  const char* why_ = nullptr;
  int throw_ticks_ = 0;
  real head_clear_ = 0;
};

// The head's least distance (mm) from the front legs' planes at joints j, either way a positive pan may
// turn it (the head's outline: [model.head], ESTIMATES); negative: they meet.
real head_clear_mm(const BodyModel& m, const Joints& j);

}  // namespace engine
}  // namespace kilo

#endif
