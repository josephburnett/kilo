// pop: getting up from his back or a side by a throw that uses momentum (engine step 5,
// "a get-up that reacts"). An engine move like every other: made from the one body
// model (protocol/spec.toml [model]) each time it is asked, each pose with the attitude the model predicts
// there, watched against the readings, its servo load logged at the start.
//
// The only move ever seen to get Kilo up is the original firmware's `rc` (deleted with protocol 3): it
// is a throw, not a slow roll: from his back the legs of one side swing as fast as the servos go to lie
// flat along his body while the other side's legs go straight up and the head comes up from tucked; he
// rolls over that side at 150-400 deg/s and carries on to his feet as the legs come down into the
// standing pose. rc's two failures on the floor were caught too early (the standing pose began short of his
// side); the slow kick that replaced it turned him 31-33 degrees and stopped dead, 9 times of 9.
//
// The pop is rc's three poses, made here from the model, the catch timed by the IMU:
//   1. WIND (rc's first pose): the legs to the standing angles, the throwing side's legs drawn the other
//      way by `windup` (the front one back, the hind one forward: a longer throw), its hind knee folded, the
//      head tucked and turned a little away from the throwing side. From a side this rolls him onto his back
//      (3 of 3 recorded). It is held, then held again as a second frame of the same pose while he settles
//      (the part the watch looks at), and the player waits until he is still (gate kGateStill).
//   2. THROW (rc's second pose), at the servos' full speed (the largest joint's travel at the body's safety
//      slew, linear): the throwing side's legs flat along his body, as far as their servos reach (front
//      forward, hind back), lower legs square to them; the other side's legs straight up; the head level,
//      turned further away. The player holds it until the IMU says he will be within kPopCatchDeg of upright
//      through the throwing side by the time the catch's legs move (gate kGateRollPast: the roll, its rate,
//      the servo's dead time and the link's age), or he stalls, or kPopCatchWaitTicks pass.
//   3. CATCH (rc's third pose): the standing pose, the head a little up, over kPopCatchTicks. It ends in STAND.
// "Over his right side" is the move as built; the player mirrors it for the left. The intent plays up to
// three tries (pop_plan) and then lets him go limp.
//
// What the model says of it (build(), from where he lies: TELEMETRY's pitch and roll at the start):
//   - each pose's attitude: the WIND's, the rest finder's (engine/rest.h, rigid and quasi-static) lying rest
//     from where he lies, with the joints of REST ("REST first" leaves them there), followed into the wind;
//     the THROW's, the gate's mark (on the throwing side, kPopCatchDeg from upright, the nose level): the
//     throw is a throw, which no rest finder follows (the laptop's dynamics do, on the same [model]:
//     kilo.tricks.righting, held to every recorded floor try); the CATCH's, the rest finder's standing rest.
//     The watch (tricks/model.h GuardWatch) holds the readings to the wind's while he settles, until the
//     throw begins (kPopWatchBandDeg): a wind-up that leaves him somewhere else than the model says stops the
//     try (the throw is planned from his back). The wind-up's own move is not watched: it rocks him (a
//     recorded try rolled 16 degrees past his back and back again). The throw's own watch is its gate. The POSE stream carries each
//     pose's attitude where the wire's +-30 degrees can hold it (the catch); lying, 0 (the board's "no
//     reference", and nothing that pushes declared: below), and the mind's log has measured against the model.
//   - what he stands on at each pose (each key's support, what the board balances through): the catch's, the
//     standing rest's feet. The wind-up's and its settling's, what of the lying rest's contacts can push,
//     where the wire can carry its attitude; on his back or a side it cannot, so nothing on the floor pushes him
//     toward a reference and the model says so (engine/rest.h kNothingPushes). The throw's: kNothingPushes,
//     he is in flight and there is no rest to find. So the board lets its corrections decay until the catch's
//     key is reached (a segment balances on what both its keys declare), and balances on his four feet there.
//   - the servo load: worst_load along the wind (from the lying rest), the throw (quasi-static: what the
//     legs push on the floor without his momentum) and the catch (standing): the peak, which joint, which
//     frame, the time past hold_kgcm; the player logs it at the start, as for every move (TrickLoad).
//   - checked each build: every angle inside the joint limits and the pulse window of Kilo's calibration
//     (engine/rest.h applied_played: the servo that plays it, mirrored); the head clear of the front legs
//     ([model.head], turned the way its pan_sign says, both ways when 0: then the turn comes down to what
//     clears); the throw no faster than the safety slew.
// The mind asks for it by itself once he lies still on a side or his back (Mind::righting_step), and B1.
// What stops any trick stops it (a get-up stops into STAND at once, then the body's fall reflex lays him down): any key but B1, a laptop client taking the body, the watch; the body's
// joint limits and safety slew apply to every pose, and SET_POSTURE LIMP still ends it.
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
// The frames: the wind-up, its settling (the same pose, the part of rc's hold the watch looks at), the throw,
// the catch. rc's wind-up: 11 ticks, then 30 held (here 14, then 1 and 15 settling).
constexpr int kPopFrames = 4;
constexpr int kPopWindTicks = 11, kPopWindHoldTicks = 14, kPopSettleTicks = 15;
constexpr int kPopStillWaitTicks = 25;  // ...then up to this long more for him to lie still
constexpr real kPopCatchDeg = 85;      // the catch starts once he will be this close to upright (side: 90)
constexpr int kPopLinkMs = KILO_MODEL_SERVO_LINK_MS;  // TELEMETRY's age and a key's way to the body (spec)
constexpr int kPopCatchWaitTicks = 40; // the throw held at most this long (rc held 25 after its move)
constexpr int kPopCatchTicks = 18;     // rc's
constexpr int kPopStopTicks = 25;      // stopped: to STAND over this
constexpr real kPopLegClearMm = KILO_MODEL_OUTLINE_LEG_CLEAR_MM;  // a front leg's half thickness, and room (spec)
// The watch on the wind-up's settling: the readings this far from the model's lying rest, kTrackOver readings
// in a row, stop the try. Wider than a standing move's 8: the model has him 7 to 11 degrees nose-lower on his
// back than the recordings (its rest finder has no head to lie on, engine/rest.h), and the recorded rc tries,
// settling, came up to 18 off it (none of the six went past 20).
constexpr real kPopWatchBandDeg = 20;
// The rest finder follows the wind-up and the throw every this many degrees of the largest joint's travel
// (the others' 2): the pop is made in the loop pass that asks for it, inside the mind's budget of rest steps
// per pass (engine/work.h), and what it needs from them is where he ends and the load's peak.
constexpr real kPopFollowDeg = 12;
// Where he lies when nothing says (engine-judge, a test): on his back, as.
constexpr real kPopOnBackPitch = KILO_MODEL_LYING_ON_BACK_PITCH_DEG, kPopOnBackRoll = KILO_MODEL_LYING_ON_BACK_ROLL_DEG;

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

// How far each side's throw can push ([0] over his left, [1] his right): the throwing hind shoulder's
// angle (rc's 115, back along his body) as that servo reaches it, from the calibration in the model
// ([model.servo]; the right hind re-seated). Kilo's: over his left 91.3 (joint 11, servo zero 82: the end
// of its travel), over his right 97.1. The model's dynamics say this stop decides the throw over his left
// (kilo.tricks.righting): reaching 97 it gets him up, stopping at 91.3 it stalls
// short of his side. A side whose push stops more than kPopReachTieDeg short is the
// weaker side.
struct PopReach {
  real hind[2] = {};
};
constexpr real kPopReachTieDeg = 1;
PopReach pop_reach(const BodyModel& m);

// The plan for the next try from where he lies: on_back, or on a side (lying_left: his left side down);
// roll_a16 his TELEMETRY roll now; reach how far each side's throw pushes.
// Try 1: lying on a side (the state estimate's ON_LEFT_SIDE / ON_RIGHT_SIDE: at least 60 degrees off his
// back), over that side: the only throw ever tried from a side (rc, 5 tries), and its first pose was seen
// to roll him onto his back first every time; the other side's from there was never tried, and if its
// first pose did not roll him over his back he would have 270 degrees to go. On his back (within 60
// degrees of it), over the side whose throw pushes further (reach: Kilo's right, 97.1 against 91.3); when
// both push as far, the side he leans to (rc's rule). The full wind-up. Try 2 over the other side, the full
// wind-up; try 3 over the side that came closer, rc's own wind-up (0: the pose seen to get him up on Kilo).
PopGoal pop_plan(bool on_back, bool lying_left, int16_t roll_a16, const PopHistory& h, const PopReach& reach);

class Pop {
 public:
  // The move for goal g from where he lies now (TELEMETRY pitch and roll, degrees).
  bool build(const BodyModel& m, const PopGoal& g, real pitch = kPopOnBackPitch, real roll = kPopOnBackRoll);
  const tricks::Trick& trick() const { return trick_; }
  bool mirror() const { return mirror_; }
  const char* why() const { return why_; }
  int throw_ticks() const { return throw_ticks_; }
  real head_clear_mm() const { return head_clear_; }  // the least, either way the pan may turn the head
  int lead_ms() const { return gates_[1].lead_ms; }
  const Joints& pose(int i) const { return pose_[i]; }  // wind, throw, catch (as built: over his right side)
                                                         // (frames 0 and 1, 2, 3)
  // The model's TELEMETRY pitch (nose down +) and roll (right side up +) at each frame (wind-up, settling,
  // throw, catch), as built (over his right side; the player mirrors the roll), degrees; and where he lies at
  // the start (the lying rest).
  real pitch(int i) const { return (real)track_pitch_[i] / 16; }
  real roll(int i) const { return (real)track_roll_[i] / 16; }
  // What the model has him on at each frame's end, as built (POSE support bits; the player mirrors them):
  // what each key declares (above).
  uint8_t support(int i) const { return support_[i]; }
  real lie_pitch() const { return lie_pitch_; }
  real lie_roll() const { return lie_roll_; }
  const tricks::TrickLoad& load() const { return load_; }

 private:
  tricks::Keyframe frames_[kPopFrames] = {};
  tricks::TrickGate gates_[2] = {};
  tricks::Trick trick_ = {};
  tricks::TrickLoad load_ = {};
  int16_t track_a16_[kPopFrames] = {};    // nose up (the watch's): -pitch
  int16_t track_pitch_[kPopFrames] = {};
  int16_t track_roll_[kPopFrames] = {};
  uint8_t support_[kPopFrames] = {};
  Joints pose_[3] = {};
  bool mirror_ = false;
  const char* why_ = nullptr;
  int throw_ticks_ = 0;
  real head_clear_ = 0;
  real lie_pitch_ = 0, lie_roll_ = 0;
};

// The head's least distance (mm) from the front legs' planes at joints j, either way a positive pan may
// turn it (the head's outline: [model.head]); negative: they meet.
real head_clear_mm(const BodyModel& m, const Joints& j);

}  // namespace engine
}  // namespace kilo

#endif
