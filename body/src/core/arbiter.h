// arbiter: who moves each joint, and the safety stage (doc §3c).
//
// Each tick, for each of the 11 driven joints:
//   1. owner  = the highest-priority active owner that holds the joint
//               REFLEX(3) > STREAM(1) > IDLE(0)
//   2. base   = that owner's angle; if the owner just changed, crossfade from
//               the previous base so the hand-over never jumps
//   3. layers = head (SET_HEAD hold, joints 0-2 under IDLE) and
//               balance (core/balance.h): joint-space owners (IDLE, and
//               STREAM when its legs are joint angles) add the balance
//               correction, except on held head joints
//   4. safety = clamp to joint limits, slew-limit, convert to PCA counts
//               (whose pulse clamp is the end of the servo's travel with
//               this robot's calibration); `limited` records which legs
//               (and the head) steps 3-4 cut, and each run of a joint past
//               its travel is told once in EVENT JOINT_TRAVEL
//
// IDLE (the built-in postures and STANCE), STREAM (the mind's POSE
// stream, core/stream.h: every leg joint, and the head joints its pose
// drives) and REFLEX (battery, link watchdog, warm-boot hold, fall).
//
// Crossfades start from the joint's last OUTPUT (after balance, limits and
// slew), so a hand-over never jumps even when the previous owner's angle was
// beyond a limit or carried a balance correction. Into STREAM and REFLEX
// there is none (they start from that output themselves); out of them it
// lasts XFADE_TICKS.
#ifndef KILO_CORE_ARBITER_H
#define KILO_CORE_ARBITER_H
#include <stdint.h>
#include "balance.h"
#include "events.h"
#include "joints.h"

// OWN_PI_HOLD is not an owner that supplies a base angle: it tags a head
// joint held by SET_HEAD (owner[] and TELEMETRY), whose real owner is IDLE
// or STREAM.
enum Owner : uint8_t { OWN_IDLE = 0, OWN_STREAM = 1, OWN_REFLEX = 3, OWN_PI_HOLD = 4 };

// Tunables are live params (core/params.h): XFADE_TICKS (out of STREAM or
// REFLEX, 10), POSTURE_TICKS (default IDLE transition, 25 = 0.5 s) and
// SLEW_MAX_A16 (160 = 10 deg per tick = 500 deg/s).

// Moves all driven joints from a snapshot to a posture with cosine easing.
// IDLE and REFLEX each own one.
struct Mover {
  int16_t from[DRIVEN_COUNT];  // a16 or JOINT_OFF
  uint8_t posture;             // PostureId (incl. LIMP, HOLD)
  uint8_t n, i;                // transition length and progress, ticks
};

struct Arbiter {
  Mover idle, reflex;
  uint8_t reflex_active;
  uint8_t owner[DRIVEN_COUNT];  // owner on the previous tick (OWN_PI_HOLD: held head joint)
  int16_t xsrc[DRIVEN_COUNT];   // crossfade source: the output when the owner changed
  uint8_t xn[DRIVEN_COUNT], xi[DRIVEN_COUNT];
  int16_t out[DRIVEN_COUNT];    // output after the safety stage (a16 or OFF)
  int16_t last_on[DRIVEN_COUNT];  // last powered output: slew reference
  // Head layer (SET_HEAD mode=1): targets for pan, tilt, tail (a16 as sent;
  // the safety stage clamps them; JOINT_OFF = that joint not held), the
  // slew in a16 per tick (1..0x3FFF), and the ticks left before the hold
  // lapses (0 = released).
  int16_t head_tgt[3];
  int16_t head_step;
  uint8_t head_ttl;
  uint8_t limited;  // this tick: legs (bits LF RF RB LB) and head (bit 4) whose angle a limit, the slew or the servo's travel cut
  // Travel (step 4's pulse clamp): per joint, the largest cut of its current
  // run past the end of its servo's travel (a16, asked - reached; 0 within),
  // and which runs EVENT JOINT_TRAVEL has told (bit k).
  int16_t travel[DRIVEN_COUNT];
  uint16_t travel_told;
};

// warm = null: cold start, everything LIMP.
// warm = the angles read back from the PCA9685: hold them with the REFLEX
// owner (JOINT_OFF entries stay limp).
void arbiter_init(Arbiter& a, const int16_t* warm);

// IDLE posture goal. Re-sending the current posture is a no-op (goals are
// refreshed at 5 Hz and must not restart the move) unless `restart` (a
// posture that ends a stream: IDLE moves from where the stream left the
// joints over `ticks`). ticks 0 = default.
void arbiter_set_idle(Arbiter& a, uint8_t posture, uint8_t ticks, bool restart = false);
uint8_t arbiter_idle_posture(const Arbiter& a);

// REFLEX takes every driven joint and moves it from the current output to
// `posture` over `ticks` (its first frame starts at the current pose, so no
// crossfade is needed on entry). release() hands back with a crossfade.
void arbiter_reflex(Arbiter& a, uint8_t posture, uint8_t ticks);
void arbiter_reflex_release(Arbiter& a);
// True once the active mover has reached its target.
bool arbiter_reflex_settled(const Arbiter& a);

// Head layer (doc §3c layer 1). A hold (body_goal_head sets head_tgt,
// head_step, head_ttl): joints 0-2 follow head_tgt (JOINT_OFF = not held) at
// most head_step a16 per tick from their last output, for head_ttl ticks
// unless refreshed, whenever their owner is IDLE (a stream whose pose
// drives that joint, or a reflex, wins). Held joints get no balance correction:
// the Pi is pointing them; owner[] says OWN_PI_HOLD (TELEMETRY's head owner
// nibble PI_HOLD). release(), or head_ttl running out: the joints
// crossfade back to their owner's angle over XFADE_TICKS.
// arbiter_head_held() is TELEMETRY flags bit 5 (HEAD_HELD).
// (A held joint is recorded as owned by OWN_PI_HOLD, so a release is a
// change of owner: the crossfade is the usual hand-over.)
inline void arbiter_head_release(Arbiter& a) { a.head_ttl = 0; }
inline bool arbiter_head_held(const Arbiter& a) { return a.head_ttl != 0; }

// True while the IDLE mover is still moving to its posture.
inline bool arbiter_idle_moving(const Arbiter& a) { return a.idle.i < a.idle.n; }

// One tick of steps 1-4. Writes all 16 channel counts (unused channels and
// LIMP joints full-off). bal: the balance corrections to add to joints owned
// by a joint-space owner (null = none). The caller decides when balance runs
// (body.cpp); this only applies the current corrections. j: this tick's
// angles from core/stream.h (stream_joints, canonical order), or null:
// with `stream` the stream's pose (JOINT_OFF head joints stay IDLE's),
// else STANCE's legs in j[3..10]. stream: the POSE stream holds the joints.
// ev (null: none): where EVENT JOINT_TRAVEL goes, stamped tick and epoch:
// once per run of a joint past its servo's travel, when the cut stops
// growing (or the run ends first), arg = joint id << 12 | the largest cut
// in quarter degrees (12 bits, signed, saturated).
void arbiter_run(Arbiter& a, const JointCal& cal, uint16_t counts[JOINT_COUNT], const Balance* bal,
                 const int16_t* j = 0, bool stream = false, EventQueue* ev = 0, uint16_t tick = 0,
                 uint8_t epoch = 0);

#endif
