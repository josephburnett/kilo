// model: a move as keyframes, and their timing as the mind plays them through
// the POSE stream (tricks/player.h). Every Trick is made by the movement
// engine from the one body model when it is asked for (engine/posture.h,
// skill.h, paw.h, stretch.h, pee.h, rear.h, pop.h): there is no recorded
// library. Python reads the same keyframes from the flight recorder
// (kilo/tricks/model.py: Trick.begin, crc16, problems, trick_id_for): the
// header fields and the 14 B keyframes as Python's Trick.begin() and
// Keyframe.to_wire() make them (angles whole degrees, -128 = unchanged,
// canonical joint order). The player mirrors and changes speed as it makes
// the stream's keys.
#ifndef KILO_MIND_TRICKS_MODEL_H
#define KILO_MIND_TRICKS_MODEL_H
#include <stdint.h>
#include "engine/servo_load.h"
#include "link/consts.h"
#include "proto/kilo_protocol.h"
#include "planner/fmath.h"
#include "planner/model.h"

namespace kilo {
namespace engine {
struct Prediction;  // engine/predict.h
}
namespace tricks {

constexpr int8_t kAngleUnchanged = -128;
constexpr uint8_t kMaxFrames = 48;  // the original skills written out with the ways in and back (engine/skill.h)
constexpr uint8_t kRepeatForever = 255;
constexpr uint8_t kSpeedUnity = 64;  // speed in 1/64: 64 = 1x
constexpr uint8_t kSpeedMin = 16;    // 0.25x
constexpr uint8_t kMaxGates = 2;

// A keyframe (14 B, the order Python's Keyframe.to_wire() writes): dur
// (ticks from the previous frame, >= 1), hold (ticks at the target), flags
// (bits 0-1 easing), ang[11] (whole degrees, canonical joint order; -128 =
// unchanged: the previous frame's by index).
struct Keyframe {
  uint8_t dur, hold, flags;
  int8_t ang[KILO_JOINT_COUNT];
};
enum Easing : uint8_t { kLinear = 0, kCosine = 1, kStep = 2, kEasingReserved = 3 };
constexpr uint8_t kEasingMask = 0x03;
// Trick flags.
constexpr uint8_t kTrickFallOk = 0x02;  // played while the fall reflex holds him: the get-up (righting)
// Its keys leave the pan and the tilt to whoever holds the head (POSE head NOT_HELD), whatever its frames have there:
// a posture move. A look in force keeps the head, or it goes to the posture's own at the rate of his looks
// (request/request.h head_rest): never with the legs, in the legs' time. The frames keep the posture's head, which is
// what the predictor and the makers' kept ways go by.
constexpr uint8_t kTrickHeadFree = 0x04;

// Wire order of the 11 driven joints as legacy slots (model.py CANONICAL).
extern const uint8_t kCanonical[KILO_JOINT_COUNT];
// The canonical joint that plays joint k when a trick plays mirrored (LF<->RF, RB<->LB; trick_angle also
// negates pan and tail).
extern const uint8_t kMirror[KILO_JOINT_COUNT];

// A wait the player puts after frame `frame` (its move and hold): the keys after it are held back (the
// body holds the frame's pose) until the condition holds, at most max_ticks; then the next frame's move
// starts at once. The get-up's (engine/pop.h) closed loop: the catch waits until he is over his side.
// Read on every TELEMETRY from the frame's move on (mirrored with the trick):
//   kGateStill     at rest (perception/stillness.h Rest) on still_readings in a row;
//   kGateRollPast  he is rolling over his RIGHT side toward upright (mirrored: his left) and, from the
//                  roll and its rate, will be within past_a16 of upright lead_ms from now (once true, it
//                  stays true: he has passed); the roll at rest (Roll) for still_readings
//                  in a row short of it ends the wait too (he stopped: stalled).
enum GateKind : uint8_t { kGateStill = 1, kGateRollPast = 2 };
struct TrickGate {
  uint8_t frame;
  uint8_t kind;        // GateKind
  int16_t past_a16;    // kGateRollPast: within this of upright (1/16 deg)
  uint16_t lead_ms;    // kGateRollPast: where he will be this long from now
  uint8_t max_ticks;   // open anyway after this
  uint8_t still_readings;  // at rest: this many readings in a row
};
// How a gate opened (PlayResult.gate_how).
enum GateHow : uint8_t { kGateNotYet = 0, kGateMet = 1, kGateStalled = 2, kGateTimedOut = 3 };
const char* gate_how_name(uint8_t how);
// The distance (a16, 0..360 deg) from upright of roll `roll_a16` (TELEMETRY), going round through his
// right side (mirrored: his left): 0 upright, 90 on that side, 180 on his back, 270 on the other side.
int32_t roll_to_go_a16(int16_t roll_a16, bool mirror);

struct Trick {
  const char* name;    // the Kilo name ("sniff", "be_standing", "paw_wash")
  const char* legacy;  // the original's token ("snf"), "" for the engine's own moves
  uint8_t n_frames;
  uint8_t loop_start;
  uint8_t loop_end;
  uint8_t repeats;      // total plays of the loop: 0 and 1 once, 255 until stopped
  uint16_t joint_mask;  // u16 over the 16 legacy slots
  uint8_t flags;        // kTrickFallOk, kTrickHeadFree
  uint8_t end_posture;  // KILO_POSTURE_*: the posture the body takes when it ends
  int8_t exp_roll;      // whole degrees, clamped to +-127: the attitude expected (the balance's reference)
  int8_t exp_pitch;
  const Keyframe* frames;
  uint8_t stop_ticks;   // a stop's transition to the end posture (0 = XFADE_TICKS), Trick.stop_ticks
  const TrickGate* gates = nullptr;    // the engine's closed-loop waits (the get-up's)
  uint8_t n_gates = 0;
  // The engine's continuous moves (engine/rear.h, engine/pop.h), watched while they play (watch/watch.h,
  // TrickPlayer):
  //   watch_from, watch_until  judged from the one frame's move on until the other's starts (0: to the end; the
  //                  rear-up's last move is quicker than the servos answer and needs no watch).
  //   land_to        a stop (a guard, a key) while frame f plays goes on from frame land_to[f] instead of the
  //                  straight line to the end posture: the planned way down from there (kNoLanding: the
  //                  straight line). The player then plays to the trick's last frame and ends STOPPED.
  //   frame_names    for the log (null: numbers).
  uint8_t watch_from = 0;
  uint8_t watch_until = 0;
  const char* const* frame_names = nullptr;
  const uint8_t* land_to = nullptr;
  //   nominal_band   the watch's band is widened by the nominal model's path alone, not by the models with his centre of mass
  //                  off (the original's tricks, the rear-up)
  //   may_hold       the watch may hold the keys until he settles (not the rear-up's: it stands there on its hind feet)
  bool nominal_band = false;
  bool may_hold = true;
  // What its maker worked out of it, as built (the player mirrors it with the trick): the get-up's whole prediction
  // (FALL_OK: the predictor's rest finder cannot follow a throw), and the attitudes a skill's keys carry, of its
  // angles before they were cut to whole degrees (engine/skill.h). Null: the predictor's is all there is.
  const engine::Prediction* own = nullptr;
  // The move's design number (spec [designs], move_design): its engine sets it into every move it makes;
  // the play's log line and its PLAY_BEGIN carry it. 0: a move with none (the postures, the
  // idle layer's small moves).
  uint16_t design = 0;
};
constexpr uint8_t kNoLanding = 0xFF;
constexpr const char* kBoardChange = "the board's own change";  // Trick.name of one the board makes by itself (engine/posture.h)
// The moves that turn him faster than the board's balance follows ([balance] slew_deg_per_tick a tick): per
// frame from 1 on, the attitude change of the move into it by its prediction (the pitch: the keys' own) over its time
// at speed_q6, at the cosine ease's peak (pi/2 x the mean). Saying so is all it does: a move is the owner's to change.
struct TooFast {
  int16_t follows = 0;               // what the balance follows, deg/s
  uint8_t n = 0;                     // the moves that are faster, in order:
  struct {
    uint8_t frame;                   // the move into it
    bool roll;                       // on the roll, else the pitch
    int16_t rate;                    // deg/s, TELEMETRY's signs
  } at[kMaxFrames] = {};
};
TooFast too_fast(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const engine::Prediction& p);

// a16 (1/16 deg) as "-12.3" into buf (12 B).
const char* fmt_a16(char* buf, int a16);

// CRC-16/CCITT-FALSE over the n x 14 B frame array: which version of a
// trick played (the flight recorder's trick lines).
uint16_t trick_crc16(const Trick& t);
// model.py trick_id_for: a stable 1..254 tag, crc_hqx(header(0)[1:] + frames,
// 0xFFFF) % 254 + 1, the header packed as the 11 B the body's store took.
uint8_t trick_id_for(const Trick& t);
// Which move a play of this name is: the one definition, for whoever asks (the check, the battery, the learning over the
// recordings). A move made in variants plays under the variant's name ("pee_sit") and is asked for, limited and learned
// under its own ("pee").
struct MoveId {
  const char* move;     // the name it is asked for by; a name nobody knows: itself
  uint16_t design = 0;  // spec [designs], raised when the move is redesigned, so that only plays of its current design count
                        // for it (limits/limits.h, power/battery.h move_min_mv); 0: a move with none, and nothing is learned of it
  bool known = false;   // false: no name of a move, which whoever finds it records (CHECK found NO_DESIGN)
};
MoveId move_of(const char* played);
inline uint16_t move_design(const char* name) { return move_of(name).design; }
// model.py problems(): null when the player can play it, else the first
// problem. Checks the frame count, loop, joint mask (every leg joint is
// the stream's: a trick drives all eight; the head joints it may leave),
// dur, the reserved easing, frame 0 setting every leg joint, and the angles
// against the spec's joint limits.
const char* trick_problem(const Trick& t);

// round(speed x 64), 0 when outside 16..255 (0.25x..3.98x).
uint8_t speed_q6(double speed);

// ---- the timing ---------------------------------------------------------------------------

// Ticks a phase of n ticks takes at speed_q6: ceil(n x 64 / speed).
uint32_t phase_ticks(uint32_t n, uint8_t speed_q6 = kSpeedUnity);
// How far along a cosine-eased move is, u of its time gone (both 0 to 1).
planner::real eased(planner::real u);
// Ticks from the trick's start to its last key; false for a trick that
// loops until stopped.
bool total_ticks(const Trick& t, uint8_t speed_q6, uint32_t* ticks);

// One key of a trick for the POSE stream: frame `frame`'s pose, reached
// `at` ticks after the trick's start, along `ease` (kLinear or kCosine).
struct TrickKey {
  uint32_t at;
  uint8_t frame;
  uint8_t ease;
  bool hold;  // the end of the frame's hold (the pose unchanged since the last key)
};

// The keys of a trick in play order (frames 0..loop_end, the loop's repeats,
// the rest; a loop until stopped repeats for ever): per frame a key at the
// end of its move (dur, eased as the frame says; a step is a key one tick
// after the last and a hold key at the move's end) and one at the end of
// its hold (if any), each phase ceil(n x 64 / speed) ticks.
class KeySeq {
 public:
  KeySeq(const Trick& t, uint8_t speed_q6 = kSpeedUnity) : t_(&t), speed_(speed_q6) {}
  KeySeq() = default;
  // The next key; false after the last.
  bool next(TrickKey* k);

 private:
  const Trick* t_ = nullptr;
  uint8_t speed_ = kSpeedUnity;
  uint8_t frame_ = 0;
  uint8_t phase_ = 0;  // 0 the move, 1 a step's rest of the move, 2 the hold
  uint8_t plays_ = 0;
  bool done_ = false;
  uint32_t at_ = 0;
};

// Frame f's angle of canonical joint k, a16, with -128 resolved to the last
// frame before it (by index) that sets it, mirrored (L/R legs swapped, pan
// and tail negated) if asked; KILO_HEAD_NOT_HELD when no frame up to f sets
// it (a head joint left to the body's posture).
int16_t trick_angle(const Trick& t, uint8_t f, uint8_t k, bool mirror);

}  // namespace tricks
}  // namespace kilo

#endif
