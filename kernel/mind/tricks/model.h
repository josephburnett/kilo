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
#include "proto/kilo_protocol.h"

namespace kilo {
namespace tricks {

constexpr int8_t kAngleUnchanged = -128;
constexpr uint8_t kMaxFrames = 48;  // the original skills written out with the ways in and back (engine/skill.h)
constexpr uint8_t kRepeatForever = 255;
constexpr uint8_t kSpeedUnity = 64;  // speed in 1/64: 64 = 1x
constexpr uint8_t kSpeedMin = 16;    // 0.25x
constexpr uint8_t kMaxGates = 2;

// A keyframe (14 B, the order Python's Keyframe.to_wire() writes): dur
// (ticks from the previous frame, >= 1), hold (ticks at the target), flags
// (bits 0-1 easing, bit 2 balance), ang[11] (whole degrees, canonical
// joint order; -128 = unchanged: the previous frame's by index).
struct Keyframe {
  uint8_t dur, hold, flags;
  int8_t ang[KILO_JOINT_COUNT];
};
enum Easing : uint8_t { kLinear = 0, kCosine = 1, kStep = 2, kEasingReserved = 3 };
constexpr uint8_t kEasingMask = 0x03;
constexpr uint8_t kFrameBalance = 0x04;  // the body's balance on while moving to and holding this frame
constexpr uint8_t kFrameTailTrim = 0x08;  // the player trims the tail with the roll (Trick.tail_trim; the mind only)
// Trick flags.
constexpr uint8_t kTrickBalance = 0x01;
constexpr uint8_t kTrickFallOk = 0x02;  // played while the fall reflex holds him: the get-up (righting)
constexpr uint8_t kTrickLoadWarn = 0x04;  // a servo past [model.servo] hold_kgcm for longer than hold_over_s: a
                                          // warning, not a refusal (the original's tricks, engine/skill.h)

// Wire order of the 11 driven joints as legacy slots (model.py CANONICAL).
extern const uint8_t kCanonical[KILO_JOINT_COUNT];
// The canonical joint that plays joint k when a trick plays mirrored (LF<->RF, RB<->LB; trick_angle also
// negates pan and tail).
extern const uint8_t kMirror[KILO_JOINT_COUNT];

// A check the mind makes while the trick plays (model.py Guard): over the
// second half of frame `frame`'s hold the TELEMETRY nose-up pitch (-pitch)
// must average inside lo..hi and |roll| stay within roll_max (all a16, 1/16
// deg), or the player stops it.
// push_a16 (0 = none; model.py Guard.push_roll): from the start of the
// frame's move to that window the roll may move at most this far from the
// last reading before the move (two readings in a row past it: stop).
struct TrickGuard {
  uint8_t frame;
  int16_t lo_a16;
  int16_t hi_a16;
  int16_t roll_a16;
  const char* name;
  int16_t push_a16 = 0;
};

// A wait the player puts after frame `frame` (its move and hold): the keys after it are held back (the
// body holds the frame's pose) until the condition holds, at most max_ticks; then the next frame's move
// starts at once. The get-up's (engine/pop.h) closed loop: the catch waits until he is over his side.
// Read on every TELEMETRY from the frame's move on (mirrored with the trick):
//   kGateStill     every body rate under kGateStillA16 on kGateStillSamples readings in a row;
//   kGateRollPast  he is rolling over his RIGHT side toward upright (mirrored: his left) and, from the
//                  roll and its rate, will be within past_a16 of upright lead_ms from now (once true, it
//                  stays true: he has passed); the rate falling under kGateStillA16 for kGateStillSamples
//                  readings in a row short of it ends the wait too (he stopped: stalled).
enum GateKind : uint8_t { kGateStill = 1, kGateRollPast = 2 };
constexpr int16_t kGateStillA16 = 20 * 16;  // deg/s: still (the body's FALL_STILL_DPS)
constexpr uint8_t kGateStillSamples = 5;
struct TrickGate {
  uint8_t frame;
  uint8_t kind;        // GateKind
  int16_t past_a16;    // kGateRollPast: within this of upright (1/16 deg)
  uint16_t lead_ms;    // kGateRollPast: where he will be this long from now
  uint8_t max_ticks;   // open anyway after this
};
// How a gate opened (PlayResult.gate_how).
enum GateHow : uint8_t { kGateNotYet = 0, kGateMet = 1, kGateStalled = 2, kGateTimedOut = 3 };
const char* gate_how_name(uint8_t how);
// The distance (a16, 0..360 deg) from upright of roll `roll_a16` (TELEMETRY), going round through his
// right side (mirrored: his left): 0 upright, 90 on that side, 180 on his back, 270 on the other side.
int32_t roll_to_go_a16(int16_t roll_a16, bool mirror);
// An angle difference (a16) the shorter way round: -180 (exclusive) .. 180 degrees.
int32_t wrap_a16(int32_t d);

// The servo load a move made with its own checks carries (the get-up, engine/pop.h: it is not followed by the
// predictor, engine/predict.h, whose rest finder cannot follow a throw): the most any leg servo carries along
// it (kg cm), which joint (canonical: shoulders 3..6, knees 7..10, as built), in the move into which frame,
// and seconds past [model.servo] hold_kgcm. The player logs it at the start and refuses the move past
// hold_over_s, as it does for every predicted move.
struct TrickLoad {
  float kgcm;
  uint8_t joint;
  uint8_t frame;
  float over_s;
};

struct Trick {
  const char* name;    // the Kilo name ("sniff", "be_standing", "paw_wash")
  const char* legacy;  // the original's token ("snf"), "" for the engine's own moves
  uint8_t n_frames;
  uint8_t loop_start;
  uint8_t loop_end;
  uint8_t repeats;      // total plays of the loop: 0 and 1 once, 255 until stopped
  uint16_t joint_mask;  // u16 over the 16 legacy slots
  uint8_t flags;        // kTrickBalance, kTrickFallOk
  uint8_t end_posture;  // KILO_POSTURE_*: the posture the body takes when it ends
  int8_t exp_roll;      // whole degrees, clamped to +-127: the attitude expected (the balance's reference)
  int8_t exp_pitch;
  const Keyframe* frames;
  uint8_t stop_ticks;   // a stop's transition to the end posture (0 = XFADE_TICKS), Trick.stop_ticks
  const TrickGuard* guards = nullptr;  // Trick.guards
  uint8_t n_guards = 0;
  int16_t roll_max_a16 = 0;            // Trick.roll_max (0 = none), a16
  const TrickGate* gates = nullptr;    // the engine's closed-loop waits (the get-up's)
  uint8_t n_gates = 0;
  // The engine's continuous moves (engine/rear.h), watched while they play (GuardWatch, TrickPlayer):
  //   track_a16      TELEMETRY nose up (a16) the model predicts at the end of each frame's move (and its
  //                  hold); between, along the frame's easing, kTrackLagUs late (the servos' dead time
  //                  and lag). From frame watch_from's move on, the measured nose up more than
  //                  track_band_a16 off it on kTrackOver readings in a row stops the trick ("off the path"),
  //                  until frame watch_until's move starts (0: to the end; the rear-up's last move, the sit,
  //                  is quicker than the prediction's lag and needs no watch).
  //   pitch_max_a16  nose up past this on two readings in a row stops it (0: none).
  //   rate_max_a16   the nose rising faster than this (a16 per second), two readings in a row, from frame
  //                  watch_from on, stops it: going over backward (0: none).
  //   tail_trim      on kFrameTailTrim frames the player adds tail_trim degrees of tail per degree of roll
  //                  away from the roll at the play's start (TELEMETRY's, right side up +), at most
  //                  tail_trim_max either way: the tail's tip swung toward the side that sinks (the sign
  //                  includes [model.tail] sign).
  //   land_to        a stop (a guard, a key) while frame f plays goes on from frame land_to[f] instead of the
  //                  straight line to the end posture: the planned way down from there (kNoLanding: the
  //                  straight line). The player then plays to the trick's last frame and ends STOPPED.
  //   frame_names    for the log (null: numbers).
  //   track_roll_a16 TELEMETRY roll (a16, right side up +) the model predicts at the end of each frame's move
  //                  (null: none). With it, each key's POSE carries the frame's predicted pitch and roll as
  //                  its expected attitude (in place of exp_pitch, exp_roll), and the log line has the roll's
  //                  prediction too (engine/skill.h).
  const int16_t* track_a16 = nullptr;
  const int16_t* track_roll_a16 = nullptr;
  int16_t track_band_a16 = 0;
  uint8_t watch_from = 0;
  uint8_t watch_until = 0;
  int16_t pitch_max_a16 = 0;
  int16_t rate_max_a16 = 0;
  int8_t tail_trim = 0;
  int8_t tail_trim_max = 0;
  const char* const* frame_names = nullptr;
  const uint8_t* land_to = nullptr;
  const TrickLoad* load = nullptr;  // a move with its own load (the get-up); null: the predictor's
  // The move's design number (spec [designs], move_design): its engine sets it into every move it makes;
  // the play's log line and its recording's trick MARK carry it. 0: a move with none (the postures, the
  // idle layer's small moves).
  uint16_t design = 0;
};
constexpr uint8_t kNoLanding = 0xFF;
constexpr uint64_t kTrackLagUs = 120000;  // the model's servo dead time + lag (50 + 70 ms)
constexpr uint8_t kTrackOver = 3;
// The watch on every other move (the attitude path engine/predict.h gives the player): roll and nose up
// more than kWatchBandA16 (plus the prediction's own widening for that frame) off the model's on
// kWatchOver readings in a row (0.2 s at 25 a second): OFF BALANCE.
constexpr int16_t kWatchBandA16 = 8 * 16;
constexpr uint8_t kWatchOver = 5;
constexpr uint8_t kMaxSegments = 64;  // the watch follows this many frame plays (a loop's repeats unrolled)

// GuardWatch: fed every TELEMETRY (microseconds since the trick's start on
// the body, TELEMETRY pitch and roll, a16), feed() returns why the trick must be
// stopped (once; the text lives in the watch), else null.
//
// The path watch compares the measured attitude with the model's along the trick, both axes: the nose up
// from Trick.track_a16 (the rear-up's own, with its band) or else from the predicted pitch given to
// reset(), the roll from the predicted roll; between two frames along the frame's easing, kTrackLagUs late.
// Where the model's path into each frame bends (engine/predict.h Prediction knot_u, knot_pitch, knot_roll):
// u[f] / 255 of the way along the move into frame f (0: none), the TELEMETRY pitch and roll there, a16.
struct Knots {
  const uint8_t* u = nullptr;
  const int16_t* pitch = nullptr;
  const int16_t* roll = nullptr;
};

class GuardWatch {
 public:
  static constexpr uint8_t kMaxGuards = 8;
  static constexpr uint32_t kEarlyTicks = 2;  // player.py GUARD_EARLY_TICKS
  // pitch, roll: the model's TELEMETRY pitch (nose down +) and roll (right side up +) at each frame's end,
  // a16, as the trick plays (mirrored with it); wide: per frame, how much wider the band is for its move;
  // knots: where each move's path bends (the path goes through it; only with pitch and roll both the
  // predictor's). Null: none (the rear-up's own nose-up track still watches).
  void reset(const Trick& t, uint8_t speed_q6, const int16_t* pitch = nullptr, const int16_t* roll = nullptr,
             const int16_t* wide = nullptr, const Knots* knots = nullptr);
  // rate_pitch_a16: TELEMETRY's pitch rate (nose down +, a16 per second; the rate guard).
  const char* feed(uint64_t t_us, int16_t pitch_a16, int16_t roll_a16, int16_t rate_pitch_a16 = 0);
  // The path watch: the nose up the model predicts at t_us (a16), the frame it is in.
  bool predicted(uint64_t t_us, int16_t* nose_up_a16, uint8_t* frame) const;
  // ...and the roll (a16, TELEMETRY's).
  bool predicted_roll(uint64_t t_us, int16_t* roll_a16) const;
  // The last prediction feed() compared with (a16) and the frame; false before any.
  bool last_predicted(int16_t* nose_up_a16, uint8_t* frame) const {
    *nose_up_a16 = last_pred_;
    *frame = last_frame_;
    return have_pred_;
  }
  bool fired() const { return fired_; }
  const char* why() const { return why_; }
  // The last reading's distance from the model's path (a16, the larger axis) and the band it is held to
  // there; false when that reading was not watched (the player adapts on it: tricks/player.h).
  bool last_off(int16_t* off_a16, int16_t* band_a16) const {
    *off_a16 = last_off_;
    *band_a16 = last_band_;
    return have_off_;
  }
  // The path watch fired (he left the model's attitude path: off balance, or the rear-up off its path).
  bool off_path() const { return off_path_; }
  // How far he got from the model's path at most (a16, measured minus model), where and when; false
  // when nothing was compared.
  struct Worst {
    int16_t roll = 0, roll_model = 0, nose = 0, nose_model = 0;  // the readings and the model's at the worst
    int16_t d = 0;          // the larger of the two differences (a16, unsigned)
    bool roll_axis = false; // which axis it was
    uint8_t frame = 0;
    uint32_t at_ms = 0;
  };
  bool worst(Worst* w) const {
    *w = worst_;
    return have_worst_;
  }
  // when guard i decides (us since the play), for the tests
  uint64_t decide_us(uint8_t i) const { return i < n_ ? decide_us_[i] : 0; }

 private:
  const Trick* t_ = nullptr;
  uint8_t n_ = 0;
  uint64_t from_us_[kMaxGuards] = {};
  uint64_t decide_us_[kMaxGuards] = {};
  uint64_t move_us_[kMaxGuards] = {};  // the guarded frame's move starts (push_a16)
  int16_t roll0_[kMaxGuards] = {};     // the last roll before it
  bool have_roll0_[kMaxGuards] = {};
  uint8_t push_over_[kMaxGuards] = {};
  int32_t sum_[kMaxGuards] = {};
  uint16_t count_[kMaxGuards] = {};
  bool done_[kMaxGuards] = {};
  uint8_t over_ = 0;
  bool fired_ = false;
  // the path watch: the frame plays in play order (each one's frame, its move's start and end and its
  // hold's end, us since the play), each frame's first move start (watch_from, watch_until), the attitude
  // before frame 0 (the first reading)
  struct Segment {
    uint8_t frame;
    uint64_t from, to, end;
  };
  Segment seg_[kMaxSegments] = {};
  uint8_t nseg_ = 0;
  uint64_t f_from_[kMaxFrames] = {};
  uint8_t nf_ = 0;
  const int16_t* pitch_ = nullptr;  // the predicted path (reset())
  const int16_t* roll_ = nullptr;
  const int16_t* wide_ = nullptr;
  Knots knots_;
  int16_t start_a16_ = 0, start_roll_ = 0;
  bool have_start_ = false;
  uint8_t track_over_ = 0, pitch_over_ = 0, rate_over_ = 0, roll_track_over_ = 0;
  int16_t last_pred_ = 0;
  uint8_t last_frame_ = 0;
  bool have_pred_ = false;
  bool off_path_ = false;
  int16_t last_off_ = 0, last_band_ = 0;
  bool have_off_ = false;
  Worst worst_;
  bool have_worst_ = false;
  int16_t nose_at(uint8_t frame) const;  // the predicted nose up at frame's end (a16)
  bool path_at(uint64_t t_us, int which, int16_t* a16, uint8_t* frame) const;
  char why_[144] = {};
};

// a16 (1/16 deg) as "-12.3" into buf (12 B).
const char* fmt_a16(char* buf, int a16);

// CRC-16/CCITT-FALSE over the n x 14 B frame array: which version of a
// trick played (the flight recorder's trick lines).
uint16_t trick_crc16(const Trick& t);
// model.py trick_id_for: a stable 1..254 tag, crc_hqx(header(0)[1:] + frames,
// 0xFFFF) % 254 + 1, the header packed as the 11 B the body's store took.
uint8_t trick_id_for(const Trick& t);
// The design number of the move asked for by `name` (spec [designs]: "hi", "rear_up", "wash_face", "pop"):
// raised when the move is redesigned, so its battery (power/battery.h move_min_mv) and kilo log battery
// count only plays of its current design. 0: no such move.
uint16_t move_design(const char* name);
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
  // Go on from frame `frame`'s move, its key `at` ticks after the trick's start plus the move (a trick that
  // plays once: the landing, Trick.land_to).
  void seek(uint8_t frame, uint32_t at) {
    frame_ = frame;
    phase_ = 0;
    done_ = false;
    at_ = at;
  }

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
