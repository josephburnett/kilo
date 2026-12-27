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
#include "link/consts.h"
#include "proto/kilo_protocol.h"
#include "planner/fmath.h"
#include "planner/model.h"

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
constexpr uint8_t kTrickLoadWarn = 0x04;  // a servo past [model.servo] hold_kgcm for longer than hold_over_s: a
                                          // warning, not a refusal (the original's tricks, engine/skill.h)

// Wire order of the 11 driven joints as legacy slots (model.py CANONICAL).
extern const uint8_t kCanonical[KILO_JOINT_COUNT];
// The canonical joint that plays joint k when a trick plays mirrored (LF<->RF, RB<->LB; trick_angle also
// negates pan and tail).
extern const uint8_t kMirror[KILO_JOINT_COUNT];

// A wait the player puts after frame `frame` (its move and hold): the keys after it are held back (the
// body holds the frame's pose) until the condition holds, at most max_ticks; then the next frame's move
// starts at once. The get-up's (engine/pop.h) closed loop: the catch waits until he is over his side.
// Read on every TELEMETRY from the frame's move on (mirrored with the trick):
//   kGateStill     every body rate under gate_still_a16() on kGateStillSamples readings in a row;
//   kGateRollPast  he is rolling over his RIGHT side toward upright (mirrored: his left) and, from the
//                  roll and its rate, will be within past_a16 of upright lead_ms from now (once true, it
//                  stays true: he has passed); the rate falling under gate_still_a16() for kGateStillSamples
//                  readings in a row short of it ends the wait too (he stopped: stalled).
enum GateKind : uint8_t { kGateStill = 1, kGateRollPast = 2 };
// a16/s: still (the body's [fall] still_dps, the fall reflex's)
inline int16_t gate_still_a16(const planner::BodyModel& m) { return (int16_t)(m.fall.still_dps * 16); }
constexpr uint8_t kGateStillSamples = KILO_LOOP_RIGHTING_STILL_READINGS;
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
  uint8_t flags;        // kTrickFallOk, kTrickLoadWarn
  uint8_t end_posture;  // KILO_POSTURE_*: the posture the body takes when it ends
  int8_t exp_roll;      // whole degrees, clamped to +-127: the attitude expected (the balance's reference)
  int8_t exp_pitch;
  const Keyframe* frames;
  uint8_t stop_ticks;   // a stop's transition to the end posture (0 = XFADE_TICKS), Trick.stop_ticks
  const TrickGate* gates = nullptr;    // the engine's closed-loop waits (the get-up's)
  uint8_t n_gates = 0;
  // The engine's continuous moves (engine/rear.h, engine/pop.h), watched while they play (GuardWatch,
  // TrickPlayer):
  //   track_a16      TELEMETRY nose up (a16) the model predicts at the end of each frame's move (and its
  //                  hold), in place of the predictor's (the move's own path). The watch follows it from
  //                  frame watch_from's move on until frame watch_until's move starts (0: to the end; the
  //                  rear-up's last move, the sit, is quicker than the servos answer and needs no watch).
  //   track_band_a16 the get-up's alone (FALL_OK: lying, he has no feet under him and no room): the
  //                  measured nose up more than this off the path on kTrackOver readings in a row stops it.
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
  const char* const* frame_names = nullptr;
  const uint8_t* land_to = nullptr;
  const TrickLoad* load = nullptr;  // a move with its own load (the get-up); null: the predictor's
  // A move the predictor does not follow (FALL_OK: the get-up) says what the model has him on at each frame's
  // end itself (POSE support bits, as built: the player mirrors them with the trick; engine/rest.h
  // kNothingPushes where nothing that can push is on the floor). Every other move's support is the
  // predictor's (engine/predict.h).
  const uint8_t* track_support = nullptr;
  // The move's design number (spec [designs], move_design): its engine sets it into every move it makes;
  // the play's log line and its recording's trick MARK carry it. 0: a move with none (the postures, the
  // idle layer's small moves).
  uint16_t design = 0;
};
constexpr uint8_t kNoLanding = 0xFF;
constexpr uint8_t kTrackOver = KILO_LOOP_WATCH_GET_UP_OVER_READINGS;
// The adaptation's band (tricks/player.h adapt): a move held while the error grows past a share of
// this (plus the prediction's own widening for that frame). It stops nothing: the watch's rule does.
constexpr int16_t kAdaptBandA16 = (int16_t)to_a16(KILO_LOOP_WATCH_ADAPT_BAND_DEG);
constexpr uint8_t kMaxSegments = 64;  // the watch follows this many frame plays (a loop's repeats unrolled)

// GuardWatch: fed every TELEMETRY (microseconds since the trick's start on the body, TELEMETRY pitch and
// roll, a16), feed() returns why the trick must be stopped (once; the text lives in the watch), else null.
//
// The model's path: the nose up from Trick.track_a16 (the move's own) or else the predicted pitch given to
// reset(), the roll from the predicted roll; from the frame before (or the first reading) to each frame's
// along its easing, through the move's knot where the model's path bends (engine/predict.h Prediction
// knot_u, knot_pitch, knot_roll: u[f] / 255 of the way along the move into frame f, 0 none; the TELEMETRY
// pitch and roll there, a16). The body answers it as the model's servos do ([model] servo_lag_ms, then a
// first-order servo_tau_ms): the watch follows that answer, not the keys' jumps.
//
// The rule, one for every move the predictor follows (OFF BALANCE): on each axis the measured attitude,
// carried on at the error's rate (measured less the model's, over the last two readings) for as long as
// nothing can act on it yet, past the attitudes the move passes through (its two ends and its knot) by more
// than the room that way (engine/predict.h Prediction room: how far he tips before his centre of mass is
// over the edge of what he stands on), on kRoomOver readings in a row. How long nothing acts: where the
// board's balance corrects that axis on the support both ends of the move declare (all four feet: both; a
// hind foot and no front one: the roll alone; else neither), the error within its reach ([balance]
// max_corr_deg) and its rate within what the correction follows (slew_deg_per_tick a tick), the board takes
// it back: its low-pass (lowpass_shift) and the servos (board_acts_us); else the stop does: the next reading,
// a tick, the servos (stop_acts_us). Behind the move (where the model had him a moment ago) is not past it.
// A move the predictor did not follow, and the get-up, have no room: the get-up's own band watches it.
constexpr uint8_t kRoomOver = KILO_LOOP_WATCH_OVER_READINGS;
// The body's times (us), from its model: the servos' dead time; their dead time and time constant; the
// board's low-pass time constant and the servos (190 ms); the next reading, a tick and the servos (180 ms).
inline uint64_t servo_dead_us(const planner::BodyModel& m) { return (uint64_t)m.servo_lag_ms * 1000u; }
inline uint64_t servo_us(const planner::BodyModel& m) { return (uint64_t)(m.servo_lag_ms + m.servo_tau_ms) * 1000u; }
uint64_t board_acts_us(const planner::BodyModel& m);
inline uint64_t stop_acts_us(const planner::BodyModel& m) {
  return 1000000u / KILO_TELEMETRY_DEFAULT_HZ + (uint64_t)KILO_TICK_MS * 1000u + servo_us(m);
}
// The axes the board's balance corrects on support `support` (POSE support bits): bit 0 the roll, bit 1 the
// pitch.
uint8_t balance_axes(uint8_t support);

struct Knots {
  const uint8_t* u = nullptr;
  const int16_t* pitch = nullptr;
  const int16_t* roll = nullptr;
};

// What the room rule needs per frame (engine/predict.h Prediction): what he stands on, the room each way.
struct Rooms {
  const uint8_t* support = nullptr;
  const int16_t (*deg)[4] = nullptr;  // a16: roll growing, roll falling, pitch growing, pitch falling
};

class GuardWatch {
 public:
  // pitch, roll: the model's TELEMETRY pitch (nose down +) and roll (right side up +) at each frame's end,
  // a16, as the trick plays (mirrored with it); wide: per frame, how much wider the adaptation's band is for
  // its move; knots: where each move's path bends (only with pitch and roll both the predictor's); rooms:
  // the room rule's (null: no rule; the get-up's band alone).
  // m: the body the move is judged on (state/kilo.h Body), which outlives the watch.
  void reset(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const int16_t* pitch = nullptr, const int16_t* roll = nullptr,
             const int16_t* wide = nullptr, const Knots* knots = nullptr, const Rooms* rooms = nullptr);
  const char* feed(uint64_t t_us, int16_t pitch_a16, int16_t roll_a16);
  // The model's commanded path, the servos' dead time late: the nose up at t_us (a16), the frame it is in.
  bool predicted(uint64_t t_us, int16_t* nose_up_a16, uint8_t* frame) const;
  // ...and the roll (a16, TELEMETRY's).
  bool predicted_roll(uint64_t t_us, int16_t* roll_a16) const;
  // The last prediction feed() compared with (a16, the body's answer to the path) and the frame; false
  // before any.
  bool last_predicted(int16_t* nose_up_a16, uint8_t* frame) const {
    *nose_up_a16 = last_pred_;
    *frame = last_frame_;
    return have_pred_;
  }
  bool fired() const { return fired_; }
  void go_on() { fired_ = false; }  // compare on past where it fired (the laptop's, over a recording)
  const char* why() const { return why_; }
  // The last reading's distance from the model's path (a16, the larger axis) and the adaptation's band
  // there; false when that reading was not watched (the player adapts on it: tricks/player.h).
  bool last_off(int16_t* off_a16, int16_t* band_a16) const {
    *off_a16 = last_off_;
    *band_a16 = last_band_;
    return have_off_;
  }
  // The watch fired on the model's path (OFF BALANCE, or the get-up off its path).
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
  // What the last feed() compared, for the flight recorder (spec rec_watch): the watch's clock, the frame,
  // the attitude it expected, per axis (0 the roll, 1 TELEMETRY pitch) the reading carried on at the error's
  // rate past the attitudes the move passes through and the room that way, the readings past it in a row.
  // has_sample(): the last feed() had a prediction to compare with.
  struct Sample {
    uint32_t watch_ms = 0;
    uint8_t frame = 0;
    uint8_t flags = 0;  // KILO_WATCH_FLAGS_*
    uint8_t over = 0;
    int16_t nose_model = 0, roll_model = 0;
    int16_t ahead[2] = {}, room[2] = {};
  };
  bool has_sample() const { return have_sample_; }
  const Sample& sample() const { return sample_; }

 private:
  const planner::BodyModel* m_ = nullptr;
  uint64_t board_us_ = 0;  // board_acts_us(*m_)
  const Trick* t_ = nullptr;
  bool fired_ = false;
  // the frame plays in play order (each one's frame, its move's start and end and its hold's end, us since
  // the play), each frame's first move start (watch_from, watch_until), the attitude before frame 0 (the
  // first reading)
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
  Rooms rooms_;
  int16_t start_a16_ = 0, start_roll_ = 0;
  bool have_start_ = false;
  // the body's answer to the path (a16, nose up and roll) up to fy_us_ (us since the play, dead time off)
  planner::real fy_[2] = {};
  uint64_t fy_us_ = 0;
  bool have_fy_ = false;
  // the last reading's errors (a16, TELEMETRY roll and pitch) and when
  planner::real prev_err_[2] = {};
  uint64_t prev_us_ = 0;
  bool have_prev_ = false;
  uint8_t track_over_ = 0, room_over_ = 0;
  int16_t last_pred_ = 0;
  uint8_t last_frame_ = 0;
  bool have_pred_ = false;
  bool off_path_ = false;
  int16_t last_off_ = 0, last_band_ = 0;
  bool have_off_ = false;
  Worst worst_;
  bool have_worst_ = false;
  Sample sample_;
  bool have_sample_ = false;
  int16_t nose_at(uint8_t frame) const;  // the predicted nose up at frame's end (a16)
  // The commanded path at t (us since the play, no lag): which 0 the nose up, 1 the roll (a16); the segment.
  bool path_at(uint64_t t, int which, planner::real* a16, uint8_t* seg) const;
  // The attitudes the move of segment i passes through (a16: which 0 the nose up, 1 the roll): its ends and
  // its knot.
  void span(uint8_t i, int which, planner::real* lo, planner::real* hi) const;
  char why_[200] = {};
};

// The moves that turn him faster than the board's balance follows ([balance] slew_deg_per_tick a tick): per
// frame from 1 on, the attitude change of the move into it (TELEMETRY pitch: Trick.track_a16's nose up, else
// `pitch`; roll: `roll`, null none; a16) over its time at speed_q6, at the cosine ease's peak (pi/2 x the
// mean). "NAME nose down 115 deg/s, ..." into out (the frame's number without names); the count. Naming is
// all it does: a move is the owner's to change.
int too_fast(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, const int16_t* pitch, const int16_t* roll, char* out, size_t n);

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
