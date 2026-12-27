// player: plays any move the engine made (a posture move, a trick, a get-up) through the body's
// POSE stream, as a cooperative state machine (the body
// stores and plays no tricks; the mind sends each
// keyframe as a pose for the body to reach by its tick, and the body moves
// there by itself, in a straight line or along a cosine as the frame says,
// correcting its balance where the frame asks for it).
//
// A play (start()):
// 1. Waits for the body to be heard on this connection, its epoch and its
//    clock (TELEMETRY: engine::BodyClock), at most kStartWaitUs.
// 2. Clears the latched SET_POSTURE goal (a refresh would end the stream),
//    then sends the keys (KeySeq: per frame its move's end, a step's jump,
//    its hold's end) as POSE with every leg as joint angles, the head joints
//    the trick sets (the others left to the body's posture), the attitude
//    the model predicts as the balance's reference and the feet and tail it
//    has on the floor as the support the body balances through, EASE
//    for a cosine frame, FALL_OK for a get-up. The trick starts on the body's
//    next tick: frame 0's move from wherever the joints are, its key at
//    start + its dur (never closer than KILO_POSE_LOOKAHEAD_TICKS: a key
//    that close, and the ones after it, wait the difference). Each
//    key goes out once the one before it is within KILO_POSE_LOOKAHEAD_TICKS
//    of the body's tick, so the body always holds the next one.
//    A trick with gates (model.h TrickGate: the get-up's closed loop) holds
//    the keys after a gated frame back until its condition holds or its
//    max_ticks pass (the body holds the frame's pose meanwhile: a stream of
//    joint angles that runs out is held); the next frame's move then starts
//    at once, and every key after it is that much later.
// 3. When the body's TELEMETRY tick reaches the last key it is done: the
//    trick's end posture as a SET_POSTURE goal over XFADE_TICKS (that ends
//    the stream: the body takes the posture from where the trick left the
//    joints), cleared again once the body has left the stream; then Done
//    DONE. A trick that loops until stopped never gets there.
// 4. stop() (or the watch: model.h GuardWatch reads every TELEMETRY): in a frame with a landing (Trick.land_to) the keys go on from the landing
//    frame to the trick's end, then Done STOPPED; otherwise one last key, the end posture's joints with
//    the attitude the model predicts there (spec [[postures]]), reached over the transition asked for
//    (the trick's stop_ticks by default), then the end posture latched and Done STOPPED (result().guard
//    says which guard). A get-up (FALL_OK) stops with the end posture at once (the board's change). EVENT FELL: Done FELL (the fall reflex has the
//    joints). The stream ended by someone else (EVENT STREAM_STOPPED, an
//    epoch change, the body leaving mode STREAM): Done PREEMPTED. POSE
//    refused, the link lost, keys not reached within kDoneMarginUs of the
//    last one's tick: Failed.
// cancel() stops a play not yet done.
//
// The error stream adapts the move: while a move
// the watch follows plays (not a get-up, not the rear-up on its own path), a reading more than kAdaptStartPct
// of the adaptation's band
// (model.h kAdaptBandA16) off the model's path, kAdaptOver readings in a row (0.2 s), HOLDS it: no further key
// goes out (the body finishes the keys it has, at most the look-ahead, and holds that pose), the watch's clock
// runs on to that last key and stops there, until kAdaptSettle readings in a row are back within kAdaptSettlePct of the band, or
// kAdaptMaxUs; then the keys go on, each that much later. At most kAdaptMaxHolds a play; the watch's rule
// still stops it (OFF BALANCE). Each hold is a log line ("ADAPT"), result().adapted counts them, the
// flight recorder's watch mark and the session's tricks line carry the count.
//
// Every move is watched. Before step 2 the player has
// the one predictor (engine/predict.h) work out, a slice per pass, what the body model says the trick
// does to his attitude, from the posture he is in (the latched SET_POSTURE goal's), mirrored as it plays
// (kept for the last kCacheSize tricks). Then:
// - a trick the model says tips him over is refused (Failed, result().refused): never played. The get-up
//   (FALL_OK) and the rear-up (its own path, planned on the same model with its own checks) are not. A trick
//   the model gives no prediction of is refused too ("no prediction from the model"): the get-up alone
//   brings its own (engine/pop.h: its attitudes, its load, its support);
// - every POSE carries the model's TELEMETRY pitch and roll at that key: the board's balance reference and
//   the zero of the error it reports (TELEMETRY ref_* while a stream plays), and the support: what of the
//   model's contacts there can push (the feet, the tail's tip), which the board balances through (all four
//   feet in joint space; the hind feet, with or without the tail's tip, the roll through the hind legs;
//   three feet held; nothing that can push, engine/rest.h kNothingPushes, decaying). The pitch carries up to
//   90 deg (the rear-up's stand: 68.5);
// - the watch (GuardWatch) compares every TELEMETRY with that path: on either axis past the move by more
//   than the model's room that way, with what the board cannot take back before it acts (model.h; where
//   nothing pushes the board takes nothing back), is OFF BALANCE: a warning line, result().off_balance, and
//   the trick stops (a landing, else the end posture over its stop_ticks); at the end the log line says how
//   far off the model it got at most.
#ifndef KILO_MIND_TRICKS_PLAYER_H
#define KILO_MIND_TRICKS_PLAYER_H
#include <stdint.h>
#include "link/serial_link.h"
#include "engine/predict.h"
#include "engine/walker.h"
#include "platform.h"
#include "tricks/model.h"

namespace kilo {
namespace request {
class Requests;  // the one path that starts a move (request/request.h)
}
struct EngineTestAccess;  // the host tests' access to the engines themselves (kernel/host/tests/fakes.h)
namespace tricks {

// The feed's waits (spec [loops.feed]): the body not heard, the last key not reached, the stream's end.
constexpr uint64_t kStartWaitUs = KILO_LOOP_FEED_PLAY_START_MS * 1000u;
constexpr uint64_t kDoneMarginUs = KILO_LOOP_FEED_PLAY_LATE_MS * 1000u;
constexpr uint64_t kEndWaitUs = KILO_LOOP_FEED_PLAY_END_MS * 1000u;
// The adaptation (above; spec [loops.watch]): a hold starts past a share of the band for some readings in a
// row, and ends within a smaller share of it for some, or after kAdaptMaxUs.
constexpr int kAdaptStartPct = KILO_LOOP_WATCH_ADAPT_START_PCT;
constexpr uint8_t kAdaptOver = KILO_LOOP_WATCH_ADAPT_START_READINGS;
constexpr int kAdaptSettlePct = KILO_LOOP_WATCH_ADAPT_SETTLE_PCT;
constexpr uint8_t kAdaptSettle = KILO_LOOP_WATCH_ADAPT_SETTLE_READINGS;
constexpr uint64_t kAdaptMaxUs = KILO_LOOP_WATCH_ADAPT_MAX_MS * 1000u;
constexpr uint8_t kAdaptMaxHolds = KILO_LOOP_WATCH_ADAPT_MAX_HOLDS;

// How a play ended (Done).
enum DoneReason : uint8_t {
  kDone = 0,       // played to its last key
  kStopped = 1,    // stop(), cancel() or a guard
  kPreempted = 2,  // a reflex, an epoch bump or another goal ended the stream
  kFell = 3,       // the fall reflex took the joints
};
const char* done_reason_name(uint8_t reason);

enum class PlayState : uint8_t {
  Idle,     // never played
  Running,  // starting, playing or ending
  Done,     // ended: reason
  Failed,   // refused, timed out or no link: error
};

// How the last play went.
struct PlayResult {
  PlayState state;
  uint32_t play;         // which start() this is (start() returns it)
  uint8_t trick_id;      // trick_id_for(trick)
  uint8_t reason;        // Done: DoneReason
  uint32_t elapsed_ms;   // the trick's start on the body to its end (the last key, a stop, a fall)
  bool has_expected;
  uint32_t expected_ticks;
  const char* error;     // Failed: why
  const char* guard;     // the mind stopped it: which guard and why (null: it did not)
  uint8_t stop_cause;    // a stop asked (stop()): enum stop_cause ASKED, or REPLACED (a newer key's move)
  // A trick with gates (model.h TrickGate): how each opened and how long it held the trick back, and the
  // roll on the way (roll_to_go_a16, mirrored with the trick): at the first TELEMETRY and the least since.
  uint8_t gate_how[kMaxGates];
  uint16_t gate_wait_ms[kMaxGates];
  int32_t to_go_start_a16;
  int32_t to_go_best_a16;
  // The watch (above): the model's prediction was there; it refused the trick (he would tip); the
  // watch found him off balance (and stopped it); how far off the model he got at most.
  bool predicted;
  bool refused;
  bool off_balance;
  float load_kgcm;  // the model's most a leg servo carries along it (predicted), and seconds past hold_kgcm
  float over_s;
  int8_t load_joint;  // ...which servo (canonical id, as played: mirrored with the trick)
  uint8_t load_frame;  // ...in the move into which frame
  // The furthest frame whose keys went out before a stop or a landing (the last frame when it ran to its
  // end): how far the play got. A play stopped past load_frame has had the move's hardest part
  // (kilo.logs.battery counts its dip).
  uint8_t reached;
  float margin_mm;    // the model's least margin of his weight inside what carries him along it (predicted)
  bool overload;    // played though over_s passes hold_over_s (a kTrickLoadWarn trick: warned, not refused)
  uint8_t adapted;  // holds the error stream asked for (above), and their time in all
  uint32_t adapt_ms;
  bool has_worst;
  GuardWatch::Worst worst;
};

class TrickPlayer {
 public:
  // model: Kilo's body (state/kilo.h Body), which outlives the player: the predictions, the watch and the
  // load check judge by it. still: how still he is (Kilo::now.still), which the gates ask.
  TrickPlayer(SerialLink& link, Clock& clock, Log& log, const planner::BodyModel& model, const perception::Stillness& still)
      : link_(link), clock_(clock), log_(log), model_(model), still_(still) {}
  const planner::BodyModel& model() const { return model_; }
  // The prediction of the play under way or last (valid when result().predicted).
  const engine::Prediction& prediction() const { return pred_; }

  // From the owner's LinkListener.
  void on_telemetry(const kilo_telemetry_t& t);
  void on_event(const kilo_event_t& e);

  // The end posture over transition_ticks (kTrickStopTicks: the trick's own
  // stop_ticks; 0: XFADE_TICKS); cause: why (enum stop_cause ASKED, REPLACED), for the record. A play still
  // starting (nothing sent yet) ends there, Done STOPPED.
  static constexpr int kTrickStopTicks = -1;
  void stop(int transition_ticks = kTrickStopTicks, uint8_t cause = KILO_STOP_CAUSE_ASKED);
  // The transition a stop() with kTrickStopTicks asks for now.
  uint8_t stop_ticks() const { return trick_ != nullptr ? trick_->stop_ticks : 0; }
  // A play not yet done is stopped; nothing when none runs.
  void cancel() {
    if (busy()) stop();
  }

  // Send the keys due, watch the guards and the end. Never blocks.
  void poll();

  // A play is running (starting, playing or ending).
  bool busy() const { return step_ != Step::Idle; }
  // The head's tilt (degrees) of the last key sent that holds it; false when none does.
  bool head_tilt(double* deg) const {
    if (ring_n_ == 0) return false;
    int16_t v = ring_[(ring_n_ - 1) % kRing].m.head[1];
    if (v == (int16_t)KILO_HEAD_NOT_HELD) return false;
    *deg = (double)v / 16;
    return true;
  }
  // Stopped, on its way back: the last key (the end posture, its predicted attitude) is out, not reached.
  bool stopping() const { return stopping_ && step_ == Step::Playing; }
  // Stopped (a guard, a key): on the planned way down (a landing) or on the way back to the end posture;
  // the keys after it no longer follow the frames' times from the play.
  bool stopped() const { return (landing_ || stopping_) && step_ == Step::Playing; }
  const PlayResult& result() const { return result_; }
  // The play before the last start() (a play that ended and a new one started in the same loop pass: how
  // the first ended).
  const PlayResult& previous() const { return previous_; }
  // The trick last started (null before any).
  const Trick* trick() const { return trick_; }
  // The body is playing it: its keys go out (from played_at_us()).
  bool playing() const { return step_ == Step::Playing; }
  // The local time of the trick's start tick on the body (0 before it).
  uint64_t played_at_us() const { return played_at_; }
  uint8_t speed() const { return speed_; }
  // The body tick the play's keys count from (its low 16 bits, TELEMETRY.tick's clock).
  uint16_t base_tick() const { return (uint16_t)(base_ & 0xFFFF); }
  bool mirrored() const { return mirror_; }
  // POSE keys sent in this play.
  uint32_t keys_sent() const { return sent_; }
  // The watch (its last sample: what it compared, for the flight recorder), the readings it has compared
  // since boot, and the tick of the TELEMETRY it compared last.
  const GuardWatch& watch() const { return watch_; }
  uint32_t watch_samples() const { return watch_n_; }
  uint16_t watch_tick() const { return watch_tick_; }
  // Stopped on the planned way down (Trick.land_to): the frame playing then and the one it goes on from.
  bool landing(uint8_t* from, uint8_t* to) const {
    *from = land_from_;
    *to = land_to_;
    return landing_;
  }

 private:
  // Play trick. Returns the play's number (> 0), or 0 with *why set: an
  // invalid trick or speed, or a play still running (stop or cancel it first). Only the request path
  // starts a play (request/request.h); the host tests of the player itself through EngineTestAccess.
  friend class request::Requests;
  friend struct kilo::EngineTestAccess;
  uint32_t start(const Trick& trick, bool mirror = false, uint8_t speed_q6 = kSpeedUnity,
                 const char** why = nullptr);

  enum class Step : uint8_t { Idle, Starting, Playing, Ending };

  bool begin(uint64_t now);
  bool send_key(const TrickKey& k);
  void end_posture(uint8_t ticks);
  void fail(const char* why);
  void ended(uint8_t reason, uint64_t now);  // the stream is over: Ending (or Done at once for FELL, PREEMPTED)
  void finish();
  int64_t body_tick_now(uint64_t now) const;

  SerialLink& link_;
  Clock& clock_;
  Log& log_;
  engine::BodyClock body_;

  Step step_ = Step::Idle;
  const Trick* trick_ = nullptr;
  bool mirror_ = false;
  uint8_t speed_ = kSpeedUnity;
  uint64_t step_at_ = 0;
  uint64_t played_at_ = 0;
  int16_t epoch_ = kNoEpoch;
  uint8_t posture_flags_ = 0;  // the SET_POSTURE goal's flags when the play began (its balance flag)
  bool own_goal_ = false;      // the latched SET_POSTURE is our end posture (cleared once the body has it)

  KeySeq seq_;
  bool have_key_ = false;  // key_ is the next to send
  TrickKey key_ = {};
  int64_t base_ = 0;       // the trick's start tick (unwrapped): a key's tick is base_ + at
  int64_t last_sent_ = 0;  // the tick of the last key sent
  bool all_sent_ = false;
  uint32_t sent_ = 0;
  uint8_t reason_ = kDone;

  GuardWatch watch_;
  // the prediction (engine/predict.h): worked out while Starting, kept for the last kCacheSize tricks
  bool predict_step(uint64_t now);  // true once there is one (or none is wanted)
  bool load_check();                // the servo load: logged; refused past what a servo holds
  const planner::BodyModel& model_;
  const perception::Stillness& still_;
  engine::Predictor predictor_;
  bool predicting_ = false;
  engine::Prediction pred_;
  int16_t own_roll_[kMaxFrames] = {};  // a skill's own roll path, mirrored as it plays
  struct Cached {
    const Trick* trick;
    uint16_t crc;
    bool mirror;
    uint8_t from;  // the posture he started in (0: not known)
    engine::Prediction p;
  };
  static constexpr int kCacheSize = 6;
  Cached cache_[kCacheSize] = {};
  uint8_t cache_next_ = 0;
  uint8_t from_posture_ = 0;
  // the path's log (Trick.track_a16)
  static constexpr uint32_t kTrackLogEvery = 5;  // TELEMETRY readings between lines (0.2 s)
  void track_log(uint64_t at_us, const kilo_telemetry_t& tm);
  uint32_t track_n_ = 0;
  bool land();
  bool landing_ = false;   // stopped: on the trick's planned way down (Trick.land_to)
  uint8_t land_from_ = 0, land_to_ = 0;
  uint32_t watch_n_ = 0;
  uint16_t watch_tick_ = 0;
  bool stopping_ = false;  // stopped: the last key, the end posture with its predicted attitude, sent
  // the adaptation: holding (no key goes out), since when (us since the play), the readings counted, the
  // watch's clock held back in all (us)
  void adapt(uint64_t at, int64_t cur);
  bool adapt_hold_ = false;
  uint64_t adapt_at_ = 0;
  uint8_t adapt_n_ = 0;
  uint64_t held_us_ = 0;
  void stop_stream(uint8_t ticks, uint64_t now);
  void cancel_queued(int64_t cur);  // the keys queued on the body, not reached: replaced by the last reached
  struct Sent {
    int64_t tick;
    kilo_pose_t m;
  };
  static constexpr uint32_t kRing = 8;
  Sent ring_[kRing] = {};
  uint32_t ring_n_ = 0;
  // the gates (model.h TrickGate): the next one, its state, and how far the keys after it were pushed back
  bool gate_blocks(const TrickKey& k, int64_t cur);
  void gate_feed(const kilo_telemetry_t& t);
  bool gate_still(perception::Still s) const;
  uint8_t gate_ = 0;         // the next gate
  int64_t shift_ = 0;        // ticks the keys after the gates opened late are pushed back
  int64_t wait_from_ = -1;   // the body tick its frame's last key was reached (-1: not yet)
  uint8_t last_frame_ = 0;   // the frame of the last key sent
  bool met_ = false;         // its condition held (kGateRollPast: latched)
  bool stalled_ = false;
  uint32_t gate_n_ = 0;      // TELEMETRY readings the next gate has had: only a stillness of its own counts
  bool have_to_go_ = false;
  uint32_t seen_gate_telemetry_ = 0;
  uint32_t seen_telemetry_ = 0;
  bool stream_seen_ = false;  // TELEMETRY mode STREAM since the first key

  uint32_t plays_ = 0;
  PlayResult result_ = {};
  PlayResult previous_ = {};
  char error_[160] = {};
};

}  // namespace tricks
}  // namespace kilo

#endif
