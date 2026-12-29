// player: plays any move the engine made (a posture move, a trick, a get-up) through the body's
// POSE stream, as a cooperative state machine (the body
// stores and plays no tricks; the mind sends each
// keyframe as a pose for the body to reach by its tick, and the body moves
// there by itself, in a straight line or along a cosine as the frame says,
// correcting its balance where the frame asks for it).
//
// A play (start()):
// 1. Waits for the body to be heard on this connection, its epoch and its
//    clock (the stage board_clock's, link/body_clock.h), at most [loops.feed] play_start_ms.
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
// 4. stop() (or the watch, below): the way out of it (engine/way_out.h), from the first tick that can still be changed on
//    (link/body_clock.h open_tick()): in a frame with a landing (Trick.land_to) the frames from there to the trick's
//    end, otherwise straight to the end posture over the transition asked for (the trick's stop_ticks by default). A
//    key goes out once the one before it is reached, so the body may hold one a second and more ahead: every such one is
//    replaced by where the way out has him at its tick. Then the end posture latched and Done STOPPED (result().guard
//    says which guard). A get-up (FALL_OK) stops with the end posture at once (the board's change). EVENT FELL: Done FELL (the fall reflex has the
//    joints). The stream ended by someone else (EVENT STREAM_STOPPED, an
//    epoch change, the body leaving mode STREAM): Done PREEMPTED. POSE
//    refused, the link lost, keys not reached within play_late_ms of the
//    last one's tick: Failed.
// cancel() stops a play not yet done.
//
// While it plays, every TELEMETRY goes to the watch (watch/watch.h) with the path the model predicts (tricks/path.h),
// and the player does what the watch says (enum watch_action):
//   HOLD   no further key goes out (the body finishes the keys it has, the move it is on to its end, and holds that
//          pose); the watch's clock runs on to that last key and stops there;
//   GO_ON  the keys go on, each that much later;
//   STOP   he is off balance: result().off_balance, and the trick stops as by 4.
// From a stop on (the watch's or anyone's) the watch is given what plays then, the landing or the way back, and
// compares him with that; it stops nothing more.
//
// Every move is checked on the model. Before step 2 the player has the one predictor (the stage move_predict) work out,
// a slice per pass, what the body model says the trick does to him, from where he is (state/kilo.h moment_now), mirrored
// as it plays (kept for the last kCacheSize tricks), and the one check (the stage move_check, engine/check.h) says
// whether it may play: refused, whoever asked and whatever it is, it Failed and result().check says by what. A move a
// step past what he has been shown to hold plays as a probe: its recording moves the limit.
// While it plays the ways a stop would take are followed too (foresee_stops(), engine/stops.h) and recorded.
// Every POSE carries the model's TELEMETRY pitch and roll at that key: the board's balance reference and the zero
// of the error it reports (TELEMETRY ref_* while a stream plays), and the support: what of the model's contacts
// there can push (the feet, the tail's tip), which the board balances through (all four feet in joint space; the
// hind feet, with or without the tail's tip, the roll through the hind legs; three feet held; nothing that can
// push, engine/rest.h kNothingPushes, decaying). The pitch carries up to 90 deg (the rear-up's stand: 68.5).
#ifndef KILO_MIND_TRICKS_PLAYER_H
#define KILO_MIND_TRICKS_PLAYER_H
#include <stdint.h>
#include "link/serial_link.h"
#include "engine/check.h"
#include "engine/predict.h"
#include "engine/stops.h"
#include "engine/way_out.h"
#include "engine/walker.h"
#include "limits/limits.h"
#include "request/ends.h"
#include "platform.h"
#include "state/kilo.h"
#include "stream/stage.h"
#include "tricks/gate.h"
#include "tricks/model.h"
#include "watch/watch.h"

namespace kilo {
namespace request {
class Requests;  // the one path that starts a move (request/request.h)
}
struct EngineTestAccess;  // the host tests' access to the engines themselves (kernel/host/tests/fakes.h)
namespace tricks {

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
  uint8_t board_refused; // Failed: the board refused a pose of it (enum goal_refused_reason); 0: it did not
  const char* guard;     // the mind stopped it: which guard and why (null: it did not)
  uint8_t stop_cause;    // a stop asked (stop()): enum stop_cause ASKED, or REPLACED (a newer key's move)
  // A trick with gates (model.h TrickGate): how each opened and how long it held the trick back, and the
  // roll on the way (roll_to_go_a16, mirrored with the trick): at the first TELEMETRY and the least since.
  uint8_t gate_how[kMaxGates];
  uint16_t gate_wait_ms[kMaxGates];
  int32_t to_go_start_a16;
  int32_t to_go_best_a16;
  // The model's prediction was there; what the one check of it said; the watch found him off balance (and stopped it).
  bool predicted;
  engine::Checked check;
  bool off_balance;
  TooFast fast;     // the frames that turn him faster than the board's balance follows
  float load_kgcm;  // the model's most a leg servo carries along it (predicted), and seconds past hold_kgcm
  float over_s;
  int8_t load_joint;  // ...which servo (canonical id, as played: mirrored with the trick)
  uint8_t load_frame;  // ...in the move into which frame
  // The furthest frame whose keys went out before a stop or a landing (the last frame when it ran to its
  // end): how far the play got. A play stopped past load_frame has had the move's hardest part
  // (kilo.logs.battery counts its dip).
  uint8_t reached;
  float margin_mm;    // the model's least margin of his weight inside what carries him along it (predicted)
  uint8_t adapted;  // holds the watch asked for (above), and their time in all
  uint32_t adapt_ms;
  watch::Worst worst;  // the farthest he got from the model
};

class TrickPlayer {
 public:
  // model: Kilo's body (state/kilo.h Body), which outlives the player: the predictions and the load check judge
  // by it. still: how still he is (Kilo::now.sensed.still), which the gates ask. watch: the mind's.
  TrickPlayer(SerialLink& link, Clock& clock, Log& log, const state::Body& model, const perception::Stillness& still,
              watch::Watch& watch)
      : link_(link), clock_(clock), log_(log), model_(model), still_(still), watch_(watch), runner_(watch.stages()) {}
  const state::Body& model() const { return model_; }
  const limits::Evidence& evidence() const { return evidence_; }
  void set_evidence(const limits::Evidence& e) { evidence_ = e; }  // (default: the spec's)
  // The prediction of the play under way or last (valid when result().predicted).
  const engine::Prediction& prediction() const { return predictor_.result(); }
  const engine::Predictor& foreseen() const { return predictor_; }
  const engine::Foresee& foresee() const { return ask_; }  // what it was asked of

  // From the owner's LinkListener.
  // r: the reading as the state has it; board: the board's clock with it in (cross/checks.h BoardClock), which outlives the player.
  void on_telemetry(const state::Reading& r, const BodyClock& board);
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

  // The ways a stop would take, a slice: once a pass, after whoever makes a move has had its share. stops(): so far.
  void foresee_stops();
  const engine::StopFound& stops() const { return stops_.found(); }

  // Send the keys due, watch the guards and the end. Never blocks.
  void poll();

  // A play is running (starting, playing or ending).
  // Who hears that a play is over (the request path, which granted it the body).
  void set_ends(request::MoveEnds* ends) { ends_ = ends; }
  bool busy() const { return step_ != Step::Idle; }
  // Stopped, on its way straight back to the end posture, not there yet.
  bool stopping() const { return stopped() && !out_.landing(); }
  // Stopped (a guard, a key): on the planned way down (a landing) or on the way back to the end posture;
  // the keys after it no longer follow the frames' times from the play.
  bool stopped() const { return leaving_ && step_ == Step::Playing; }
  const PlayResult& result() const { return result_; }
  // The play before the last start() (a play that ended and a new one started in the same loop pass: how
  // the first ended).
  const PlayResult& previous() const { return previous_; }
  // The trick last started (null before any).
  const Trick* trick() const { return trick_; }
  // The body is playing it: its keys go out (from played_at_us()).
  bool playing() const { return step_ == Step::Playing; }
  // The watch holds the move: no key goes out until he settles.
  bool adapting() const { return holding_; }
  // The local time of the trick's start tick on the body (0 before it).
  uint64_t played_at_us() const { return played_at_; }
  uint8_t speed() const { return speed_; }
  // The body tick the play's keys count from (its low 16 bits, TELEMETRY.tick's clock).
  uint16_t base_tick() const { return (uint16_t)(base_ & 0xFFFF); }
  bool mirrored() const { return mirror_; }
  // POSE keys sent in this play.
  uint32_t keys_sent() const { return sent_; }
  // Stopped on the planned way down (Trick.land_to): the frame playing then and the one it goes on from.
  bool landing(uint8_t* from, uint8_t* to) const {
    *from = out_.frame;
    *to = out_.first;
    return leaving_ && out_.landing();
  }

 private:
  request::MoveEnds* ends_ = nullptr;
  // Play trick from where he is (from: state/kilo.h moment_now; null: not known). Returns the play's number (> 0), or 0
  // with *why set: an invalid trick or speed, or a play still running (stop or cancel it first). Only the request path
  // starts a play (request/request.h); the host tests of the player itself through EngineTestAccess.
  friend class request::Requests;
  friend struct kilo::EngineTestAccess;
  uint32_t start(const Trick& trick, const state::Moment* from, bool mirror = false, uint8_t speed_q6 = kSpeedUnity,
                 const char** why = nullptr);

  enum class Step : uint8_t { Idle, Starting, Playing, Ending };

  bool begin(uint64_t now);
  bool send_key(const TrickKey& k, bool last);
  // Where the model has him at the end of frame `f`, as its key says it.
  state::Moment key_moment(uint8_t f) const;
  // The key that has him in `m` at body tick `tick`, sent and kept; false: the link did not take it.
  bool send_moment(const state::Moment& m, int64_t tick, uint8_t flags, uint8_t frame);
  void end_posture(uint8_t ticks);
  void fail(const char* why);
  void ended(uint8_t reason, uint64_t now);  // the stream is over: Ending (or Done at once for FELL, PREEMPTED)
  void finish();
  int64_t body_tick_now(uint64_t now) const;

  SerialLink& link_;
  Clock& clock_;
  Log& log_;
  const BodyClock* board_ = nullptr;  // null: no reading yet
  state::Reading reading_;            // the last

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

  // the prediction (engine/predict.h): worked out while Starting, kept for the last kCacheSize tricks
  bool predict_step(uint64_t now);  // true once there is one (or none is wanted)
  bool say_check();                 // false: refused
  limits::Evidence evidence_ = limits::spec_evidence();
  const state::Body& model_;
  const perception::Stillness& still_;
  watch::Watch& watch_;
  stream::Runner& runner_;
  engine::Foresee ask_;
  engine::StopWays stops_;
  engine::Predictor stop_predictor_;
  engine::Predictor predictor_;
  bool predicting_ = false;
  struct Cached {
    const Trick* trick;
    uint16_t crc;
    bool mirror;
    bool known;  // ...from where he started (`from`), or not known
    state::Moment from;
    engine::Prediction p;
  };
  static constexpr int kCacheSize = 6;
  Cached cache_[kCacheSize] = {};
  uint8_t cache_next_ = 0;
  // A stop (ticks: the straight way back's): out of what plays, the one way every stop goes.
  void leave(uint32_t ticks, uint64_t now);
  void send_way(int64_t cur);
  bool leaving_ = false;    // stopped: on the way out
  engine::WayOut out_;
  engine::WayKey way_[engine::kMostWayKeys] = {};
  int way_n_ = 0, way_i_ = 0;  // its keys, those sent
  int64_t way_at_ = 0;         // the tick it begins at
  int64_t queued_to_ = 0;      // the last tick the body holds a key of the move for
  // the watch: a reading to it and what it says done; its clock (us since the play, less the holds), the hold
  void watch_reading(const kilo_telemetry_t& t, int64_t tick, uint64_t now, int64_t cur);
  uint32_t watch_clock(uint64_t play_us) const;
  uint64_t since_base(uint64_t now) const;  // since the play's first tick (us), by the board's clock
  // What came since the last pass, oldest first: each is compared and judged.
  struct Unread {
    int64_t tick;  // the board's, counted on
    kilo_telemetry_t t;
  };
  static constexpr int kUnread = 4;
  Unread unread_[kUnread];
  int unread_n_ = 0;
  void release(int64_t cur);
  bool holding_ = false;
  uint64_t hold_at_ = 0;  // (since the play's first tick, us)
  uint64_t held_us_ = 0;
  struct Sent {
    int64_t tick;
    state::Moment m;  // as sent (its attitude cut to what POSE carries)
    uint8_t flags, frame;
  };
  static constexpr uint32_t kRing = engine::kMostQueued;
  Sent ring_[kRing] = {};
  uint32_t ring_n_ = 0;
  // the gates (model.h TrickGate): the next one, its state, and how far the keys after it were pushed back
  bool gate_blocks(const TrickKey& k, int64_t cur);
  void gate_feed(const kilo_telemetry_t& t);
  uint8_t gate_ = 0;         // the next gate
  int64_t shift_ = 0;        // ticks the keys after the gates opened late are pushed back
  int64_t wait_from_ = -1;   // the body tick its frame's last key was reached (-1: not yet)
  uint8_t last_frame_ = 0;   // the frame of the last key sent
  GateWait gate_wait_;
  bool have_to_go_ = false;
  uint32_t seen_gate_telemetry_ = 0;
  bool stream_seen_ = false;  // TELEMETRY mode STREAM since the first key

  uint32_t plays_ = 0;
  PlayResult result_ = {};
  PlayResult previous_ = {};
  char error_[160] = {};
  char guard_[160] = {};  // what the watch said (result().guard)
};

}  // namespace tricks
}  // namespace kilo

#endif
