// walker: the solver's ticks (engine/solve.h) streamed to the body as POSE
// (four feet, quarter millimetres) at 50 Hz: one cooperative state machine
// with the walk's setup and end around it. Walker::poll() runs from the
// mind's main loop (every few ms, never blocking).
//
// A walk (Walker::start):
// 1. TELEMETRY at 50 Hz: SET_STREAM telem_div 1, JOINTS and IMU_RAW kept
//    once a second (kRecordStreamDiv); TELEMETRY's rate put back after the walk.
// 2. The STANCE posture with the posture's balance flag, for kStanceWaitUs; then the posture goal is dropped (a
//    SET_POSTURE refresh would end the stream on the body).
// 3. The stream: every 20 ms on a deadline grid (a wake more than kLateWakeUs
//    late restarts the grid, no burst), the TELEMETRY and EVENTs since the
//    last wake update the body clock, the error tracker and the planner;
//    then every solved tick up to the body's tick + KILO_POSE_LOOKAHEAD_TICKS
//    goes out through SerialLink::send_stream, so the body's 5-deep queue
//    holds about 3 (ticks already played are planned but not sent).
// 4. The planned stop: the solver steps every leg home and levels; when it
//    is done the STANCE posture ends the stream (EVENT STREAM_STOPPED), and
//    the posture goal is cleared once the body has left mode STREAM.
// 5. The quick stop (halt(): the remote's B6 and C7, the distance guard;
//    solve.h): the solver's halt, from the first tick the body has not
//    played yet: the ticks already sent ahead of it (up to kLookahead) are
//    solved again from the solver as it was before them (a copy kept for
//    each of the last kSnaps ticks) and sent again; the body replaces a
//    queued tick with a newer POSE for it. So the stop starts about 40 ms
//    after the request instead of 60 ms. Then as the planned stop.
// The stream also ends on STREAM_STOPPED from the body, GOAL_REFUSED for
// POSE, FELL, a reboot, an epoch change, the body leaving mode STREAM, the
// stream not started
// within kEnterTimeoutUs, and the mind's loop stalling (mark_alive) for kMindStallUs.
//
// The heading hold (engine/heading.h): every TELEMETRY outside a walk that finds him still teaches
// the gyro's offset; in the stream each one's yaw rate, less that offset, goes to the hold, and
// before each wake's ticks the hold sets the solver's trim. The walker keeps each gait's learned
// own turn, walking straight and turning in place, from walk to walk (starting from the model's
// [model.travel] *_yaw_dps and *_turn_yaw_dps) and logs it at the end with the turn the plan asked
// and the turn he made ("walk heading").
//
// The owner forwards its LinkListener's on_telemetry and on_event here
// (the link has one listener); time comes from the Clock it is given.
//
// A start during a planned stop is queued and started when that stop
// ends, or after kQueueWaitUs with the old stream aborted; no per-tick log
// records (a WalkObserver gets each tick: the walk recorder). The end of every walk that streamed logs log_status()'s two lines.
#ifndef KILO_MIND_ENGINE_WALKER_H
#define KILO_MIND_ENGINE_WALKER_H
#include <stdint.h>
#include "link/serial_link.h"
#include "engine/heading.h"
#include "perception/stillness.h"
#include "engine/solve.h"
#include "planner/errors.h"
#include "platform.h"
#include "request/ends.h"
#include "watch/watch.h"

namespace kilo {
namespace request {
class Requests;  // the one path that starts a move (request/request.h)
}
struct EngineTestAccess;  // the host tests' access to the engines themselves (kernel/host/tests/fakes.h)
namespace engine {

using planner::ErrorEstimate;
using planner::ErrorTracker;

constexpr int kLookahead = KILO_POSE_LOOKAHEAD_TICKS;
// The pose feed's numbers (spec [loops.feed], which says what each is); the self-measurement's stream
// (measure/measure.h) and the trick player go by the same.
constexpr int kClockWindow = KILO_LOOP_FEED_CLOCK_WINDOW_FRAMES;
constexpr int64_t kClockBehindUs = KILO_LOOP_FEED_CLOCK_BEHIND_TICKS * (int64_t)kTickUs;
constexpr int kClockResetFrames = KILO_LOOP_FEED_CLOCK_RESET_FRAMES;
constexpr uint64_t kLateWakeUs = KILO_LOOP_FEED_LATE_WAKES * kTickUs;
constexpr uint64_t kSetStreamWaitUs = KILO_LOOP_FEED_STREAM_RATE_MS * 1000u;
constexpr uint64_t kStanceWaitUs = KILO_LOOP_FEED_STANCE_MS * 1000u;
constexpr uint64_t kEnterTimeoutUs = KILO_LOOP_FEED_ENTER_MS * 1000u;
constexpr uint64_t kMindStallUs = KILO_LOOP_FEED_MIND_STALL_MS * 1000u;
constexpr uint64_t kHandoverTimeoutUs = KILO_LOOP_FEED_WALK_HANDOVER_MS * 1000u;
constexpr uint64_t kQueueWaitUs = KILO_LOOP_FEED_WALK_QUEUE_MS * 1000u;
constexpr int kSnaps = kLookahead + 3;         // the solver as it was before each of the last ticks (halt)
constexpr int kReplanAheadTicks = KILO_LOOP_FEED_REPLAN_AHEAD_TICKS;

// The body's tick, estimated from TELEMETRY arrival times (the body's
// clock): body time = local time + the largest (tick x 20 ms - arrival)
// of the window, the least delayed frame; restarted from the newest frames
// when kClockResetFrames in a row are more than kClockBehindUs below that maximum
// (the body's tick fell back after a stall of its loop).
class BodyClock {
 public:
  void reset();
  // One TELEMETRY: its u16 tick and arrival (us). Returns the tick unwrapped.
  int64_t add(uint16_t raw_tick, uint64_t rx_us);
  // The body's tick (fractional) at local time t_us; false before any TELEMETRY.
  bool now(uint64_t t_us, double* tick) const;
  int64_t tick() const { return tick_; }
  uint32_t resets() const { return resets_; }

 private:
  int64_t offs_[kClockWindow] = {};  // tick x 20 ms - arrival, us; a ring
  int head_ = 0, n_ = 0;
  bool has_raw_ = false;
  uint16_t raw_ = 0;
  int64_t max_ = 0;
  int below_ = 0;
  int64_t tick_ = 0;
  uint32_t resets_ = 0;
};

// POSE for one solved tick: four feet (quarter mm), the head left to
// IDLE; the attitude the model predicts TELEMETRY reads (the plan's, on the
// sensor's level reading m.imu_*_deg, as every move's key carries), kept
// inside the field's range (the body refuses a POSE beyond it: BAD_ARG ends
// the walk).
void pack_pose(uint8_t epoch, const TickPlan& tp, const BodyModel& m, kilo_pose_t* out);

struct WalkGoal {
  const Gait* gait = &default_gait();
  Direction direction = Direction::Forward;
  real speed_mm_s = -1;  // < 0: the gait's default
  real steer = 0;        // -1..1, + left: bends a forward or backward walk (Solver::set_steer)
  real cadence = 0;      // 0: the gait's own; else kCadenceMin..kCadenceMax of it (Solver::set_cadence)
};

enum class WalkPhase : uint8_t {
  Idle,
  SetStream,  // SET_STREAM telem_div 1 sent, waiting for its ACK
  Stance,     // the STANCE posture, waiting kStanceWaitUs
  Streaming,  // POSE going out (also through the planned stop and the handover)
};

// One walk's stream counters and end.
struct StreamStats {
  uint32_t sent;
  uint32_t skipped;     // planned ticks already past when planned: not sent
  uint32_t underruns;   // EVENT POSE_UNDERRUN seen
  uint32_t max_behind;  // the most ticks one wake had to send
  uint32_t dropped_rx;  // TELEMETRY/EVENTs dropped between two wakes (queue full)
};

// How far a walk took him (the odometry): the plan's push, and the floor's share of it. Each solved
// tick, the feet on the ground at both ends of it moved back under the hips by their mean: the push
// (forward +; `kilo log wall` reckons the same from the POSE stream). The model's [model.travel]
// *_ground_frac of it is how far the body really went over the floor (the walk's measured against a
// wall), along the heading the gyro says (engine/heading.h). An estimate for the
// log and the recording only: nothing drives by it. A quick stop solves a few ticks again from an
// earlier copy of the solver: a tick at or before the last one counted takes back the ones from it on.
class Odometer {
 public:
  void reset();
  void add(const TickPlan& tp, real ground_frac, real heading_deg);
  real pushed_mm() const { return pushed_; }  // the feet's push, forward +
  real travel_mm() const { return travel_; }  // ...x the gait's ground fraction
  real x_mm() const { return x_; }            // where that put him: ahead of where he started ...
  real y_mm() const { return y_; }            // ... and to the left (by the gyro's heading)
  uint32_t ticks() const { return ticks_; }   // the ticks counted

 private:
  struct Step {
    uint32_t tick;
    int16_t xq[kLegs];
    uint8_t support;
    real push, travel, dx, dy;
  };
  static constexpr int kRing = 16;  // more than a quick stop solves again (kSnaps)
  Step ring_[kRing] = {};
  int head_ = 0, n_ = 0;  // the newest at head_ - 1
  real pushed_ = 0, travel_ = 0, x_ = 0, y_ = 0;
  uint32_t ticks_ = 0;
};

class Walker;

// What a walk did, as it happens (the walk recorder, record/recorder.h). The
// observer reads the rest from the Walker (goal(), solver(), stream_stats(),
// tracker(), ended()); it must not call back into it.
enum class WalkMark : uint8_t {
  Setup,   // start(): the setup began (goal() is what was asked)
  Stream,  // the stream began: solver() has the walk's timing, config and model
  Change,  // start() while walking or in the setup: goal() changed
  Stop,    // stop(): the planned stop began
  Queued,  // start() during the planned stop: it walks after it (queued_goal())
  End,     // the walk ended (ended(), ended_ok()); its teardown follows
};

class WalkObserver {
 public:
  virtual void on_walk_mark(const Walker& w, WalkMark mark) = 0;
  // Every tick the solver solved: sent as POSE, or skipped (already past).
  virtual void on_walk_tick(const Walker& w, const TickPlan& tp, bool sent) = 0;

 protected:
  ~WalkObserver() = default;
};

class Walker {
 public:
  // A walk starts from standing (its STANCE): from a sit or rest its asker takes him to standing first (the
  // planned stand).
  static bool starts_from(uint8_t at) { return at == KILO_POSTURE_STAND || at == KILO_POSTURE_STANCE; }
  // model, still: Kilo's body and how still he is (state/kilo.h Body, Now), which outlive the walker; watch: the
  // mind's, which compares the walk with its plan (watch/watch.h).
  Walker(SerialLink& link, Clock& clock, Log& log, const BodyModel& model, const perception::Stillness& still,
         watch::Watch& watch,
         const SolverConfig& config = SolverConfig());

  // From the owner's LinkListener.
  void on_telemetry(const kilo_telemetry_t& t);
  void on_event(const kilo_event_t& e);

  // The planned stop (each leg steps home, the body levels, then STANCE).
  void stop();
  // The quick stop (5. above): also during the planned stop; nothing once
  // the solver is done. The ticks it planned again: replanned().
  // as: how a walk so ended is told (enum key_reason).
  void halt(uint8_t as = KILO_KEY_REASON_STOPPED);
  uint32_t replanned() const { return replanned_; }
  // End the stream now, without the planned stop: the body holds the last
  // pose, then settles on its own. why: the end's reason; asked: the
  // owner meant it (the remote's freeze): logged as Info, ended_ok().
  void abort(const char* why = "aborted", bool asked = false);
  // The walk's work: setup, the 20 ms stream wakes, teardown. Never blocks.
  void poll();

  void set_observer(WalkObserver* observer) { obs_ = observer; }
  const WalkGoal& goal() const { return goal_; }
  const WalkGoal& queued_goal() const { return queued_goal_; }

  // Who hears that a walk is over (the request path, which granted it the body).
  void set_ends(request::MoveEnds* ends) { ends_ = ends; }
  bool active() const { return phase_ != WalkPhase::Idle; }
  WalkPhase phase() const { return phase_; }
  // How the last walk ended (null while one runs or before any) and whether
  // it was the planned stop.
  const char* ended() const { return ended_; }
  bool ended_ok() const { return ok_; }
  const StreamStats& stream_stats() const { return stats_; }
  const Solver& solver() const { return solver_; }
  const ErrorTracker& tracker() const { return tracker_; }
  const BodyClock& body_clock() const { return clock_est_; }
  const HeadingHold& heading() const { return hold_; }
  const GyroBias& gyro_bias() const { return bias_; }
  // How far this walk (or the last) took him: the plan's push and the model's share of it on the floor.
  const Odometer& odometry() const { return odo_; }
  // The gait's own turn (deg/s, + left) walking straight or turning in place, as learned so far this boot
  // (the model's until a walk in it has run).
  real learned_own(const Gait& g, Motion mo) const;
  // The trim walking straight in this gait at this speed starts from: its own turn steered off.
  real straight_trim(const Gait& g, real speed_mm_s) const;
  // The log lines: gait, speed, what the stream did, the model's error, the heading, the odometry.
  void log_status(LogLevel level) const;

 private:
  // Walk, or while walking change gait, direction, speed, steer and cadence
  // at once (a gait change after every leg has stepped home). Null when accepted, else why
  // not: nothing changed then. Only the request path starts a walk
  // (request/request.h); the host tests of the walker itself through EngineTestAccess.
  friend class request::Requests;
  friend struct kilo::EngineTestAccess;
  const char* start(const WalkGoal& goal);

  struct Tel {
    kilo_telemetry_t t;
    uint64_t rx_us;
  };
  static constexpr int kQueue = 32;
  static constexpr int kPred = 64;

  const char* check_can_walk() const;
  void update(const WalkGoal& goal);
  void begin_setup(const WalkGoal& goal, uint64_t now);
  void setup_step(uint64_t now);
  bool begin_stream(uint64_t now);
  bool wake(uint64_t now);
  void ingest();
  // as: how it ended for whoever asks for the body next (enum key_reason; ok: NONE).
  void end(const char* why, bool ok, uint8_t as = KILO_KEY_REASON_OTHER);
  void teardown(bool streamed);
  void posture_stance(bool balance);
  void send_stream_divs_step();
  void hold_key();

  void mark(WalkMark m) {
    if (obs_ != nullptr) obs_->on_walk_mark(*this, m);
  }

  SerialLink& link_;
  Clock& clock_;
  Log& log_;
  const perception::Stillness& still_;
  watch::Watch& watch_;
  int64_t watch_from_ = 0;  // the body's tick the watch's clock began at
  void follow();
  void watch_reading(const kilo_telemetry_t& m, int64_t tick);
  WalkObserver* obs_ = nullptr;
  Solver solver_;
  ErrorTracker tracker_;
  GyroBias bias_;
  HeadingHold hold_;
  Odometer odo_;
  real learned_[kGaits][2] = {};  // each gait's own turn, straight and turning (Motion), deg/s
  int hold_key_ = -1;         // the gait and motion whose own turn the hold has (gait index x 2 + motion)
  bool has_yaw_tick_ = false;
  int64_t yaw_tick_ = 0;      // the last STREAM TELEMETRY's tick (the hold's time step)
  bool bound_logged_ = false;
  BodyClock clock_est_;

  WalkPhase phase_ = WalkPhase::Idle;
  WalkGoal goal_;
  bool queued_ = false;  // a start during a planned stop
  WalkGoal queued_goal_;
  uint64_t queued_at_ = 0;

  // setup and teardown
  uint8_t divs_[3] = {KILO_TELEMETRY_DEFAULT_DIV, kRecordStreamDiv, kRecordStreamDiv};
  uint8_t telem_div_before_ = KILO_TELEMETRY_DEFAULT_DIV;
  bool stream_req_sent_ = false;
  uint8_t stream_req_seq_ = 0;  // our SET_STREAM's seq (a restore may be the request before it)
  bool restore_divs_ = false;  // SET_STREAM back to telem_div_before_, when the request slot is free
  bool posture_balance_ = false;
  uint64_t phase_at_ = 0;

  // TELEMETRY seen, for the body clock at a walk's start (BodyState.history)
  struct Seen {
    uint16_t tick;
    uint64_t rx_us;
  };
  Seen seen_[kClockWindow] = {};
  int seen_head_ = 0, seen_n_ = 0;

  // what arrived since the last wake (the stream's _new_items)
  Tel tel_q_[kQueue] = {};
  int tel_head_ = 0, tel_n_ = 0;
  kilo_event_t ev_q_[kQueue] = {};
  int ev_head_ = 0, ev_n_ = 0;

  // the stream
  int16_t epoch_ = 0;
  uint32_t reboots_ = 0;
  StreamStats stats_ = {};
  bool gait_seen_ = false;
  bool has_last_tel_ = false;
  uint8_t last_mode_ = 0;
  bool handover_ = false;
  uint64_t handover_at_ = 0;
  bool started_ = false;
  uint64_t started_at_ = 0;
  bool stalled_ = false;
  uint64_t stalled_since_ = 0;
  uint64_t next_wake_ = 0;
  const char* ended_ = nullptr;  // points at ended_buf_ once ended
  char ended_buf_[96] = {};
  char why_[96] = {};  // an end reason being formatted
  bool ok_ = false;
  uint8_t ended_as_ = KILO_KEY_REASON_NONE, halted_as_ = KILO_KEY_REASON_NONE;
  request::MoveEnds* ends_ = nullptr;
  struct Pred {
    bool used;
    uint16_t tick;
    Attitude att;
  };
  Pred pred_[kPred] = {};  // u16 tick -> the attitude sent for it (the last 64)
  struct Snap {
    bool used = false;
    uint32_t tick = 0;  // the solver's tick() then: the copy solves this tick next
    Solver p;
  };
  Snap snaps_[kSnaps];
  uint32_t replanned_ = 0;
  uint32_t replan_from_now();
};

}  // namespace engine
}  // namespace kilo

#endif
