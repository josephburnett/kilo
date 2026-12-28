// measure: Kilo measures himself, the remote's B1.
// The script's poses (measure/script.h) streamed to the body as POSE (four feet) at
// 50 Hz with the body's balance off, so the tilt the IMU reads is the
// body's own answer to each pose; every frame and a mark per step go into
// the flight recorder (a run of its own, "measure"), and the laptop fits
// the model to it afterwards (kilo model fit). Nothing here changes a
// model number.
//
// start() refuses (and nothing moves) when: the body's protocol is not
// ours or its TELEMETRY is older than KILO_BODY_LOST_MS; it is on USB power;
// the pack at rest (Kilo's battery, power/battery.h Battery, as the tricks')
// is under its self-measurement mark (spec [battery] measure_min_mv); it is not IDLE in STAND or
// STANCE; it is not level and still (|pitch|, |roll| over kLevelMaxDeg, or
// either moved more than kMovedMaxDeg over the last second's TELEMETRY:
// picked up, on a slope, still settling).
//
// A run:
// 1. SET_STREAM telem_div 1 (50 Hz TELEMETRY; JOINTS and IMU_RAW as after each boot,
//    link/consts.h), its ACK waited for;
// 2. SET_BALANCE off (the goal there before put back at the end), the head
//    released to the posture's, STANCE without the balance flag for
//    [loops.feed] stance_ms; then the posture goal is dropped (a refresh would end the stream);
// 3. the stream: every 20 ms each script tick up to the body's tick +
//    KILO_POSE_LOOKAHEAD_TICKS goes out as POSE with the rigid model's
//    attitude and support for it (measure/script.h rigid_rest: "the model's
//    prediction" in the recording); TELEMETRY watched for each sweep's tip
//    (measure/script.h: the tilt toward the lifted foot kTipRiseDeg above
//    the lifted hold's and risen kTipJumpDeg within kTipJumpTicks, or
//    kTipUpFraction of the model's tip from the settle hold's during the
//    lifted hold: Script::tip; a "base" line with both baselines and a
//    "tip" line go into the recording) and for trouble;
// 4. the end: once the last tick has played, STAND (which ends the stream on
//    the body), the balance goal and the TELEMETRY rate put back, and the run
//    closed once the body has left mode STREAM (or after measure_end_ms).
//
// It stops at once, into the same end (STAND), on stop() (the remote: any
// key, B1 again among them), on EVENT FELL (the body's fall reflex has the
// joints; STAND is refused until it lets go, as for any posture), on the
// body leaving mode STREAM or refusing POSE, on a body reboot or epoch change, on
// a tilt over kAbortTiltDeg, on a tilt kAbortOffDeg away from the model's
// prediction (less the offset it had at the start: an IMU offset is
// expected), and on the mind's loop stalling.
#ifndef KILO_MIND_MEASURE_MEASURE_H
#define KILO_MIND_MEASURE_MEASURE_H
#include <stdint.h>
#include "link/serial_link.h"
#include "power/battery.h"
#include "measure/script.h"
#include "engine/walker.h"
#include "platform.h"
#include "request/request.h"

namespace kilo {
namespace measure {

// Who records the run (the Mind: the flight recorder). Not pure (as remote::BehaviourHook).
class MeasureObserver {
 public:
  // The run begins, its steps, baselines and tips as they come, then its end (which may come without a beginning:
  // it ended before its stream began).
  virtual void measure_begin(const kilo_rec_measure_begin_t& /*b*/) {}
  virtual void measure_step(const kilo_rec_measure_step_t& /*s*/, const char* /*experiment*/, const char* /*phase*/) {}
  virtual void measure_base(const kilo_rec_measure_base_t& /*b*/, const char* /*experiment*/) {}
  virtual void measure_tip(const kilo_rec_measure_tip_t& /*t*/, const char* /*experiment*/, const char* /*phase*/,
                           const char* /*how*/) {}
  virtual void measure_end(const kilo_rec_measure_end_t& /*e*/, const char* /*why*/) {}

 protected:
  ~MeasureObserver() = default;
};

enum class Phase : uint8_t { Idle, SetStream, Stance, Streaming, Finish, Ending };

class Measure {
 public:
  // (the stream's waits are the pose feed's: planner/model.h feed, spec [loops.feed])
  static constexpr real kLevelMaxDeg = kBuilt.loops.measure.level_max_deg;    // start: |pitch| and |roll| at most this
  // ...and moved at most [loops.still] measure_moved_deg over window_ms (Stillness::moved)
  static constexpr real kAbortTiltDeg = kBuilt.loops.measure.stop_tilt_deg;   // stop: a tilt past this (the body's fall reflex: 75)
  static constexpr real kAbortOffDeg = kBuilt.loops.measure.stop_off_deg;    // stop: this far from the model's prediction (less the start's offset)

  // Its STANCE before the stream and its STAND at the end are asked of the request path (request/request.h)
  // as the Measure's: the board's own changes, unchecked.
  Measure(SerialLink& link, request::Requests& requests, Clock& clock, Log& log,
          const planner::BodyModel& model,        // Kilo's body and how still he is (state/kilo.h Body,
          const perception::Stillness& still);    // Now): they outlive the Measure
  void set_observer(MeasureObserver* o) { obs_ = o; }

  // From the owner's LinkListener.
  // r: the reading as the state has it; board: the board's clock with it in (cross/checks.h BoardClock), which outlives this.
  void on_telemetry(const state::Reading& r, const BodyClock& board);
  void on_event(const kilo_event_t& e);

  // Begin a run: accepted, or why not (nothing sent then). battery: Kilo's (Kilo::now.battery): the pack at
  // rest (else the last reading) at or above its measure_min_mv mark, a measurement wants the servos at
  // their full strength; none on USB power.
  request::Answer start(const power::Battery& battery);
  // Stop now (into STAND); why: for the log and the run's end ("B6 (0x02, stand)").
  void stop(const char* why);
  // The run's work. Never blocks.
  void poll();

  bool active() const { return phase_ != Phase::Idle; }
  Phase phase() const { return phase_; }
  // How the last run ended (null while one runs or before any), and whether it ran to its end.
  const char* ended() const { return ended_; }
  bool ended_ok() const { return ok_; }
  uint32_t ticks_sent() const { return sent_; }
  uint32_t tips() const { return tips_; }
  uint32_t runs() const { return runs_; }
  const Script& script() const { return script_; }
  // The body tick of script tick 0 (valid once streaming).
  int64_t tick0() const { return tick0_; }

 private:
  static constexpr int kRing = 256;  // script ticks remembered (predictions, steps)

  request::Answer refuse(uint8_t reason, const char* why) const;
  void begin_stream(uint64_t now);
  void wake(uint64_t now);
  void finish(uint8_t reason, const char* why);
  void ending(uint64_t now);
  void send_stance();
  void watch(const kilo_telemetry_t& t, int64_t tick);

  SerialLink& link_;
  request::Requests& req_;
  Clock& clock_;
  Log& log_;
  const planner::BodyModel& model_;
  const perception::Stillness& still_;
  MeasureObserver* obs_ = nullptr;
  Script script_;
  const BodyClock* board_ = nullptr;  // null: no reading yet
  state::Reading reading_;            // the last

  Phase phase_ = Phase::Idle;
  uint32_t grant_ = 0;  // its hold of the body (state/owner.h)
  uint8_t ended_as_ = KILO_KEY_REASON_NONE;
  uint64_t phase_at_ = 0;
  uint64_t next_wake_ = 0;
  bool req_sent_ = false;
  uint8_t req_seq_ = 0;
  bool restore_divs_ = false;
  uint64_t restore_at_ = 0;
  bool balance_changed_ = false, restore_balance_ = false;
  uint8_t balance_before_[KILO_SET_BALANCE_LEN] = {};

  int16_t epoch_ = 0;
  uint32_t reboots_ = 0;
  int64_t tick0_ = 0;
  int64_t planned_ = 0;   // the next body tick to plan
  int64_t last_tick_ = 0;  // the last body tick planned
  bool gait_seen_ = false;
  uint64_t stream_at_ = 0;
  bool stalled_ = false;
  uint64_t stalled_since_ = 0;
  uint8_t prev_support_ = 0xF;
  uint32_t sent_ = 0, late_ = 0, tips_ = 0, runs_ = 0;

  struct Planned {
    int64_t tick;  // script tick, -1 none
    int16_t step;
    int16_t into;  // ticks into its step
    int16_t pitch_a16, roll_a16;  // the prediction
  };
  Planned ring_[kRing] = {};
  bool have_offset_ = false;
  real off_p_ = 0, off_r_ = 0;  // measured - predicted at the start (the IMU's offset, roughly)
  // the tip's watch: the sweep's two baselines, the tilt above the second
  int base_exp_ = -1;           // the experiment whose settle hold the baseline is of
  real base_p_ = 0, base_r_ = 0;
  uint32_t base_n_ = 0;
  real lift_p_ = 0, lift_r_ = 0;  // the lifted hold's last kTipBaseTicks, averaged
  uint32_t lift_n_ = 0;
  bool base_marked_ = false;    // the "base" line written
  bool tip_fired_ = false;      // this sweep's tip seen
  struct Rel {
    int64_t tick;  // script tick, -1 none
    real v;
  };
  static constexpr int kRel = 16;
  Rel rel_[kRel] = {};
  int last_mark_step_ = -1;

  const char* abort_why_ = nullptr;  // set from a callback, acted on in poll()
  uint8_t abort_reason_ = KILO_MEASURE_END_DONE;  // with abort_why_: enum measure_end
  char abort_buf_[96] = {};
  const char* ended_ = nullptr;
  char ended_buf_[112] = {};
  bool ok_ = false;
  char why_[112] = {};
};

}  // namespace measure
}  // namespace kilo

#endif
