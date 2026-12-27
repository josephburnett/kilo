// guard: the distance guard. Kilo reads the
// ultrasonic range on his head; he reacts to what comes close in every state
// but light sleep and a laptop holding him. The eyes show the zone: green
// clear, blue too close, red very close.
//
// 1. The filter (DistanceFilter). The body measures every 80 ms (12.5 Hz,
//    TELEMETRY flag DIST_FRESH). Only fresh readings count. No echo (0) or a
//    reading beyond kMaxRangeMm is not a reading; a reading at or beyond
//    where the beam meets the floor is the floor, not a reading: with the
//    beam tilted down more than the body's sensor.floor_tilt_deg (the head held down plus the
//    body's nose-down pitch) the floor is sensor.height_mm / sin(tilt) away,
//    and readings from kFloorShare of that on are dropped (a hand closer
//    than the floor still counts); lying in REST or LIMP every reading is
//    the floor. The filtered range is the median of the readings of the last
//    kWindowS (at most 3), and needs two of them: one short echo never acts.
//    Without a reading for kStaleS there is no range (green), except right
//    after something very close (under kRedMm): then no echo means
//    closer than the sensor measures, and the range holds for kCloseHoldS.
// 2. Zones with hysteresis. Two sets of thresholds, each tracked with its
//    own hysteresis on every reading:
//    - walking forward: RED below kRedMm (left above kRedExitMm); BLUE
//      below blue_mm(v) (left above it + kBlueExitMm), v the forward walk's
//      speed: the gap left after the stop (kStopGapMm), the way travelled
//      while the reading comes in and the quick stop starts (v x react_s()),
//      and the quick stop's own way (v^2 / 2a, a by gait: stop_way_mm()).
//      Never below kBlueMinMm. These hold through the guard's own stop and
//      back-off of a forward walk (at the speed it had when the guard acted);
//    - not walking forward (standing, sitting, turning in place, walking
//      backward, after the walk has ended): closer, he does not move into
//      it. BLUE below kBlueStillMm (left above it + kBlueStillExitMm), RED
//      below kRedStillMm (left above kRedStillExitMm). The sensor reads down
//      to about 30 mm (lying it reads the floor at 55-63 mm), so RED at 80 mm
//      is read, not guessed.
//    The zone in force (zone(), the eyes, the reactions) is the walking one
//    while walking forward, else the still one; the walking one at the
//    speed held (kBlueMinMm when none) is also kept while still (walk_zone()):
//    a forward key is refused while it is not green (refuses_forward()), so a
//    walk never starts into something it would stop for at once, and after a
//    stop for something ahead the hold lasts until the way is clear for
//    walking, while he may stand (B6) and stays standing.
// 3. What he does (poll()) in the zone in force, with the guard on and
//    nothing in the way (GuardHost::not_now(): a laptop holds the body, a
//    trick, picked up, light sleep):
//    - walking forward (any gait, also steering): BLUE: the quick stop
//      (Walker::halt), then sit and the behaviour runner's sitting variant
//      (GuardHost::sit_and_behave). RED: back off (the walk turns backward
//      at kBackSpeedMmS for kBackS; no rear sensor, so short
//      and slow), the quick stop, then as BLUE; the crawl and the trot
//      only stop (their strides turn round at 0.5 and 0.75 mm a tick: 4 s,
//      and 0.7 to 1.5 s, before they would go back; the trot's quick stop
//      has him still in 0.2 to 0.6 s), so backing off is the walk's alone;
//    - turning in place: RED only (a hand in his face): the quick stop, then
//      sit (a wall seen while turning is not a reason to stop turning);
//    - walking backward: nothing (he is going away; the eyes show it);
//    - standing still: something enters BLUE: he looks at it and sits; RED:
//      a short back-off (as above) and sits;
//    - sitting: BLUE: he looks at it; RED: he leans back (GuardHost::flinch);
//    - lying (REST, after A7): the eyes only.
//    Every RED reaction hisses (hisses()). Then HOLDING: forward keys are
//    refused (refuses_forward()); turning, backward and the posture keys
//    work, and B6 next to what stopped him stands him up for good (only a
//    new entry into the zone in force makes him react). It releases after
//    kClearS of green in the walking zone.
//    The release rule: at most kMaxBacks RED reactions (backing off,
//    leaning back, a stopped turn) until the walking zone has been green
//    for kClearS; after that only the eyes. A hand reaching for him or the floor
//    seen with the head down never backs him off over and over.
// The eyes show the zone; while the zone is green and Kilo is tired they
// are a dim orange instead (it reads Kilo's battery, set_battery():
// power/battery.h Battery's tired, the pack at rest just above where a key's
// move is refused, or the body's LOW_BATT). The guard only
// names the colour (eyes()); the Mind's eye language (signal/signal.h,
// docs/keys-and-signals.md) sends it, blue and red over every other signal.
// The log and the flight recorder: every zone change and action is a line
// and a MARK ("guard zone=blue mm=287 ...", "guard action=stopping ..."),
// and every change of what the guard makes of it (the state Kilo is in and
// why it acts or not) one compact line: "guard decides: zone=red mm=89
// raw=91 seen=reading state=sitting: lean back" or "... state=lying: eyes
// only (lying: the floor)"; the counters in the metrics line "guard:".
#ifndef KILO_MIND_GUARD_GUARD_H
#define KILO_MIND_GUARD_GUARD_H
#include <stdint.h>
#include "link/serial_link.h"
#include "planner/model.h"
#include "platform.h"
#include "power/battery.h"
#include "intent/table.h"
#include "request/request.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace guard {

// ---- the thresholds (spec [loops.range] the reading and its zones, [loops.guard] what he does about them) ----
constexpr bool kDefaultOn = true;         // the kernel's default (kilo guard on|off --host)
constexpr double kMaxRangeMm = KILO_LOOP_RANGE_MAX_MM;
constexpr double kWindowS = KILO_LOOP_RANGE_WINDOW_S;
constexpr int kRangeReadings = KILO_LOOP_RANGE_MIN_READINGS;
constexpr double kStaleS = KILO_LOOP_RANGE_STALE_S;
constexpr double kFloorShare = KILO_LOOP_RANGE_FLOOR_SHARE;
constexpr double kCloseHoldS = KILO_LOOP_RANGE_CLOSE_HOLD_S;
constexpr double kStopGapMm = KILO_LOOP_GUARD_STOP_GAP_MM;
constexpr double kReactMarginMs = KILO_LOOP_GUARD_REACT_MARGIN_MS;
constexpr double kBlueMinMm = KILO_LOOP_RANGE_AHEAD_MIN_MM;
constexpr double kBlueExitMm = KILO_LOOP_RANGE_AHEAD_EXIT_MM;
constexpr double kRedMm = KILO_LOOP_RANGE_NEAR_MM;
constexpr double kRedExitMm = KILO_LOOP_RANGE_NEAR_EXIT_MM;
constexpr double kBlueStillMm = KILO_LOOP_RANGE_STAND_BLUE_MM;
constexpr double kBlueStillExitMm = KILO_LOOP_RANGE_STAND_BLUE_EXIT_MM;
constexpr double kRedStillMm = KILO_LOOP_RANGE_STAND_RED_MM;
constexpr double kRedStillExitMm = KILO_LOOP_RANGE_STAND_RED_EXIT_MM;
constexpr double kBackSpeedMmS = KILO_LOOP_GUARD_BACK_MM_S;
constexpr double kBackS = KILO_LOOP_GUARD_BACK_S;
constexpr double kClearS = KILO_LOOP_GUARD_CLEAR_S;
constexpr int kMaxBacks = KILO_LOOP_GUARD_BACKS_MAX;
// The eyes (SET_EYES all six LEDs; the legacy firmware's dim 0x22 levels, a little brighter).
constexpr uint8_t kEyeLevel = 0x30;
// Orange (low battery): red at kEyeLevel, green a third of it, no blue.
constexpr uint8_t kOrangeGreen = kEyeLevel / 3;

enum class Zone : uint8_t { Green = KILO_GUARD_ZONE_GREEN, Blue = KILO_GUARD_ZONE_BLUE, Red = KILO_GUARD_ZONE_RED };
enum class Action : uint8_t {
  Watch = KILO_GUARD_ACTION_WATCH,
  Stopping = KILO_GUARD_ACTION_STOPPING,
  Backing = KILO_GUARD_ACTION_BACKING,
  Holding = KILO_GUARD_ACTION_HOLDING,
};
enum class Eyes : uint8_t {
  Green = KILO_GUARD_EYES_GREEN,
  Blue = KILO_GUARD_EYES_BLUE,
  Red = KILO_GUARD_EYES_RED,
  Orange = KILO_GUARD_EYES_ORANGE,
};
const char* zone_name(Zone z);
const char* eyes_name(Eyes e);
const char* action_name(Action a);

// From something coming too close to his legs slowing down, in seconds: each delay once, from the number that
// is it. The readings the range needs (kRangeReadings of them, the board's US_PERIOD_TICKS apart), the link
// ([model.servo] link_ms), the keys already sent (kReplanAheadTicks), the servos ([model] servo_lag_ms and
// servo_tau_ms: the stop's own way, stop_way_mm, is the commanded feet's and has no servo in it), and the
// margin over them (spec [loops.guard] react_margin_ms).
double react_s(const planner::BodyModel& m);
// The quick stop's way at v mm/s in this gait, by the body m (state/kilo.h Body: its stop, spec
// [model.travel]: slack_mm + v^2 / 2a, a the gait's deceleration; the crawl's crawl_mm, its lean as the
// legs square up).
double stop_way_mm(const planner::BodyModel& m, const char* gait, double v_mm_s);
// BLUE's threshold at v (0: not walking forward).
double blue_mm(const planner::BodyModel& m, const char* gait, double v_mm_s);

// Where the beam meets the floor (1. above): 0 when it does not (tilted down the body's
// sensor.floor_tilt_deg or less); readings from the return on are the floor (the sensor sensor.height_mm
// above it standing, spec [model.sensor]).
double floor_from_mm(const planner::BodyModel& m, double tilt_down_deg);

// What the last fresh reading was.
enum class Seen : uint8_t { None, Reading, NoEcho, TooFar, Floor };
const char* seen_name(Seen s);

// Step 1 above.
class DistanceFilter {
 public:
  // One TELEMETRY: its range, whether it is a new reading, and from where on
  // a reading is the floor (0: no floor in view; < 0: every reading). t in
  // seconds.
  void feed(double t, uint16_t raw_mm, bool fresh, double floor_mm);
  bool has() const { return has_; }
  double mm() const { return mm_; }
  uint16_t raw() const { return raw_; }
  uint32_t readings() const { return readings_; }
  uint32_t dropouts() const { return dropouts_; }
  uint32_t floor_ignored() const { return floor_; }
  Seen last() const { return last_; }
  bool close_hold() const { return hold_; }  // no echo after something very close: holding the range

 private:
  struct Pt {
    double t, mm;
  };
  Pt pts_[3] = {};
  int n_ = 0;
  bool has_ = false;
  double mm_ = 0;
  uint16_t raw_ = 0;
  uint32_t readings_ = 0, dropouts_ = 0, floor_ = 0;
  Seen last_ = Seen::None;
  bool hold_ = false;
  double hold_until_ = 0;
};

// Step 2: the zone for a filtered range (has false: none) at thresholds blue, red; BLUE is left
// above blue + blue_exit, RED above red_exit.
Zone next_zone(Zone now, bool has, double mm, double blue, double red, double blue_exit = kBlueExitMm,
               double red_exit = kRedExitMm);

// Kilo when the walker is idle (GuardHost::still(): what the state estimate has him, intent/table.h State),
// in the guard's words: standing, sitting, lying (RESTING), else moving (between postures).
const char* still_name(intent::State s);

// What the guard asks of the Mind.
class GuardHost {
 public:
  // Sit and start the behaviour runner's sitting variant.
  virtual void sit_and_behave() {}
  // Why the guard must not act now (a laptop holds the body, a trick plays,
  // picked up, light sleep), or null.
  virtual const char* not_now() { return nullptr; }
  // How Kilo is when the walker is idle: what he is (Kilo::now.posture), STANDING, SITTING or RESTING;
  // anything else is between postures.
  virtual intent::State still() { return intent::State::Unknown; }
  // BLUE while still: look straight at it (the head ahead).
  virtual void notice() {}
  // RED while sitting: lean back. False if it could not.
  virtual bool flinch() { return false; }
  // A MARK line into the flight recorder.
  virtual void mark(const char* /*line*/) {}

 protected:
  ~GuardHost() = default;
};

class DistanceGuard {
 public:
  // Its stops and walks back are asked of the request path (request/request.h) as the Guard's.
  DistanceGuard(SerialLink& link, request::Requests& requests, Clock& clock, Log& log);
  void set_host(GuardHost* host) { host_ = host; }
  void set_enabled(bool on);
  bool enabled() const { return on_; }

  // Every TELEMETRY (after the walker has seen it). head_tilt_deg: the
  // tilt the head is held at (0 when not held; - = down). lying: Kilo lies
  // with the head down (REST or LIMP, as after A7 and in light sleep): the
  // beam reads the floor, so no reading counts.
  void on_telemetry(const kilo_telemetry_t& t, double head_tilt_deg, bool lying = false);
  // Every pass: the actions' steps and the eyes' colour (eyes()).
  void poll();

  // The guard holds or acts (not watching).
  bool holds() const { return on_ && action_ != Action::Watch; }
  // A remote key would walk forward now (remote.h's rules): refused while
  // the guard holds or acts, or the walking zone is not green (something
  // closer than a forward walk would stop for). why: the reason for the log
  // ("holding: blue, 110 mm ahead", "175 mm ahead, a forward walk needs 200").
  bool refuses_forward(char* why, uint32_t n) const;

  Zone zone() const { return zone_; }       // the zone in force (the eyes, the reactions)
  Zone walk_zone() const { return walk_zone_; }  // the zone at the walking thresholds
  bool walking_thresholds() const { return walking_; }
  Action action() const { return action_; }
  const DistanceFilter& filter() const { return filter_; }
  double blue_now() const { return blue_; }  // the thresholds in force
  double floor_mm() const { return floor_mm_; }  // where the floor is in view now (0: not; < 0: every reading)
  double red_now() const { return red_; }
  double speed_now() const { return v_; }
  // The battery (Kilo::now.battery, the Mind's): while it is tired, orange eyes while the zone is green.
  void set_battery(const power::Battery* battery) { battery_ = battery; }
  // The eyes: the colour asked for, and whether the body takes SET_EYES.
  Eyes eyes() const { return eyes_; }
  bool eyes_driven() const;
  void fill(kilo_host_guard_status_t& s) const;
  // One metrics line ("guard: on=1 zone=green ...").
  void metrics_line(char* out, uint32_t n) const;
  // A remote key the guard let through (B6, A7, C7, a turn, backward):
  // the stop or the backing it was doing is the key's now; it keeps holding.
  void key_took_over();
  // A forward key was refused (the Mind logs it): counted.
  void count_refused() { refused_++; }
  uint32_t refused() const { return refused_; }
  uint32_t stops() const { return stops_; }
  uint32_t pullbacks() const { return pullbacks_; }
  uint32_t hisses() const { return hisses_; }  // RED reactions (the Mind hisses once for each)
  uint32_t reactions() const { return reactions_; }  // reactions while still or turning (looks, sits, leans back)
  int backs() const { return backs_; }  // RED reactions since the last release (kMaxBacks)
  const char* decision() const { return decided_; }  // the last "guard decides" line's state and reason

 private:
  enum class Walk : uint8_t { None, Forward, Turn, Back, Other, Stopping };
  Walk walk_kind(double* v, const char** gait) const;
  bool forward_walk(double* v, const char** gait) const;
  void quick_stop(uint64_t now, const char* why);
  void back_off(uint64_t now, const char* why);
  bool react_still(uint64_t now, intent::State s);
  void decide(const char* state, const char* reason);
  void set_action(Action a, const char* why);
  void note(const char* what);
  void eyes_step();

  SerialLink& link_;
  request::Requests& req_;
  const engine::Walker& walker_;
  Clock& clock_;
  Log& log_;
  GuardHost* host_ = nullptr;
  bool on_ = kDefaultOn;
  DistanceFilter filter_;
  Zone zone_ = Zone::Green;       // in force: walk_zone_ or still_zone_
  Zone walk_zone_ = Zone::Green;  // at the walking thresholds (blue_walk_, kRedMm)
  Zone still_zone_ = Zone::Green; // at the still thresholds
  bool walking_ = false;          // the walking thresholds are in force
  Action action_ = Action::Watch;
  double blue_ = kBlueStillMm, red_ = kRedStillMm;  // in force
  double blue_walk_ = kBlueMinMm;
  double v_ = 0;           // the forward walk's speed (held through the guard's actions)
  const char* gait_ = "";  // ... and its gait
  uint64_t action_at_ = 0;
  uint64_t deadline_ = 0;
  bool back_started_ = false;  // Backing: the walk goes backward now (kBackS runs from then)
  uint64_t green_since_ = 0;
  bool green_ = true;
  Eyes eyes_ = Eyes::Green;
  const power::Battery* battery_ = nullptr;  // null: never tired
  uint32_t zone_changes_ = 0, stops_ = 0, pullbacks_ = 0, refused_ = 0, releases_ = 0;
  uint32_t hisses_ = 0, reactions_ = 0;
  int backs_ = 0;
  bool blue_new_ = false, red_new_ = false;  // the zone entered BLUE (from green) or RED: not yet reacted to
  char decided_[80] = {};  // the last decision line's state and reason
  bool lying_ = false;
  double floor_mm_ = 0;
  double min_mm_ = 0;  // the closest filtered range while walking forward
  bool has_min_ = false;
};

}  // namespace guard
}  // namespace kilo

#endif
