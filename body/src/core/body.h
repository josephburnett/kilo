// body: the logic half of the 50 Hz tick plus
// the reflexes: battery, link watchdog, IMU health, warm-boot hold and
// the fall reflex (core/reflex.h, fall_step in body.cpp).
//
// Pure C++: the caller (src/app/main.cpp) does the hardware steps (IMU FIFO
// read, PCA9685 burst, ADC, ultrasonic) and passes the results in TickIn.
// That split is what lets body_tick() run, unchanged, in the host tests.
#ifndef KILO_CORE_BODY_H
#define KILO_CORE_BODY_H
#include <stdint.h>
#include "arbiter.h"
#include "attitude.h"
#include "balance.h"
#include "battery.h"
#include "events.h"
#include "notes.h"
#include "params.h"
#include "reflex.h"
#include "stream.h"

// Durations in 20 ms ticks. The watchdog's are live params (core/params.h).
#define WD_STOP_TICKS PARAM_TICKS(WD_STOP_MS)                      // 0.5 s without a valid frame: stop
#define WD_REST_TICKS PARAM_TICKS(WD_REST_MS)                      // 1.5 s: lie down
#define WD_LIMP_TICKS ((uint16_t)(PARAM(WD_LIMP_S) * KILO_TICK_HZ))  // 10 s after REST: limp
// The reflexes' (spec [reflex]).
#define REST_MOVE_TICKS KILO_REFLEX_REST_MOVE_TICKS  // reflex moves to REST
#define BATT_LIMP_TICKS KILO_REFLEX_BATT_LIMP_TICKS  // low battery: limp this long after REST
#define WARM_HOLD_TICKS KILO_REFLEX_WARM_HOLD_TICKS  // warm boot: hold at most this long waiting for the IMU
#define IMU_STALE_TICKS KILO_REFLEX_IMU_STALE_TICKS  // no fresh packet this long -> IMU_FAULT
#define IMU_ERR_RUN KILO_REFLEX_IMU_ERR_RUN          // or this many consecutive I2C errors
#define HEAD_HOLD_TICKS (KILO_HEAD_HOLD_MS / KILO_TICK_MS)  // SET_HEAD hold without a refresh: 2 s

enum ImuStatus : uint8_t { IMU_NONE = 0, IMU_FRESH = 1, IMU_ERR = 2 };

// Who holds the REFLEX owner. A higher value may take it from a lower one.
enum ReflexHolder : uint8_t { RH_NONE = 0, RH_WARM_HOLD = 1, RH_FALL = 2, RH_WATCHDOG = 3, RH_BATTERY = 4 };

// Goal results. The values are the ACK status codes, which EVENT
// GOAL_REFUSED reuses as its reason (core/link.cpp static_asserts them).
enum GoalResult : uint8_t {
  GOAL_OK = 0,
  GOAL_BAD_ARG = 2,
  GOAL_BUSY = 3,
  GOAL_LOW_BATT = 7,
  GOAL_FALLEN = 8,  // the fall reflex holds the joints (ACK REFUSED_FALLEN)
  GOAL_STALE = 10,
};

struct TickIn {
  uint8_t imu;          // ImuStatus of this tick's FIFO read
  Attitude att;         // valid when imu == IMU_FRESH
  uint8_t batt_valid;   // a new ADC sample of the pack (10 Hz)
  uint16_t batt_counts;
  uint8_t bg_valid;     // a new ADC sample of the 1.1 V bandgap against the supply (10 Hz)
  uint16_t bg_counts;
};

struct LinkWatchdog {
  uint8_t armed;  // a valid frame has been seen since boot
  uint8_t stage;  // 0 ok, 1 stopped, 2 resting, 3 limp
  uint16_t since;       // ticks since the last valid frame
  uint16_t limp_timer;  // the watchdog reflex's own LIMP timer
};

struct Body {
  Arbiter arb;
  Battery batt;
  EventQueue ev;
  Notes notes;
  Attitude att;
  LinkWatchdog wd;
  uint16_t tick;
  uint8_t epoch;
  uint8_t holder;  // ReflexHolder
  uint16_t batt_limp_timer;
  uint8_t hold_ticks;
  uint8_t balance_req;  // SET_POSTURE flags bit 0; cleared by an epoch bump
  Balance bal;          // the balance layer: SET_BALANCE settings + controller
  Fall fall;            // the fall reflex (core/reflex.h)
  Stream stream;        // the POSE stream and STANCE (core/stream.h)
  // IMU health
  uint8_t imu_fault;
  uint8_t imu_stale_run, imu_err_run;
  uint16_t imu_stale_total;
  uint8_t settled;  // ticks in a row the accelerometer has agreed with the attitude, up to SETTLED_TICKS: there it stays
  uint16_t settling;  // ticks since the sensor started, until then
};

// warm_angles: canonical-order angles read back from the PCA9685, or null
// for a cold start. imu_ok: did dmpInitialize succeed.
void body_init(Body& b, const int16_t* warm_angles, bool imu_ok, uint8_t epoch = 0);

// Steps 2 and 4-6 of the tick. Fills all 16 PCA9685 channel counts.
void body_tick(Body& b, const TickIn& in, uint16_t counts[JOINT_COUNT]);

// ---- Integration points for the link layer (protocol round) ----
// Call on every CRC-valid frame from the Pi: feeds the link watchdog.
void body_link_frame(Body& b);
// SET_POSTURE goal. Ends a POSE stream (STREAM_STOPPED arg 0): IDLE takes
// the joints into the posture from where they are, over `ticks`.
GoalResult body_goal_posture(Body& b, uint8_t epoch, uint8_t posture, uint8_t ticks, uint8_t flags);
// SET_HEAD goal (payload: epoch, mode, pan, tilt, tail, max_speed_dps).
// mode 0 releases (never stale); mode 1 holds: STALE, FALLEN,
// LOW_BATT; BAD_ARG for mode > 1. The safety stage clamps the targets;
// -32768 leaves that joint to its owner.
GoalResult body_goal_head(Body& b, const uint8_t* p);
// POSE (the whole payload; core/stream.h). BAD_ARG for a field out of
// range; STALE; FALLEN while the fall reflex holds the joints, unless the
// key has FALL_OK (it takes them: the mind's get-up); LOW_BATT;
// BUSY under another reflex or in LIMP or CALIB.
// Then queued (or dropped: STATS pose_dropped, no refusal). The first one
// starts the stream from where the joints are (a stream of feet makes
// IDLE's posture STANCE, the head and tail of STAND); it holds the joints
// until a SET_POSTURE, an epoch bump or a reflex (STREAM_STOPPED 0), or the
// settle after an underrun with every leg a foot (STREAM_STOPPED 1).
GoalResult body_pose(Body& b, const uint8_t* p);
// A POSE stream holds the joints (moving, holding, settling). TELEMETRY
// mode STREAM, flags STREAM, leg owner nibble STREAM (unless a reflex holds
// the legs).
inline bool body_stream_on(const Body& b) { return stream_on(b.stream); }
// The fall reflex holds the joints (FALLEN or LYING).
inline bool body_fallen(const Body& b) { return b.fall.state != FS_UPRIGHT; }
// Past the fall's angles for as long as a fall takes, or fallen (TELEMETRY flag DOWN).
inline bool body_down(const Body& b) { return b.fall.past >= FALL_SAMPLES || body_fallen(b); }
// The attitude has agreed with the accelerometer since the motion sensor started, or SETTLED_MOST_TICKS are over and it
// is taken as it is: the mind says which (TELEMETRY flag SETTLING: not yet).
#define SETTLED_MOST_TICKS KILO_BOARD_IMU_SETTLED_MOST_TICKS
#define SETTLED_TICKS KILO_BOARD_IMU_SETTLED_TICKS
inline bool body_settled(const Body& b) { return b.settled >= SETTLED_TICKS; }
// SET_BALANCE goal: enable, Kp (Q8), Kd (ms), dead band and clamp (deg).
// Live, not persisted. BAD_ARG if enable > 1 or a band/clamp > 30 deg.
GoalResult body_goal_balance(Body& b, const uint8_t p[5]);
// Balance runs this tick: requested (posture flag or SET_BALANCE enable),
// eligible (IDLE SIT or STAND, settled, no REFLEX) and no IMU_FAULT.
// TELEMETRY flags bit 0.
inline bool body_balance_active(const Body& b) { return b.bal.active; }
// The geometric balance holds its corrections this tick (a support bit
// clear, or just after; body_tick).
inline bool body_balance_held(const Body& b) { return b.bal.active && b.bal.hold; }
// Fall detection must stay off: a FALL_OK stream is on (the mind's
// get-up).
inline bool body_fall_suppressed(const Body& b) { return stream_on(b.stream) && b.stream.fall_ok; }
// IMU re-initialised (hal finished a runtime DMP upload while LIMP).
void body_imu_recovered(Body& b);
// TELEMETRY.mode: 1 LIMP, 2 IDLE, 3 STREAM (a POSE stream: moving,
// holding or settling), 5 FALLEN, 7 LOW_BATT, 8 CALIB, 9 LINK_LOST.
uint8_t body_mode(const Body& b);
// TELEMETRY.support: the feet the balance corrects through this tick. The
// stream's support bits while it is on; all four in IDLE SIT, STAND and
// STANCE; none otherwise (LIMP, REST, CALIB, ZERO, a reflex: no foot model
// there).
uint8_t body_support(const Body& b);

// A new goal epoch: clears the latched motion goals and ends a
// stream (STREAM_STOPPED 0, carrying the new epoch).
void body_epoch_bump(Body& b);

#endif
