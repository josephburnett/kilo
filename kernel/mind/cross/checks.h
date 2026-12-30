// checks: his sources held against each other, on Kilo as he runs and over a recording (protocol/streams.toml): each
// check says what one source should read given the others (*_EXPECTED) and what is left (*_RESIDUAL). They watch and
// record; nothing he does depends on them, but for board_clock (every reader goes by when it says a reading was taken) and
// settle (settle.h: whether its attitude is to be believed yet). What each source is off by is the model's ([sources]), the checks' own
// numbers [loops.cross]; how late a source is they are told, not asked: learn/lag.h measures it from what they recorded.
//
//   board_clock   every TELEMETRY: when it was taken by the mind's clock (its tick, on the arrival of the least delayed
//                 frame of late), how late it was read, and whether it was read in one go with the one before
//   tilt_check    every TELEMETRY, one answer in window_ms: the attitude then, turned as the gyro's samples since say, is
//                 the attitude now; and while he is still the accelerometer points where the attitude has up
//   joints_check  every JOINTS: the board drives each joint to where the keys sent have it at that tick. JOINTS is what
//                 the board puts out, not what a servo did, so no servo lag is in it; what is left is the board's
//                 own balance and limits, or a disagreement
//   sight_check   every MOTION, a picture late, on sight's core: the picture turns against the camera: the body by the
//                 gyro, the head by its keys as late as a servo follows them. The turn about the optical axis needs no lens;
//                 the shift is held to it by the lens's length (state/view.h px_per_deg)
#ifndef KILO_MIND_CROSS_CHECKS_H
#define KILO_MIND_CROSS_CHECKS_H
#include <stdint.h>
#include "cross/samples.h"
#include "cross/turn.h"
#include "link/body_clock.h"
#include "state/pose.h"
#include "state/reading.h"
#include "vision/self_motion.h"

namespace kilo {
namespace state {
struct Body;
}
namespace cross {

// What the board said of itself: whether it tells that its attitude is settling (HELLO), and how long it has been up (STATS).
struct BoardProto {
  uint8_t minor = 0;  // 0: not heard yet
  uint32_t up_s = 0;  // 0: not known since its last HELLO
  bool tells_settling() const { return minor >= KILO_SETTLING_PROTO_MINOR; }
  // Its tick has 16 bits and began again at 0 since: it is no longer the time since its start.
  bool tick_wrapped() const { return (uint64_t)up_s * 1000 / KILO_TICK_MS > 0xFFFF; }
  void hello(uint8_t proto_minor) { minor = proto_minor, up_s = 0; }
};

struct BoardClock {
  BodyClock clock;
  uint64_t heard_us = 0;  // the last reading's arrival
  int64_t taken_us = 0;   // ... and when its tick was
  // since the record before
  uint16_t readings = 0, together = 0;
  uint32_t late_max_us = 0;
  uint64_t late_sum_us = 0;
  bool due = false;       // a second is full: record() is to be recorded
  uint64_t said_us = 0;

  // A frame of the board's near the last reading: its tick counted on, and when that was.
  int64_t tick_of(uint16_t raw) const { return clock.tick() + (int16_t)(raw - (uint16_t)clock.tick()); }
  int64_t taken_of(int64_t tick) const { return taken_us + (tick - clock.tick()) * (int64_t)kTickUs; }
  kilo_rec_board_clock_t record() const;
};
void board_clock(const state::Body& body, const state::Reading& reading, BoardClock* out);
// When the reading the clock was just given was taken, in the reading: what everything goes by.
void time_reading(const BoardClock& clock, state::Reading* reading);

struct Tilt {
  bool gyro = false, gravity = false;  // what was asked of this reading: expected is said, the residual's part is
  kilo_rec_tilt_expected_t expected = {};
  kilo_rec_tilt_residual_t residual = {};
  bool any() const { return gyro || gravity; }
  // where the window began
  bool from_any = false;
  int64_t from_us = 0;
  int16_t from_pitch = 0, from_roll = 0;
  uint32_t unlike = 0;  // imu_raw's count then
};
// imu_raw has this reading's own sample already.
void tilt_check(const state::Body& body, const state::Reading& reading, const Samples& imu_raw, const BoardClock& clock, Tilt* out);

struct Joints {
  kilo_joints_t m = {};
};
struct JointsOff {
  bool any = false;
  kilo_rec_joints_expected_t expected = {};
  kilo_rec_joints_residual_t residual = {};
};
// Where the commands have each joint (JOINTS' order) at a tick, in a16: the head always, the legs while a stream has
// them (streams: the reading of that tick says so); what they do not say: kNoKey. False: nothing.
constexpr int kDriven = sizeof(kilo_joints_t::angle) / sizeof(int16_t);
constexpr int16_t kNoKey = INT16_MIN;
bool joints_by_keys(const state::Body& body, const state::Sent& sent, uint16_t tick, bool streams, double angle[kDriven]);
// (reading: the TELEMETRY of the same tick)
void joints_check(const state::Body& body, const Joints& joints, const state::Reading& reading, const state::Sent& sent, JointsOff* out);

// How high his body's origin is above the floor: by the legs' keys at that tick while a stream has them, else as he
// stands (pitch, roll: the body's own, state/view.h Where). The estimator's view and the floor's echo go by it.
double height_at(const state::Body& body, const state::Sent& sent, const state::Reading& r, uint16_t tick, double pitch, double roll);

// Where the head was between two of the board's ticks, as late as the servos follow its keys (deg: pan + left, tilt + nose
// up). False: it moved, and which way a pan turns it is not known.
bool head_turned(const state::Body& body, const state::Sent& sent, double tick0, double tick1, double pan[2], double tilt[2]);
// ... with the head this much later than the model's servos, in place of the model's own ([model.head] late_ms): for whoever measures that.
bool head_turned(const state::Body& body, const state::Sent& sent, double tick0, double tick1, double pan[2], double tilt[2], double late_ms);
// How the picture turned from one moment to another (the camera's: a picture's time), by the gyro and the head: picture_turn's
// (turn.h). hold_us: the gyro's last rates stand for what is not heard of it yet, this long at most (0: every sample has to
// be there). False: they do not say.
bool picture_turned(const state::Body& body, const Samples& imu_raw, const state::Sent& sent, double from_us, double to_us,
                    double hold_us, double way[3]);
struct Sight {
  bool any = false, seen = false;  // expected is said; the residual too (the MOTION can be used)
  kilo_rec_sight_expected_t expected = {};
  kilo_rec_sight_residual_t residual = {};
};
void sight_check(const state::Body& body, const vision::SelfMotionResult& motion, const Samples& imu_raw, const state::Sent& sent, Sight* out);

}  // namespace cross
}  // namespace kilo

#endif
