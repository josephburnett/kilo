// settle: whether the board's attitude is to be believed. For some seconds after its motion sensor starts it is another
// than the gyro and the accelerometer say, up to 50 degrees: the sensor's own processor finds level first. A stage at
// every TELEMETRY (protocol/streams.toml); what it finds is the reading's (state/reading.h settled): until then he is in no
// posture, nothing touches him and nothing is compared with the model. It always ends:
//
//   AGREED  the board says so: the accelerometer has pointed where the attitude has up, spec [board_imu] settled_ticks in a
//           row (TELEMETRY's flag SETTLING has gone; body/src/core/attitude.h gravity_agrees). Of a board that does not
//           say it (before protocol 3.8): sources.gyro attitude_settle_ms are over
//   TAKEN   settled_most_ticks are over and they have not agreed. The attitude is taken as it is, the board's word or not:
//           he can be commanded, and the watch compares. The mind says so (Signal::Refused) and starts no get-up by itself
//   UNSEEN  the board was past its wait when this mind first heard it (an update or a restart of the mind alone), so how it
//           ended is not known: the attitude is taken, and no get-up starts by itself, until it is PROVEN
//   PROVEN  they agreed after all, for settled_ticks as well, a sample a tick as the board has it
//
// And at any time FAULT: the board says its motion sensor has failed. The attitude stands still and is not believed, for as
// long as that lasts (request/request.h unbelieved: he lies down and does nothing else); the sensor started again, it is waited for anew.
//
// The raw sample of every tick is held against the attitude here too (halfway between two readings where a tick has none), by
// the check's own number (loops.cross disagree_gravity_deg), so that the record (SETTLED) says which one failed and by how much.
#ifndef KILO_MIND_CROSS_SETTLE_H
#define KILO_MIND_CROSS_SETTLE_H
#include <stdint.h>
#include "cross/checks.h"

namespace kilo {
namespace cross {

struct Settle {
  bool settled = false;  // the last reading's attitude is to be believed
  bool due = false;      // `record` is to be recorded: a wait began, or ended
  kilo_rec_settled_t record = {};
  // Believed, and the accelerometer has never said the same.
  bool unproven() const { return record.how == KILO_SETTLED_HOW_TAKEN || record.how == KILO_SETTLED_HOW_UNSEEN; }
  bool failed() const { return record.how == KILO_SETTLED_HOW_FAULT; }

 private:
  friend void settle(const state::Body&, const state::Reading&, const Samples&, const BoardClock&, const BoardProto&, Settle*);
  void compare(const ModelNumbers& n, const Samples& raw, int64_t tick, double pitch, double roll);
  bool any_ = false, flag_ = false;
  bool began_ = false;   // the sensor's start is known: waited_ is since then
  uint16_t raw_tick_ = 0;
  uint32_t waited_ = 0;  // ticks since the sensor's start (else since it was first heard)
  uint32_t before_ = 0;  // ... those of them before it was first heard: the board's tick then, as long as that is its age
  // the reading before
  int64_t tick_ = 0;
  int64_t from_ = 0;     // the tick of the sensor's start, of a board that does not say how it settles
  double pitch_ = 0, roll_ = 0;
  int agreed_ticks_ = 0;  // the samples, one a tick, that agreed in a row (spec [board_imu] settled_ticks is held to it)
};
// imu_raw has the samples up to the reading before this one.
void settle(const state::Body& body, const state::Reading& reading, const Samples& imu_raw, const BoardClock& clock, const BoardProto& board, Settle* out);

// How far the accelerometer's up is from the attitude's, deg (turn.h apart), and how long it has gravity. False: not within
// loops.cross disagree_gravity_deg of it.
struct Gravity {
  double pitch = 0, roll = 0, g = 0;
};
bool gravity_agrees(const ModelNumbers& n, const double accel[3], double pitch_deg, double roll_deg, Gravity* off);

}  // namespace cross
}  // namespace kilo

#endif
