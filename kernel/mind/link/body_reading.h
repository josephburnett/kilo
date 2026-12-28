// body_reading: what the mind asks the body once it is heard, so that every
// boot's recording and log say what the body held. After the first HELLO of
// a boot, and again after every body restart (a reboot, a flash), it asks
// through the link's one command slot, one request at a time:
//
//   1. SET_STREAM: TELEMETRY at the body's default rate (25 a second), and
//      the body's own joint angles (JOINTS) once a second and its raw IMU
//      (IMU_RAW) every tick (link/consts.h); the walker and the
//      self-measurement keep these two when they raise TELEMETRY to 50 a
//      second.
//   2. CAL_GET: the 16 calibration offsets (CAL_VALUES), so a re-seated
//      servo's zero shows in the boot it changed in.
//   3. PARAM_GET for every param id (PARAM_VALUE): the values the body runs
//      with; a model param (spec [[params]] model = true) that differs from
//      the spec's default is a warning: the body and the mind's model
//      disagree.
//
// The answers are frames like any other, so the flight recorder keeps them;
// the log gets one line for the calibration and one for the params.
//
// Rate: a request at most every kTickUs (one body tick), and none while a
// walk or the self-measurement runs (they use the slot): 21 requests over
// about half a second, about 500 bytes on the link both ways. It never
// holds back the ready signal; a walk asked meanwhile waits for one
// request's answer (a few ms; 0.2 s if the body does not answer). A request the body does not
// answer (the link's retries spent) is recorded (BOARD_ASK) and passed over: the reading
// goes on with the next one.
#ifndef KILO_MIND_LINK_BODY_READING_H
#define KILO_MIND_LINK_BODY_READING_H
#include <stdint.h>
#include "link/serial_link.h"
#include "platform.h"
#include "record/events.h"

namespace kilo {

class BodyReading {
 public:
  BodyReading(SerialLink& link, Clock& clock, Log& log, const ModelNumbers::Loops::Feed& n)  // (n outlives it)
      : num_(n), link_(link), clock_(clock), log_(log) {}

  // Who records what the board refused or did not answer (BOARD_ASK).
  void set_events(record::EventLog* events) { events_ = events; }
  // From the start again (the body restarted): at the next poll once it is heard.
  void restart();
  // Once a pass, after the link's poll. may_ask false: someone else wants the command slot now.
  void poll(bool may_ask);
  bool done() const { return step_ == kDone; }
  // Readings completed since the start (one per body boot heard).
  uint32_t readings() const { return readings_; }
  // The last calibration read (valid once has_cal()).
  bool has_cal() const { return has_cal_; }
  const int16_t* cal() const { return cal_; }
  // A param's value in the last reading; false: the body did not answer for it.
  bool param(uint32_t id, int16_t* v) const {
    if (id < KILO_PARAM_COUNT && got_[id]) *v = value_[id];
    return id < KILO_PARAM_COUNT && got_[id];
  }
  // Params that differed from the spec's default in the last reading.
  uint32_t params_off_default() const { return off_default_; }

 private:
  const ModelNumbers::Loops::Feed& num_;
  static constexpr int kSetStream = 0;
  static constexpr int kCal = 1;
  static constexpr int kParam0 = 2;  // kParam0 + id
  static constexpr int kDone = kParam0 + (int)KILO_PARAM_COUNT;
  static constexpr int kIdle = -1;  // not started (no body heard yet)

  bool send(uint64_t now);
  void answered(const Request& r);
  void missing(const Request& r, uint32_t param = 0);
  void param_line();

  SerialLink& link_;
  Clock& clock_;
  Log& log_;
  record::EventLog* events_ = nullptr;
  int step_ = kIdle;
  bool waiting_ = false;  // our request is in the slot
  uint32_t cmd_ = 0;  // the link's command count at our request: another request since means it is not ours
  uint64_t last_us_ = 0;
  uint32_t readings_ = 0;
  bool has_cal_ = false;
  int16_t cal_[16] = {};
  bool got_[KILO_PARAM_COUNT] = {};
  int16_t value_[KILO_PARAM_COUNT] = {};
  int16_t body_default_[KILO_PARAM_COUNT] = {};
  uint32_t off_default_ = 0;
};

}  // namespace kilo

#endif
