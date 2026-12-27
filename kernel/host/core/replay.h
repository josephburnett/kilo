// replay: a recording run through the stages, the same code that ran on Kilo (protocol/streams.toml: state_estimate
// and battery_now of the control loop, self_motion of sight), with the model's numbers as they are or others. It takes
// the recording's records one by one, in their order: the TELEMETRY, EVENTs and HELLOs received, and PRIOR, which
// lies after the TELEMETRY it was first told with and before the next frame received; so a TELEMETRY is run once
// the next of them has come, or at finish(). A POSTURE or a BATTERY record lies after what it was made of; of a
// BATTERY's making only the time is taken, for the pack at rest's window moves on with it; of a POSTURE only what
// was asked, in a recording from before PRIOR (its head and its lying are not told then).
// The reduced pictures are put together from their parts (a recording with their bytes: kilo.pictures rebuild) and
// each run against the one before it: moved().
#ifndef KILO_HOST_CORE_REPLAY_H
#define KILO_HOST_CORE_REPLAY_H
#include <string.h>
#include "power/battery.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"

namespace kilo {

class Replay {
 public:
  explicit Replay(const ModelNumbers& n = ModelNumbers(), const power::MoveTable& moves = power::spec_moves())
      : body_(moves, n), sensed_(body_, body_.numbers), battery_(body_.numbers, body_.battery) {}

  // A record (kind: enum walk_record; data: its payload). True: the stages ran, on reading().
  bool feed(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    moved_ = false;
    if (kind == KILO_WALK_RECORD_REDUCED) {
      picture(data, n);
      return false;
    }
    if (kind == KILO_WALK_RECORD_PRIOR && n >= sizeof prior_) {
      memcpy(&prior_, data, sizeof prior_);
      told_ = true;
      return false;
    }
    if (kind == KILO_WALK_RECORD_POSTURE) {
      const bool ran = finish();
      if (!told_ && n == sizeof(kilo_now_posture_t)) {  // (no PRIOR yet: the posture asked, as it was recorded)
        kilo_now_posture_t p;
        memcpy(&p, data, sizeof p);
        prior_.asked = p.asked;
      }
      return ran;
    }
    if (kind == KILO_WALK_RECORD_BATTERY) {
      const bool ran = finish();
      said_.at_us = t_us;
      streams::BatteryNow::run(body_, reading_, said_, &battery_);
      return ran || reading_.count != 0;
    }
    if (kind == KILO_WALK_RECORD_TX && n >= 1 && data[0] == KILO_MSG_HELLO_REQ) hello_asked_ = true;
    if (kind != KILO_WALK_RECORD_RX || n < 2) return false;
    const bool ran = finish();
    const uint8_t type = data[0];
    data += 2;  // type, seq
    n -= 2;
    said_.at_us = t_us;
    if (type == KILO_MSG_TELEMETRY && n != 0) {
      next_.at_us = t_us;
      next_.count = reading_.count + 1;
      next_.t = {};  // (what an older board did not send reads as 0)
      memcpy(&next_.t, data, n < sizeof next_.t ? n : sizeof next_.t);
      waiting_ = true;
    } else if (type == KILO_MSG_EVENT && n == sizeof(kilo_event_t)) {
      kilo_event_t e;
      memcpy(&e, data, sizeof e);
      if (e.code == KILO_EVENT_LOW_BATTERY && e.arg >= KILO_BATTERY_LEVEL_CRITICAL) said_.critical = true;
    } else if (type == KILO_MSG_HELLO) {  // one nobody asked for: the board started again
      if (had_hello_ && !hello_asked_) {
        said_.critical = false;
        said_.started_at = reading_.count;
      }
      had_hello_ = true;
      hello_asked_ = false;
    }
    return ran;
  }
  // The last TELEMETRY's turn, with nothing after it.
  bool finish() {
    if (!waiting_) return false;
    waiting_ = false;
    reading_ = next_;
    said_.at_us = reading_.at_us;
    streams::StateEstimate::run(body_, reading_, prior_, &sensed_);
    streams::BatteryNow::run(body_, reading_, said_, &battery_);
    return true;
  }

  const state::Reading& reading() const { return reading_; }
  const state::Prior& prior() const { return prior_; }  // what the mind told the estimate with it
  const state::Sensed& sensed() const { return sensed_; }
  const power::Battery& battery() const { return battery_; }

  // How the picture moved, when the last record fed made one whole that has one before it; else null.
  const vision::SelfMotionResult* moved() const { return moved_ ? &motion_ : nullptr; }

 private:
  void picture(const uint8_t* data, uint32_t n) {
    kilo_rec_picture_t h;
    if (n < sizeof h) return;
    memcpy(&h, data, sizeof h);
    n -= sizeof h;
    vision::Reduced& p = pictures_[newest_ ^ 1];
    if (h.offset == 0) got_ = 0;
    if (h.flags != 0 || h.bytes > sizeof p.px || (uint32_t)h.width * h.height != h.bytes || h.offset != got_ || n > h.bytes - got_)
      return;  // its bytes are not here, or a part is missing
    memcpy(p.px + got_, data + sizeof h, n);
    got_ += n;
    if (got_ != h.bytes) return;
    p.seq = h.seq;
    p.width = h.width;
    p.height = h.height;
    newest_ ^= 1;
    if (whole_++ == 0) return;
    streams::SelfMotion::run(body_, p, pictures_[newest_ ^ 1], work_, &motion_);
    moved_ = true;
  }

  state::Body body_;
  state::Sensed sensed_;
  power::Battery battery_;
  state::Reading reading_, next_;
  state::Prior prior_ = {};
  power::BoardSaid said_;
  bool waiting_ = false, told_ = false, had_hello_ = false, hello_asked_ = false;
  vision::Reduced pictures_[2] = {};
  uint32_t newest_ = 0, got_ = 0, whole_ = 0;
  bool moved_ = false;
  vision::SelfMotionWork work_;
  vision::SelfMotionResult motion_ = {};
};

}  // namespace kilo

#endif
