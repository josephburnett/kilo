// body: what the behaviours call on the body, and where the runner gets
// its snapshot; the Mind implements it over its
// SerialLink and TrickPlayer (mind.cpp), the tests with a recording fake.
//
// The defaults refuse (no pure virtuals: the freestanding core does not
// link __cxa_pure_virtual).
#ifndef KILO_MIND_BEHAVIOUR_BODY_H
#define KILO_MIND_BEHAVIOUR_BODY_H
#include <stdint.h>
#include "behaviour/tree.h"
#include "state/around.h"

namespace kilo {
namespace behaviour {

class BodyIface {
 public:
  // runner hooks
  virtual void snapshot(Snapshot& out) { out = Snapshot(); }
  virtual void on_tick() {}
  // Latch a posture (rest, sit, stand, balance = stand with the flag);
  // balance 0 or 1, or -1: the name decides. False: refused.
  virtual bool posture(const char* /*name*/, int8_t /*balance*/) { return false; }
  virtual bool look(double /*pan_deg*/, double /*tilt_deg*/) { return false; }
  // Where the head is believed to be now (what was sent to it, as late as its servos follow), and how fast a look turns
  // it, deg/s. False: nothing says.
  virtual bool head(double* /*pan_deg*/, double* /*tilt_deg*/, double* /*dps*/) { return false; }
  // Start a library trick: a handle > 0, or 0 when it cannot start.
  virtual uint32_t play(const char* /*trick*/) { return 0; }
  // Running until the trick is done: Success when it played to its end, Failure otherwise.
  virtual Status play_status(uint32_t /*handle*/) { return Status::Failure; }
  // Abandon it: stopped on the body if still playing (play() cancelled).
  virtual void play_cancel(uint32_t /*handle*/) {}
  // [(midi note, ms), ...]
  virtual void beep(const uint16_t (*/*notes*/)[2], int /*n*/) {}
  // ---- for the exploring mode (behaviour/explore.h) ----
  // What is around him now: where he is, the grid of the floor, what he would best do next. Null: nothing says.
  virtual const state::Around* around() { return nullptr; }
  // A walk asked of the request path: a turn on the spot (to the left or not), or ahead at mm_s (under 0: straight back
  // at that). NONE: it began; else why not (enum key_reason).
  virtual uint8_t walk(bool /*turn*/, bool /*left*/, double /*mm_s*/) { return KILO_KEY_REASON_OTHER; }
  virtual void walk_stop() {}                 // the walk it began: the quick stop
  virtual bool walking() { return false; }   // a walk has him
  virtual bool standing() { return false; }  // he stands, and nothing moves him: a walk may begin
  virtual bool free() { return false; }      // nothing has him, nor his head
  virtual bool sat() { return false; }       // what was last asked of his body is to sit or to lie (the guard's sit, a nap)
  virtual void acted(const kilo_rec_act_t& /*a*/) {}  // what became of an act: recorded

 protected:
  ~BodyIface() = default;
};

}  // namespace behaviour
}  // namespace kilo

#endif
