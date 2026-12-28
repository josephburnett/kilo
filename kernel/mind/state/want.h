// want: the wish (Kilo::now.want), what a person asked him to end up doing: a remote key, or the laptop's TRICK
// and named postures, which the remote carries the same way (remote/remote.h). One slot: a key press sets it,
// and the newest replaces any wish that has not started yet (that one ends REPLACED). The stop key (C7) clears
// it. A speed or turn key while a walk is on its way changes that walk and leaves the wish. The remote takes it
// there from where he is, through the request path (request/request.h):
//   stopping     what moves him now ends the safe way (a walk's planned stop, a trick's landing or way back);
//   getting up   he is down on a side or his back: the checked get-up first;
//   standing up  he sits or rests and the move starts from standing: the planned stand first;
//   making       the move made from the model;
// and it ends STARTED (the move plays: the wish is done), REFUSED (a step on the way refused or failed: the
// refused signal, and why), REPLACED or CLEARED. The behaviour runner, the alive layer and the distance guard
// do not use the slot: they ask the request path themselves and give way while a wish is on its way (state/owner.h,
// its KEY). Every change is a WANT record at once (spec now_want), through the events log, and the arbiter hears it.
#ifndef KILO_MIND_STATE_WANT_H
#define KILO_MIND_STATE_WANT_H
#include <stdint.h>
#include "proto/kilo_protocol.h"
#include "record/events.h"

namespace kilo {
namespace state {

// A wish is set and on its way (not ended).
inline bool pending(const kilo_now_want_t& w) { return w.step != KILO_WANT_STEP_NONE && w.step < KILO_WANT_STEP_STARTED; }

// Who hears of every change of the wish, as it happens (the request path, for the arbiter).
class WishHeard {
 public:
  virtual void wish_changed() = 0;

 protected:
  ~WishHeard() = default;
};

class Want {
 public:
  void set_events(record::EventLog* events) { events_ = events; }
  void set_heard(WishHeard* heard) { heard_ = heard; }
  // Asked (kind enum want_kind, asker enum request_asker, arg the key's IR arg, grid "B3" or "laptop", name the
  // trick, posture or gait). A wish still on its way ends REPLACED first (by: grid).
  void ask(uint8_t kind, uint8_t asker, uint16_t arg, const char* grid, const char* name, uint32_t now_ms);
  // A step on its way (enum want_step STOPPING .. MAKING); the same step again changes nothing.
  void step(uint8_t step);
  // Its end (STARTED, REFUSED with reason, REPLACED, CLEARED) and the words why: no longer pending; the slot
  // keeps how the last wish ended until the next.
  void end(uint8_t step, uint8_t reason, const char* detail);

  bool pending() const { return state::pending(rec_); }
  uint8_t step() const { return rec_.step; }
  uint8_t kind() const { return rec_.kind; }
  const char* grid() const { return grid_; }
  const char* name() const { return name_; }
  const kilo_now_want_t& now() const { return rec_; }

 private:
  void record(const char* detail);

  record::EventLog* events_ = nullptr;
  WishHeard* heard_ = nullptr;
  kilo_now_want_t rec_ = {KILO_WANT_STEP_NONE, KILO_WANT_KIND_NONE, 255, KILO_KEY_REASON_NONE, 0, 0, 0};
  char grid_[8] = {};
  char name_[24] = {};
};

}  // namespace state
}  // namespace kilo

#endif
