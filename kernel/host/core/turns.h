// turns: what the arbiter was told (state/owner.h Turn) in a recording from before TURN (host.walk_format 20), out of
// what it does say: a REQUEST asks, and begins what it was granted; a PLAY_END, a WALK_END, an INTENT's end and a
// MEASURE_END are over. What a part told it of itself is in no record of its own then, only in the ACTIVITY it made: the modes, and
// whether a posture move moves him; those are taken from there, so of an ACTIVITY only the rest can be compared. The
// words of a wish, the WANT record has. A play's end comes with the recorder's next pass, maybe after the next REQUEST.
#ifndef KILO_HOST_CORE_TURNS_H
#define KILO_HOST_CORE_TURNS_H
#include <initializer_list>
#include <string.h>
#include "intent/table.h"
#include "state/owner.h"

namespace kilo {

// A record's struct, and its texts after it; short or longer than today's, what is there of it.
template <class T>
const char* record_as(const uint8_t* data, uint32_t n, T* out, char (*text)[24]) {
  *out = {};
  memcpy(out, data, n < sizeof *out ? n : sizeof *out);
  (*text)[0] = 0;
  if (n > sizeof *out) {
    const uint32_t m = n - (uint32_t)sizeof *out < sizeof *text - 1 ? n - (uint32_t)sizeof *out : (uint32_t)sizeof *text - 1;
    memcpy(*text, data + sizeof *out, m);
    (*text)[m] = 0;
  }
  return *text;
}

class Turns {
 public:
  static constexpr int kMost = 12;  // of one record

  // The turns of a record, in their order; what each does to him, owner says as they are run. down: he is down then.
  // asked: the REQUEST's own ASKED is the first of them.
  int of(uint8_t kind, const uint8_t* data, uint32_t n, const state::Owner& owner, bool down, state::Turn out[kMost]) {
    int k = 0;
    auto add = [&](uint8_t event, uint8_t what, uint8_t flags, uint32_t id) -> state::Turn& {
      state::Turn& t = out[k++];
      t = {};
      t.r.event = event, t.r.what = what, t.r.flags = flags, t.r.id = id;
      return t;
    };
    switch (kind) {
      case KILO_WALK_RECORD_RX:
        if (n >= 2 && data[0] == KILO_MSG_TELEMETRY) add(KILO_TURN_EVENT_BOARD, 0, KILO_TURN_FLAGS_ON, 0);
        break;
      case KILO_WALK_RECORD_TX:
        if (n >= 4 && data[0] == KILO_MSG_SET_POSTURE) calib_ = data[3] == KILO_POSTURE_CALIB;
        break;
      case KILO_WALK_RECORD_REQUEST: {
        kilo_rec_request_t q;
        record_as(data, n, &q, &name_);
        if (q.what == KILO_REQUEST_WHAT_MAKE || q.what == KILO_REQUEST_WHAT_RELEASE) break;
        const bool posture = q.what == KILO_REQUEST_WHAT_POSTURE, planned = q.check == KILO_REQUEST_CHECK_PLANNED;
        const uint8_t of = (uint8_t)((strncmp(name_, "alive_", 6) == 0 ? KILO_TURN_FLAGS_SMALL : 0) |
                                     (posture && planned && down && q.posture == KILO_POSTURE_STAND ? KILO_TURN_FLAGS_GET_UP : 0));
        // (the player takes no play while another is on: that one is over, its end not recorded yet)
        if (q.accepted && q.what == KILO_REQUEST_WHAT_PLAY && owner.playing()) add(KILO_TURN_EVENT_OVER, KILO_ACTIVITY_TRICK, 0, owner.play());
        // the one word for a posture that waits for a trick's end is REQUEST's detail
        const uint32_t detail = (uint32_t)(sizeof q + strlen(name_) + 1);
        const bool waits = n >= detail + 14 && memcmp(data + detail, "once the trick", 14) == 0;
        for (const uint8_t event : {KILO_TURN_EVENT_ASKED, KILO_TURN_EVENT_GIVEN}) {
          if (event == KILO_TURN_EVENT_GIVEN && !q.accepted) break;
          state::Turn& t = add(event, q.what, of, q.what == KILO_REQUEST_WHAT_PLAY ? q.id : 0);
          t.r.asker = q.asker, t.r.check = q.check, t.r.posture = q.posture, t.name = name_;
          if (event == KILO_TURN_EVENT_ASKED) t.r.flags |= calib_ ? KILO_TURN_FLAGS_CALIB : 0;
          else if (planned && posture)
            for (const intent::State s : intent::kGoalStates)
              if (intent::posture_of(s) == q.posture) t.name = intent::state_name(s);
          if (event == KILO_TURN_EVENT_GIVEN && posture && (!planned || waits)) t.r.flags |= KILO_TURN_FLAGS_NO_GRANT;
          if (event == KILO_TURN_EVENT_GIVEN && q.what == KILO_REQUEST_WHAT_PLAY) started_ = false;
        }
        break;
      }
      case KILO_WALK_RECORD_PLAY_START: started_ = true; break;
      case KILO_WALK_RECORD_PLAY_END:
        if (started_ && owner.playing()) add(KILO_TURN_EVENT_OVER, KILO_ACTIVITY_TRICK, 0, owner.play());
        break;
      case KILO_WALK_RECORD_WALK_END:
        if (owner.walking()) add(KILO_TURN_EVENT_OVER, KILO_ACTIVITY_WALK, 0, owner.grant());
        break;
      case KILO_WALK_RECORD_MEASURE_END:
        if (owner.measuring()) add(KILO_TURN_EVENT_OVER, KILO_ACTIVITY_MEASURE, 0, owner.grant());
        break;
      case KILO_WALK_RECORD_INTENT:
        if (n != 0 && data[0] != KILO_INTENT_EVENT_ASKED && owner.posing())
          add(KILO_TURN_EVENT_OVER, KILO_ACTIVITY_POSTURE_MOVE, 0, owner.grant());
        break;
      case KILO_WALK_RECORD_ACTIVITY: {
        kilo_now_activity_t a;
        record_as(data, n, &a, &name_);
        for (const uint8_t m : {KILO_ACTIVITY_FLASH, KILO_ACTIVITY_UPDATE, KILO_ACTIVITY_LAPTOP, KILO_ACTIVITY_BEHAVIOUR,
                                KILO_ACTIVITY_ASLEEP, KILO_ACTIVITY_FROZEN, KILO_ACTIVITY_MAINTENANCE}) {
          const bool holds = m == KILO_ACTIVITY_FROZEN || m == KILO_ACTIVITY_MAINTENANCE;
          const bool on = holds ? a.holder == m : (a.flags & (1u << (m - 1))) != 0;
          if (on != owner.on(m)) add(KILO_TURN_EVENT_MODE, m, on ? KILO_TURN_FLAGS_ON : 0, 0);
        }
        const bool still = (a.flags & KILO_ACTIVITY_FLAGS_POSTURE_CHECK) != 0;
        if (owner.posing() && still != owner.settling()) add(KILO_TURN_EVENT_STEP, 0, still ? KILO_TURN_FLAGS_ON : 0, 0);
        break;
      }
      default: break;
    }
    return k;
  }

 private:
  char name_[24] = {};
  bool calib_ = false, started_ = false;  // the posture goal sent last is CALIB; the play given last began
};

}  // namespace kilo

#endif
