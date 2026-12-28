// lying: how he lies, in one answer (Kilo::lying), read by whoever leaves the board alone (LIE_DOWN, a flash, an update),
// by what lays him down, by the state estimate (PRIOR) and by the card's bench. It is worked out when asked, of Kilo::now: what is asked
// of him changes in the middle of a pass.
#ifndef KILO_MIND_STATE_LYING_H
#define KILO_MIND_STATE_LYING_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

struct Lying {
  uint8_t how = KILO_LIES_NO;  // enum lies. YES: nothing has him or is about to, and he is limp or at rest in REST
  bool limp = false;           // the servos are off, by the last reading (false: none yet)
  bool laid_down = false;      // the head down, where the distance sensor reads the floor: limp, or asked to lie and no walk moves him
  bool up = false;             // off the floor, on his feet or sitting: not laid down, not fallen, and somebody asked it or the board says it
  uint8_t why = KILO_KEY_REASON_NONE;  // on the floor in no way and nothing laying him down: why (enum key_reason)
  bool lies() const { return how == KILO_LIES_YES; }
  // The mind may stop talking to the board: he lies, or it is not heard and was not lost with him up. That is the board
  // with no firmware that works, which only a flash mends.
  bool may_be_left() const { return how != KILO_LIES_NO && how != KILO_LIES_LOST_UP; }
};

}  // namespace state
}  // namespace kilo

#endif
