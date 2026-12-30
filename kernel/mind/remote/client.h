// client: the goals on the link that are not moves: set_balance(), look(); and the posture names. A posture goal is
// a move: it goes through the request path (request/request.h).
// Each latches a goal on the link (refreshed at 5 Hz, epoch-stamped by
// the link) and returns false when it cannot (an unknown name, a value
// outside the wire range, a body with another protocol, a full goal table).
#ifndef KILO_MIND_REMOTE_CLIENT_H
#define KILO_MIND_REMOTE_CLIENT_H
#include <stdint.h>
#include "link/serial_link.h"
#include "planner/model.h"

namespace kilo {

// The SET_POSTURE code of a posture's name; "balance" is STAND with the flag. -1: unknown.
int posture_code(const char* name);

// SET_BALANCE on or off, with the model's gains (m.balance).
bool client_set_balance(SerialLink& link, const planner::BodyModel& m, bool enable);
// Look: SET_HEAD HOLD, the tail not held, at dps (no faster than [head] speed_dps). The mind's own looks are asked of the
// request path (request/request.h What::Head), which sends this.
bool client_look(SerialLink& link, double pan_deg, double tilt_deg, double dps = KILO_HEAD_SPEED_DPS);

}  // namespace kilo

#endif
