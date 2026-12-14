// client: the goal calls of kilo/body/client.py's BodyClient that the
// remote and the behaviour layer share: set_balance(), look(); and the posture names. A posture goal is
// a move: it goes through the request path (request/request.h).
// Each latches a goal on the link (refreshed at 5 Hz, epoch-stamped by
// the link) and returns false where Python raises (an unknown name, a value
// outside the wire range, a body with another protocol, a full goal table).
#ifndef KILO_MIND_REMOTE_CLIENT_H
#define KILO_MIND_REMOTE_CLIENT_H
#include <stdint.h>
#include "link/serial_link.h"
#include "planner/model.h"

namespace kilo {

// client.py POSTURE_CHOICES -> SET_POSTURE code; "balance" is STAND with the flag. -1: unknown.
int posture_code(const char* name);

// BodyClient.set_balance(enable, kp): the gains' other values are the body's (m.balance: Kd, dead band,
// clamp). kp 0..0.996; < 0: the body's.
bool client_set_balance(SerialLink& link, const planner::BodyModel& m, bool enable, double kp = -1);
// BodyClient.look(pan, tilt): SET_HEAD HOLD, the tail not held, 120 deg/s.
bool client_look(SerialLink& link, double pan_deg, double tilt_deg);

}  // namespace kilo

#endif
