// goal: the one writer of a SET_POSTURE goal. Its callers are the request path (request/request.h), the walker
// (the STANCE a walk it was asked for begins from) and the trick player (the end posture of a play it was
// asked for); kernel/host/tests/test_mind.cpp test_one_path fails on any other.
#ifndef KILO_MIND_REQUEST_GOAL_H
#define KILO_MIND_REQUEST_GOAL_H
#include <stdint.h>
#include "link/serial_link.h"

namespace kilo {
namespace request {

// SET_POSTURE posture (enum posture) over ticks (0: the board's default) with flags; the link fills the epoch.
// False: the link refused it (not our protocol, the goal table full).
bool send_posture(SerialLink& link, uint8_t posture, uint8_t ticks, uint8_t flags);

// The board holds the calibration pose, where it takes no POSE: the goal on the link is it (the board's own word, the mode
// CALIB, comes with a later TELEMETRY).
bool holds_calib(SerialLink& link);

}  // namespace request
}  // namespace kilo

#endif
