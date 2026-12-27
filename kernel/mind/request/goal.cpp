#include "request/goal.h"

namespace kilo {
namespace request {

bool send_posture(SerialLink& link, uint8_t posture, uint8_t ticks, uint8_t flags) {
  kilo_set_posture_t g = {0, posture, ticks, flags};
  return link.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
}

bool holds_calib(SerialLink& link) {
  const Goal* g = link.goal(KILO_MSG_SET_POSTURE);
  return g != nullptr && g->len >= 2 && g->payload[1] == KILO_POSTURE_CALIB;
}

}  // namespace request
}  // namespace kilo
