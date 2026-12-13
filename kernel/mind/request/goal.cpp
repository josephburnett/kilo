#include "request/goal.h"

namespace kilo {
namespace request {

bool send_posture(SerialLink& link, uint8_t posture, uint8_t ticks, uint8_t flags) {
  kilo_set_posture_t g = {0, posture, ticks, flags};
  return link.set_goal(KILO_MSG_SET_POSTURE, (const uint8_t*)&g, sizeof g);
}

}  // namespace request
}  // namespace kilo
