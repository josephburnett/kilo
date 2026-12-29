#include "engine/not_made.h"

namespace kilo {
namespace engine {

const char* not_made_words(uint8_t why) {
  switch (why) {
    case KILO_NOT_MADE_NO_SUCH_MOVE: return "no such move";
    case KILO_NOT_MADE_FROM: return "from STAND or SIT only";
    case KILO_NOT_MADE_REACH: return "a pose outside a leg's reach";
    case KILO_NOT_MADE_FRAMES: return "too many frames";
    case KILO_NOT_MADE_NO_WAY: return "no way there keeps the weight inside what carries him";
    case KILO_NOT_MADE_NO_CROUCH: return "no crouch with the hind feet under the knees";
    case KILO_NOT_MADE_NO_SETTLE: return "no settle puts the tail's tip down with him on all four feet";
    case KILO_NOT_MADE_NO_STAND: return "no stand on the hind feet and the tail";
    case KILO_NOT_MADE_NO_GATHER: return "no gather over the hind feet and the tail with the front feet on the floor";
    case KILO_NOT_MADE_HEAD_MEETS_LEG: return "the head would meet a front leg";
    default: return "?";  // (what only older builds gave up for: the recording has the enum's name)
  }
}

}  // namespace engine
}  // namespace kilo
