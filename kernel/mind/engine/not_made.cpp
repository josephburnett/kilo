#include "engine/not_made.h"

namespace kilo {
namespace engine {

const char* not_made_words(uint8_t why) {
  switch (why) {
    case KILO_NOT_MADE_NO_SUCH_MOVE: return "no such move";
    case KILO_NOT_MADE_FROM: return "from STAND or SIT only";
    case KILO_NOT_MADE_REACH: return "a pose outside a leg's reach";
    case KILO_NOT_MADE_LEAN: return "no lean within the limits keeps the weight inside the three feet";
    case KILO_NOT_MADE_EDGE: return "too close to the edge of his feet, or something else on the floor";
    case KILO_NOT_MADE_FRAMES: return "too many frames";
    case KILO_NOT_MADE_NO_WAY: return "no way there keeps the weight inside what carries him";
    case KILO_NOT_MADE_RISKY: return "risky by the model: only from the laptop";
    case KILO_NOT_MADE_NO_CROUCH: return "no crouch with the hind feet under the knees";
    case KILO_NOT_MADE_NO_SETTLE: return "no settle puts the tail's tip down with him on all four feet";
    case KILO_NOT_MADE_SETTLE_FALLS: return "no settle he gets to from the crouch without a fall";
    case KILO_NOT_MADE_NO_STAND: return "no stand on the hind feet and the tail that the servos hold";
    case KILO_NOT_MADE_NO_GATHER: return "no gather over the hind feet and the tail with the front feet on the floor";
    case KILO_NOT_MADE_NO_RISE: return "no way from the settle onto the hind feet and the tail";
    case KILO_NOT_MADE_TOUCHES: return "something but the feet and the tail touches the floor";
    case KILO_NOT_MADE_DROPS: return "a fall (mm)";
    case KILO_NOT_MADE_NEAR_EDGE: return "near the edge of what carries him (mm)";
    case KILO_NOT_MADE_STOP_TOUCHES: return "a stop would put him down on something but his feet or tail";
    case KILO_NOT_MADE_STOP_DROPS: return "a stop would drop him (mm)";
    case KILO_NOT_MADE_STOP_NEAR_EDGE: return "a stop near the edge of what carries him (mm)";
    case KILO_NOT_MADE_STOP_PITCHES: return "a stop would pitch him back (deg)";
    case KILO_NOT_MADE_HEAD_MEETS_LEG: return "the head would meet a front leg";
    default: return "?";
  }
}

}  // namespace engine
}  // namespace kilo
