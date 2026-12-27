// ends: how the engines the request path starts say that what they were granted the body for is over
// (request/request.h, the arbiter): the trick player each play's end, the walker each walk's.
#ifndef KILO_MIND_REQUEST_ENDS_H
#define KILO_MIND_REQUEST_ENDS_H
#include <stdint.h>

namespace kilo {
namespace tricks {
struct PlayResult;
}
namespace request {

class MoveEnds {
 public:
  // The play is over, he is down from it: r how, end_posture where a finished or stopped one left him (enum posture).
  virtual void play_ended(const tricks::PlayResult& r, uint8_t end_posture) = 0;
  // The walk is over and none is queued behind its stop: reason (enum key_reason; NONE: it stopped as asked), why.
  virtual void walk_ended(uint8_t reason, const char* why) = 0;

 protected:
  ~MoveEnds() = default;
};

}  // namespace request
}  // namespace kilo

#endif
