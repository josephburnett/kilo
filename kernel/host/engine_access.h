// engine_access: the host programs' and tests' own way into the engines the request path alone may start
// (kernel/mind/request/request.h): the walk demo and the tests of the trick player, the walker and the maker
// themselves. Nothing in kernel/mind uses it (kernel/host/tests/test_mind.cpp test_one_path).
#ifndef KILO_HOST_ENGINE_ACCESS_H
#define KILO_HOST_ENGINE_ACCESS_H
#include "engine/maker.h"
#include "engine/posture.h"
#include "engine/walker.h"
#include "remote/client.h"
#include "request/goal.h"
#include "tricks/player.h"
#include "util/str.h"

namespace kilo {

struct EngineTestAccess {
  static uint32_t play(tricks::TrickPlayer& p, const tricks::Trick& t, bool mirror = false,
                       uint8_t speed_q6 = tricks::kSpeedUnity, const char** why = nullptr) {
    // (he is in the posture latched, as the request path has it)
    const Goal* g = p.link_.goal(KILO_MSG_SET_POSTURE);
    state::Moment from;
    const bool known = g != nullptr && engine::posture_moment(g->payload[1], &from);
    return p.start(t, known ? &from : nullptr, mirror, speed_q6, why);
  }
  static const char* walk(engine::Walker& w, const engine::WalkGoal& g) { return w.start(g); }
  static uint32_t ask(engine::Maker& m, const engine::MoveAsk& a) { return m.ask(a); }
};

namespace test {
inline uint32_t play(tricks::TrickPlayer& p, const tricks::Trick& t, bool mirror = false,
                     uint8_t speed_q6 = tricks::kSpeedUnity, const char** why = nullptr) {
  return EngineTestAccess::play(p, t, mirror, speed_q6, why);
}
inline const char* walk(engine::Walker& w, const engine::WalkGoal& g) { return EngineTestAccess::walk(w, g); }
inline uint32_t ask(engine::Maker& m, const engine::MoveAsk& a) { return EngineTestAccess::ask(m, a); }
// A posture goal latched as the tests' own setting of the scene (no request, no move of the mind's): "sit",
// "balance" (STAND with the flag), ...
inline bool latch_posture(SerialLink& link, const char* name) {
  int code = posture_code(name);
  return code >= 0 && request::send_posture(link, (uint8_t)code, 0, str_eq(name, "balance") ? KILO_POSTURE_FLAGS_BALANCE : 0);
}
}  // namespace test

}  // namespace kilo

#endif
