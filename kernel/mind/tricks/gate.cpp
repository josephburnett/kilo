#include "tricks/gate.h"

namespace kilo {
namespace tricks {

void GateWait::feed(const TrickGate& g, const kilo_telemetry_t& t, bool mirror, const perception::Stillness& still) {
  n_++;
  if (g.kind != kGateRollPast) return;
  // where he will be lead_ms from now, on the half of the turn that ends upright through the side
  const int32_t to_go = roll_to_go_a16(t.roll, mirror);
  const int32_t rate = mirror ? -(int32_t)t.rate_roll : (int32_t)t.rate_roll;  // + toward upright through the side
  const int32_t ahead = to_go - rate * (int32_t)g.lead_ms / 1000;
  if (to_go <= 180 * 16 && (ahead <= g.past_a16 || to_go <= g.past_a16)) met_ = true;
  if (!met_ && at_rest(g, perception::Still::Roll, still)) stalled_ = true;
}

GateHow GateWait::how(const TrickGate& g, const perception::Stillness& still, int64_t waited) const {
  if (met_) return kGateMet;
  if (waited < 0) return kGateNotYet;
  if (stalled_) return kGateStalled;
  if (g.kind == kGateStill && at_rest(g, perception::Still::Rest, still)) return kGateMet;
  return waited >= (int64_t)g.max_ticks ? kGateTimedOut : kGateNotYet;
}

}  // namespace tricks
}  // namespace kilo
