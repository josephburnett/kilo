#include "engine/check.h"
#include "state/kilo.h"

namespace kilo {
namespace engine {

uint8_t expected(const limits::Verdict& balance, const limits::Verdict& load, bool goes_over) {
  if (goes_over && balance.says == KILO_LIMIT_SAYS_NONE) return KILO_MOVE_EXPECTS_FAILS;  // no play says anything of it
  return load.says >= balance.says ? load.expects() : balance.expects();
}

void move_check(const state::Body& body, const CheckAsk& ask, const Predictor& foreseen, Checked* out) {
  *out = Checked();
  out->done = true;
  const Prediction& p = foreseen.result();
  const tricks::Trick& t = *ask.trick;
  const tricks::MoveId is = tricks::move_of(t.name);
  if (!is.known) out->found |= KILO_MOVE_FOUND_NO_DESIGN;
  if (p.n != t.n_frames) {
    out->refused = KILO_MOVE_CHECK_NO_PREDICTION;
    return;
  }
  if (p.tips) out->found |= KILO_MOVE_FOUND_TIPS | (p.tip.model > 0 ? KILO_MOVE_FOUND_CORNER : 0);
  if (p.rocks) out->found |= KILO_MOVE_FOUND_ROCKS;
  ServoLoad asks;
  asks.add(p.load, (real)tricks::kSpeedUnity / ask.speed_q6);  // (slower holds longer)
  out->load = limits::load(ask.evidence, asks, body.probe_step_s);
  const bool lying = (t.flags & tricks::kTrickFallOk) != 0;  // (a get-up begins on the floor)
  if (!lying) out->balance = limits::balance(ask.evidence, is.move, is.design, ask.from, p.tips, p.tip.model > 0);
  out->limit = out->load.says >= out->balance.says ? out->load : out->balance;  // (a probe on both counts: the load says how far)
  out->expects = expected(out->balance, out->load, !lying && p.tips);
}

}  // namespace engine
}  // namespace kilo
