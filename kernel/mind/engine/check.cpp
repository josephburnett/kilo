#include "engine/check.h"
#include "state/kilo.h"

namespace kilo {
namespace engine {

void move_check(const state::Body& body, const CheckAsk& ask, const Predictor& foreseen, Checked* out) {
  *out = Checked();
  out->done = true;
  const Prediction& p = foreseen.result();
  const tricks::Trick& t = *ask.trick;
  const tricks::MoveId is = tricks::move_of(t.name);
  const bool lying = (t.flags & tricks::kTrickFallOk) != 0;
  if (!is.known) out->found |= KILO_MOVE_FOUND_NO_DESIGN;
  if (p.n != t.n_frames) {
    out->refused = KILO_MOVE_CHECK_NO_PREDICTION;
    return;
  }
  if (p.tips) out->found |= KILO_MOVE_FOUND_TIPS | (p.tip.model > 0 ? KILO_MOVE_FOUND_CORNER : 0);
  if (p.rocks) out->found |= KILO_MOVE_FOUND_ROCKS;
  if (!lying) out->margin = past_margins(body.numbers.loops.check, p);
  if (out->margin != nullptr) out->found |= KILO_MOVE_FOUND_MARGINS;

  if (!lying) {
    const bool tips = p.tips && t.checks == tricks::Checks::Predictor;
    out->balance = limits::balance(ask.evidence, is.move, is.design, ask.from, tips, p.tip.model > 0);
    if (out->balance.refuses()) out->refused = KILO_MOVE_CHECK_FALLS;
    else if (tips && out->balance.says == KILO_LIMIT_SAYS_NONE) out->refused = KILO_MOVE_CHECK_TIPS;
    if (out->balance.refuses() || (!out->refuses() && out->balance.says == KILO_LIMIT_SAYS_PROBE)) out->limit = out->balance;
  }
  ServoLoad asks;
  asks.add(p.load, (real)tricks::kSpeedUnity / ask.speed_q6);  // (slower holds longer)
  out->load = limits::load(ask.evidence, asks, body.probe_step_s);
  if (out->refuses()) return;
  if (out->load.says >= out->limit.says) out->limit = out->load;  // (a probe on both counts: the load says how far)
  if (!lying && out->load.refuses())
    out->refused = out->load.says == KILO_LIMIT_SAYS_UNTRIED ? KILO_MOVE_CHECK_UNTRIED : KILO_MOVE_CHECK_SERVO_LOAD;
}

}  // namespace engine
}  // namespace kilo
