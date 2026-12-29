#include "engine/stops.h"

namespace kilo {
namespace engine {

namespace {
uint8_t ticks(uint32_t n) { return (uint8_t)(n < 1 ? 1 : n > 255 ? 255 : n); }
}  // namespace

void StopWays::begin(const tricks::Trick& t, uint8_t speed_q6, const Prediction& p, const limits::Evidence& e, const BodyModel& m) {
  drop();
  if ((t.flags & tricks::kTrickFallOk) != 0 || p.n != t.n_frames) return;  // (a get-up: he lies, and stops where he is)
  n_ = p.n;
  p_ = &p;
  t_ = t;
  speed_q6_ = speed_q6;
  stop_ticks_ = t.stop_ticks != 0 ? t.stop_ticks : (uint32_t)m.change.stop_ticks;
  evidence_ = e;
  step_s_ = m.probe_step_s;
  found_.edge = (real)1e9;
}

state::Moment StopWays::at(int i) const {
  const int f = i / 2;
  return i % 2 != 0 || f == 0 ? p_->at[f] : state::between(p_->at[f - 1], p_->at[f], 512);
}

bool StopWays::seen(int i) const {
  if (i == 0) return true;  // (half way into the first: from where is not in the prediction)
  const state::Moment b = at(i);
  for (int j = 1; j < i; j++) {
    if (lands(j) != lands(i)) continue;
    const state::Moment a = at(j);
    bool same = a.at[0] == b.at[0] && a.at[1] == b.at[1];
    for (int k = 0; k < kJoints && same; k++) same = a.joint[k] == b.joint[k];
    if (same) return true;
  }
  return false;
}

const Foresee* StopWays::next() {
  if (n_ == 0 || found_.done) return nullptr;
  if (ask_.trick != nullptr) return &ask_;  // (on its way)
  while (i_ < stops() && (seen(i_) || !way_out(t_, speed_q6_, *p_, (uint8_t)(i_ / 2), at(i_), stop_ticks_, &out_))) i_++;
  if (i_ >= stops()) {
    found_.done = true;
    return nullptr;
  }
  for (int f = 0; f < out_.n; f++) {  // (the predictor counts his load at a move's own pace)
    out_.frames[f].dur = ticks(tricks::phase_ticks(out_.frames[f].dur, out_.speed_q6));
    out_.frames[f].hold = (uint8_t)planner::m_min((real)tricks::phase_ticks(out_.frames[f].hold, out_.speed_q6), (real)255);
  }
  way_ = out_.trick();
  ask_ = Foresee();
  ask_.trick = &way_;
  ask_.known = ask_.settled = true;
  ask_.from = out_.from;
  ask_.id = (uint32_t)i_ + 1;
  return &ask_;
}

void StopWays::took(const Prediction& p) {
  const int16_t f = (int16_t)(i_ / 2);
  found_.ways++;
  if (p.tips) {
    found_.tips++;
    if (p.tip.model == 0) found_.nominal++;
    if (found_.frame < 0) found_.frame = f, found_.landing = out_.landing(), found_.tip = p.tip;
  }
  if (p.edge < found_.edge) found_.edge = p.edge, found_.edge_frame = f;
  if (p.load_kgcm > found_.load_kgcm) found_.load_kgcm = p.load_kgcm, found_.load_frame = f;
  const limits::Verdict v = limits::load(evidence_, p.load, step_s_);
  if (found_.limit_frame < 0 || v.says > found_.limit.says || (v.says == found_.limit.says && v.asks_s > found_.limit.asks_s))
    found_.limit = v, found_.limit_frame = f;
  ask_.trick = nullptr;
  i_++;
}

}  // namespace engine
}  // namespace kilo
