#include "engine/stops.h"
#include "engine/posture.h"

namespace kilo {
namespace engine {

namespace {
int8_t whole(int16_t a16) { return a16 == (int16_t)KILO_HEAD_NOT_HELD ? tricks::kAngleUnchanged : (int8_t)planner::round_i((real)a16 / 16); }
uint8_t ticks(uint32_t n) { return (uint8_t)(n < 1 ? 1 : n > 255 ? 255 : n); }
}  // namespace

void StopWays::begin(const tricks::Trick& t, uint8_t speed_q6, const Prediction& p, const limits::Evidence& e, const BodyModel& m) {
  drop();
  if ((t.flags & tricks::kTrickFallOk) != 0 || p.n != t.n_frames) return;  // (a get-up: he lies, and stops where he is)
  n_ = p.n;
  p_ = &p;
  end_ = t.end_posture;
  stop_ticks_ = ticks(t.stop_ticks != 0 ? t.stop_ticks : (uint32_t)m.change.stop_ticks);
  evidence_ = e;
  step_s_ = m.probe_step_s;
  for (int f = 0; f < n_; f++) {
    dur_[f] = ticks(tricks::phase_ticks(t.frames[f].dur, speed_q6));
    hold_[f] = (uint8_t)planner::m_min((real)tricks::phase_ticks(t.frames[f].hold, speed_q6), (real)255);
    land_[f] = t.land_to != nullptr && t.land_to[f] < n_ ? t.land_to[f] : tricks::kNoLanding;
  }
  found_.edge = (real)1e9;
}

bool StopWays::seen(int f) const {
  for (int g = 0; g < f; g++) {
    bool same = land_[g] == land_[f] && p_->at[g].at[0] == p_->at[f].at[0] && p_->at[g].at[1] == p_->at[f].at[1];
    for (int k = 0; k < kJoints && same; k++) same = p_->at[g].joint[k] == p_->at[f].joint[k];
    if (same) return true;
  }
  return false;
}

const Foresee* StopWays::next() {
  if (n_ == 0 || found_.done) return nullptr;
  if (ask_.trick != nullptr) return &ask_;  // (on its way)
  while (f_ < n_ && seen(f_)) f_++;
  if (f_ >= n_) {
    found_.done = true;
    return nullptr;
  }
  int n = 0;
  if (land_[f_] == tricks::kNoLanding) {
    posture_frame(end_, stop_ticks_, &frames_[n++]);
  } else {
    for (int g = land_[f_]; g < n_; g++, n++) {
      frames_[n].dur = dur_[g];
      frames_[n].hold = hold_[g];
      frames_[n].flags = tricks::kCosine;
      for (int k = 0; k < kJoints; k++) frames_[n].ang[k] = whole(p_->at[g].joint[k]);
    }
  }
  way_ = {};
  way_.n_frames = (uint8_t)n;
  way_.frames = frames_;
  way_.end_posture = end_;
  ask_ = Foresee();
  ask_.trick = &way_;
  ask_.known = ask_.settled = true;
  ask_.from = p_->at[f_];
  ask_.id = (uint32_t)f_ + 1;
  return &ask_;
}

void StopWays::took(const Prediction& p) {
  const int16_t f = (int16_t)f_;
  found_.ways++;
  if (p.tips) {
    found_.tips++;
    if (p.tip.model == 0) found_.nominal++;
    if (found_.frame < 0) found_.frame = f, found_.landing = land_[f_] != tricks::kNoLanding, found_.tip = p.tip;
  }
  if (p.edge < found_.edge) found_.edge = p.edge, found_.edge_frame = f;
  if (p.load_kgcm > found_.load_kgcm) found_.load_kgcm = p.load_kgcm, found_.load_frame = f;
  const limits::Verdict v = limits::load(evidence_, p.load, step_s_);
  if (found_.limit_frame < 0 || v.says > found_.limit.says || (v.says == found_.limit.says && v.asks_s > found_.limit.asks_s))
    found_.limit = v, found_.limit_frame = f;
  ask_.trick = nullptr;
  f_++;
}

}  // namespace engine
}  // namespace kilo
