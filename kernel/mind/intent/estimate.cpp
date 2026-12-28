#include "intent/estimate.h"
#include "proto/kilo_protocol.h"
#include "state/reading.h"
#include "util/angle.h"

namespace kilo {
namespace intent {

namespace {
constexpr int32_t kA16 = 16;
int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
}  // namespace

namespace {
bool cmd_state(Cmd c, State* out) {
  switch (c) {
    case Cmd::Stand:
      *out = State::Standing;
      return true;
    case Cmd::Sit:
      *out = State::Sitting;
      return true;
    case Cmd::Rest:
    case Cmd::Limp:
      *out = State::Resting;
      return true;
    default:
      return false;
  }
}
}  // namespace

// |pitch| folded about 90 deg (the body reflects it past 90 when he is upside down).
static int16_t fold_pitch(int16_t pitch) {
  int32_t p = iabs(pitch);
  return (int16_t)(p <= 90 * kA16 ? p : 180 * kA16 - p);
}

bool Estimator::attitude_class(int16_t pitch, int16_t roll, State* out) const {
  if (fold_pitch(pitch) >= n_.end_deg * kA16) {
    *out = State::OnEnd;
    return true;
  }
  int32_t r = iabs(roll);
  if (r > n_.back_deg * kA16) {
    *out = State::OnBack;
    return true;
  }
  if (r >= n_.side_deg * kA16) {
    *out = roll > 0 ? State::OnLeftSide : State::OnRightSide;
    return true;
  }
  return false;
}

Answer Estimator::classify(int16_t pitch, int16_t roll, Cmd cmd, State prev) const {
  State f;
  if (attitude_class(pitch, roll, &f)) {
    if (f == State::OnEnd || f == State::OnBack) return {f, (uint8_t)n_.fallen_pct, 0, 0};
    int32_t want = roll > 0 ? 90 * kA16 : -90 * kA16;
    return {f, (uint8_t)n_.fallen_pct, 0, (int16_t)(roll - want)};
  }
  // the rows that fit: their score (the worse error as a part of its tolerance, x1000) and errors
  const Row* rows = table_.rows;
  int fit_row[kGoals];
  int32_t fit_score[kGoals];
  int32_t fit_dp[kGoals], fit_dr[kGoals];
  int fits = 0;
  for (int i = 0; i < kGoals; i++) {
    const PitchRoll<int32_t> off = tilt_off_a16(pitch, roll, rows[i].pitch, rows[i].roll);
    if (off.most() <= rows[i].tol) {
      fit_row[fits] = i;
      fit_score[fits] = off.most() * 1000 / rows[i].tol;
      fit_dp[fits] = off.pitch;
      fit_dr[fits] = off.roll;
      fits++;
    }
  }
  if (fits == 0) return {State::Unknown, 0, 0, 0};
  State asked;
  bool has_asked = cmd_state(cmd, &asked);
  if (has_asked) {
    for (int k = 0; k < fits; k++)
      if (rows[fit_row[k]].state == asked)
        return {asked, (uint8_t)(n_.asked_pct - fit_score[k] * n_.asked_loss_pct / 1000), (int16_t)fit_dp[k], (int16_t)fit_dr[k]};
    int best = 0;  // the nearest of the others (the first of equals: the table's order)
    for (int k = 1; k < fits; k++)
      if (fit_score[k] < fit_score[best]) best = k;
    return {rows[fit_row[best]].state, (uint8_t)(n_.other_pct - fit_score[best] * n_.other_loss_pct / 1000), (int16_t)fit_dp[best],
            (int16_t)fit_dr[best]};
  }
  if (fits == 1)
    return {rows[fit_row[0]].state, (uint8_t)(n_.alone_pct - fit_score[0] * n_.alone_loss_pct / 1000), (int16_t)fit_dp[0], (int16_t)fit_dr[0]};
  for (int k = 0; k < fits; k++)
    if (rows[fit_row[k]].state == prev) return {prev, (uint8_t)n_.before_pct, (int16_t)fit_dp[k], (int16_t)fit_dr[k]};
  return {State::Unknown, 0, 0, 0};
}

void Estimator::residual(const Sample& s, const Answer& ans) {
  residual_ = Residual();
  residual_.at_us = s.t_us;
  if (ans.state == State::OnLeftSide || ans.state == State::OnRightSide) {
    residual_.against = ans.state;
    residual_.err_roll = ans.err_roll;
    return;
  }
  State who = ans.state;
  if (who == State::Unknown && !cmd_state(s.cmd, &who)) return;
  for (const Row& row : table_.rows) {
    if (row.state != who) continue;
    residual_.against = who;
    residual_.has_pitch = true;
    const PitchRoll<int32_t> off = tilt_off_a16(s.pitch, s.roll, row.pitch, row.roll);
    residual_.err_pitch = (int16_t)off.pitch;
    residual_.err_roll = (int16_t)off.roll;
    return;
  }
}

bool Estimator::as_held(State s) const {
  for (const Row& row : table_.rows)
    if (row.state == s) return started_ && tilt_off_a16(pitch_, roll_, row.pitch, row.roll).most() <= row.varies;
  return false;
}

bool Estimator::feed(const Sample& s) {
  pitch_ = s.pitch, roll_ = s.roll;
  settled_ = s.still_us >= (uint64_t)n_.still_ms * 1000u;
  Answer ans;
  if (state::board_moves_unfallen(s.mode) || !settled_) ans = {State::Moving, 0, 0, 0};
  else ans = classify(s.pitch, s.roll, s.cmd == Cmd::None && s.mode == KILO_MODE_LIMP ? Cmd::Limp : s.cmd, resting_);
  residual(s, ans);
  if (!started_) {
    started_ = true;
    est_ = Estimate();
    est_.since_us = s.t_us;
    cand_ = ans.state;
    cand_since_ = s.t_us;
  }
  if (ans.state != cand_) {
    cand_ = ans.state;
    cand_since_ = s.t_us;
  }
  if (ans.state == est_.state) {
    est_.confidence = ans.confidence;
    est_.err_pitch = ans.err_pitch;
    est_.err_roll = ans.err_roll;
    return false;
  }
  if (s.t_us - cand_since_ < (uint64_t)n_.confirm_ms * 1000u) return false;
  est_.state = ans.state;
  est_.confidence = ans.confidence;
  est_.since_us = s.t_us;
  est_.err_pitch = ans.err_pitch;
  est_.err_roll = ans.err_roll;
  if (ans.state != State::Moving && ans.state != State::Unknown) resting_ = ans.state;
  changes_++;
  return true;
}

}  // namespace intent
}  // namespace kilo
