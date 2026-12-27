#include "intent/estimate.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace intent {

namespace {
constexpr int32_t kA16 = 16;
int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
int32_t imax(int32_t a, int32_t b) { return a > b ? a : b; }
int16_t a16(double deg) { return (int16_t)(deg * kA16 + (deg < 0 ? -0.5 : 0.5)); }
bool moving_mode(uint8_t mode) { return mode == KILO_MODE_STREAM || mode == KILO_MODE_BOOT; }
}  // namespace

const char* state_name(State s) {
  static const char* const kNames[kStates] = {"UNKNOWN",      "MOVING",        "STANDING", "SITTING", "RESTING",
                                              "ON_LEFT_SIDE", "ON_RIGHT_SIDE", "ON_BACK",  "ON_END"};
  return (int)s < kStates ? kNames[(int)s] : "?";
}

const char* cmd_name(Cmd c) {
  static const char* const kNames[5] = {"none", "stand", "sit", "rest", "limp"};
  return (int)c < 5 ? kNames[(int)c] : "?";
}

Cmd cmd_of_posture(uint8_t posture) {
  switch (posture) {
    case KILO_POSTURE_STAND:
    case KILO_POSTURE_STANCE:
      return Cmd::Stand;
    case KILO_POSTURE_SIT:
      return Cmd::Sit;
    case KILO_POSTURE_REST:
      return Cmd::Rest;
    case KILO_POSTURE_LIMP:
      return Cmd::Limp;
    default:
      return Cmd::None;
  }
}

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

Estimator::Estimator(const ModelNumbers& n) : n_(n.loops.posture) {
  const int16_t tol = (int16_t)a16(n_.model_error_deg + n_.spreads * n_.spread_deg);
  rows_[0] = {State::Standing, a16(n.postures.stand.pitch_deg), a16(n.postures.stand.roll_deg), tol, tol};
  rows_[1] = {State::Sitting, a16(n.postures.sit.pitch_deg), a16(n.postures.sit.roll_deg), tol, tol};
  rows_[2] = {State::Resting, a16(n.postures.rest.pitch_deg), a16(n.postures.rest.roll_deg), tol, tol};
}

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
  int fit_row[kRows];
  int32_t fit_score[kRows];
  int32_t fit_dp[kRows], fit_dr[kRows];
  int fits = 0;
  for (int i = 0; i < kRows; i++) {
    int32_t dp = (int32_t)pitch - rows_[i].pitch, dr = (int32_t)roll - rows_[i].roll;
    if (iabs(dp) <= rows_[i].tol_pitch && iabs(dr) <= rows_[i].tol_roll) {
      fit_row[fits] = i;
      fit_score[fits] = imax(iabs(dp) * 1000 / rows_[i].tol_pitch, iabs(dr) * 1000 / rows_[i].tol_roll);
      fit_dp[fits] = dp;
      fit_dr[fits] = dr;
      fits++;
    }
  }
  if (fits == 0) return {State::Unknown, 0, 0, 0};
  State asked;
  bool has_asked = cmd_state(cmd, &asked);
  if (has_asked) {
    for (int k = 0; k < fits; k++)
      if (rows_[fit_row[k]].state == asked)
        return {asked, (uint8_t)(n_.asked_pct - fit_score[k] * n_.asked_loss_pct / 1000), (int16_t)fit_dp[k], (int16_t)fit_dr[k]};
    int best = 0;  // the nearest of the others (the first of equals: the table's order)
    for (int k = 1; k < fits; k++)
      if (fit_score[k] < fit_score[best]) best = k;
    return {rows_[fit_row[best]].state, (uint8_t)(n_.other_pct - fit_score[best] * n_.other_loss_pct / 1000), (int16_t)fit_dp[best],
            (int16_t)fit_dr[best]};
  }
  if (fits == 1)
    return {rows_[fit_row[0]].state, (uint8_t)(n_.alone_pct - fit_score[0] * n_.alone_loss_pct / 1000), (int16_t)fit_dp[0], (int16_t)fit_dr[0]};
  for (int k = 0; k < fits; k++)
    if (rows_[fit_row[k]].state == prev) return {prev, (uint8_t)n_.before_pct, (int16_t)fit_dp[k], (int16_t)fit_dr[k]};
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
  for (int i = 0; i < kRows; i++) {
    if (rows_[i].state != who) continue;
    residual_.against = who;
    residual_.has_pitch = true;
    residual_.err_pitch = (int16_t)(s.pitch - rows_[i].pitch);
    residual_.err_roll = (int16_t)(s.roll - rows_[i].roll);
    return;
  }
}

bool Estimator::feed(const Sample& s) {
  settled_ = s.still_us >= (uint64_t)n_.still_ms * 1000u;
  Answer ans;
  if (moving_mode(s.mode) || !settled_) ans = {State::Moving, 0, 0, 0};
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
