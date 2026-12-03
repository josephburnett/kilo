#include "engine/predict.h"
#include "engine/work.h"
#include "util/fmt.h"

namespace kilo {
namespace engine {

using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::round_i;

namespace {
int16_t a16(real deg) { return (int16_t)round_i(deg * 16); }
}  // namespace

bool Predictor::is_of(const tricks::Trick& t, bool mirror) const {
  return state_ == PlanState::Ready && t_ != nullptr && mirror_ == mirror && n_frames_ == t.n_frames &&
         crc_ == tricks::trick_crc16(t);
}

void Predictor::pose(int f, Joints* j) const {
  for (int k = 0; k < kJoints; k++) {
    int16_t v = tricks::trick_angle(*t_, (uint8_t)f, (uint8_t)k, mirror_);
    j->a[k] = v == (int16_t)KILO_HEAD_NOT_HELD ? (real)0 : (real)v / 16;
  }
}

PlanState Predictor::ask(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from, bool corners) {
  t_ = &t;
  n_models_ = corners ? kModels : 1;
  have_start_ = from != nullptr;
  if (from != nullptr) start_ = *from;
  mirror_ = mirror;
  crc_ = tricks::trick_crc16(t);
  n_frames_ = t.n_frames;
  p_ = Prediction();
  static const real kDx[kCorners] = {0, 0, kComUncertainMm, -kComUncertainMm};
  static const real kDy[kCorners] = {kComUncertainMm, -kComUncertainMm, 0, 0};
  m_[0] = m;
  for (int c = 0; c < kCorners; c++) {
    m_[1 + c] = m;
    m_[1 + c].com_dx_mm += kDx[c];
    m_[1 + c].com_dy_mm += kDy[c];
  }
  if (t.n_frames < 1 || t.n_frames > tricks::kMaxFrames) {
    state_ = PlanState::Failed;
    return state_;
  }
  bool loops = t.loop_end > t.loop_start && (t.repeats > 1 || t.repeats == tricks::kRepeatForever);
  n_moves_ = t.n_frames + (loops ? 1 : 0);  // move 0: frame 0's rest; 1..n-1 into frame i; n: the loop's way back
  mi_ = 0;
  si_ = sn_ = 0;
  started_ = false;
  p_.margin = (real)1e9;
  state_ = PlanState::Planning;
  return state_;
}

void Predictor::tip(const char* what, int f, real a, real b) {
  if (p_.tips) return;
  p_.tips = true;
  p_.tip_frame = f;
  int t = round_i(a * 10);
  format(why_buf_, sizeof why_buf_, "%s in frame %d (%d.%d against %d)", what, f, t / 10, t % 10, round_i(b));
  p_.why = why_buf_;
}

// The move into frame f is followed: its prediction, its widening, the verdict.
void Predictor::finish(int f, bool back) {
  const Rest& r = cur_[0];
  if (!back) {
    p_.pitch[f] = a16(telemetry_pitch(m_[0], r));
    p_.roll[f] = a16(telemetry_roll(m_[0], r));
    p_.four_feet[f] = r.contacts == kFeet && r.margin >= kBalanceMarginMm;
    if (f == t_->loop_end)
      for (int v = 0; v < n_models_; v++) at_end_[v] = cur_[v];
  }
  int16_t w = a16(wide_);
  if (w > p_.wide[f]) p_.wide[f] = w;
  for (int v = 0; v < n_models_; v++) {
    const Along& a = along_[v];
    uint32_t bad = a.contacts & ~kMayCarry;
    if (bad != 0 && !p_.tips) {
      int pt = 0;
      while (pt < kPoints && !(bad & (1u << pt))) pt++;
      format(why_buf_, sizeof why_buf_, "his %s on the floor in frame %d%s", point_name(pt), f,
             v == 0 ? "" : " (within the model's uncertainty)");
      p_.tips = true;
      p_.tip_frame = f;
      p_.why = why_buf_;
    }
    if (a.drop > kTipDropMm && !(f == 0 && !have_start_)) tip(v == 0 ? "a topple, mm," : "a topple within the model's uncertainty, mm,", f, a.drop, kTipDropMm);
  }
  if (along_[0].margin < p_.margin) {
    p_.margin = along_[0].margin;
    p_.margin_frame = f;
  }
}

// The nominal's load along the move into frame f (its along_[0]) and over the frame's hold after it: the
// peak, and the seconds past hold_kgcm (the move's share of samples over it times its length; the hold
// whole when the end pose is over it). A loop's frames count as often as the loop plays (forever: once).
void Predictor::add_load(int f, bool back) {
  const Along& a = along_[0];
  if (a.load_hi > p_.load_kgcm) {
    p_.load_kgcm = a.load_hi;
    p_.load_joint = a.load_joint;
    p_.load_frame = f;
  }
  const tricks::Keyframe& kf = t_->frames[f];
  real tick_s = (real)KILO_TICK_MS / 1000;
  real over = a.over_frac() * (real)kf.dur * tick_s;
  if (!back && worst_load(m_[0], Servos::Reseated, to_, cur_[0]).kgcm > m_[0].hold_kgcm) over += (real)kf.hold * tick_s;
  bool in_loop = t_->loop_end > t_->loop_start && f >= t_->loop_start && f <= t_->loop_end;
  int times = in_loop && t_->repeats > 1 && t_->repeats != tricks::kRepeatForever ? t_->repeats : 1;
  if (back) times = times > 1 ? times - 1 : 1;  // the way back is played once less than the loop
  p_.over_s += over * (real)times;
}

PlanState Predictor::plan(uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  while (b.left() && state_ == PlanState::Planning) {
    if (mi_ >= n_moves_) {
      p_.n = t_->n_frames;
      state_ = PlanState::Ready;
      break;
    }
    bool back = mi_ == t_->n_frames;  // the loop's way back
    int f = back ? t_->loop_start : mi_;
    if (mi_ == 0 && sn_ == 0 && !started_) {
      // where he starts: the pose he is in (its rest from level), or without one frame 0's own rest
      started_ = true;
      if (have_start_) to_ = start_;
      else pose(0, &to_);
      for (int v = 0; v < n_models_; v++) cur_[v] = rest(m_[v], Servos::Reseated, to_);
      if (!have_start_) {
        for (int v = 0; v < n_models_; v++) {
          along_[v] = Along();
          along_[v].add(cur_[v]);  // (the set-down from level is no topple of his)
        }
        along_[0].add_load(worst_load(m_[0], Servos::Reseated, to_, cur_[0]), m_[0].hold_kgcm);
        wide_ = 0;
        finish(0, false);
        add_load(0, false);
        mi_++;
      }
      continue;
    }
    if (sn_ == 0) {  // the move into frame f begins
      if (mi_ == 0) from_ = start_;
      else pose(back ? t_->loop_end : f - 1, &from_);
      pose(f, &to_);
      if (back)
        for (int v = 0; v < n_models_; v++) cur_[v] = at_end_[v];
      sn_ = follow_samples(m_[0], Servos::Reseated, from_, to_);
      si_ = 1;
      for (int v = 0; v < n_models_; v++) along_[v] = Along();
      a0p_ = telemetry_pitch(m_[0], cur_[0]);
      a0r_ = telemetry_roll(m_[0], cur_[0]);
      wide_ = 0;
    }
    for (int v = 0; v < n_models_; v++) follow_sample(m_[v], Servos::Reseated, from_, to_, si_, sn_, &cur_[v], &along_[v]);
    real np = telemetry_pitch(m_[0], cur_[0]), nr = telemetry_roll(m_[0], cur_[0]);
    for (int v = 1; v < n_models_; v++) {
      real d = m_max(m_fabs(telemetry_pitch(m_[v], cur_[v]) - np), m_fabs(telemetry_roll(m_[v], cur_[v]) - nr));
      if (d > p_.spread) {
        p_.spread = d;
        p_.spread_frame = f;
      }
      // a corner that goes over is the verdict, not a wider band (the band stays the nominal's)
      if (d > kTipDeg) tip("within the model's uncertainty he goes over: degrees off the nominal", f, d, kTipDeg);
      else wide_ = m_max(wide_, d);
    }
    // the nominal path's departure from the straight line between the two frames' predictions: its range
    // against the ends' (the end is known once the move is done)
    if (si_ == 1) {
      lo_p_ = m_min(a0p_, np);
      hi_p_ = m_max(a0p_, np);
      lo_r_ = m_min(a0r_, nr);
      hi_r_ = m_max(a0r_, nr);
    } else {
      lo_p_ = m_min(lo_p_, np);
      hi_p_ = m_max(hi_p_, np);
      lo_r_ = m_min(lo_r_, nr);
      hi_r_ = m_max(hi_r_, nr);
    }
    if (++si_ <= sn_) continue;
    real out = 0;
    out = m_max(out, m_min(a0p_, np) - lo_p_);
    out = m_max(out, hi_p_ - m_max(a0p_, np));
    out = m_max(out, m_min(a0r_, nr) - lo_r_);
    out = m_max(out, hi_r_ - m_max(a0r_, nr));
    wide_ = m_max(wide_, out);
    finish(f, back);
    add_load(f, back);
    sn_ = 0;
    mi_++;
  }
  return state_;
}

bool Predictor::build(const BodyModel& m, const tricks::Trick& t, bool mirror, const Joints* from) {
  if (ask(m, t, mirror, from) != PlanState::Planning) return false;
  return plan(kAllSteps) == PlanState::Ready;
}

}  // namespace engine
}  // namespace kilo
