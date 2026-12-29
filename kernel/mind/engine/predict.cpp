#include "engine/predict.h"
#include "engine/posture.h"
#include "engine/work.h"
#include "state/kilo.h"
#include "util/fmt.h"

namespace kilo {
namespace engine {

using planner::m_fabs;
using planner::m_max;
using planner::round_i;

namespace {
int16_t a16(real deg) { return (int16_t)round_i(deg * 16); }
constexpr real kNoRoomYet = 1e9f;
// the corners' centre of mass off the nominal, as a share of the uncertainty (forward +, left +)
const real kDx[kCorners] = {0, 0, 1, -1};
const real kDy[kCorners] = {1, -1, 0, 0};
const char* const kCornerName[kCorners] = {"left", "right", "forward", "back"};
}  // namespace

void mirrored(const Prediction& p, Prediction* out) {
  *out = p;
  for (int f = 0; f < p.n; f++) out->at[f] = mirrored(p.at[f]);
  if (p.load_joint >= 3) out->load_joint = tricks::kMirror[p.load_joint];
}

bool Predictor::is_of(const tricks::Trick& t, bool mirror) const {
  return state_ == PlanState::Ready && t_ != nullptr && mirror_ == mirror && n_frames_ == t.n_frames &&
         crc_ == tricks::trick_crc16(t);
}

void Predictor::pose(int f, Joints* j) const {
  if (poses_ != nullptr) {
    *j = poses_[f];
    return;
  }
  for (int k = 0; k < kJoints; k++) {
    int16_t v = tricks::trick_angle(*t_, (uint8_t)f, (uint8_t)k, mirror_);
    j->a[k] = v == (int16_t)KILO_HEAD_NOT_HELD ? (real)0 : (real)v / 16;
  }
}

PlanState Predictor::ask(const BodyModel& m, const tricks::Trick& t, bool mirror, const state::Moment* from, bool corners,
                         real off_mm, const Joints* poses, bool settled) {
  t_ = &t;
  poses_ = poses;
  n_models_ = corners ? kModels : 1;
  off_mm_ = off_mm = off_mm < 0 ? m.watch.com_uncertain_mm : off_mm;
  have_start_ = from != nullptr;
  if (from != nullptr) start_ = joints_of(*from);
  settled_ = settled && from != nullptr;
  if (settled_)
    orientation_of((real)from->at[state::kPitch] / 16 - m.imu_pitch_deg, (real)from->at[state::kRoll] / 16 - m.imu_roll_deg, &lying_);
  mirror_ = mirror;
  crc_ = tricks::trick_crc16(t);
  n_frames_ = t.n_frames;
  p_ = Prediction();
  m_[0] = m;
  for (int c = 0; c < kCorners; c++) {
    m_[1 + c] = m;
    m_[1 + c].com_dx_mm += kDx[c] * off_mm;
    m_[1 + c].com_dy_mm += kDy[c] * off_mm;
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
  p_.margin = p_.edge = (real)1e9;
  state_ = PlanState::Planning;
  return state_;
}

void tip_text(const Tip& t, char* out, size_t n) {
  size_t k = 0;
  if (t.model > 0)
    k = format(out, n, "within the model's uncertainty (the centre of mass %d mm %s), ", (int)round_i(t.off_mm), kCornerName[t.model - 1]);
  if (k < n) format(out + k, n - k, "his %s on the floor in frame %d", point_name(t.point), t.frame);
}

void Predictor::rock(const char* what, int f, real a, real b) {
  if (p_.rocks) return;
  p_.rocks = true;
  p_.rock_frame = f;
  int t = round_i(a * 10);
  format(rock_buf_, sizeof rock_buf_, "%s in frame %d (%d.%d against %d)", what, f, t / 10, t % 10, (int)round_i(b));
  p_.rock_why = rock_buf_;
}

// The nominal's room at pose j (its rest cur_[0]) into the move's least.
// Where the rigid model topples him from one support onto the next, it has no room that means anything (the
// centre of mass passes over an edge in no time): those samples do not count.
void Predictor::add_room(const Joints& j, const Rest& r) {
  if (r.topples != 0 || poses_ != nullptr) return;
  Room x = tilt_room(m_[0], Servos::Calibrated, j, r);
  for (int w = 0; w < 4; w++)
    if (x.deg[w] < room_[w]) {
      room_[w] = x.deg[w];
      room_at_[w] = x;
      room_j_[w] = j;
      room_r_[w] = r;
    }
}

// The move into frame f is followed: its prediction, its widening, the verdict.
void Predictor::finish(int f, bool back) {
  const Rest& r = cur_[0];
  // the move's least room each way (none at rest without a topple: the end's); past a landing, to its edge
  int16_t room[4] = {};
  for (int w = 0; w < 4 && poses_ == nullptr; w++) {
    if (room_[w] > (real)1e8) {
      Rest end = r;
      end.topples = 0;
      add_room(to_, end);
    }
    real landed = landed_room(m_[0], Servos::Calibrated, room_j_[w], room_r_[w], room_at_[w], w);
    real deg = landed >= 0 ? planner::m_max(landed, room_[w]) : (room_[w] > (real)1e8 ? 0 : room_[w]);
    room[w] = a16(planner::m_min(deg, kRoomMostDeg));
  }
  state::Moment& at = p_.at[f];
  if (!back) {
    ends_[f] = r;
    for (int k = 0; k < kJoints; k++) at.joint[k] = tricks::trick_angle(*t_, (uint8_t)f, (uint8_t)k, mirror_);
    at.at[state::kPitch] = a16(telemetry_pitch(m_[0], r));
    at.at[state::kRoll] = a16(telemetry_roll(m_[0], r));
    p_.four_feet[f] = r.contacts == kFeet && r.margin >= m_[0].foresee.balance_margin_mm;
    p_.tripod[f] = r.contacts == kHindTripod;
    at.support = support_at(m_[0], r);
    for (int w = 0; w < 4; w++) at.room[w / 2][w % 2] = room[w];
    if (f == t_->loop_end)
      for (int v = 0; v < n_models_; v++) at_end_[v] = cur_[v];
  } else {  // the loop's way back into frame f: the least of it and the first way in
    for (int w = 0; w < 4; w++)
      if (room[w] < at.room[w / 2][w % 2]) at.room[w / 2][w % 2] = room[w];
  }
  int16_t w = a16(wide_);
  if (w > p_.wide[f]) p_.wide[f] = w;
  for (int v = 0; v < n_models_; v++) {
    const Along& a = along_[v];
    uint32_t bad = a.contacts & ~kNotOver;
    if (bad != 0 && !p_.tips) {
      int pt = 0;
      while (pt < kPoints && !(bad & (1u << pt))) pt++;
      p_.tips = true;
      p_.tip = {f, v, pt, v == 0 ? (real)0 : off_mm_};
      tip_text(p_.tip, why_buf_, sizeof why_buf_);
      p_.why = why_buf_;
    }
    if (!(f == 0 && !have_start_)) {
      if (a.drop > p_.drop) p_.drop = a.drop;
      if (a.drop > m_[0].change.drop_max_mm) rock(v == 0 ? "a topple, mm," : "a topple within the model's uncertainty, mm,", f, a.drop, m_[0].change.drop_max_mm);
    }
  }
  if (!(f == 0 && !have_start_)) {
    const Along& a = along_[0];
    p_.nose_lo = planner::m_min(p_.nose_lo, a.pitch_lo);
    p_.nose_hi = m_max(p_.nose_hi, a.pitch_hi);
    p_.roll_most = m_max(p_.roll_most, a.roll_max);
    p_.topple = m_max(p_.topple, a.drop);
    p_.touched |= a.contacts;
  }
  if (along_[0].margin < p_.margin) {
    p_.margin = along_[0].margin;
    p_.margin_frame = f;
  }
  // (frame 0's set-down from level, without a pose he started in, is not his move)
  if (along_[0].share_margin < p_.edge && !(f == 0 && !have_start_)) {
    p_.edge = along_[0].share_margin;
    p_.edge_frame = f;
  }
}

// The move into frame f is followed (end_p, end_r: the nominal's TELEMETRY pitch and roll at its end): the
// sample of its path furthest from the straight line between its ends is the knot, when watch.knot_deg or more
// (not for the loop's way back: the watch draws that move without one); the widening is the most the path
// departs from the line the watch draws, through the knot.
void Predictor::knot(int f, bool back, real end_p, real end_r) {
  auto off = [](real u0, real p0, real r0, real u1, real p1, real r1, real u, real p, real r) {
    real s = u1 > u0 ? (u - u0) / (u1 - u0) : (real)1;
    return m_max(m_fabs(p - (p0 + (p1 - p0) * s)), m_fabs(r - (r0 + (r1 - r0) * s)));
  };
  int best = -1;
  real most = 0;
  for (int i = 0; i < n_path_; i++) {
    real d = off(0, a0p_, a0r_, 1, end_p, end_r, path_u_[i], path_p_[i], path_r_[i]);
    if (d > most) {
      most = d;
      best = i;
    }
  }
  bool has = !back && best >= 0 && most >= m_[0].watch.knot_deg && path_u_[best] < (real)1;
  if (!back) {
    p_.knot_u[f] = 0;
    if (has) {
      int u = round_i(path_u_[best] * 255);
      p_.knot_u[f] = (uint8_t)(u < 1 ? 1 : u > 254 ? 254 : u);
      p_.knot_pitch[f] = a16(path_p_[best]);
      p_.knot_roll[f] = a16(path_r_[best]);
    }
  }
  real out = 0;
  for (int i = 0; i < n_path_; i++) {
    real u = path_u_[i], d;
    if (!has) d = off(0, a0p_, a0r_, 1, end_p, end_r, u, path_p_[i], path_r_[i]);
    else {
      // the line the watch draws: through the knot as sent (a16), from the start to it, from it to the end
      real ku = (real)p_.knot_u[f] / 255, kp = (real)p_.knot_pitch[f] / 16, kr = (real)p_.knot_roll[f] / 16;
      d = u <= ku ? off(0, a0p_, a0r_, ku, kp, kr, u, path_p_[i], path_r_[i])
                  : off(ku, kp, kr, 1, end_p, end_r, u, path_p_[i], path_r_[i]);
    }
    out = m_max(out, d);
  }
  wide_ = m_max(wide_, out);
}

// The nominal's load along the move into frame f (its along_[0]) and over the frame's hold after it: the
// peak, and the time past each level (the move's share of samples over it times its length; the hold
// whole at the end pose's). A loop's frames count as often as the loop plays (forever: once).
void Predictor::add_load(int f, bool back) {
  const Along& a = along_[0];
  if (a.load_hi > p_.load_kgcm) {
    p_.load_kgcm = a.load_hi;
    p_.load_joint = a.load_joint;
    p_.load_frame = f;
  }
  const tricks::Keyframe& kf = t_->frames[f];
  real tick_s = (real)KILO_TICK_MS / 1000;
  bool in_loop = t_->loop_end > t_->loop_start && f >= t_->loop_start && f <= t_->loop_end;
  int times = in_loop && t_->repeats > 1 && t_->repeats != tricks::kRepeatForever ? t_->repeats : 1;
  if (back) times = times > 1 ? times - 1 : 1;  // the way back is played once less than the loop
  a.load_over((real)kf.dur * tick_s, (real)times, &p_.load);
  if (!back) p_.load.add(worst_load(m_[0], Servos::Calibrated, to_, cur_[0]), (real)kf.hold * tick_s * (real)times);
  p_.over_s = p_.load.past(m_[0].hold_kgcm);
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
      // the corners from where the nominal has him: he lies in one stance, and a corner set down from level
      // may settle in another one his pose also rests on (REST: level on three feet, or rolled onto the
      // right front foot)
      cur_[0] = rest(m_[0], Servos::Calibrated, to_, settled_ ? &lying_ : nullptr);
      p_.nose_start = cur_[0].pitch;
      for (int v = 1; v < n_models_; v++)
        cur_[v] = rest(m_[v], Servos::Calibrated, to_, have_start_ ? &cur_[0] : nullptr);
      if (!have_start_) {
        for (int v = 0; v < n_models_; v++) {
          along_[v] = Along();
          along_[v].add(cur_[v]);  // (the set-down from level is no topple of his)
        }
        along_[0].add_load(worst_load(m_[0], Servos::Calibrated, to_, cur_[0]));
        wide_ = 0;
        for (int w = 0; w < 4; w++) room_[w] = kNoRoomYet;
        add_room(to_, cur_[0]);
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
      sn_ = follow_samples(m_[0], Servos::Calibrated, from_, to_);
      si_ = 1;
      for (int v = 0; v < n_models_; v++) along_[v] = Along();
      a0p_ = telemetry_pitch(m_[0], cur_[0]);
      a0r_ = telemetry_roll(m_[0], cur_[0]);
      wide_ = 0;
      for (int w = 0; w < 4; w++) room_[w] = kNoRoomYet;
      n_path_ = 0;
      stride_ = (sn_ + kPathSamples - 1) / kPathSamples;
    }
    for (int v = 0; v < n_models_; v++) follow_sample(m_[v], Servos::Calibrated, from_, to_, si_, sn_, &cur_[v], &along_[v]);
    {
      Joints j;
      real u = (real)si_ / (real)sn_;
      for (int k = 0; k < kJoints; k++) j.a[k] = from_.a[k] + (to_.a[k] - from_.a[k]) * u;
      add_room(j, cur_[0]);
    }
    real np = telemetry_pitch(m_[0], cur_[0]), nr = telemetry_roll(m_[0], cur_[0]);
    for (int v = 1; v < n_models_; v++) {
      real d = m_max(m_fabs(telemetry_pitch(m_[v], cur_[v]) - np), m_fabs(telemetry_roll(m_[v], cur_[v]) - nr));
      if (d > p_.spread) {
        p_.spread = d;
        p_.spread_frame = f;
      }
      // a corner in another stance is a rock, not a wider band (the band stays the nominal's)
      if (d > m_[0].foresee.stance_deg) rock("within the model's uncertainty he rocks onto another stance: degrees off the nominal", f, d, m_[0].foresee.stance_deg);
      else if (!t_->nominal_band) wide_ = m_max(wide_, d);
    }
    // the nominal's path, kept for the knot (the end is known once the move is done)
    if ((si_ % stride_ == 0 || si_ == sn_) && n_path_ < kPathSamples) {
      path_u_[n_path_] = (real)si_ / (real)sn_;
      path_p_[n_path_] = np;
      path_r_[n_path_] = nr;
      n_path_++;
    }
    if (++si_ <= sn_) continue;
    knot(f, back, np, nr);
    finish(f, back);
    add_load(f, back);
    sn_ = 0;
    mi_++;
  }
  return state_;
}

void Predictor::hold(const Prediction& p) {
  p_ = p;
  state_ = PlanState::Ready;
  asked_ = steps_ = slices_ = 0;
  if (!p_.tips) return;
  tip_text(p_.tip, why_buf_, sizeof why_buf_);  // (the words were the one's that made it)
  p_.why = why_buf_;
}

void Predictor::take(const BodyModel& m, const Foresee& a) {
  if (a.id != asked_ || state_ == PlanState::None) {
    ask(m, *a.trick, a.mirror, a.known ? &a.from : nullptr, a.corners, kOffByModel, nullptr, a.settled);
    asked_ = a.id;
    steps_ = slices_ = 0;
  }
  if (a.steps == 0) return;
  const uint32_t before = work().rest_steps;
  plan(a.steps);
  steps_ += work().rest_steps - before;
  slices_++;
}

void move_predict(const state::Body& body, const Foresee& ask, Predictor* out) { out->take(body, ask); }

bool Predictor::build(const BodyModel& m, const tricks::Trick& t, bool mirror, const state::Moment* from, bool corners) {
  if (ask(m, t, mirror, from, corners) != PlanState::Planning) return false;
  return plan(kAllSteps) == PlanState::Ready;
}

}  // namespace engine
}  // namespace kilo
