#include "engine/rear.h"
#include "engine/pop.h"
#include "engine/work.h"
#include "util/fmt.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::degrees;
using planner::m_atan2;
using planner::m_cos;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::m_sin;
using planner::m_sqrt;
using planner::radians;
using planner::round_i;

namespace {

constexpr int kLF = planner::LF, kRF = planner::RF, kRB = planner::RB, kLB = planner::LB;
constexpr uint32_t kHindFeet = (1u << (kFootLF + planner::RB)) | (1u << (kFootLF + planner::LB));
// the hind shoulder servos' housings (the model's hip balls): on the corrected model ([model.outline]
// haunch_z_mm, boot 25) what he sits back onto in "tall", before the haunches take him at the top
constexpr uint32_t kHindHips = (1u << (kHipLF + planner::RB)) | (1u << (kHipLF + planner::LB));
constexpr uint32_t kRearSet = kHindFeet | kHaunches | kHindHips | kTail;  // what may carry him with the paws up
constexpr uint32_t kRearCarry = kMayCarry | kHindHips;  // what may touch anywhere in the move
// The searches' grids (degrees): the hind legs of the crouch, of "tall", and of the top.
constexpr int kCrouchSh0 = -80, kCrouchSh1 = -30, kCrouchKn0 = -60, kCrouchKn1 = 60;
constexpr int kTallSh0 = -80, kTallSh1 = -30, kTallKn0 = -75, kTallKn1 = 0;
constexpr int kTopSh0 = -80, kTopSh1 = 40, kTopKn0 = -75, kTopKn1 = 60;
constexpr int kGrid = 5;
constexpr int kCrouchN = ((kCrouchSh1 - kCrouchSh0) / kGrid + 1) * ((kCrouchKn1 - kCrouchKn0) / kGrid + 1);
constexpr int kTallN = ((kTallSh1 - kTallSh0) / kGrid + 1) * ((kTallKn1 - kTallKn0) / kGrid + 1);
constexpr int kTopN = ((kTopSh1 - kTopSh0) / kGrid + 1) * ((kTopKn1 - kTopKn0) / kGrid + 1);
constexpr real kTallTilt = -10, kPawsTilt = -20, kTopTilt = -35;

real asin_(real x) { return m_atan2(x, m_sqrt(m_max((real)0, 1 - x * x))); }

void set_leg(Joints* j, int leg, real sh, real kn) {
  j->a[shoulder(leg)] = sh;
  j->a[knee(leg)] = kn;
}

void set_hind(Joints* j, real sh, real kn) {
  set_leg(j, kRB, sh, kn);
  set_leg(j, kLB, sh, kn);
}

bool within_reach(const BodyModel& m, const Joints& j) {
  for (int k = 3; k < kJoints; k++) {
    real a = j.a[k];
    for (int s = -1; s <= 1; s += 2) {
      real want = a + s * (real)2;
      if (m_fabs(applied(m, Servos::Reseated, k, want) - want) > (real)0.01) return false;
    }
  }
  return true;
}

int ticks(real n, real tempo) { return (int)clamp((real)round_i(n / tempo), 1, 255); }

// The tail tip's height above the floor at rest r of pose j (the floor: under the centre of mass by com_h).
real tail_height(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 T = tail_at(m, applied(m, Servos::Reseated, kTailJ, j.a[kTailJ]), 1);
  V3 C = com(m, Servos::Reseated, j);
  real zt = r.R[2][0] * T.x + r.R[2][1] * T.y + r.R[2][2] * T.z;
  real zc = r.R[2][0] * C.x + r.R[2][1] * C.y + r.R[2][2] * C.z;
  return zt - (zc - r.com_h);
}

// How far the hind foot is ahead (+) of its knee along the floor at rest r of pose j, mm (the right hind leg;
// the left is its mirror).
real shank_ahead(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 hip, kn, ft;
  leg_at(m, Servos::Reseated, j, kRB, &hip, &kn, &ft);
  real vx = ft.x - kn.x, vy = ft.y - kn.y, vz = ft.z - kn.z;
  return r.R[0][0] * vx + r.R[0][1] * vy + r.R[0][2] * vz;
}

Joints lerp(const Joints& a, const Joints& b, int i, int n) {
  Joints j;
  real f = (real)i / (real)n;
  for (int k = 0; k < kJoints; k++) j.a[k] = a.a[k] + (b.a[k] - a.a[k]) * f;
  return j;
}

}  // namespace

namespace {
Tripod rigid(const BodyModel& m, const Joints& j);
}

Tripod tripod(const BodyModel& m, const Joints& j) {
  Tripod t = rigid(m, j);
  if (!t.ok) return t;
  // each hind joint gives by its load, the way that lowers the hips (both legs alike)
  Joints g = j;
  for (int pass = 0; pass < 2; pass++) {
    const real load[2] = {t.sh_kgcm, t.kn_kgcm};
    for (int s = 0; s < 2; s++) {
      int kr = s == 0 ? shoulder(kRB) : knee(kRB), kl = s == 0 ? shoulder(kLB) : knee(kLB);
      real d = kRearSagDegPerKgcm * load[s];
      Joints up = g, dn = g;
      up.a[kr] = up.a[kl] = j.a[kr] + d;
      dn.a[kr] = dn.a[kl] = j.a[kr] - d;
      Tripod a = rigid(m, up), b = rigid(m, dn);
      g = a.ok && (!b.ok || a.hip_h < b.hip_h) ? up : dn;
    }
  }
  Tripod given = rigid(m, g);
  t.given_pitch = given.ok ? given.pitch : t.pitch;
  return t;
}

namespace {
Tripod rigid(const BodyModel& m, const Joints& j) {
  Tripod t;
  V3 hip, kneeP, foot;
  leg_at(m, Servos::Reseated, j, kRB, &hip, &kneeP, &foot);
  V3 T = tail_at(m, applied(m, Servos::Reseated, kTailJ, j.a[kTailJ]), 1);
  real r = m.foot_r_mm;
  real A = foot.x - T.x, B = foot.z - T.z, rho = m_sqrt(A * A + B * B);
  if (rho <= r) return t;
  real phi = asin_(r / rho) - m_atan2(B, A);
  real s = m_sin(phi), c = m_cos(phi);
  auto zw = [&](real x, real z) { return x * s + z * c; };
  auto xw = [&](real x, real z) { return x * c - z * s; };
  real floor = zw(T.x, T.z);
  V3 C = com(m, Servos::Reseated, j);
  real hx = xw(hip.x, hip.z);
  t.pitch = degrees(phi);
  t.hip_h = zw(hip.x, hip.z) - floor;
  t.foot_x = xw(foot.x, foot.z) - hx;
  t.com_x = xw(C.x, C.z) - hx;
  t.tail_x = xw(T.x, T.z) - hx;
  real knee_x = xw(kneeP.x, kneeP.z) - hx;
  real W = m.total_g();
  real span = t.foot_x - t.tail_x;
  if (span <= 1) return t;
  t.feet_g = W * (t.com_x - t.tail_x) / span;
  t.tail_g = W - t.feet_g;
  t.sh_kgcm = t.feet_g / 2 * m_fabs(t.foot_x) / 10000;
  t.kn_kgcm = t.feet_g / 2 * m_fabs(t.foot_x - knee_x) / 10000;
  t.fwd_mm = t.foot_x - t.com_x;
  t.back_mm = t.com_x - t.tail_x;
  t.paw_mm = (real)1e9;
  for (int leg = 0; leg < 2; leg++) {
    V3 h2, k2, f2;
    leg_at(m, Servos::Reseated, j, leg, &h2, &k2, &f2);
    t.paw_mm = m_min(t.paw_mm, m_min(zw(f2.x, f2.z) - r, zw(k2.x, k2.z)) - floor);
  }
  real tilt = radians(j.a[kTilt]);
  real mx = m.head.neck_x_mm + m.head.len_mm * m_cos(tilt), mz = m.head.neck_z_mm + m.head.len_mm * m_sin(tilt);
  t.nose_mm = m_min(zw(mx, mz), zw(m.outline.nose_x, m.outline.nose_z)) - floor;
  t.given_pitch = t.pitch;
  t.ok = true;
  return t;
}
}  // namespace

PlanState Rear::fail_at(const char* why, int frame, real value) {
  format(why_buf_, sizeof why_buf_, "%s (from %s: %d)", why, frame_names_[frame], (int)round_i(value));
  return fail(why_buf_);
}

PlanState Rear::fail(const char* why) {
  why_ = why;
  state_ = PlanState::Failed;
  return state_;
}

// tall's pose with the front paws folded up and the hind legs as given (the head down a little).
Joints Rear::tucked(const Joints& hind) const {
  Joints j = hind;
  set_leg(&j, kLF, kRearTuck[0], kRearTuck[1]);
  set_leg(&j, kRF, kRearTuck[0], kRearTuck[1]);
  j.a[kTilt] = kPawsTilt;
  return j;
}

bool Rear::rear_only(uint32_t contacts) const {
  return (contacts & ~kRearSet) == 0 && (contacts & kHindFeet) == kHindFeet;
}

int Rear::move_ticks(const Joints& a, const Joints& b, real dps, int least) const {
  real big = 0;
  for (int k = 0; k < kJoints; k++) big = m_max(big, m_fabs(b.a[k] - a.a[k]));
  real per_tick = dps * (real)KILO_TICK_MS / 1000;
  int n = (int)(big / per_tick + (real)0.999);
  // the cosine ease's fastest moment, pi/2 x the mean, inside the body's slew
  int slew = (int)(planner::kPi / 2 * big / m_->slew_deg_per_tick + (real)0.999);
  if (slew > n) n = slew;
  return (int)clamp((real)(n > least ? n : least), 1, 255);
}

void Rear::add(const char* name, const Joints& j, int dur, int hold, uint8_t flags) {
  if (n_ >= kMaxFrames) return;
  poses_[n_] = j;
  frame_names_[n_] = name;
  tricks::Keyframe& f = kf_[n_];
  f = {};
  f.dur = (uint8_t)dur;
  f.hold = (uint8_t)hold;
  f.flags = flags;
  for (int k = 0; k < kJoints; k++) f.ang[k] = (int8_t)round_i(j.a[k]);
  n_++;
}

PlanState Rear::ask(const BodyModel& m, const RearGoal& g) {
  m_ = &m;
  g_ = g;
  g_.tempo = clamp(g.tempo, kRearTempoMin, kRearTempoMax);
  g_.pitch_max = clamp(g.pitch_max, kRearMinTop, kRearPitchCap);
  why_ = nullptr;
  n_ = 0;
  pawed_ = false;
  have_crouch_ = have_tall_ = have_top_ = false;
  n_cand_ = 0;
  rock_best_ = 0;
  if (!posture_joints(KILO_POSTURE_SIT, &sit_)) return fail("no sitting pose");
  for (int k = 0; k < kJoints; k++) sit_.a[k] = (real)round_i(applied(m, Servos::Reseated, k, sit_.a[k]));
  sit_.a[kPan] = 0;
  sit_.a[kTilt] = 0;
  sit_.a[kTailJ] = kRearTail;
  sit_pitch_ = rest(m, Servos::Reseated, sit_).pitch;
  gi_ = 0;
  step_ = Step::Crouch;
  state_ = PlanState::Planning;
  return state_;
}

PlanState Rear::plan(const BodyModel& m, uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  const real hold = m.hold_kgcm;
  while (b.left() && state_ == PlanState::Planning) {
    switch (step_) {
      case Step::Crouch: {
        // the crouch: on all four feet, each hind foot under its knee (the shin upright), the rear as low as
        // that allows (the rock back onto the rear in "tall" then the least), the least load
        if (gi_ >= kCrouchN) {
          if (!have_crouch_) return fail("no crouch with the hind feet under the knees");
          gi_ = 0;
          step_ = Step::Tall;
          break;
        }
        const int nk = (kCrouchKn1 - kCrouchKn0) / kGrid + 1;
        real sh = (real)(kCrouchSh0 + kGrid * (gi_ / nk)), kn = (real)(kCrouchKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j;
        posture_joints(KILO_POSTURE_STAND, &j);
        j.a[kPan] = 0;
        j.a[kTilt] = 0;
        j.a[kTailJ] = kRearTail;
        set_hind(&j, sh, kn);
        if (!within_reach(m, j)) break;
        Rest r = rest(m, Servos::Reseated, j);
        if ((r.contacts & ~kFeet) != 0 || (r.contacts & kFeet) != kFeet || r.margin < kRearSideMm) break;
        real ahead = shank_ahead(m, j, r);
        if (m_fabs(ahead) > kRearShankMm) break;
        real pitch = -telemetry_pitch(m, r);
        real load = worst_load(m, Servos::Reseated, j, r).kgcm;
        if (load > hold) break;
        if (!have_crouch_ || pitch > crouch_pitch_ + (real)0.5 ||
            (pitch > crouch_pitch_ - (real)0.5 && load < crouch_load_)) {
          have_crouch_ = true;
          crouch_ = j;
          crouch_rest_ = r;
          crouch_pitch_ = pitch;
          crouch_shank_ = ahead;
          crouch_load_ = load;
          LegLoad hl = leg_load(m, Servos::Reseated, j, r, false);
          crouch_sh_ = hl.sh_kgcm;
          crouch_kn_ = hl.kn_kgcm;
        }
        break;
      }
      case Step::Tall: {
        // the hind legs for "tall" (from the crouch: the front legs push him up from there): sat back on the
        // haunches or the hind servos' housings, and once the paws fold, on the rear alone; the candidates by
        // the least load on the hind servos then, for the rock check (Step::TallRock)
        if (gi_ >= kTallN) {
          if (n_cand_ == 0) return fail("no tall sit with the haunches down holds him once the paws fold");
          gi_ = 0;
          ci_ = 0;
          sn_ = 0;
          step_ = Step::TallRock;
          break;
        }
        const int nk = (kTallKn1 - kTallKn0) / kGrid + 1;
        real sh = (real)(kTallSh0 + kGrid * (gi_ / nk)), kn = (real)(kTallKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j = sit_;
        set_leg(&j, kLF, kRearTallFront[0], kRearTallFront[1]);
        set_leg(&j, kRF, kRearTallFront[0], kRearTallFront[1]);
        set_hind(&j, sh, kn);
        j.a[kTilt] = kTallTilt;
        if (!within_reach(m, j)) break;
        Rest r = rest(m, Servos::Reseated, j, &crouch_rest_);  // he goes there from the crouch
        // the front feet still carrying a share (by the load model, which counts a foot within a few mm of the
        // floor as carrying, as the legs give that much): the way down from "tall" then sets him on them
        // rather than tipping him forward onto them
        if ((r.contacts & kHindFeet) != kHindFeet || (r.contacts & (kHaunches | kHindHips)) == 0 ||
            (r.contacts & ~kRearCarry) != 0 || r.margin < kRearSideMm ||
            leg_load(m, Servos::Reseated, j, r, true).feet_g < kRearTallFrontShare * m.total_g())
          break;
        Joints t = tucked(j);
        Rest rt = rest(m, Servos::Reseated, t, &r);
        if (!rear_only(rt.contacts) || rt.margin < kRearSideMm || rt.pitch < r.pitch - 5) break;
        TallCand c;
        c.j = j;
        c.r = r;
        c.rt = rt;
        c.load = worst_load(m, Servos::Reseated, t, rt).kgcm;
        c.pitch = -telemetry_pitch(m, r);
        // kept by the least load (then the higher), the kTallKeep best
        int at = n_cand_;
        while (at > 0 && (c.load < cand_[at - 1].load - (real)0.005 ||
                          (c.load < cand_[at - 1].load + (real)0.005 && c.pitch > cand_[at - 1].pitch)))
          at--;
        if (at >= kTallKeep) break;
        for (int k = (n_cand_ < kTallKeep ? n_cand_ : kTallKeep - 1); k > at; k--) cand_[k] = cand_[k - 1];
        cand_[at] = c;
        if (n_cand_ < kTallKeep) n_cand_++;
        break;
      }
      case Step::TallRock: {
        // the move from the crouch to each candidate, a sample at a time: the first (the least loaded) that
        // gets him there (sat back on his rear: the move can also leave him on all four feet, nose level, a
        // second rest of the same pose) with the fall back onto his rear at most kRearRockMm (the rest
        // finder's largest topple; boot 25 rocked back at 170 to 230 deg/s in "tall")
        if (ci_ >= n_cand_)
        {
          if (rock_best_ <= 0) return fail("no tall he gets to from the crouch");
          format(why_buf_, sizeof why_buf_, "every tall drops him onto his rear (at least %d mm)", (int)round_i(rock_best_));
          return fail(why_buf_);
        }
        const TallCand& c = cand_[ci_];
        if (sn_ == 0) {
          sn_ = follow_samples(m, Servos::Reseated, crouch_, c.j);
          si_ = 1;
          along_ = Along();
          cur_ = crouch_rest_;
        }
        follow_sample(m, Servos::Reseated, crouch_, c.j, si_, sn_, &cur_, &along_);
        if (++si_ <= sn_) break;
        sn_ = 0;
        if (m_fabs(cur_.pitch - c.r.pitch) > 3 || (cur_.contacts & (kHaunches | kHindHips)) == 0) {
          ci_++;  // the move leaves him elsewhere
          break;
        }
        if (along_.drop > kRearRockMm) {
          if (rock_best_ == 0 || along_.drop < rock_best_) rock_best_ = along_.drop;
          ci_++;
          break;
        }
        have_tall_ = true;
        tall_ = c.j;
        tall_load_ = c.load;
        tall_pitch_ = c.pitch;
        tucked_pitch_ = -telemetry_pitch(m, c.rt);
        tucked_rest_ = c.rt;
        tall_shank_ = shank_ahead(m, c.j, c.r);
        LegLoad hl = leg_load(m, Servos::Reseated, c.j, c.r, false);
        tall_sh_ = hl.sh_kgcm;
        tall_kn_ = hl.kn_kgcm;
        tall_rest_ = c.r;
        n_cand_ = 0;
        gi_ = 0;
        step_ = Step::Top;
        break;
      }
      case Step::Top: {
        // the top: the highest rests on the haunches, hind feet and tail that every servo holds, the
        // candidates for the path check (Step::TopPath)
        if (gi_ >= kTopN) {
          if (n_cand_ == 0) return fail("no pose on the haunches and the tail is held by the servos");
          ci_ = 0;
          sn_ = 0;
          step_ = Step::TopPath;
          break;
        }
        const int nk = (kTopKn1 - kTopKn0) / kGrid + 1;
        real sh = (real)(kTopSh0 + kGrid * (gi_ / nk)), kn = (real)(kTopKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j = tucked(tall_);
        set_hind(&j, sh, kn);
        j.a[kTilt] = kTopTilt;
        if (!within_reach(m, j) || head_clear_mm(m, j) < kRearHeadClearMm) break;
        Rest r = rest(m, Servos::Reseated, j, &tucked_rest_);
        real pitch = -telemetry_pitch(m, r);
        if (!rear_only(r.contacts) || r.margin < kRearSideMm || m_fabs(r.roll) > 1 || pitch > g_.pitch_max ||
            pitch < kRearMinTop)
          break;
        LegLoad hl = leg_load(m, Servos::Reseated, j, r, false), fl = leg_load(m, Servos::Reseated, j, r, true);
        if (hl.sh_kgcm > hold || hl.kn_kgcm > hold || fl.clear_mm < kRearPawClearMm) break;
        TallCand c;
        c.j = j;
        c.r = r;
        c.rt = r;
        c.load = r.margin;
        c.pitch = pitch;
        // kept by the highest (then the widest margin), the kTallKeep best
        int at = n_cand_;
        while (at > 0 && (c.pitch > cand_[at - 1].pitch + (real)0.05 ||
                          (c.pitch > cand_[at - 1].pitch - (real)0.05 && c.load > cand_[at - 1].load)))
          at--;
        if (at >= kTallKeep) break;
        for (int k = (n_cand_ < kTallKeep ? n_cand_ : kTallKeep - 1); k > at; k--) cand_[k] = cand_[k - 1];
        cand_[at] = c;
        if (n_cand_ < kTallKeep) n_cand_++;
        break;
      }
      case Step::TopPath: {
        // "up" from tall to each candidate, a sample at a time: the first (the highest) on which he stays on
        // his rear (nothing but the hind feet, haunches, hind servos and tail touching) and does not topple
        // more than kRearRockMm
        if (ci_ >= n_cand_) return fail("no top he gets to from tall on his rear alone");
        const TallCand& c = cand_[ci_];
        if (sn_ == 0) {
          sn_ = follow_samples(m, Servos::Reseated, tall_, c.j);
          si_ = 1;
          along_ = Along();
          cur_ = tall_rest_;
        }
        follow_sample(m, Servos::Reseated, tall_, c.j, si_, sn_, &cur_, &along_);
        if (++si_ <= sn_) break;
        sn_ = 0;
        if ((along_.contacts & ~kRearSet) != 0 || along_.drop > kRearRockMm) {
          ci_++;
          break;
        }
        have_top_ = true;
        top_j_ = c.j;
        top_.pitch = c.pitch;
        top_.margin = c.r.margin;
        {
          LegLoad hl = leg_load(m, Servos::Reseated, c.j, c.r, false), fl = leg_load(m, Servos::Reseated, c.j, c.r, true);
          top_.sh_kgcm = hl.sh_kgcm;
          top_.kn_kgcm = hl.kn_kgcm;
          top_.paw_mm = fl.clear_mm;
        }
        top_.contacts = c.r.contacts;
        {
          frames();
          if (state_ != PlanState::Planning) return state_;
          fi_ = si_ = sn_ = 0;
          margin_ = stop_margin_ = (real)1e9;
          margin_at_ = stop_at_ = drop_at_ = load_at_ = 0;
          stop_drop_ = load_peak_ = up_drop_ = 0;
          up_drop_at_ = 0;
          tail_clear_ = (real)1e9;
          load_joint_ = 0;
          over_s_[0] = over_s_[1] = 0;
          Joints stand;
          posture_joints(KILO_POSTURE_STAND, &stand);
          cur_ = rest(m, Servos::Reseated, stand);
          step_ = Step::Path;
        }
        break;
      }
      case Step::Path: {
        // frame fi_'s move, from the pose before it (STAND before frame 0), a sample at a time
        Joints from;
        if (fi_ == 0) posture_joints(KILO_POSTURE_STAND, &from);
        else from = poses_[fi_ - 1];
        if (sn_ == 0) {
          sn_ = follow_samples(m, Servos::Reseated, from, poses_[fi_]);
          si_ = 1;
          along_ = Along();
        }
        follow_sample(m, Servos::Reseated, from, poses_[fi_], si_, sn_, &cur_, &along_);
        if (fi_ > 0) {  // from the crouch on the tail is aside: its tip stays off the floor
          real h = tail_height(m, lerp(from, poses_[fi_], si_, sn_), cur_);
          if (h < tail_clear_) tail_clear_ = h;
          if (h < kRearTailClearMm) return fail_at("the tail tip near the floor (mm)", fi_, h);
        }
        if (++si_ <= sn_) break;
        if ((along_.contacts & ~kRearCarry) != 0)
          return fail_at("something but the feet, knees, haunches, hind servos and tail touches", fi_, 0);
        if (fi_ < down_frame_ && along_.drop > up_drop_) {
          up_drop_ = along_.drop;
          up_drop_at_ = fi_;
        }
        if (along_.margin < margin_) {
          margin_ = along_.margin;
          margin_at_ = fi_;
        }
        // the servos: the peak, and the time past what they hold (the move, and the hold if it ends past it)
        frame_load_[fi_] = along_.load_hi;
        if (along_.load_hi > load_peak_) {
          load_peak_ = along_.load_hi;
          load_joint_ = along_.load_joint;
          load_at_ = fi_;
        }
        if (along_.load_hi > hold * kRearPeakFrac) return fail_at("a leg servo past what it can hold (x100 kg cm)", fi_, along_.load_hi * 100);
        real over = along_.over_frac() * (real)kf_[fi_].dur * (real)KILO_TICK_MS / 1000;
        if (worst_load(m, Servos::Reseated, poses_[fi_], cur_).kgcm > hold) over += (real)kf_[fi_].hold * (real)KILO_TICK_MS / 1000;
        over_s_[fi_ < down_frame_ ? 0 : 1] += over;
        if (over_s_[0] > m.hold_over_s * kRearOverShare || over_s_[1] > m.hold_over_s * kRearOverShare)
          return fail_at("a leg servo past what it holds for too long (ms)", fi_, m_max(over_s_[0], over_s_[1]) * 1000);
        track_[fi_] = (int16_t)round_i(-telemetry_pitch(m, cur_) * 16);
        rests_[fi_] = cur_;
        sn_ = 0;
        if (++fi_ < n_) break;
        fi_ = 0;
        step_ = Step::Stops;
        break;
      }
      case Step::Stops: {
        // a stop at the end of frame fi_: the landing's first move (the rest of it is the path, checked
        // above), or without one the straight line to SIT
        if (fi_ >= n_ - 1) {
          finish();
          return state_;
        }
        const Joints& to = land_[fi_] == tricks::kNoLanding ? sit_ : poses_[land_[fi_]];
        real end_pitch = land_[fi_] == tricks::kNoLanding ? sit_pitch_ : rests_[land_[fi_]].pitch;
        if (land_[fi_] == fi_) {  // a frame on the way down: the stop goes on with it
          fi_++;
          break;
        }
        if (sn_ == 0) {
          sn_ = follow_samples(m, Servos::Reseated, poses_[fi_], to, 3);
          si_ = 1;
          along_ = Along();
          cur_ = rests_[fi_];
        }
        follow_sample(m, Servos::Reseated, poses_[fi_], to, si_, sn_, &cur_, &along_);
        {
          real h = tail_height(m, lerp(poses_[fi_], to, si_, sn_), cur_);
          if (h < tail_clear_) tail_clear_ = h;
          if (h < kRearTailClearMm) return fail_at("a stop would put the tail tip near the floor (mm)", fi_, h);
        }
        if (++si_ <= sn_) break;
        if ((along_.contacts & ~kRearCarry) != 0)
          return fail_at("a stop would put him down on something but his feet, haunches, hind servos or tail", fi_, 0);
        if (along_.drop > stop_drop_) {
          stop_drop_ = along_.drop;
          drop_at_ = fi_;
        }
        if (along_.pitch_hi > m_max(m_max(rests_[fi_].pitch, end_pitch), rests_[top_frame_].pitch) + kRearStopRiseDeg) {
          return fail_at("a stop would pitch him back", fi_, along_.pitch_hi);
        }
        if (along_.margin < stop_margin_) {
          stop_margin_ = along_.margin;
          stop_at_ = fi_;
        }
        sn_ = 0;
        fi_++;
        break;
      }
    }
  }
  return state_;
}

// Every frame, once tall's hind legs and the top are found.
void Rear::frames() {
  const BodyModel& m = *m_;
  real tempo = g_.tempo;
  n_ = 0;
  Joints stand;
  posture_joints(KILO_POSTURE_STAND, &stand);
  Joints look = stand;
  look.a[kPan] = 0;
  look.a[kTailJ] = 0;
  look.a[kTilt] = 15;
  const uint8_t ease = tricks::kCosine;
  add("look", look, ticks(15, tempo), 0, ease);
  // crouch: the rear comes down on all four feet, the hind feet under the knees (the search above; going to
  // "tall" straight from standing the hind feet would lift the rear first)
  const Joints& crouch = crouch_;
  add("crouch", crouch, move_ticks(look, crouch, kRearSlowDps * tempo, ticks(20, tempo)), ticks(5, tempo), ease);
  add("tall", tall_, move_ticks(crouch, tall_, kRearMidDps, 4), ticks(10, tempo), ease);
  // up: the paws fold and the hind legs open in one quick move, the hind servos past what they hold only
  // while it lasts
  add("up", top_j_, move_ticks(tall_, top_j_, kRearQuickDps, 4), ticks(kRearTopHoldTicks, tempo), ease);
  top_frame_ = n_ - 1;
  if (g_.look) {
    int pan = kRearLookPan;
    Joints l = top_j_;
    l.a[kTilt] = m_min(top_j_.a[kTilt] + 10, (real)0);
    for (; pan > 0; pan -= 5) {
      l.a[kPan] = (real)pan;
      Joints r = l;
      r.a[kPan] = (real)-pan;
      if (head_clear_mm(m, l) >= kRearHeadClearMm && head_clear_mm(m, r) >= kRearHeadClearMm) break;
    }
    if (pan > 0) {
      Joints r = l;
      r.a[kPan] = (real)-pan;
      l.a[kPan] = (real)pan;
      add("look_l", l, ticks(20, tempo), ticks(10, tempo), ease);
      add("look_r", r, ticks(30, tempo), ticks(10, tempo), ease);
      add("look", top_j_, ticks(20, tempo), ticks(5, tempo), ease);
    }
  }
  if (g_.paw) {
    Joints p = top_j_;
    set_leg(&p, kLF, kRearPawShoulder, kRearPawKnee);
    Rest r = rest(m, Servos::Reseated, p, &tucked_rest_);
    LegLoad hl = leg_load(m, Servos::Reseated, p, r, false), fl = leg_load(m, Servos::Reseated, p, r, true);
    if (within_reach(m, p) && rear_only(r.contacts) && r.margin >= kRearSideMm && m_fabs(r.roll) <= 2 &&
        hl.sh_kgcm <= m.hold_kgcm && hl.kn_kgcm <= m.hold_kgcm && fl.clear_mm >= kRearPawClearMm &&
        head_clear_mm(m, p) >= kRearHeadClearMm) {
      add("paw", p, ticks(12, tempo), ticks(4, tempo), ease);
      add("unpaw", top_j_, ticks(12, tempo), ticks(4, tempo), ease);
      pawed_ = true;
    }
  }
  down_frame_ = n_;
  add("down", tall_, move_ticks(top_j_, tall_, kRearQuickDps, 4), 0, ease);
  add("sit", sit_, move_ticks(tall_, sit_, kRearMidDps, 4), 0, ease);
  if (n_ >= kMaxFrames) {
    fail("too many frames");
    return;
  }
  // the landings: before the paws fold the straight line to SIT; from the paws on, the way down; on the
  // way down, on
  for (int i = 0; i < n_; i++) land_[i] = tricks::kNoLanding;
  for (int i = top_frame_; i < down_frame_; i++) land_[i] = (uint8_t)down_frame_;
  for (int i = down_frame_; i < n_; i++) land_[i] = (uint8_t)i;
}

void Rear::finish() {
  trick_ = {};
  trick_.name = "rear_up";
  trick_.legacy = "";
  trick_.n_frames = (uint8_t)n_;
  trick_.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.end_posture = KILO_POSTURE_SIT;
  trick_.frames = kf_;
  trick_.stop_ticks = (uint8_t)kRearStopTicks;
  trick_.roll_max_a16 = (int16_t)round_i(kRearRollMaxDeg * 16);
  trick_.track_a16 = track_;
  trick_.track_band_a16 = (int16_t)round_i(kRearTrackBandDeg * 16);
  trick_.watch_from = 3;  // from "up" on (on the way to "tall" he dips and rocks back onto his haunches: the
                          // trick dynamics, 4 deg below the eased path and then 10 above it for 0.2 s)
  trick_.watch_until = (uint8_t)(n_ - 1);  // ...until he sits down at the end
  trick_.pitch_max_a16 = (int16_t)(track_[top_frame_] + round_i(kRearPitchOverDeg * 16));
  // the rate guard: past the fastest rise the path itself plans in the watched frames (the cosine ease's
  // peak, pi/2 x the mean), by kRearRateMaxDps
  rate_plan_ = 0;
  for (int i = trick_.watch_from; i < n_; i++) {
    real rise = (real)(track_[i] - track_[i - 1]) / 16;
    real s = (real)kf_[i].dur * (real)KILO_TICK_MS / 1000;
    if (rise > 0 && s > 0) rate_plan_ = m_max(rate_plan_, planner::kPi / 2 * rise / s);
  }
  trick_.rate_max_a16 = (int16_t)round_i((kRearRateMaxDps + rate_plan_) * 16);
  trick_.tail_trim = 0;  // the tail is aside (SIT's), not under him: no trim
  trick_.tail_trim_max = 0;
  trick_.frame_names = frame_names_;
  trick_.land_to = land_;
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    fail(p);
    return;
  }
  state_ = PlanState::Ready;
}

bool Rear::build(const BodyModel& m, const RearGoal& g) {
  if (ask(m, g) != PlanState::Planning) return false;
  return plan(m, kAllSteps) == PlanState::Ready;
}

}  // namespace engine
}  // namespace kilo
