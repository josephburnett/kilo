#include "engine/rear.h"
#include "engine/pop.h"
#include "engine/work.h"
#include "util/fmt.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::degrees;
using planner::kFront;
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
constexpr real kHindX0 = -68;   // STAND's hind feet, world x (the first designs' frame of reference)
constexpr real kFrontGap = 128; // STAND's front feet this far ahead of them
constexpr real kTuck[2] = {-15, -25};  // the paws folded up in front (shoulder, knee; the left knee's pulse ends at -32)
constexpr uint32_t kOnTripod = (1u << (kFootLF + planner::RB)) | (1u << (kFootLF + planner::LB)) | kTail;

real asin_(real x) { return m_atan2(x, m_sqrt(m_max((real)0, 1 - x * x))); }

real sigma(int leg) { return kFront[leg] ? (real)1 : (real)-1; }

real reach_max(const BodyModel& m) {
  real c = m_cos(radians(kRearKneeBendDeg));
  return m_sqrt(m.l1_mm * m.l1_mm + m.l2_mm * m.l2_mm + 2 * m.l1_mm * m.l2_mm * c);
}

// The foot's disc centre at world offset (dxw forward, dzw up) from its shoulder axle, the body pitched phi
// nose up -> the leg's angles (whole degrees); false out of reach (the knee bent less than kRearKneeBendDeg).
bool ik_world(const BodyModel& m, int leg, real dxw, real dzw, real phi, real* sh, real* kn) {
  real p = radians(phi);
  real xb = dxw * m_cos(p) + dzw * m_sin(p);
  real zb = -dxw * m_sin(p) + dzw * m_cos(p);
  real depth = -zb;
  real d = m_sqrt(xb * xb + depth * depth), dmax = reach_max(m);
  if (depth <= 0 || d > dmax + (real)0.01 || d < m.min_reach_mm()) return false;
  BodyModel mm = m;
  mm.reach_frac = dmax / (m.l1_mm + m.l2_mm) + (real)1e-4;
  real t1, t2;
  mm.ik(leg, xb, depth, &t1, &t2);
  *sh = (real)round_i(-degrees(t1));
  *kn = (real)round_i(-(degrees(t2) - sigma(leg) * 90));
  real fx, fz;
  m.fk(radians(-*sh), radians(sigma(leg) * 90 - *kn), &fx, &fz);
  return m_fabs(fx - xb) < 2 && m_fabs(fz - depth) < 2;
}

void set_leg(Joints* j, int leg, real sh, real kn) {
  j->a[shoulder(leg)] = sh;
  j->a[knee(leg)] = kn;
}

// The first designs' "on the feet": the hind feet where STAND put them, `ahead` mm in front of the hind
// axles, the axles h up, pitch phi; the front feet `gap` ahead of the hind feet.
bool on_feet(const BodyModel& m, real ahead, real h, real phi, real gap, Joints* j) {
  real r = m.foot_r_mm, L = m.length_mm, p = radians(phi);
  real sh, kn;
  if (!ik_world(m, kRB, ahead, r - h, phi, &sh, &kn)) return false;
  set_leg(j, kRB, sh, kn);
  set_leg(j, kLB, sh, kn);
  real X = kHindX0 - ahead, fx = X + L * m_cos(p);
  if (!ik_world(m, kLF, kHindX0 + gap - fx, r - (h + L * m_sin(p)), phi, &sh, &kn)) return false;
  set_leg(j, kLF, sh, kn);
  set_leg(j, kRF, sh, kn);
  return true;
}

real head_tilt(real phi) { return clamp((real)round_i((real)-0.75 * phi), -45, 0); }

bool within_reach(const BodyModel& m, const Joints& j) {
  for (int k = 3; k < kJoints; k++) {
    real a = j.a[k];
    for (int s = -1; s <= 1; s += 2) {
      real want = a + s * kRearReachMarginDeg;
      if (m_fabs(applied(m, Servos::Reseated, k, want) - want) > (real)0.01) return false;
    }
  }
  return true;
}

// A rest finder start pitched phi nose up (level side to side): the tripod is the rest he is in once he has
// rocked back; from level the finder would topple him forward onto his paws instead.
Rest pitched(real phi) {
  Rest r = {};
  real s = m_sin(radians(phi)), c = m_cos(radians(phi));
  r.R[0][0] = c;
  r.R[0][2] = -s;
  r.R[1][1] = 1;
  r.R[2][0] = s;
  r.R[2][2] = c;
  return r;
}

int ticks(real n, real tempo) { return (int)clamp((real)round_i(n / tempo), 1, 255); }

// A move at the rise's joint speed: the largest joint's change at kRearRiseDps x tempo, at least `least`.
int rate_ticks(const Joints& a, const Joints& b, real tempo, int least) {
  real big = 0;
  for (int k = 0; k < kJoints; k++) big = m_max(big, m_fabs(b.a[k] - a.a[k]));
  real per_tick = kRearRiseDps * tempo * (real)KILO_TICK_MS / 1000;
  int n = (int)(big / per_tick + (real)0.999);
  return (int)clamp((real)(n > least ? n : least), 1, 255);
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
  // the tail turned aside: the floor's push turns it about the servo's axis with the tip's circle's radius,
  // the turn's sine and the axis's tilt ([model.tail]; at servo 0 the push goes through the shaft)
  real ax = radians(m.tail.axis_deg), dr = radians(m.tail.droop_deg);
  real ca = -m_cos(ax) * -m_cos(dr) + m_sin(ax) * -m_sin(dr);
  real radius = m.tail.len * m_sqrt(m_max((real)0, 1 - ca * ca));
  t.tail_kgcm = t.tail_g * radius * m_sin(radians((real)kRearTailTrimMaxDeg)) * m_cos(ax) / 10000;
  t.given_pitch = t.pitch;
  t.ok = true;
  return t;
}
}  // namespace

PlanState Rear::fail_at(const char* why, int frame, real value) {
  format(why_buf_, sizeof why_buf_, "%s (from %s: %d)", why, frame_names_[frame], round_i(value));
  return fail(why_buf_);
}

PlanState Rear::fail(const char* why) {
  why_ = why;
  state_ = PlanState::Failed;
  return state_;
}

// The hind legs for the tripod at pitch phi with the centre of mass fwd mm behind the feet (the rest of j
// as in base).
bool Rear::tripod_at(const BodyModel& m, real phi, real fwd, const Joints& base, Joints* j) {
  *j = base;
  real p = radians(phi), L = m.length_mm, r = m.foot_r_mm;
  V3 T = tail_at(m, applied(m, Servos::Reseated, kTailJ, base.a[kTailJ]), 1);
  real tx = T.x + L / 2;
  real h = -(tx * m_sin(p) + T.z * m_cos(p));  // the hind axles' height with the tail tip on the floor
  for (int it = 0; it < 4; it++) {
    V3 C = com(m, Servos::Reseated, *j);
    real cx = (C.x + L / 2) * m_cos(p) - C.z * m_sin(p);
    real sh, kn;
    if (!ik_world(m, kRB, cx + fwd, r - h, phi, &sh, &kn)) return false;
    set_leg(j, kRB, sh, kn);
    set_leg(j, kLB, sh, kn);
  }
  return true;
}

// The pose at pitch phi, and null if its statics pass (the rest finder's check comes after), else why not.
const char* Rear::check(const BodyModel& m, real phi, Joints* j, Tripod* t) {
  Joints base = poses_[4];  // the paws pose: the front paws tucked, the tail at 0
  base.a[kPan] = 0;
  base.a[kTilt] = head_tilt(phi);
  base.a[kTailJ] = 0;
  if (!tripod_at(m, phi, kRearFwdMm, base, j)) return "the hind feet out of reach";
  *t = tripod(m, *j);
  if (!t->ok) return "no tripod";
  if (!within_reach(m, *j)) return "a joint past what its servo reaches";
  if (t->back_mm < kRearBackMm) return "the centre of mass too near the tail tip";
  if (t->sh_kgcm > kRearTorqueKgcm) return "the hind shoulders loaded too much";
  if (t->kn_kgcm > kRearTorqueKgcm) return "the hind knees loaded too much";
  if (t->paw_mm < kRearPawClearMm) return "the paws too near the floor";
  if (t->nose_mm < kRearNoseClearMm) return "the muzzle too near the floor";
  if (head_clear_mm(m, *j) < kRearHeadClearMm) return "the head against a front leg";
  if (t->fwd_mm < kRearFwdMm - 3) return "the centre of mass too near the hind feet";
  if (t->tail_kgcm > m.tail.servo_kgcm) return "the tail's servo loaded too much";
  return nullptr;
}

const char* Rear::explain(const BodyModel& m, real phi, Joints* j, Tripod* t) {
  if (n_ < 5) {
    RearGoal g;
    if (ask(m, g) != PlanState::Planning) return why_;
  }
  const char* why = check(m, phi, j, t);
  if (why != nullptr) return why;
  Rest from = pitched(t->pitch);
  Rest r = rest(m, Servos::Reseated, *j, &from);
  if (r.contacts != kOnTripod) return "the rest finder has him on other points";
  if (m_fabs(r.pitch - t->pitch) > kRearPitchAgreeDeg) return "the rest finder's pitch differs";
  if (r.margin < kRearSideMm) return "the centre of mass too near the tripod's side";
  return nullptr;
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
  g_.pitch_max = clamp(g.pitch_max, kRearLowPitch, kRearPitchCap);
  why_ = nullptr;
  n_ = 0;
  pawed_ = false;
  // the way onto the haunches and the tail (boot 20's, which held): look, crouch, back, the paws
  Joints stand;
  if (!posture_joints(KILO_POSTURE_STAND, &stand) || !posture_joints(KILO_POSTURE_SIT, &sit_))
    return fail("no standing or sitting pose");
  for (int k = 0; k < kJoints; k++) sit_.a[k] = (real)round_i(applied(m, Servos::Reseated, k, sit_.a[k]));
  real tempo = g_.tempo;
  Joints j = stand;
  j.a[kPan] = 0;
  j.a[kTailJ] = 0;
  j.a[kTilt] = 15;
  add("look", j, ticks(15, tempo), 0, tricks::kCosine);
  if (!on_feet(m, 60, 66, 0, kFrontGap, &j)) return fail("the crouch is out of the legs' reach");
  j.a[kTilt] = 10;
  add("crouch", j, ticks(18, tempo), ticks(4, tempo), tricks::kCosine);
  if (!on_feet(m, 85, 42, 5, 112, &j)) return fail("the rock back is out of the legs' reach");
  j.a[kTilt] = 0;
  add("back", j, ticks(18, tempo), ticks(4, tempo), tricks::kCosine);
  set_leg(&j, kLF, kTuck[0], kTuck[1]);
  j.a[kTilt] = -10;
  add("paw_l", j, ticks(12, tempo), 0, tricks::kCosine);
  set_leg(&j, kRF, kTuck[0], kTuck[1]);
  j.a[kTilt] = -15;
  add("paws", j, ticks(12, tempo), ticks(6, tempo), tricks::kCosine);
  phi_ = g_.pitch_max;
  step_ = Step::Search;
  state_ = PlanState::Planning;
  return state_;
}

PlanState Rear::plan(const BodyModel& m, uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  while (b.left() && state_ == PlanState::Planning) {
    switch (step_) {
      case Step::Search: {
        if (phi_ < kRearLowPitch) return fail("no pose on the tripod passes the checks");
        Joints j;
        Tripod t;
        real phi = phi_;
        phi_ -= 1;
        if (check(m, phi, &j, &t) != nullptr) break;
        Rest from = pitched(t.pitch);
        Rest r = rest(m, Servos::Reseated, j, &from);
        if (r.contacts != kOnTripod || m_fabs(r.pitch - t.pitch) > kRearPitchAgreeDeg || r.margin < kRearSideMm) break;
        top_j_ = j;
        top_ = t;
        frames();
        if (state_ != PlanState::Planning) return state_;
        fi_ = 0;
        si_ = 0;
        sn_ = 0;
        margin_ = stop_margin_ = (real)1e9;
        margin_at_ = stop_at_ = drop_at_ = 0;
        stop_drop_ = 0;
        tri_margin_ = (real)1e9;
        tri_at_ = 0;
        Joints stand;
        posture_joints(KILO_POSTURE_STAND, &stand);
        cur_ = rest(m, Servos::Reseated, stand);
        sit_pitch_ = rest(m, Servos::Reseated, sit_).pitch;
        step_ = Step::Path;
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
        if (++si_ <= sn_) break;
        if ((along_.contacts & ~kMayCarry) != 0) return fail_at("something but the feet, knees, haunches and tail touches", fi_, 0);
        if (along_.margin < margin_) {
          margin_ = along_.margin;
          margin_at_ = fi_;
        }
        if ((kf_[fi_].flags & tricks::kFrameTailTrim) && along_.margin < tri_margin_) {
          tri_margin_ = along_.margin;
          tri_at_ = fi_;
        }
        // what TELEMETRY will read at the frame's end: on the tripod with the legs' give, else the rest finder's
        real pred = cur_.pitch;
        if (kf_[fi_].flags & tricks::kFrameTailTrim) {
          Tripod tp = tripod(m, poses_[fi_]);
          if (tp.ok) pred = tp.given_pitch;
        }
        track_[fi_] = (int16_t)round_i((pred - m.imu_pitch_deg) * 16);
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
        if (++si_ <= sn_) break;
        if ((along_.contacts & ~kMayCarry) != 0) return fail_at("a stop would put him down on something but his feet, haunches or tail", fi_, 0);
        if (along_.drop > stop_drop_) {
          stop_drop_ = along_.drop;
          drop_at_ = fi_;
        }
        if (along_.pitch_hi > m_max(rests_[fi_].pitch, end_pitch) + kRearStopRiseDeg)
          return fail_at("a stop would pitch him back", fi_, along_.pitch_hi);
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

// Every frame from the top found (the approach is made by ask()).
void Rear::frames() {
  const BodyModel& m = *m_;
  real tempo = g_.tempo;
  n_ = 5;
  const uint8_t trip = tricks::kCosine | tricks::kFrameTailTrim;
  // the rise: tripod poses from kRearLowPitch up, those whose servos' loads stay within 15 % of the hold's
  Joints rise[kRearMaxRise];
  int nr = 0;
  real lo = kRearLowPitch, hi = top_.pitch;
  int steps = (int)((hi - lo) / kRearStepDeg + (real)0.999);
  if (steps > kRearMaxRise - 1) steps = kRearMaxRise - 1;
  for (int i = 0; i < steps; i++) {
    real phi = lo + (hi - lo) * (real)i / (real)steps;
    Joints base = poses_[4];
    base.a[kPan] = 0;
    base.a[kTilt] = head_tilt(phi);
    Joints j;
    if (!tripod_at(m, phi, kRearFwdMm, base, &j) || !within_reach(m, j)) continue;
    Tripod t = tripod(m, j);
    if (!t.ok || t.sh_kgcm > kRearTorqueKgcm * (real)1.15 || t.kn_kgcm > kRearTorqueKgcm * (real)1.15 ||
        t.paw_mm < kRearPawClearMm || head_clear_mm(m, j) < kRearHeadClearMm)
      continue;
    rise[nr++] = j;
  }
  static const char* const kRise[kRearMaxRise] = {"rise1", "rise2", "rise3", "rise4", "rise5"};
  static const char* const kDown[kRearMaxRise] = {"down1", "down2", "down3", "down4", "down5"};
  Joints prev = poses_[4];
  for (int i = 0; i < nr; i++) {
    add(kRise[i], rise[i], rate_ticks(prev, rise[i], tempo, ticks(10, tempo)), 0, trip);
    prev = rise[i];
  }
  add("top", top_j_, rate_ticks(prev, top_j_, tempo, ticks(10, tempo)), ticks(kRearTopHoldTicks, tempo), trip);
  top_frame_ = n_ - 1;
  Joints last = top_j_;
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
      add("look_l", l, ticks(20, tempo), ticks(10, tempo), trip);
      add("look_r", r, ticks(30, tempo), ticks(10, tempo), trip);
      add("look", top_j_, ticks(20, tempo), ticks(5, tempo), trip);
    }
  }
  if (g_.paw) {
    Joints p = top_j_;
    set_leg(&p, kLF, kRearPawShoulder, kRearPawKnee);
    Tripod t = tripod(m, p);
    if (t.ok && within_reach(m, p) && t.fwd_mm >= kRearPawFwdMm && t.back_mm >= kRearBackMm &&
        t.paw_mm >= kRearPawClearMm && t.sh_kgcm <= kRearTorqueKgcm * (real)1.1 &&
        t.kn_kgcm <= kRearTorqueKgcm * (real)1.1 && head_clear_mm(m, p) >= kRearHeadClearMm) {
      add("paw", p, ticks(12, tempo), ticks(4, tempo), trip);
      add("unpaw", top_j_, ticks(12, tempo), ticks(4, tempo), trip);
      pawed_ = true;
    }
  }
  (void)last;
  // down: the rise in reverse, back onto the haunches and the tail, the paws down, SIT
  prev = top_j_;
  for (int i = nr - 1; i >= 0; i--) {
    add(kDown[nr - 1 - i], rise[i], rate_ticks(prev, rise[i], tempo, ticks(10, tempo)), 0, trip);
    prev = rise[i];
  }
  int settle = n_;
  add("settle", poses_[4], rate_ticks(prev, poses_[4], tempo, ticks(25, tempo)), 0, tricks::kCosine);
  add("drop", poses_[2], ticks(15, tempo), 0, tricks::kCosine);
  add("sit", sit_, ticks(25, tempo), 0, tricks::kCosine);
  if (n_ >= kMaxFrames) {
    fail("too many frames");
    return;
  }
  // the landings: from the approach the straight line to SIT; from a rise pose the way down from the pose
  // below it; from the top, the looks and the bat the way down; on the way down, on
  int first_down = settle - nr;
  for (int i = 0; i < n_; i++) land_[i] = tricks::kNoLanding;
  for (int k = 0; k < nr; k++) land_[5 + k] = (uint8_t)(k == 0 ? settle : first_down + nr - k);
  for (int i = top_frame_; i < first_down; i++) land_[i] = (uint8_t)(nr > 0 ? first_down : settle);
  for (int i = first_down; i < n_; i++) land_[i] = (uint8_t)i;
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
  trick_.watch_from = 3;  // from the paws folding up (the rock back before it overshoots: boot 20)
  trick_.watch_until = (uint8_t)(n_ - 1);  // ...until he sits down at the end
  trick_.pitch_max_a16 = (int16_t)(track_[top_frame_] + round_i(kRearPitchOverDeg * 16));
  trick_.rate_max_a16 = (int16_t)round_i(kRearRateMaxDps * 16);
  trick_.tail_trim = (int8_t)(m_->tail.sign < 0 ? -kRearTailTrim : kRearTailTrim);
  trick_.tail_trim_max = (int8_t)kRearTailTrimMaxDeg;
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
