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
constexpr uint32_t kMay = kFeet | kTail;         // what may touch the floor anywhere in the move
// The searches' grids (degrees): the hind legs of the crouch; the front legs of the settle; the hind legs of
// the stand (the knees as far back as they go) and of the gather.
constexpr int kCrouchSh0 = -80, kCrouchSh1 = -30, kCrouchKn0 = -60, kCrouchKn1 = 60;
constexpr int kSettleSh0 = 0, kSettleSh1 = 70, kSettleKn0 = 20, kSettleKn1 = 95;
constexpr int kStandSh0 = -40, kStandSh1 = 60, kStandKn0 = -110, kStandKn1 = 0;
constexpr int kGatherSh0 = -75, kGatherSh1 = 20, kGatherKn0 = -110, kGatherKn1 = -20;
constexpr int kGrid = 5;
constexpr int span(int a, int b) { return (b - a) / kGrid + 1; }
constexpr int kCrouchN = span(kCrouchSh0, kCrouchSh1) * span(kCrouchKn0, kCrouchKn1);
constexpr int kSettleN = span(kSettleSh0, kSettleSh1) * span(kSettleKn0, kSettleKn1);
constexpr int kStandN = span(kStandSh0, kStandSh1) * span(kStandKn0, kStandKn1);
constexpr int kGatherN = span(kGatherSh0, kGatherSh1) * span(kGatherKn0, kGatherKn1);
constexpr real kUpTilt = -35;  // the head on the stand (kept clear of the front legs)

real asin_(real x) { return m_atan2(x, m_sqrt(m_max((real)0, 1 - x * x))); }

void set_leg(Joints* j, int leg, real sh, real kn) {
  j->a[shoulder(leg)] = sh;
  j->a[knee(leg)] = kn;
}

void set_hind(Joints* j, real sh, real kn) {
  set_leg(j, kRB, sh, kn);
  set_leg(j, kLB, sh, kn);
}

void set_front(Joints* j, real sh, real kn) {
  set_leg(j, kLF, sh, kn);
  set_leg(j, kRF, sh, kn);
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

// How far the hind foot is ahead (+) of its knee along the floor at rest r of pose j, mm (the right hind leg;
// the left is its mirror).
real shank_ahead(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 hip, kn, ft;
  leg_at(m, Servos::Reseated, j, kRB, &hip, &kn, &ft);
  real vx = ft.x - kn.x, vy = ft.y - kn.y, vz = ft.z - kn.z;
  return r.R[0][0] * vx + r.R[0][1] * vy + r.R[0][2] * vz;
}

real zw(const Rest& r, V3 q) { return r.R[2][0] * q.x + r.R[2][1] * q.y + r.R[2][2] * q.z; }

// A point's height above the floor at rest r (the floor: under the hind feet, which carry him in every pose
// this asks it of).
real above_floor(const BodyModel& m, const Joints& j, const Rest& r, V3 p) {
  V3 h, k, f;
  leg_at(m, Servos::Reseated, j, kRB, &h, &k, &f);
  return zw(r, p) - (zw(r, f) - m.foot_r_mm);
}

// The front paws' height (the higher foot's centre), the hind shoulder axles', the muzzle's.
real paw_height(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 h, k, fl, fr;
  leg_at(m, Servos::Reseated, j, kLF, &h, &k, &fl);
  leg_at(m, Servos::Reseated, j, kRF, &h, &k, &fr);
  return m_max(above_floor(m, j, r, fl), above_floor(m, j, r, fr));
}
real hip_height(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 h, k, f;
  leg_at(m, Servos::Reseated, j, kRB, &h, &k, &f);
  return above_floor(m, j, r, h);
}
real nose_height(const BodyModel& m, const Joints& j, const Rest& r) {
  real tilt = radians(j.a[kTilt]);
  V3 muzzle = {m.head.neck_x_mm + m.head.len_mm * m_cos(tilt), 0, m.head.neck_z_mm + m.head.len_mm * m_sin(tilt)};
  return above_floor(m, j, r, muzzle);
}
// A point's height above the floor, the floor being the lowest point at rest r.
real height(const BodyModel& m, const Joints& j, const Rest& r, int point) {
  V3 P[kPoints];
  real rad[kPoints];
  V3 h, k, f;
  for (int leg = 0; leg < planner::kLegs; leg++) {
    leg_at(m, Servos::Reseated, j, leg, &h, &k, &f);
    P[kFootLF + leg] = f;
    rad[kFootLF + leg] = m.foot_r_mm;
  }
  P[kTailTip] = tail_at(m, applied(m, Servos::Reseated, kTailJ, j.a[kTailJ]), 1);
  rad[kTailTip] = 0;
  real floor = (real)1e18;
  for (int leg = 0; leg < planner::kLegs; leg++) floor = m_min(floor, zw(r, P[kFootLF + leg]) - rad[kFootLF + leg]);
  floor = m_min(floor, zw(r, P[kTailTip]));
  return zw(r, P[point]) - rad[point] - floor;
}

// The tail servo's load when the tip carries tail_g: the floor's (vertical) push about the servo's axis
// ([model.tail] axis_deg, in the mid-plane), kg cm. At servo 0 it goes through the shaft: next to nothing.
real tail_servo_kgcm(const BodyModel& m, const Joints& j, const Rest& r, real tail_g) {
  V3 T = tail_at(m, applied(m, Servos::Reseated, kTailJ, j.a[kTailJ]), 1);
  real ax = -m_cos(radians(m.tail.axis_deg)), az = m_sin(radians(m.tail.axis_deg));
  real ux = r.R[2][0], uy = r.R[2][1], uz = r.R[2][2];  // the world's up in the body's frame
  real dx = T.x - m.tail.pivot_x, dy = T.y, dz = T.z - m.tail.pivot_z;
  real cx = dy * uz - dz * uy, cz = dx * uy - dy * ux;  // (d x up), its x and z (the axis has no y)
  return m_fabs((cx * ax + cz * az) * tail_g) / 10000;
}

// A hind leg's joints with its foot centre at (x, z) from its shoulder axle (body frame, mm), the knee bent
// the way kn0 bends it (leg_points' geometry); false out of the leg's reach.
bool hind_ik(const BodyModel& m, real x, real z, real kn0, real* sh, real* kn) {
  real l1 = m.l1_mm, l2 = m.l2_mm, d2 = x * x + z * z;
  real c = (d2 - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  if (c > 1 || c < -1) return false;
  real t2 = m_atan2(m_sqrt(1 - c * c), c);
  if (-kn0 - 90 < 0) t2 = -t2;
  real t1 = m_atan2(x, -z) - m_atan2(l2 * m_sin(t2), l1 + l2 * m_cos(t2));
  *sh = -degrees(t1);
  *kn = -degrees(t2) - 90;
  return true;
}

// The board's tripod balance (body/src/core/stream.cpp tripod_leg) draws the raised side's hind foot up along
// the body's z, the foot at the same x, by track_mm x sin(the roll it takes back). How far it can, on hind leg
// `leg` of pose j: the roll (degrees) it takes back before that leg's knee or shoulder reaches its limit or
// the end of its servo's travel (Kilo's calibration, Servos::Reseated), at most 20; *kn_for: how far the knee
// folds (degrees) for `lean`.
real draw_up_room(const BodyModel& m, const Joints& j, int leg, real lean, real* kn_for) {
  V3 h, k, f;
  leg_at(m, Servos::Reseated, j, leg, &h, &k, &f);
  real x = f.x - h.x, z = f.z - h.z, kn0 = j.a[knee(leg)];
  auto fits = [&](real deg, real* kn) {
    real sh = 0;
    *kn = kn0;
    if (!hind_ik(m, x, z + m.track_mm * m_sin(radians(deg)), kn0, &sh, kn)) return false;
    return m_fabs(applied(m, Servos::Reseated, shoulder(leg), sh) - sh) < (real)0.01 &&
           m_fabs(applied(m, Servos::Reseated, knee(leg), *kn) - *kn) < (real)0.01;
  };
  real kn = kn0;
  *kn_for = fits(lean, &kn) ? m_fabs(kn - kn0) : (real)1e9;
  real lo = 0, hi = 20;
  if (fits(hi, &kn)) return hi;
  for (int i = 0; i < 12; i++) {
    real mid = (lo + hi) / 2;
    (fits(mid, &kn) ? lo : hi) = mid;
  }
  return lo;
}

// How far past rest r he pitches nose up, about the tail's tip, before his centre of mass is over it (the
// centre of mass kEdgeMm further back than the model's): going over backward. Degrees; <= 0: already over.
real back_tip_deg(const BodyModel& m, const Joints& j, const Rest& r) {
  V3 C = com(m, Servos::Reseated, j);
  V3 T = tail_at(m, applied(m, Servos::Reseated, kTailJ, j.a[kTailJ]), 1);
  real fx = r.R[0][0], fy = r.R[1][0], L = m_sqrt(fx * fx + fy * fy);  // the body's forward along the floor
  real dx = C.x - T.x, dy = C.y - T.y, dz = C.z - T.z;
  real ahead = ((r.R[0][0] * dx + r.R[0][1] * dy + r.R[0][2] * dz) * fx +
                (r.R[1][0] * dx + r.R[1][1] * dy + r.R[1][2] * dz) * fy) / L - kEdgeMm;
  real up = r.R[2][0] * dx + r.R[2][1] * dy + r.R[2][2] * dz;
  return degrees(m_atan2(ahead, up));
}

// A rest pitched `nose_up` degrees (body), level side to side: where the searches on the hind feet and the
// tail start (rest() sets him down from it; from lower he would fall forward onto the front legs).
Rest pitched(real nose_up) {
  Rest r = {};
  real p = radians(nose_up), s = m_sin(p), c = m_cos(p);
  r.R[0][0] = c;
  r.R[0][2] = -s;
  r.R[1][1] = 1;
  r.R[2][0] = s;
  r.R[2][2] = c;
  return r;
}

}  // namespace

namespace {
Tripod rigid(const BodyModel& m, const Joints& j);
}

real tripod_room_deg(const BodyModel& m, const Joints& j) {
  real kn = 0;
  return m_min(draw_up_room(m, j, kRB, 0, &kn), draw_up_room(m, j, kLB, 0, &kn));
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
  auto zw2 = [&](real x, real z) { return x * s + z * c; };
  auto xw = [&](real x, real z) { return x * c - z * s; };
  real floor = zw2(T.x, T.z);
  V3 C = com(m, Servos::Reseated, j);
  real hx = xw(hip.x, hip.z);
  t.pitch = degrees(phi);
  t.hip_h = zw2(hip.x, hip.z) - floor;
  t.foot_x = xw(foot.x, foot.z) - hx;
  t.com_x = xw(C.x, C.z) - hx;
  t.tail_x = xw(T.x, T.z) - hx;
  real knee_x = xw(kneeP.x, kneeP.z) - hx;
  real W = m.total_g();
  real sp = t.foot_x - t.tail_x;
  if (sp <= 1) return t;
  t.feet_g = W * (t.com_x - t.tail_x) / sp;
  t.tail_g = W - t.feet_g;
  t.sh_kgcm = t.feet_g / 2 * m_fabs(t.foot_x) / 10000;
  t.kn_kgcm = t.feet_g / 2 * m_fabs(t.foot_x - knee_x) / 10000;
  t.fwd_mm = t.foot_x - t.com_x;
  t.back_mm = t.com_x - t.tail_x;
  t.paw_mm = (real)1e9;
  for (int leg = 0; leg < 2; leg++) {
    V3 h2, k2, f2;
    leg_at(m, Servos::Reseated, j, leg, &h2, &k2, &f2);
    t.paw_mm = m_min(t.paw_mm, m_min(zw2(f2.x, f2.z) - r, zw2(k2.x, k2.z)) - floor);
  }
  real tilt = radians(j.a[kTilt]);
  real mx = m.head.neck_x_mm + m.head.len_mm * m_cos(tilt), mz = m.head.neck_z_mm + m.head.len_mm * m_sin(tilt);
  t.nose_mm = m_min(zw2(mx, mz), zw2(m.outline.nose_x, m.outline.nose_z)) - floor;
  t.given_pitch = t.pitch;
  t.ok = true;
  return t;
}
}  // namespace

PlanState Rear::fail_at(const char* why, int frame, real value) {
  format(why_buf_, sizeof why_buf_, "%s (in %s: %d)", why, frame_names_[frame], (int)round_i(value));
  return fail(why_buf_);
}

PlanState Rear::fail(const char* why) {
  why_ = why;
  state_ = PlanState::Failed;
  return state_;
}

void Rear::keep(Cand* list, int* n, const Cand& c) {
  int at = *n;
  while (at > 0 && c.score < list[at - 1].score) at--;
  if (at >= kKeep) return;
  for (int k = (*n < kKeep ? *n : kKeep - 1); k > at; k--) list[k] = list[k - 1];
  list[at] = c;
  if (*n < kKeep) (*n)++;
}

// Is j at rest r a stand: on the hind feet and the tail tip alone, the centre of mass inside, not too steep,
// every hind servo under what it holds, the paws clear? *out: what carries him there.
bool Rear::stand_ok(const BodyModel& m, const Joints& j, const Rest& r, RearStand* out) const {
  if (r.contacts != kHindTripod) return false;
  real pitch = -telemetry_pitch(m, r);
  if (r.margin < kRearSideMm || m_fabs(r.roll) > 1 || pitch > g_.pitch_max || pitch < kRearMinTop) return false;
  LegLoad hl = leg_load(m, Servos::Reseated, j, r, false), fl = leg_load(m, Servos::Reseated, j, r, true);
  if (hl.sh_kgcm > m.hold_kgcm || hl.kn_kgcm > m.hold_kgcm || fl.clear_mm < kRearPawClearMm) return false;
  // room for the board's balance to take back the lean he stands with, on either side
  real kn_r = 0, kn_l = 0;
  real room = m_min(draw_up_room(m, j, kRB, m.tripod_lean_deg, &kn_r), draw_up_room(m, j, kLB, m.tripod_lean_deg, &kn_l));
  if (room < m.tripod_lean_deg) return false;
  // the pitch watch stops him before he goes over backward
  real back = back_tip_deg(m, j, r);
  if (back <= kRearPitchOverDeg) return false;
  out->room_deg = room;
  out->room_kn_deg = m_max(kn_r, kn_l);
  out->back_deg = back;
  out->pitch = pitch;
  out->margin = r.margin;
  out->sh_kgcm = hl.sh_kgcm;
  out->kn_kgcm = hl.kn_kgcm;
  out->tail_g = m.total_g() - hl.feet_g - fl.feet_g;
  out->tail_kgcm = tail_servo_kgcm(m, j, r, out->tail_g);
  out->paw_mm = paw_height(m, j, r);
  out->nose_mm = nose_height(m, j, r);
  out->hip_mm = hip_height(m, j, r);
  out->sh = j.a[shoulder(kRB)];
  out->kn = j.a[knee(kRB)];
  return true;
}

// The front legs of `tucked` (resting at r on the hind feet and the tail tip, the paws folded) put straight
// down to the floor under the front shoulders, by the legs' own geometry (BodyModel::ik), in whole degrees.
// False when they do not reach it.
bool Rear::front_down(const BodyModel& m, const Joints& tucked, const Rest& r, Joints* out) const {
  Joints j = tucked;
  for (int leg = kLF; leg <= kRF; leg++) {
    V3 h, k, f;
    leg_at(m, Servos::Reseated, tucked, leg, &h, &k, &f);
    real down = above_floor(m, tucked, r, h) - m.foot_r_mm;  // the shoulder axle over the foot's centre
    // that straight down in the world, in the body's frame (z down for the legs' geometry)
    real x = -down * r.R[2][0], z = down * r.R[2][2];
    if (!m.reachable(x, z)) return false;
    real t1 = 0, t2 = 0;
    m.ik(leg, x, z, &t1, &t2);
    set_leg(&j, leg, (real)round_i(-degrees(t1)), (real)round_i(90 - degrees(t2)));
  }
  if (!within_reach(m, j)) return false;
  *out = j;
  return true;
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

bool Rear::follow_step(const BodyModel& m, const Joints& a, const Joints& b) {
  if (sn_ == 0) {
    sn_ = follow_samples(m, Servos::Reseated, a, b);
    si_ = 1;
    along_ = Along();
  }
  follow_sample(m, Servos::Reseated, a, b, si_, sn_, &cur_, &along_);
  if (++si_ <= sn_) return false;
  sn_ = 0;
  return true;
}

bool Rear::moved_ok(uint32_t may) const {
  return (along_.contacts & ~may) == 0 && along_.drop <= kDropMaxMm && along_.share_margin >= kEdgeMm;
}

PlanState Rear::ask(const BodyModel& m, const RearGoal& g) {
  m_ = &m;
  g_ = g;
  g_.tempo = clamp(g.tempo, kRearTempoMin, kRearTempoMax);
  g_.pitch_max = clamp(g.pitch_max, kRearMinTop, kRearPitchCap);
  why_ = nullptr;
  n_ = 0;
  pawed_ = false;
  have_crouch_ = have_stand_ = false;
  n_cand_ = n_stand_ = 0;
  if (!posture_joints(KILO_POSTURE_STAND, &end_)) return fail("no standing pose");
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
        // that allows, the least load; the tail centred and off the floor
        if (gi_ >= kCrouchN) {
          if (!have_crouch_) return fail("no crouch with the hind feet under the knees");
          gi_ = 0;
          n_cand_ = 0;
          step_ = Step::Settle;
          break;
        }
        const int nk = span(kCrouchKn0, kCrouchKn1);
        real sh = (real)(kCrouchSh0 + kGrid * (gi_ / nk)), kn = (real)(kCrouchKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j = end_;
        j.a[kPan] = 0;
        j.a[kTilt] = 0;
        j.a[kTailJ] = kRearTail;
        set_hind(&j, sh, kn);
        if (!within_reach(m, j)) break;
        Rest r = rest(m, Servos::Reseated, j);
        if (r.contacts != kFeet || r.margin < kRearSideMm) break;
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
      case Step::Settle: {
        // the settle: from the crouch the front legs push his chest up until the tail's tip is on the floor,
        // the four feet still carrying him; the candidates by the least load, then the first the move from
        // the crouch gets there (SettlePath)
        if (gi_ >= kSettleN) {
          if (n_cand_ == 0) return fail("no settle puts the tail's tip down with him on all four feet");
          ci_ = 0;
          sn_ = 0;
          step_ = Step::SettlePath;
          break;
        }
        const int nk = span(kSettleKn0, kSettleKn1);
        real sh = (real)(kSettleSh0 + kGrid * (gi_ / nk)), kn = (real)(kSettleKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j = crouch_;
        set_front(&j, sh, kn);
        if (!within_reach(m, j)) break;
        Rest r = rest(m, Servos::Reseated, j, &crouch_rest_);
        if ((r.contacts & ~kMay) != 0 || support_margin(m, Servos::Reseated, j, r) < kRearSideMm) break;
        bool near = height(m, j, r, kTailTip) <= kShareMm;
        for (int leg = 0; leg < planner::kLegs && near; leg++) near = height(m, j, r, kFootLF + leg) <= kShareMm;
        if (!near) break;
        Cand c;
        c.j = j;
        c.r = r;
        c.score = worst_load(m, Servos::Reseated, j, r).kgcm;
        keep(cand_, &n_cand_, c);
        break;
      }
      case Step::SettlePath: {
        if (ci_ >= n_cand_) return fail("no settle he gets to from the crouch without a fall");
        if (sn_ == 0) cur_ = crouch_rest_;
        if (!follow_step(m, crouch_, cand_[ci_].j)) break;
        if (!moved_ok(kMay) || (cur_.contacts & kFeet) == 0 || m_fabs(cur_.pitch - cand_[ci_].r.pitch) > 3) {
          ci_++;
          break;
        }
        settle_j_ = cand_[ci_].j;
        settle_rest_ = cur_;
        gi_ = 0;
        n_stand_ = 0;
        step_ = Step::Stand;
        break;
      }
      case Step::Stand: {
        // the stand: on the hind feet and the tail tip, the paws folded; the candidates by the least of the
        // larger hind servo load (hundredths of a kg cm; the hip and the knee sharing it), then by the front
        // paws' height
        if (gi_ >= kStandN) {
          if (n_stand_ == 0) return fail("no stand on the hind feet and the tail that the servos hold");
          gi_ = 0;
          n_cand_ = 0;
          step_ = Step::Gather;
          break;
        }
        const int nk = span(kStandKn0, kStandKn1);
        real sh = (real)(kStandSh0 + kGrid * (gi_ / nk)), kn = (real)(kStandKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints j = crouch_;
        set_front(&j, kRearTuck[0], kRearTuck[1]);
        set_hind(&j, sh, kn);
        j.a[kTilt] = kUpTilt;
        if (!within_reach(m, j) || head_clear_mm(m, j) < kRearHeadClearMm) break;
        Tripod tp = rigid(m, j);
        if (!tp.ok) break;
        Rest from = pitched(tp.pitch);
        Rest r = rest(m, Servos::Reseated, j, &from);
        RearStand st;
        if (!stand_ok(m, j, r, &st)) break;
        Cand c;
        c.j = j;
        c.r = r;
        c.score = (real)round_i(m_max(st.sh_kgcm, st.kn_kgcm) * 100) - st.paw_mm / 1000;
        keep(stands_, &n_stand_, c);
        break;
      }
      case Step::Gather: {
        // the gather: on the hind feet and the tail tip once the paws fold, the centre of mass kRearSideMm
        // inside; the front legs straight down to the floor until then; the candidates by the most a hind
        // servo carries with the paws up (GatherPath tries them)
        if (gi_ >= kGatherN) {
          if (n_cand_ == 0) return fail("no gather over the hind feet and the tail with the front feet on the floor");
          ci_ = 0;
          sn_ = seg_ = 0;
          step_ = Step::GatherPath;
          break;
        }
        const int nk = span(kGatherKn0, kGatherKn1);
        real sh = (real)(kGatherSh0 + kGrid * (gi_ / nk)), kn = (real)(kGatherKn0 + kGrid * (gi_ % nk));
        gi_++;
        Joints t = crouch_;
        set_front(&t, kRearTuck[0], kRearTuck[1]);
        set_hind(&t, sh, kn);
        t.a[kTilt] = kUpTilt;
        if (!within_reach(m, t)) break;
        Tripod tp = rigid(m, t);
        if (!tp.ok) break;
        Rest from = pitched(tp.pitch);
        Rest rt = rest(m, Servos::Reseated, t, &from);
        if (rt.contacts != kHindTripod || rt.margin < kRearSideMm || m_fabs(rt.roll) > 1) break;
        Joints j;
        if (!front_down(m, t, rt, &j)) break;
        j.a[kTilt] = settle_j_.a[kTilt];
        Rest r = rest(m, Servos::Reseated, j, &rt);
        if ((r.contacts & ~kMay) != 0 || (r.contacts & kHindTripod) != kHindTripod) break;
        bool near = true;
        for (int leg = kLF; leg <= kRF && near; leg++) near = height(m, j, r, kFootLF + leg) <= kShareMm;
        if (!near) break;
        Cand c;
        c.j = j;
        c.r = rt;  // its rest with the paws up, for the report
        c.score = worst_load(m, Servos::Reseated, t, rt).kgcm;
        keep(cand_, &n_cand_, c);
        break;
      }
      case Step::GatherPath: {
        // for the stands in turn (the least loaded first), the gathers in turn (the least loaded first): the move
        // from the settle (seg 0), on to the stand (seg 1), a sample at a time; the first pair that keeps him
        // on his feet and tail, never near an edge, without a fall, and ends on the stand
        int s = ci_ / kKeep, w = ci_ % kKeep;
        if (s >= n_stand_) return fail("no way from the settle onto the hind feet and the tail");
        if (w >= n_cand_) {
          ci_ = (s + 1) * kKeep;
          sn_ = seg_ = 0;
          break;
        }
        const Joints& a = seg_ == 0 ? settle_j_ : cand_[w].j;
        const Joints& bj = seg_ == 0 ? cand_[w].j : stands_[s].j;
        if (sn_ == 0 && seg_ == 0) cur_ = settle_rest_;
        if (!follow_step(m, a, bj)) break;
        bool ok = moved_ok(kMay) && (cur_.contacts & kHindTripod) == kHindTripod;
        if (ok && seg_ == 1) ok = cur_.contacts == kHindTripod && m_fabs(cur_.pitch - stands_[s].r.pitch) <= 3;
        if (!ok) {
          ci_++;
          seg_ = 0;
          break;
        }
        if (seg_ == 0) {
          gather_rest_ = cur_;
          seg_ = 1;
          break;
        }
        stand_j_ = stands_[s].j;
        stand_rest_ = cur_;
        gather_j_ = cand_[w].j;
        stand_ = {};
        stand_ok(m, stand_j_, stand_rest_, &stand_);
        stand_.gather_sh = gather_j_.a[shoulder(kRB)];
        stand_.gather_kn = gather_j_.a[knee(kRB)];
        stand_.gather_pitch = -telemetry_pitch(m, gather_rest_);
        stand_.gather_margin = cand_[w].r.margin;
        stand_.gather_kgcm = cand_[w].score;
        stand_.settle_pitch = -telemetry_pitch(m, settle_rest_);
        frames();
        if (state_ != PlanState::Planning) return state_;
        fi_ = si_ = sn_ = 0;
        edge_ = stop_margin_ = (real)1e9;
        edge_at_ = stop_at_ = drop_at_ = load_at_ = 0;
        stop_drop_ = load_peak_ = drop_ = 0;
        load_joint_ = 0;
        over_s_[0] = over_s_[1] = 0;
        cur_ = rest(m, Servos::Reseated, end_);
        step_ = Step::Path;
        break;
      }
      case Step::Path: {
        // frame fi_'s move, from the pose before it (STAND before frame 0), a sample at a time
        const Joints& from = fi_ == 0 ? end_ : poses_[fi_ - 1];
        if (!follow_step(m, from, poses_[fi_])) break;
        if ((along_.contacts & ~kMay) != 0)
          return fail_at("something but the feet and the tail touches the floor", fi_, 0);
        if (along_.drop > drop_) {
          drop_ = along_.drop;
          drop_at_ = fi_;
        }
        if (along_.drop > kDropMaxMm) return fail_at("a fall (mm)", fi_, along_.drop);
        if (along_.share_margin < edge_) {
          edge_ = along_.share_margin;
          edge_at_ = fi_;
        }
        if (along_.share_margin < kEdgeMm) return fail_at("near the edge of what carries him (mm)", fi_, along_.share_margin);
        // the servos: the peak, and the time past what they hold (the move, and the hold if it ends past it),
        // counted as the player counts it (engine/predict.h)
        frame_load_[fi_] = along_.load_hi;
        if (along_.load_hi > load_peak_) {
          load_peak_ = along_.load_hi;
          load_joint_ = along_.load_joint;
          load_at_ = fi_;
        }
        real over = along_.over_frac() * (real)kf_[fi_].dur * (real)KILO_TICK_MS / 1000;
        if (worst_load(m, Servos::Reseated, poses_[fi_], cur_).kgcm > hold) over += (real)kf_[fi_].hold * (real)KILO_TICK_MS / 1000;
        over_s_[fi_ < down_frame_ ? 0 : 1] += over;
        if (over_s_[0] + over_s_[1] > m.hold_over_s)
          return fail_at("a leg servo past what it holds for longer than it holds (ms)", fi_, (over_s_[0] + over_s_[1]) * 1000);
        track_[fi_] = (int16_t)round_i(-telemetry_pitch(m, cur_) * 16);
        rests_[fi_] = cur_;
        if (++fi_ < n_) break;
        fi_ = 0;
        step_ = Step::Stops;
        break;
      }
      case Step::Stops: {
        // a stop at the end of frame fi_: the landing's first move (the rest of it is the path, checked
        // above), or without one the straight line to STAND
        if (fi_ >= n_ - 1) {
          finish();
          return state_;
        }
        if (land_[fi_] == fi_) {  // a frame on the way down: the stop goes on with it
          fi_++;
          break;
        }
        const Joints& to = land_[fi_] == tricks::kNoLanding ? end_ : poses_[land_[fi_]];
        if (sn_ == 0) {
          sn_ = follow_samples(m, Servos::Reseated, poses_[fi_], to, 3);
          si_ = 1;
          along_ = Along();
          cur_ = rests_[fi_];
        }
        follow_sample(m, Servos::Reseated, poses_[fi_], to, si_, sn_, &cur_, &along_);
        if (++si_ <= sn_) break;
        sn_ = 0;
        if ((along_.contacts & ~kMay) != 0)
          return fail_at("a stop would put him down on something but his feet or tail", fi_, 0);
        if (along_.drop > stop_drop_) {
          stop_drop_ = along_.drop;
          stop_at_ = fi_;
        }
        if (along_.drop > kDropMaxMm) return fail_at("a stop would drop him (mm)", fi_, along_.drop);
        if (along_.share_margin < stop_margin_) stop_margin_ = along_.share_margin;
        if (along_.share_margin < kEdgeMm) return fail_at("a stop near the edge of what carries him (mm)", fi_, along_.share_margin);
        if (along_.pitch_hi > m_max(rests_[fi_].pitch, rests_[top_frame_].pitch) + kRearStopRiseDeg)
          return fail_at("a stop would pitch him back", fi_, along_.pitch_hi);
        fi_++;
        break;
      }
    }
  }
  return state_;
}

// Every frame, once the crouch, the settle, the gather and the stand are found.
void Rear::frames() {
  const BodyModel& m = *m_;
  real tempo = g_.tempo;
  n_ = 0;
  const uint8_t ease = tricks::kCosine;
  Joints look = end_;
  look.a[kPan] = 0;
  look.a[kTailJ] = kRearTail;
  look.a[kTilt] = 15;
  add("look", look, ticks(15, tempo), ticks(5, tempo), ease);
  add("crouch", crouch_, move_ticks(look, crouch_, kRearSlowDps * tempo, ticks(20, tempo)), ticks(5, tempo), ease);
  settle_frame_ = n_;
  add("settle", settle_j_, move_ticks(crouch_, settle_j_, kRearSlowDps * tempo, ticks(10, tempo)), ticks(5, tempo), ease);
  // gather and rear: quick, the hind servos past what they hold only while they last
  add("gather", gather_j_, move_ticks(settle_j_, gather_j_, kRearQuickDps, 4), 0, ease);
  add("rear", stand_j_, move_ticks(gather_j_, stand_j_, kRearQuickDps, 4), ticks(kRearTopHoldTicks, tempo), ease);
  top_frame_ = n_ - 1;
  if (g_.paw) {
    // the stretch: both paws up and forward, then one bat with each (a swipe down and back up), each only
    // where he still stands on the hind feet and the tail with the paws so
    Joints up = stand_j_;
    set_front(&up, kRearReach[0], kRearReach[1]);
    Rest r = rest(m, Servos::Reseated, up, &stand_rest_);
    RearStand st;
    if (within_reach(m, up) && stand_ok(m, up, r, &st) && head_clear_mm(m, up) >= kRearHeadClearMm) {
      add("stretch", up, move_ticks(stand_j_, up, kRearQuickDps, ticks(15, tempo)), ticks(15, tempo), ease);
      stand_.reach_mm = paw_height(m, up, r);
      pawed_ = true;
      for (int leg = kLF; leg <= kRF; leg++) {
        Joints bat = up;
        set_leg(&bat, leg, kRearTuck[0], kRearTuck[1]);
        Rest rb = rest(m, Servos::Reseated, bat, &r);
        if (!stand_ok(m, bat, rb, &st) || head_clear_mm(m, bat) < kRearHeadClearMm) continue;
        add(leg == kLF ? "bat_l" : "bat_r", bat, move_ticks(up, bat, kRearQuickDps, 4), ticks(3, tempo), ease);
        add("unbat", up, move_ticks(bat, up, kRearQuickDps, 4), ticks(5, tempo), ease);
      }
      add("fold", stand_j_, move_ticks(up, stand_j_, kRearQuickDps, ticks(12, tempo)), ticks(5, tempo), ease);
    }
  }
  // the way down: the way up backwards, ending standing
  down_frame_ = n_;
  add("lower", gather_j_, move_ticks(stand_j_, gather_j_, kRearLowerDps, 4), 0, ease);
  add("resettle", settle_j_, move_ticks(gather_j_, settle_j_, kRearQuickDps, 4), ticks(5, tempo), ease);
  int recrouch = n_;
  add("recrouch", crouch_, move_ticks(settle_j_, crouch_, kRearSlowDps * tempo, ticks(10, tempo)), ticks(5, tempo), ease);
  add("stand", end_, move_ticks(crouch_, end_, kRearSlowDps * tempo, ticks(20, tempo)), ticks(10, tempo), ease);
  if (n_ >= kMaxFrames) {
    fail("too many frames");
    return;
  }
  // the landings: before the settle the straight line to STAND; the settle, back to the crouch; from the
  // gather on, the way down; on the way down, on
  for (int i = 0; i < n_; i++) land_[i] = tricks::kNoLanding;
  land_[settle_frame_] = (uint8_t)recrouch;
  for (int i = settle_frame_ + 1; i < down_frame_; i++) land_[i] = (uint8_t)down_frame_;
  for (int i = down_frame_; i < n_; i++) land_[i] = (uint8_t)i;
}

void Rear::finish() {
  trick_ = {};
  trick_.name = "rear_up";
  trick_.design = tricks::move_design("rear_up");
  trick_.legacy = "";
  trick_.n_frames = (uint8_t)n_;
  trick_.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.end_posture = KILO_POSTURE_STAND;
  trick_.frames = kf_;
  trick_.stop_ticks = (uint8_t)kRearStopTicks;
  trick_.roll_max_a16 = (int16_t)round_i(kRearRollMaxDeg * 16);
  trick_.track_a16 = track_;
  trick_.track_band_a16 = (int16_t)round_i(kRearTrackBandDeg * 16);
  trick_.watch_from = 1;                   // from the crouch on
  trick_.watch_until = (uint8_t)(n_ - 1);  // ...until he stands up at the end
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
