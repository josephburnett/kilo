#include "engine/pop.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::kFront;
using planner::kLeft;
using planner::m_fabs;
using planner::m_cos;
using planner::m_max;
using planner::m_min;
using planner::m_sin;
using planner::radians;
using planner::round_i;

namespace {

constexpr int kLF = planner::LF, kRF = planner::RF, kRB = planner::RB, kLB = planner::LB;

// The leg's three points (shoulder axle, knee, foot) in the body frame's x-z plane, mm.
void leg_xz(const BodyModel& m, int leg, real sh, real kn, real x[3], real z[3]) {
  real hx = (kFront[leg] ? (real)0.5 : (real)-0.5) * m.length_mm;
  real t1 = radians(-sh);
  real t2 = kFront[leg] ? radians(90 - kn) : radians(-kn - 90);
  x[0] = hx;
  z[0] = 0;
  x[1] = hx + m.l1_mm * m_sin(t1);
  z[1] = -m.l1_mm * m_cos(t1);
  x[2] = x[1] + m.l2_mm * m_sin(t1 + t2);
  z[2] = z[1] - m.l2_mm * m_cos(t1 + t2);
}

void set_leg(Joints* j, int leg, real sh, real kn) {
  j->a[shoulder(leg)] = sh;
  j->a[knee(leg)] = kn;
}

tricks::Keyframe frame_of(const Joints& j, int dur, int hold, uint8_t ease) {
  tricks::Keyframe f = {};
  f.dur = (uint8_t)dur;
  f.hold = (uint8_t)hold;
  f.flags = ease;
  for (int k = 0; k < kJoints; k++) f.ang[k] = (int8_t)round_i(j.a[k]);
  return f;
}

}  // namespace

real head_clear_mm(const BodyModel& m, const Joints& j) {
  // the head's outline at pan 0, tilt 0 (from the neck): the muzzle's and the cheeks' corners
  const real L = m.head.len_mm, w = m.head.half_width_mm;
  const real pts[4][3] = {{L, (real)0.6 * w, 0}, {L, (real)-0.6 * w, 0}, {(real)0.4 * L, w, 0}, {(real)0.4 * L, -w, 0}};
  real tilt = radians(j.a[kTilt]);
  real best = (real)1e9;
  for (int s = 0; s < 2; s++) {
    real sign = m.head.pan_sign != 0 ? m.head.pan_sign : (s == 0 ? (real)1 : (real)-1);
    if (m.head.pan_sign != 0 && s == 1) break;
    real pan = radians(sign * j.a[kPan]);
    for (const auto& p : pts) {
      // tilt (a positive tilt lifts the nose) about y, then pan about z, from the neck
      real xt = p[0] * m_cos(tilt) - p[2] * m_sin(tilt);
      real zt = p[0] * m_sin(tilt) + p[2] * m_cos(tilt);
      real x = m.head.neck_x_mm + xt * m_cos(pan) - p[1] * m_sin(pan);
      real y = xt * m_sin(pan) + p[1] * m_cos(pan);
      real z = m.head.neck_z_mm + zt;
      for (int leg = 0; leg < planner::kLegs; leg++) {
        if (!kFront[leg]) continue;
        real lx[3], lz[3];
        leg_xz(m, leg, j.a[shoulder(leg)], j.a[knee(leg)], lx, lz);
        // the leg's box in x-z (its points, and the leg's thickness about them)
        real x0 = m_min(lx[0], m_min(lx[1], lx[2])) - kPopLegClearMm, x1 = m_max(lx[0], m_max(lx[1], lx[2])) + kPopLegClearMm;
        real z0 = m_min(lz[0], m_min(lz[1], lz[2])) - kPopLegClearMm, z1 = m_max(lz[0], m_max(lz[1], lz[2])) + kPopLegClearMm;
        if (x < x0 || x > x1 || z < z0 || z > z1) continue;
        real plane = (kLeft[leg] ? (real)0.5 : (real)-0.5) * m.track_mm;
        // the head is between the legs: the room to the leg's plane, less the leg's own half thickness
        real room = (plane > 0 ? plane - y : y - plane) - kPopLegClearMm;
        best = m_min(best, room);
      }
    }
  }
  return best;
}

PopReach pop_reach(const BodyModel& m) {
  PopReach r;
  const int k = shoulder(kRB);  // the throwing hind shoulder as built (over his right); mirrored, the left's
  for (int i = 0; i < 2; i++)
    r.hind[i] = applied_played(m, Servos::Reseated, k, (real)kPopNearHindShoulderThrow, i == 0);
  return r;
}

PopGoal pop_plan(bool on_back, bool lying_left, int16_t roll_a16, const PopHistory& h, const PopReach& reach) {
  PopGoal g;
  // try 1: on a side, over it; on his back, over the side whose throw pushes further, else the side he leans
  // to (roll > 0: his left side down)
  real dh = reach.hind[0] - reach.hind[1];
  bool first = !on_back                     ? lying_left
               : m_fabs(dh) > kPopReachTieDeg ? dh > 0
                                            : roll_a16 > 0;
  if (h.n == 0) {
    g.left = first;
    g.windup = 1;
  } else if (h.n == 1) {
    g.left = !h.left[0];
    g.windup = 1;
  } else {
    // the side that came closer to upright (the smaller roll still to go), with rc's own wind-up
    g.left = h.best_a16[1] < h.best_a16[0] ? h.left[1] : h.left[0];
    g.windup = 0;
  }
  return g;
}

bool Pop::build(const BodyModel& m, const PopGoal& goal, real start_pitch, real start_roll) {
  why_ = nullptr;
  mirror_ = goal.left;
  real windup = clamp(goal.windup, 0, 1);
  Joints stand;
  if (!posture_joints(KILO_POSTURE_STAND, &stand)) {
    why_ = "no standing pose";
    return false;
  }
  // every angle as the servo that plays it really reaches it (the limits, the end of its travel with
  // Kilo's calibration; the right hind re-seated): over his left the poses play mirrored, so the left
  // legs' servos decide (the left hind shoulder stops at 91.3 where the right one reaches 97)
  // (in whole degrees, the frames', rounded toward what it reaches: 91.4 is 91, not 92)
  auto reach = [&](Joints* j) {
    for (int k = 0; k < kJoints; k++) {
      real r = applied_played(m, Servos::Reseated, k, j->a[k], goal.left);
      real v = (real)round_i(r);
      if (applied_played(m, Servos::Reseated, k, v, goal.left) != v) v += r > v ? 1 : -1;
      j->a[k] = v;
    }
  };
  // 1. wind: standing angles, the throwing (right) side's legs drawn the other way (front back, hind forward),
  //    its hind knee folded, the head tucked
  Joints wind = stand;
  wind.a[kPan] = kPopPanWind;
  wind.a[kTilt] = kPopTiltWind;
  wind.a[kTailJ] = 0;
  wind.a[shoulder(kRF)] = stand.a[shoulder(kRF)] + windup * kPopCockDeg;  // a front shoulder + swings it back
  wind.a[shoulder(kRB)] = stand.a[shoulder(kRB)] - windup * kPopCockDeg;  // a hind shoulder - swings it forward
  wind.a[knee(kRB)] = kPopNearHindKneeWind;
  wind.a[knee(kLB)] = kPopFarHindKneeWind;
  reach(&wind);
  // 2. throw: the right legs flat along the body as far as they reach, the left legs straight up, head level
  Joints thr = wind;
  thr.a[kPan] = kPopPanThrow;
  thr.a[kTilt] = kPopTiltThrow;
  set_leg(&thr, kRF, kPopNearFrontShoulderThrow, kPopNearFrontKneeThrow);
  set_leg(&thr, kRB, kPopNearHindShoulderThrow, kPopNearHindKneeThrow);
  set_leg(&thr, kLF, kPopFarFrontThrow[0], kPopFarFrontThrow[1]);
  set_leg(&thr, kLB, kPopFarHindThrow[0], kPopFarHindThrow[1]);
  reach(&thr);
  // 3. catch: standing, the head a little up
  Joints cat = stand;
  cat.a[kPan] = 0;
  cat.a[kTilt] = kPopTiltCatch;
  cat.a[kTailJ] = 0;
  reach(&cat);
  // the head clear of the front legs in every pose and on the way between them, the way [model.head] says a
  // positive pan looks (either way when it does not say): where it is not, the pan comes down until it is
  Joints* poses[3] = {&wind, &thr, &cat};
  head_clear_ = (real)1e9;
  for (int i = 0; i < 3; i++) {
    const Joints& prev = i == 0 ? wind : *poses[i - 1];
    for (int s = 0; s <= 8; s++) {
      Joints mid;
      real u = (real)s / 8;
      for (int k = 0; k < kJoints; k++) mid.a[k] = prev.a[k] + (poses[i]->a[k] - prev.a[k]) * u;
      real c = engine::head_clear_mm(m, mid);
      while (c < 0 && m_fabs(mid.a[kPan]) > 0) {
        // the pose's own pan comes down (and the one before, which it moves from)
        real p = poses[i]->a[kPan];
        poses[i]->a[kPan] = p > 0 ? m_max(p - 2, 0) : m_min(p + 2, 0);
        if (i > 0) {
          real q = poses[i - 1]->a[kPan];
          if (m_fabs(q) > m_fabs(poses[i]->a[kPan]))
            poses[i - 1]->a[kPan] = q > 0 ? m_max(q - 2, 0) : m_min(q + 2, 0);
        }
        mid.a[kPan] = prev.a[kPan] + (poses[i]->a[kPan] - prev.a[kPan]) * u;
        c = engine::head_clear_mm(m, mid);
      }
      if (c < 0) {
        why_ = "the head would meet a front leg";
        return false;
      }
      head_clear_ = m_min(head_clear_, c);
    }
  }
  // the throw at the servos' full speed: the largest joint's travel at the body's safety slew
  real travel = 0;
  for (int k = 0; k < kJoints; k++) travel = m_max(travel, m_fabs(thr.a[k] - wind.a[k]));
  throw_ticks_ = (int)(travel / m.slew_deg_per_tick + (real)0.999);
  if (throw_ticks_ < (int)KILO_POSE_LOOKAHEAD_TICKS) throw_ticks_ = (int)KILO_POSE_LOOKAHEAD_TICKS;
  // what the model says of it: each pose's attitude and the servo load (pop.h). The poses are as built (over
  // his right side) and already what the servos that play them reach (Servos::Asked); over his left the
  // world is mirrored instead: where he lies, with the roll the other way.
  {
    Joints rest_js;
    if (!posture_joints(KILO_POSTURE_REST, &rest_js)) {
      why_ = "no resting pose";
      return false;
    }
    Rest lie;
    orientation_of(start_pitch, goal.left ? -start_roll : start_roll, &lie);
    lie = rest(m, Servos::Asked, rest_js, &lie);
    telemetry_any(m, lie, &lie_pitch_, &lie_roll_);
    if (goal.left) lie_roll_ = -lie_roll_;
    Along a[3];
    Rest cur = lie;
    follow(m, Servos::Asked, rest_js, wind, &cur, &a[0], kPopFollowDeg);
    real p = 0, r = 0;
    telemetry_any(m, cur, &p, &r);
    track_pitch_[0] = track_pitch_[1] = (int16_t)round_i(p * 16);  // the wind-up and its settling
    track_roll_[0] = track_roll_[1] = (int16_t)round_i(r * 16);
    // what of what he lies on can push (pop.h)
    support_[0] = support_[1] = support_at(m, cur);
    follow(m, Servos::Asked, wind, thr, &cur, &a[1], kPopFollowDeg);  // quasi-static: the load of the push, not where he goes
    track_pitch_[2] = (int16_t)round_i(m.imu_pitch_deg * 16);  // the gate's mark: on his right side, nose level
    track_roll_[2] = (int16_t)round_i(-kPopCatchDeg * 16);
    support_[2] = kNothingPushes;  // in flight: no rest to find
    cur = rest(m, Servos::Asked, cat);  // landed: from level
    support_[3] = support_at(m, cur);
    a[2].add(cur);
    a[2].add_load(worst_load(m, Servos::Asked, cat, cur), m.hold_kgcm);
    track_pitch_[3] = (int16_t)round_i(telemetry_pitch(m, cur) * 16);
    track_roll_[3] = (int16_t)round_i(telemetry_roll(m, cur) * 16);
    for (int i = 0; i < kPopFrames; i++) track_a16_[i] = (int16_t)-track_pitch_[i];
    load_ = {};
    real tick_s = (real)KILO_TICK_MS / 1000;
    const int dur[3] = {kPopWindTicks + kPopWindHoldTicks + 1 + kPopSettleTicks, throw_ticks_, kPopCatchTicks};
    for (int i = 0; i < 3; i++) {
      if (a[i].load_hi > load_.kgcm) {
        load_.kgcm = (float)a[i].load_hi;
        load_.joint = (uint8_t)a[i].load_joint;
        load_.frame = (uint8_t)(i == 0 ? 0 : i + 1);  // the wind-up, the throw (frame 2), the catch (3)
      }
      load_.over_s += (float)(a[i].over_frac() * (real)dur[i] * tick_s);
    }
  }
  pose_[0] = wind;
  pose_[1] = thr;
  pose_[2] = cat;
  frames_[0] = frame_of(wind, kPopWindTicks, kPopWindHoldTicks, tricks::kCosine);
  frames_[1] = frame_of(wind, 1, kPopSettleTicks, tricks::kCosine);  // the same pose: he settles (watched)
  frames_[2] = frame_of(thr, throw_ticks_, 0, tricks::kLinear);
  frames_[3] = frame_of(cat, kPopCatchTicks, 0, tricks::kCosine);
  // the waits: still before the throw; past his side (where he will be when the catch's legs move) before the catch
  gates_[0] = {1, tricks::kGateStill, 0, 0, (uint8_t)kPopStillWaitTicks};
  gates_[1] = {2, tricks::kGateRollPast, (int16_t)round_i(kPopCatchDeg * 16),
               (uint16_t)round_i(m.servo_lag_ms + (real)kPopLinkMs), (uint8_t)kPopCatchWaitTicks};
  trick_ = {};
  trick_.name = "pop";
  trick_.design = tricks::move_design("pop");
  trick_.legacy = "";
  trick_.n_frames = kPopFrames;
  trick_.loop_start = 0;
  trick_.loop_end = 0;
  trick_.repeats = 0;
  trick_.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.flags = tricks::kTrickFallOk;
  trick_.end_posture = KILO_POSTURE_STAND;
  trick_.exp_roll = 0;
  trick_.exp_pitch = 0;
  trick_.frames = frames_;
  trick_.stop_ticks = (uint8_t)kPopStopTicks;
  trick_.guards = nullptr;
  trick_.n_guards = 0;
  trick_.roll_max_a16 = 0;  // FALL_OK: he is meant to roll right over
  trick_.gates = gates_;
  trick_.n_gates = 2;
  // the model's attitude at each pose (above): the watch holds him to it while he settles from the wind-up,
  // until the throw begins (the wind-up's own move rocks him, up to 16 degrees past his
  // back and back again; it is not watched)
  static const char* const kNames[kPopFrames] = {"the wind-up", "the wind-up, settling", "the throw", "the catch"};
  trick_.track_a16 = track_a16_;
  trick_.track_roll_a16 = track_roll_;
  trick_.track_band_a16 = (int16_t)round_i(kPopWatchBandDeg * 16);
  trick_.watch_from = 1;
  trick_.watch_until = 2;
  trick_.frame_names = kNames;
  trick_.load = &load_;
  trick_.track_support = support_;
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    why_ = p;
    return false;
  }
  return true;
}

}  // namespace engine
}  // namespace kilo
