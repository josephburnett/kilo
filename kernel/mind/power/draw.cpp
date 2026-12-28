#include "power/draw.h"
#include "state/kilo.h"
#include "util/dmath.h"

namespace kilo {
namespace power {

namespace {
// Modes the board had before protocol 3.0 (the recordings of then are read by the same rule): it played a trick, or got
// up, by itself.
constexpr uint8_t kOldTrick = 4, kOldRecovering = 6;
constexpr uint8_t kJoints = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB;

// What a first-order lag of time constant tau_s has done after dt_s, of what is left to do.
double share(double dt_s, double tau_s) { return 1 - d_exp(-dt_s / tau_s); }
}  // namespace

// It keeps 1 - 2^-shift of its error a sample: that as a time constant (within 0.1 %).
double filtered(const ModelNumbers& n, double dt_s) {
  return share(dt_s, n.board_battery.sample_ticks * (KILO_TICK_MS / 1000.0) * ((1 << n.board_battery.filter_shift) - 0.5));
}

uint8_t load_of(const state::Reading& reading, const kilo_now_activity_t& activity, const state::Prior& prior, const state::Sent& sent,
                const state::Sensed& sensed) {
  const uint8_t mode = reading.t.mode;
  if (activity.flags & KILO_ACTIVITY_FLAGS_ASLEEP) return KILO_PACK_LOAD_ASLEEP;
  if (mode == KILO_MODE_STREAM) return sent.has && (sent.key.flags & kJoints) == kJoints ? KILO_PACK_LOAD_MOVE : KILO_PACK_LOAD_WALKING;
  if (mode == KILO_MODE_FALLEN || mode == kOldTrick || mode == kOldRecovering) return KILO_PACK_LOAD_MOVE;
  if (mode == KILO_MODE_LIMP || mode == KILO_MODE_LINK_LOST || mode == KILO_MODE_BOOT || mode == KILO_MODE_LOW_BATT ||
      !(reading.t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED))
    return KILO_PACK_LOAD_LIMP;
  switch ((intent::Cmd)prior.asked) {
    case intent::Cmd::Rest: return KILO_PACK_LOAD_LYING;
    case intent::Cmd::Sit: return KILO_PACK_LOAD_SITTING;
    case intent::Cmd::Stand: return KILO_PACK_LOAD_STANDING;
    default: break;
  }
  const uint8_t where = sensed.where();
  return where == KILO_POSTURE_STAND ? KILO_PACK_LOAD_STANDING : where == KILO_POSTURE_SIT ? KILO_PACK_LOAD_SITTING : KILO_PACK_LOAD_LYING;
}

void pack_expect(const state::Body& body, const state::Reading& reading, const kilo_now_activity_t& activity, const state::Prior& prior,
                 const state::Sent& sent, const state::Sensed& sensed, const PackExpected& before, const PackResidual& off, PackExpected* out) {
  const ModelNumbers& n = body.numbers;
  PackExpected e;
  e.any = reading.count != 0 && reading.t.batt_mv != 0 && !(reading.t.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY);
  e.at_us = reading.at_us;
  e.tick = reading.t.tick;
  if (e.any) {
    e.load = load_of(reading, activity, prior, sent, sensed);
    const double sag = n.battery.draw.sag_mv[e.load];
    const double dt_s = before.any ? (double)(reading.at_us - before.at_us) / 1e6 : 0;
    if (!before.any || !off.any || reading.at_us < before.at_us || dt_s > n.loops.battery.lost_s) {
      e.drop_mv = sag;
      e.open_mv = reading.t.batt_mv + sag;
    } else {
      e.open_mv = before.open_mv + off.off_mv * share(dt_s, n.loops.battery.follow_s);
      e.drop_mv = before.drop_mv + (sag - before.drop_mv) * filtered(n, dt_s);
    }
  }
  *out = e;
}

void pack_residual(const state::Body&, const state::Reading& reading, const PackExpected& expected, PackResidual* out) {
  out->any = expected.any;
  out->off_mv = expected.any ? reading.t.batt_mv - expected.mv() : 0;
}

kilo_rec_pack_expected_t expected_record(const PackExpected& e) {
  kilo_rec_pack_expected_t r = {};
  r.tick = e.tick;
  r.load = e.load;
  r.open_mv = (uint16_t)d_iround(e.open_mv);
  r.mv = (uint16_t)d_iround(e.mv());
  return r;
}

kilo_rec_pack_residual_t residual_record(const PackExpected& e, const PackResidual& r) {
  return {e.tick, (int16_t)d_iround(r.off_mv)};
}

}  // namespace power
}  // namespace kilo
