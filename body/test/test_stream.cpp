// The POSE stream, STANCE and the body pose (core/stream.*), as wired into
// body_tick, the arbiter and the link, and the balance of a stream of feet
// against a plant that tips (test/tip_plant.h). Every POSE goes
// through the real link path (COBS, CRC, dispatch) and every tick runs as
// app/main.cpp's run_tick: link_poll, body_tick, link_poll, link_tick.
//   STANCE: the IK posture, the pose terms, the foot nudge; the geometric
//     balance closed through a four-foot plant (slopes, a flipped sensor,
//     a commanded pose as the target).
//   The queue: tick order, past, too-far and no-room keys dropped and
//     counted (STATS pose_dropped), a repeat replacing its tick, no ACK,
//     refusals.
//   Playing: the IK of the pose, a lost key moved toward the next, a wild
//     pose slew-limited; keys far apart reached on their tick in a straight
//     line or along a cosine; joint-angle legs, the head, a leg changing
//     between a foot and angles, the joint-space balance; TELEMETRY limited.
//   Underrun: POSE_UNDERRUN, the hold, the settle, STREAM_STOPPED 1; a POSE
//     during the hold resumes; the settle on a leaning body (the plane of
//     the support feet; on two feet their mean); joint-angle legs hold.
//   The end: SET_POSTURE (over its ticks), an epoch bump (a fall), a
//     reflex: STREAM_STOPPED 0.
//   TELEMETRY at 50 Hz with POSE at 50 Hz on a 250 kbaud budget.
//   The tipping plant: its time constant; a walk plan that moves the mass
//     into each support triangle stays up with small corrections; the same
//     plan without the shift tips; a three-foot stance at Kp 0.99 shoved.
//   The per-tick cost.
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <cstring>
#include <vector>
#include "../src/core/body.h"
#include "../src/core/fx.h"
#include "../src/core/ik.h"
#include "../src/core/link.h"
#include "../src/core/params.h"
#include "../src/core/posture.h"
#include "check.h"
#include "body_fixture.h"
#include "fake_eeprom.h"
#include "fake_link_hal.h"
#include "tip_plant.h"

static Config cfg;
static Body& b = g_body;
static uint16_t counts[16];
static TickIn in;
static uint8_t seq;
static bool heartbeat = true;  // the mind's HEARTBEAT every 100 ms (false: the link goes quiet)
static const double D2R = M_PI / 180.0;

struct Ev {
  uint8_t code;
  int16_t arg;
  uint16_t tick;
  uint8_t epoch;
};
static std::vector<Ev> evlog;                   // every EVENT the body sent since reset()
static std::vector<kilo_telemetry_t> tlog;      // every TELEMETRY
static std::vector<TxFrame> other;              // every other frame (ACKs, replies)

static void collect() {
  for (const TxFrame& f : g_lh.take()) {
    if (f.type == KILO_MSG_EVENT) {
      kilo_event_t e;
      memcpy(&e, f.payload.data(), sizeof e);
      evlog.push_back({e.code, e.arg, e.tick, e.epoch});
    } else if (f.type == KILO_MSG_TELEMETRY) {
      kilo_telemetry_t t;
      memcpy(&t, f.payload.data(), sizeof t);
      tlog.push_back(t);
    } else {
      other.push_back(f);
    }
  }
}

static void reset(uint8_t cfg_state = CFG_MIGRATED) {
  fixture_body(b, cfg, cfg_state);
  g_lh.reset();
  link_init(0xFEE7FEE7u, KILO_HELLO_CAPS_DMP);
  g_lh.feed(frame(KILO_MSG_SET_STREAM, 0xFF, {1, 0, 0}));  // TELEMETRY every tick
  link_poll();
  g_lh.take();
  in = fixture_upright();
  heartbeat = true;
  evlog.clear();
  tlog.clear();
  other.clear();
  seq = 0;
}

static void send(uint8_t type, const std::vector<uint8_t>& p) { g_lh.feed(frame(type, seq++, p)); }

// app/main.cpp's run_tick: the link before and after the body, then the
// streams. Frames sent before it are handled by its first link_poll.
static void tick(int n = 1) {
  for (int i = 0; i < n; i++) {
    if (heartbeat && b.tick % 5 == 0) send(KILO_MSG_HEARTBEAT, {});
    link_poll();
    body_tick(b, in, counts);
    link_poll();
    link_tick();
    collect();
  }
}

static int count_ev(uint8_t code, int arg = -1) {
  int n = 0;
  for (const Ev& e : evlog) n += e.code == code && (arg < 0 || e.arg == arg);
  return n;
}

static void posture(uint8_t p, uint8_t flags = 0, uint8_t ticks = 0) {
  send(KILO_MSG_SET_POSTURE, {b.epoch, p, ticks, flags});
}

// One POSE in mm and degrees: four feet (the walk's), unless `joint` says a
// leg is joint angles (sh, kn in degrees); the head left to IDLE unless
// given (degrees).
struct Pose {
  double x[4] = {0, 0, 0, 0}, z[4] = {76, 76, 76, 76};
  double pitch = 0, roll = 0;
  uint8_t sup = 0xF;
  uint8_t flags = 0;  // KILO_POSE_FLAGS_*: JOINT_* legs, BALANCE, FALL_OK, EASE
  double sh[4] = {0, 0, 0, 0}, kn[4] = {0, 0, 0, 0};
  double head[3] = {NAN, NAN, NAN};
};
static int16_t i16(double v) { return (int16_t)std::lround(v); }
// Feet in whole mm (x 4 for q2), as the mind's walk sends them (the walk's
// tests below then play exactly what the FEET player played).
static std::vector<uint8_t> feet_msg(uint16_t t, const Pose& p, int epoch = -1) {
  std::vector<uint8_t> m(KILO_POSE_LEN);
  int16_t legs[8], head[3];
  for (int l = 0; l < 4; l++) {
    bool j = (p.flags >> l) & 1;
    legs[2 * l] = j ? i16(p.sh[l] * 16) : (int16_t)(std::lround(p.x[l]) * 4);
    legs[2 * l + 1] = j ? i16(p.kn[l] * 16) : (int16_t)(std::lround(p.z[l]) * 4);
  }
  for (int k = 0; k < 3; k++) head[k] = std::isnan(p.head[k]) ? JOINT_OFF : i16(p.head[k] * 16);
  fixture_pose(m.data(), (uint8_t)(epoch < 0 ? b.epoch : epoch), t, p.flags, legs, head, i16(p.pitch * 16),
               i16(p.roll * 16), p.sup);
  return m;
}
static void feet(uint16_t t, const Pose& p, int epoch = -1) { send(KILO_MSG_POSE, feet_msg(t, p, epoch)); }

// The model in double: OpenCat angles (a16) -> foot (mm), leg frame.
static void fk(int leg, int16_t sh, int16_t kn, double* x, double* z) {
  double l1 = PARAM(LEG_L1_MM), l2 = PARAM(LEG_L2_MM);
  double t1 = PARAM(LEG_SH_ZERO_DEG) + IK_SGN_SH * sh / 16.0;
  double t2 = ik_sigma((uint8_t)leg) * PARAM(LEG_KN_ZERO_DEG) + IK_SGN_KN * kn / 16.0;
  *x = l1 * std::sin(t1 * D2R) + l2 * std::sin((t1 + t2) * D2R);
  *z = l1 * std::cos(t1 * D2R) + l2 * std::cos((t1 + t2) * D2R);
}
// The foot the joints command (after crossfade, limits and slew).
static void out_foot(int leg, double* x, double* z) { fk(leg, b.arb.out[3 + leg], b.arb.out[7 + leg], x, z); }
// The joints a pose asks for (no pose, no correction).
static bool at_pose(const Pose& p) {
  for (int l = 0; l < 4; l++) {
    int16_t sh, kn;
    ik_leg((uint8_t)l, i16(p.x[l] * 4), i16(p.z[l] * 4), &sh, &kn);
    if (b.arb.out[3 + l] != sh || b.arb.out[7 + l] != kn) return false;
  }
  return true;
}
static double max_step(const int16_t* prev) {
  double m = 0;
  for (uint8_t k = 3; k < DRIVEN_COUNT; k++) m = std::fmax(m, std::fabs((b.arb.out[k] - prev[k]) / 16.0));
  return m;
}
static GoalResult pose(int16_t pitch_a16, int16_t roll_a16, int8_t dh, int8_t xs) {
  uint8_t p[7] = {b.epoch, (uint8_t)pitch_a16, (uint8_t)(pitch_a16 >> 8), (uint8_t)roll_a16, (uint8_t)(roll_a16 >> 8),
                  (uint8_t)dh, (uint8_t)xs};
  return body_goal_pose(b, p);
}

// STANCE, settled, the link alive.
static void stance(uint8_t flags = 0) {
  reset();
  posture(POSTURE_STAND, 0, 1);
  tick(5);
  posture(POSTURE_STANCE, flags);
  tick(30);
}

// ---- STANCE, the pose terms and the foot nudge -------------------------------------
static void test_stance_pose() {
  stance();
  int16_t want_sh[4], want_kn[4];
  int16_t h = (int16_t)(ik_reach_q2() * KILO_GAIT_STANCE_H_256 / 256);
  for (int l = 0; l < 4; l++) ik_leg((uint8_t)l, 0, h, &want_sh[l], &want_kn[l]);
  bool ok = true;
  for (int l = 0; l < 4; l++) ok = ok && b.arb.out[3 + l] == want_sh[l] && b.arb.out[7 + l] == want_kn[l];
  CHECK(ok);
  CHECK(b.arb.out[0] == 0 && b.arb.out[1] == 0 && b.arb.out[2] == 0);  // STAND's head
  CHECK(body_mode(b) == KILO_MODE_IDLE && b.arb.owner[3] == OWN_IDLE);
  // Foot nudge: x-shift +10 mm moves every foot 10 mm forward (slewed at 1
  // mm per tick).
  double x0[4], z0[4];
  for (int l = 0; l < 4; l++) out_foot(l, &x0[l], &z0[l]);
  CHECK(pose(0, 0, 0, 10) == GOAL_OK);
  tick();
  double x, z;
  out_foot(LEG_LF, &x, &z);
  CHECK(std::fabs(x - x0[LEG_LF] - 1) < 0.2);
  tick(20);
  for (int l = 0; l < 4; l++) {
    out_foot(l, &x, &z);
    CHECKF(std::fabs(x - x0[l] - 10) < 0.3 && std::fabs(z - z0[l]) < 0.3, "nudge leg %d: dx %.2f dz %.2f", l,
           x - x0[l], z - z0[l]);
  }
  // Pitch +10 deg (nose down): the back legs lengthen by (Lb/2) sin 10, the
  // front ones shorten by as much. Roll +10 deg (right side up): the right
  // legs by (W/2) sin 10. Height delta -8 mm: all of them.
  CHECK(pose(160, 0, 0, 0) == GOAL_OK);
  tick(40);
  double dp = PARAM(LEG_LB_MM) / 2.0 * std::sin(10 * D2R), dr = PARAM(LEG_W_MM) / 2.0 * std::sin(10 * D2R);
  for (int l = 0; l < 4; l++) {
    out_foot(l, &x, &z);
    CHECKF(std::fabs(z - z0[l] - (leg_front((uint8_t)l) ? -dp : dp)) < 0.3, "pitch leg %d: dz %.2f", l, z - z0[l]);
  }
  CHECK(pose(0, 160, -8, 0) == GOAL_OK);
  tick(40);
  for (int l = 0; l < 4; l++) {
    out_foot(l, &x, &z);
    CHECKF(std::fabs(z - z0[l] - (leg_left((uint8_t)l) ? -dr : dr) + 8) < 0.3, "roll leg %d: dz %.2f", l, z - z0[l]);
  }
  // STANCE re-entered from another posture starts at the default height.
  b.stream.h = 280;
  posture(POSTURE_STAND);
  tick(30);
  posture(POSTURE_STANCE);
  tick();
  CHECK(b.stream.h == h);
}

// ---- The geometric balance in STANCE, closed through a four-foot plant ---------------
// The body stands on a board tilted by `slope`. What the IMU reads is the
// board plus the body's attitude relative to it, which the feet make:
// pitch = atan((z_back - z_front) / Lb), roll = atan((z_right - z_left) / W),
// with the commanded feet through a first-order lag (servo, tau 0.15 s) and
// a gain `k` (legs that answer less than the model, or more). Level, the
// sensor reads what the model says it reads in STANCE (spec [[postures]]:
// Kilo's 2.3 deg nose down, 0.5 right up), the reference STANCE holds to.
static const double IMU_P = KILO_POSTURE_STANCE_PITCH_A16 / 16.0, IMU_R = KILO_POSTURE_STANCE_ROLL_A16 / 16.0;
static double run_board(double slope_p, double slope_r, double k, int ticks, bool flip, double* out_r) {
  double fp = 0, fr = 0;
  for (int t = 0; t < ticks; t++) {
    double z[4], x;
    for (int l = 0; l < 4; l++) out_foot(l, &x, &z[l]);
    double cp = std::atan2((z[LEG_LB] + z[LEG_RB] - z[LEG_LF] - z[LEG_RF]) / 2, PARAM(LEG_LB_MM)) / D2R;
    double cr = std::atan2((z[LEG_RF] + z[LEG_RB] - z[LEG_LF] - z[LEG_LB]) / 2, PARAM(LEG_W_MM)) / D2R;
    fp += (cp - fp) / 7.5;
    fr += (cr - fr) / 7.5;
    double mp = slope_p + k * fp + IMU_P, mr = slope_r + k * fr + IMU_R;
    if (flip) mp = -mp;
    in.att.pitch = (int16_t)std::lround(mp * 16);
    in.att.roll = (int16_t)std::lround(mr * 16);
    tick();
  }
  *out_r = in.att.roll / 16.0;
  return in.att.pitch / 16.0;
}

static const uint8_t BAL_KP99[5] = {1, 253, 30, 2, 15};  // Kp 0.99 (the mind's default on Kilo, kernel/src/kernel.cpp), Kd 30 ms

static void test_stance_balance() {
  // (At 0.5x the 10 deg slope would need 20 deg of correction, past the
  // 15 deg clamp.)
  for (double k : {1.0, 0.7, 1.6}) {
    stance(KILO_POSTURE_FLAGS_BALANCE);
    CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
    double r, p = run_board(-10, 10, k, 50, false, &r);  // nose up 10, right up 10
    std::printf("stream: STANCE balance, leg response %.1fx: 10 deg slope -> pitch %+.2f roll %+.2f after 1 s\n", k, p,
                r);
    CHECK(std::fabs(p - IMU_P) <= 3 && std::fabs(r - IMU_R) <= 3);  // H13
    CHECK(b.bal.active && b.stream.geo && !body_balance_held(b));
    // No joint-space corrections: the legs are exactly the IK's.
    int16_t legs[DRIVEN_COUNT];
    stream_joints(b.stream, b.bal.ax[BAL_ROLL].corr, b.bal.ax[BAL_PITCH].corr, legs);
    bool ik_only = true;
    for (int l = 3; l < (int)DRIVEN_COUNT; l++) ik_only = ik_only && b.arb.out[l] == legs[l];
    CHECK(ik_only && b.arb.out[1] == 0);
    p = run_board(-10, 10, k, 200, false, &r);
    CHECKF(std::fabs(p - IMU_P) <= 2.5 && std::fabs(r - IMU_R) <= 2.5, "settled %.2f %.2f", p, r);
    // TELEMETRY: the reference (the pose, 0, on STANCE's attitude), the correction, all four feet.
    const kilo_telemetry_t& m = tlog.back();
    CHECK(m.ref_pitch == KILO_POSTURE_STANCE_PITCH_A16 && m.ref_roll == KILO_POSTURE_STANCE_ROLL_A16 &&
          m.support == 0xF && m.pose_queued == 0);
    CHECKF(m.corr_pitch == b.bal.ax[BAL_PITCH].corr && m.corr_roll == b.bal.ax[BAL_ROLL].corr && m.corr_roll < -64,
           "corr %d %d / %d %d", m.corr_pitch, m.corr_roll, b.bal.ax[BAL_PITCH].corr, b.bal.ax[BAL_ROLL].corr);
  }
  // A flipped sensor runs away to the clamp.
  stance(KILO_POSTURE_FLAGS_BALANCE);
  double r, p = run_board(-10, 0, 1.0, 200, true, &r);
  CHECKF(std::fabs(b.bal.ax[BAL_PITCH].corr) >= 15 * 16 - 1, "flipped: corr %d, pitch %.1f", b.bal.ax[BAL_PITCH].corr,
         p);
  // A commanded pose is the target attitude: on a level floor with pitch
  // +6 deg asked for, the body reads +6 deg, and balance does not fight it.
  stance(KILO_POSTURE_FLAGS_BALANCE);
  CHECK(pose(96, 0, 0, 0) == GOAL_OK);
  p = run_board(0, 0, 1.0, 150, false, &r);
  CHECKF(std::fabs(p - 6 - IMU_P) < 0.3 && b.bal.ax[BAL_PITCH].corr == 0, "pose pitch: %.2f, corr %d", p,
         b.bal.ax[BAL_PITCH].corr);
  CHECK(tlog.back().ref_pitch == 96 + KILO_POSTURE_STANCE_PITCH_A16);
  // Leaving the geometric balance for a joint-space posture zeroes it.
  posture(POSTURE_STAND);
  tick();
  CHECK(!b.stream.geo && b.bal.ax[BAL_PITCH].corr == 0);
  in.att.pitch = in.att.roll = 0;
}

// ---- The queue -------------------------------------------------------------------------
static void test_queue() {
  stance();
  Pose p;
  CHECK(body_mode(b) == KILO_MODE_IDLE && !body_stream_on(b));
  uint16_t n = b.tick;
  // Late (this tick, an earlier one) and too far ahead: dropped, counted,
  // and none of them starts a stream.
  feet(n, p);
  feet((uint16_t)(n - 3), p);
  feet((uint16_t)(n + KILO_POSE_MAX_AHEAD_TICKS + 1), p);
  link_poll();
  CHECK(b.stream.dropped == 3 && !body_stream_on(b) && b.stream.n == 0);
  // (From SIT a dropped first key leaves IDLE's posture alone.)
  posture(POSTURE_SIT);
  feet(n, p);
  link_poll();
  CHECK(arbiter_idle_posture(b.arb) == POSTURE_SIT && b.stream.dropped == 4);
  posture(POSTURE_STANCE);
  tick(30);
  n = b.tick;
  // Out of order, n+1 .. n+5: all queued, in tick order.
  const int order[KILO_POSE_DEPTH] = {3, 1, 5, 2, 4};
  for (int a : order) {
    Pose q = p;
    q.x[0] = a;
    feet((uint16_t)(n + a), q);
  }
  link_poll();
  CHECK(stream_queued(b.stream) == KILO_POSE_DEPTH && b.stream.dropped == 4);
  bool sorted = true;
  for (int i = 0; i < (int)KILO_POSE_DEPTH; i++) sorted = sorted && b.stream.q[i].tick == n + 1 + i;
  CHECK(sorted && body_stream_on(b) && body_mode(b) == KILO_MODE_STREAM && b.stream.state == ST_PLAY);
  // Full: one later than every queued key is dropped; an earlier one makes
  // room (the latest goes); a repeat replaces its tick.
  feet((uint16_t)(n + 7), p);
  link_poll();
  CHECK(b.stream.dropped == 5 && b.stream.q[KILO_POSE_DEPTH - 1].tick == n + 5);
  Pose q = p;
  q.x[0] = 30;
  feet((uint16_t)(n + 2), q);
  link_poll();
  CHECK(stream_queued(b.stream) == KILO_POSE_DEPTH && b.stream.q[1].v[3] == 30 * 4 && b.stream.dropped == 5);
  // Each is reached on its own tick: the STREAM owner takes the legs on n+1.
  tick();
  CHECK(b.tick == n + 1 && b.stream.state == ST_PLAY && b.stream.cur.v[3] == 4 && b.arb.owner[3] == OWN_STREAM);
  CHECK(stream_queued(b.stream) == KILO_POSE_DEPTH - 1 && tlog.back().pose_queued == KILO_POSE_DEPTH - 1);
  tick();
  CHECK(b.stream.cur.v[3] == 30 * 4);
  // A key for the tick just played, or one too far ahead: dropped.
  feet(b.tick, p);
  feet((uint16_t)(b.tick + KILO_POSE_MAX_AHEAD_TICKS + 1), p);
  tick();
  CHECK(b.stream.dropped == 7 && b.stream.cur.v[3] == 3 * 4);
  // STATS through the link.
  other.clear();
  send(KILO_MSG_STATS_REQ, {});
  tick();
  bool stats = false;
  for (const TxFrame& f : other)
    if (f.type == KILO_MSG_STATS) {
      kilo_stats_t st;
      memcpy(&st, f.payload.data(), sizeof st);
      stats = st.pose_dropped == 7 && st.pose_underruns == 0;
    }
  CHECK(stats);
  // A stream is never acked (nor refused while it is right).
  for (const TxFrame& f : other) CHECK(!(f.type == KILO_MSG_ACK && f.payload[1] == KILO_MSG_POSE));
  CHECK(count_ev(EV_GOAL_REFUSED) == 0);
}

// ---- Refusals ----------------------------------------------------------------------------
static void test_refusals() {
  stance();
  Pose p;
  uint16_t n = b.tick;
  // STALE through the link: one GOAL_REFUSED per second however many come.
  for (int t = 0; t < 30; t++) {
    feet((uint16_t)(n + t + 5), p, b.epoch + 1);
    tick();
  }
  // (30 ticks: within one rate-limit second, or across one boundary.)
  int nref = count_ev(EV_GOAL_REFUSED, (KILO_MSG_POSE << 8) | KILO_GOAL_REFUSED_REASON_STALE);
  CHECKF(nref >= 1 && nref <= 2, "%d refusals", nref);
  CHECK(!body_stream_on(b) && b.stream.n == 0);
  // A field out of range: BAD_ARG (and nothing queued). Offsets: flags 3,
  // LF's x 4 and z 6, support 30, pitch 26, roll 28.
  std::vector<uint8_t> m = feet_msg((uint16_t)(b.tick + 3), p);
  CHECK(body_pose(b, m.data()) == GOAL_OK);
  stream_stop(b.stream);
  auto put = [&](int at, int16_t v) { m[at] = (uint8_t)v, m[at + 1] = (uint8_t)(v >> 8); };
  put(6, 59);
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  put(6, 441);
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  put(6, 304), put(4, -481);
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  put(4, 481);
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  put(4, 0), m[30] = 0x20;  // a support bit above TAIL
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG && b.stream.n == 0 && !b.stream.state);
  m[30] = 0x1F;  // the four feet and the tail's tip
  CHECK(body_pose(b, m.data()) == GOAL_OK);
  stream_stop(b.stream);
  m[30] = 0xF, m[3] = 0x80;  // an unknown flag
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  m[3] = KILO_POSE_FLAGS_JOINT_LF, put(4, JOINT_OFF);  // a joint angle may not be left to IDLE
  CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG);
  put(4, 30 * 16), put(6, -2000);  // any other angle passes (the limits clamp it)
  CHECK(body_pose(b, m.data()) == GOAL_OK);
  stream_stop(b.stream);
  m[3] = 0, put(4, 0), put(6, 304);
  // pitch beyond +-90 deg (1440 a16), roll beyond +-30 deg (480): BAD_ARG
  // (in int16 the reference and the balance's residual could otherwise wrap).
  for (int f = 26; f <= 28; f += 2) {
    int16_t lim = f == 26 ? 1440 : 480;
    for (int16_t a : {(int16_t)(lim + 1), (int16_t)-(lim + 1), (int16_t)32767, (int16_t)-32768}) {
      m[f] = (uint8_t)a, m[f + 1] = (uint8_t)(a >> 8);
      CHECK(body_pose(b, m.data()) == GOAL_BAD_ARG && b.stream.n == 0 && !b.stream.state);
    }
    for (int16_t a : {lim, (int16_t)-lim}) {
      m[f] = (uint8_t)a, m[f + 1] = (uint8_t)(a >> 8);
      CHECK(body_pose(b, m.data()) == GOAL_OK);
      stream_stop(b.stream);
    }
    m[f] = m[f + 1] = 0;
  }
  // LOW_BATT, FALLEN, UNCALIBRATED, as SET_POSTURE STAND.
  b.batt.level = BATT_LOW;
  CHECK(body_pose(b, m.data()) == GOAL_LOW_BATT);
  b.batt.level = BATT_OK;
  b.fall.state = FS_FALLEN;
  CHECK(body_pose(b, m.data()) == GOAL_FALLEN);
  b.fall.state = FS_UPRIGHT;
  cfg.state = CFG_DEFAULTED;
  CHECK(body_pose(b, m.data()) == GOAL_UNCALIBRATED);
  cfg.state = CFG_MIGRATED;
  CHECK(b.stream.n == 0 && !b.stream.state);
  // LIMP and CALIB: BUSY (a stream starts from a posture, never from limp).
  posture(POSTURE_LIMP);
  tick();
  CHECK(body_pose(b, m.data()) == GOAL_BUSY);
  posture(POSTURE_CALIB);
  tick(30);
  CHECK(body_pose(b, m.data()) == GOAL_BUSY && !b.stream.state);
  // From SIT: the first key of feet makes IDLE's posture STANCE (STAND's
  // head, the default height); the stream takes the legs from where they
  // are on the next tick.
  posture(POSTURE_SIT);
  tick(30);
  b.stream.h = 250;
  feet((uint16_t)(b.tick + 3), p);
  tick();
  CHECK(arbiter_idle_posture(b.arb) == POSTURE_STANCE && b.stream.h == 304 && b.stream.state == ST_PLAY);
  CHECK(b.arb.owner[3] == OWN_STREAM && tlog.back().mode == KILO_MODE_STREAM &&
        (tlog.back().owners & 0xF) == KILO_OWNER_STREAM && (tlog.back().flags & KILO_TELEMETRY_FLAGS_STREAM));
  // A stream of joint angles leaves IDLE's posture alone.
  posture(POSTURE_SIT);
  tick(30);
  Pose j;
  j.flags = 0x0F;
  for (int l = 0; l < 4; l++) j.sh[l] = posture_angle(POSTURE_SIT, (uint8_t)(3 + l)) / 16.0, j.kn[l] = posture_angle(POSTURE_SIT, (uint8_t)(7 + l)) / 16.0;
  feet((uint16_t)(b.tick + 3), j);
  tick();
  CHECK(arbiter_idle_posture(b.arb) == POSTURE_SIT && b.stream.state == ST_PLAY && b.arb.owner[3] == OWN_STREAM);
}

// ---- Playing ------------------------------------------------------------------------------
// A stream whose sender is `lookahead` ticks ahead, as the mind is: before
// tick N + 1 plays it sends N + 1 + lookahead, so after each tick
// `lookahead` ticks wait in the queue.
struct Sender {
  uint16_t t0;  // the first tick of the plan
  int lookahead = KILO_POSE_LOOKAHEAD_TICKS;
};
static Sender start_stream(const Pose& p) {
  Sender st;
  st.t0 = (uint16_t)(b.tick + 1);
  for (int a = 0; a < st.lookahead; a++) feet((uint16_t)(st.t0 + a), p);
  return st;
}
// Send the pose the sender owes, then tick.
static void stream_tick(const Sender& st, const Pose& p) {
  feet((uint16_t)(b.tick + 1 + st.lookahead), p);
  tick();
  (void)st;
}

static void test_play() {
  stance();
  Pose p;
  Sender st = start_stream(p);
  for (int t = 0; t < 30; t++) stream_tick(st, p);
  CHECK(at_pose(p) && body_mode(b) == KILO_MODE_STREAM && b.arb.owner[3] == OWN_STREAM);
  CHECK(tlog.back().pose_queued == KILO_POSE_LOOKAHEAD_TICKS && tlog.back().support == 0xF);
  // A new pose: the IK of it (after the crossfade and slew).
  Pose q;
  q.x[LEG_LF] = 20, q.x[LEG_RB] = -15, q.z[LEG_RF] = 60, q.z[LEG_LB] = 90, q.sup = 0xD;  // RF lifted
  for (int t = 0; t < 30; t++) stream_tick(st, q);
  CHECK(at_pose(q) && tlog.back().support == 0xD && (b.stream.cur.v[7 + LEG_RF] / 4) == 60);
  // A lost key: the pose moves toward the next one, no event.
  Pose r = q;
  r.x[LEG_LF] = 25;
  feet((uint16_t)(b.tick + 1 + st.lookahead), r);  // on time
  tick();
  int16_t prev[DRIVEN_COUNT];
  for (int t = 0; t < 4; t++) {
    memcpy(prev, b.arb.out, sizeof prev);
    if (t == 0)
      tick();  // (the sender skips one: the tick it should have sent is missing later)
    else
      stream_tick(st, r);
  }
  // Every tick from here on is r; the gap moved toward it, no event.
  CHECK(count_ev(EV_POSE_UNDERRUN) == 0 && b.stream.state == ST_PLAY);
  for (int t = 0; t < 30; t++) stream_tick(st, r);
  CHECK(at_pose(r));
  // A wild pose: every foot 60 mm forward at once. The safety slew paces
  // it: never more than SLEW_MAX_A16 per tick.
  Pose w = r;
  for (int l = 0; l < 4; l++) w.x[l] = 60, w.z[l] = 50;
  double worst = 0;
  for (int t = 0; t < 40; t++) {
    memcpy(prev, b.arb.out, sizeof prev);
    stream_tick(st, w);
    worst = std::fmax(worst, max_step(prev));
  }
  CHECKF(worst <= PARAM(SLEW_MAX_A16) / 16.0 + 1e-9, "step %.2f deg", worst);
  CHECK(worst > 5);  // it was the slew that paced it
  std::printf("stream: a 60 mm jump of every foot: largest joint step %.2f deg/tick (the safety slew %.1f)\n", worst,
              PARAM(SLEW_MAX_A16) / 16.0);
}

// ---- Underrun: the hold, the settle, GAIT_STOPPED 1 ------------------------------------
static void test_underrun() {
  stance();
  Pose p;
  p.z[LEG_LB] = 61, p.x[LEG_LB] = -10, p.sup = 0x7;  // LB lifted 15 mm
  Sender st = start_stream(p);
  for (int t = 0; t < 40; t++) stream_tick(st, p);
  CHECK(at_pose(p));
  // The sender stops: the queued ticks play, then the queue is dry. (The
  // last POSE was handled before the last tick: at b.tick - 1.)
  uint16_t last_rx = (uint16_t)(b.tick - 1);
  int16_t held[DRIVEN_COUNT];
  int t = 0;
  while (count_ev(EV_POSE_UNDERRUN) == 0 && t++ < 20) tick();
  CHECK(t == KILO_POSE_LOOKAHEAD_TICKS + 1);  // the five queued ticks, then the first dry one
  CHECK(count_ev(EV_POSE_UNDERRUN, (int16_t)(b.tick - last_rx)) == 1);
  CHECK(b.stream.underruns == 1 && b.stream.state == ST_HOLD);
  memcpy(held, b.arb.out, sizeof held);
  for (int i = 1; i < (int)KILO_POSE_HOLD_TICKS; i++) {
    tick();
    CHECK(memcmp(held, b.arb.out, sizeof held) == 0 && b.stream.state == ST_HOLD);
  }
  // The settle: LB goes down at its x, 2 mm per tick, to the ground (the
  // other three feet's depth); then IDLE STANCE, GAIT_STOPPED 1.
  tick();
  CHECK(b.stream.state == ST_SETTLE && b.stream.cur.v[7 + LEG_LB] == 63 * 4 && b.stream.cur.v[3 + LEG_LB] == -10 * 4);
  double x0, z0, x, z;
  out_foot(LEG_LB, &x0, &z0);
  int n = 1;
  while (count_ev(EV_STREAM_STOPPED) == 0 && n++ < 30) {
    tick();
    out_foot(LEG_LB, &x, &z);
    CHECK(std::fabs(x - x0) < 0.5);
  }
  std::printf("stream: underrun: POSE_UNDERRUN %d ticks after the last POSE, held %d ticks, settled in %d ticks\n",
              KILO_POSE_LOOKAHEAD_TICKS + 1, KILO_POSE_HOLD_TICKS, n);
  CHECK(n == 8);  // 61 -> 76 mm at 2 mm per tick, the last step on the 8th
  CHECK(count_ev(EV_STREAM_STOPPED, 1) == 1 && count_ev(EV_STREAM_STOPPED, 0) == 0);
  CHECK(body_mode(b) == KILO_MODE_IDLE && arbiter_idle_posture(b.arb) == POSTURE_STANCE && !body_stream_on(b));
  tick(30);
  CHECK(b.arb.owner[3] == OWN_IDLE && tlog.back().pose_queued == 0 && tlog.back().support == 0xF);
  // A POSE during the hold: the stream goes on (no STREAM_STOPPED).
  stance();
  st = start_stream(p);
  for (int i = 0; i < 20; i++) stream_tick(st, p);
  while (b.stream.state != ST_HOLD) tick();
  tick(2);
  feet((uint16_t)(b.tick + 2), p);
  tick(2);
  CHECK(b.stream.state == ST_PLAY && count_ev(EV_POSE_UNDERRUN) == 1);
  tick(KILO_POSE_HOLD_TICKS + 12);
  CHECK(count_ev(EV_POSE_UNDERRUN) == 2 && count_ev(EV_STREAM_STOPPED, 1) == 1);
}

// The settle on a leaning body: the lifted foot goes to the plane through
// the three support feet at its x, not to their mean depth; on two support
// feet (no plane) to their mean.
static double plane_z(const Pose& p, const int abc[3], int leg) {
  double lb = PARAM(LEG_LB_MM), w = PARAM(LEG_W_MM), X[4], Y[4], Z[4];
  int idx[4] = {abc[0], abc[1], abc[2], leg};
  for (int k = 0; k < 4; k++) {
    int l = idx[k];
    X[k] = (leg_front((uint8_t)l) ? lb / 2 : -lb / 2) + p.x[l];
    Y[k] = leg_left((uint8_t)l) ? -w / 2 : w / 2;
    Z[k] = p.z[l];
  }
  double ux = X[1] - X[0], uy = Y[1] - Y[0], vx = X[2] - X[0], vy = Y[2] - Y[0];
  double wx = X[3] - X[0], wy = Y[3] - Y[0], d = ux * vy - uy * vx;
  return Z[0] + ((wx * vy - wy * vx) * (Z[1] - Z[0]) + (ux * wy - uy * wx) * (Z[2] - Z[0])) / d;
}
// Stream p, stop, run to GAIT_STOPPED 1 (lb: LEG_LB_MM, 0 = the default).
// The settle's ticks.
static int settle_run(const Pose& p, int16_t lb = 0) {
  stance();
  if (lb) g_param[KILO_PARAM_LEG_LB_MM] = lb;
  Sender st = start_stream(p);
  for (int t = 0; t < 40; t++) stream_tick(st, p);
  int n = 0;
  while (count_ev(EV_STREAM_STOPPED) == 0 && n++ < 60) tick();
  CHECK(count_ev(EV_STREAM_STOPPED, 1) == 1 && b.stream.support == 0xF);
  return n;
}
static void test_settle_plane() {
  // The walk's lean (6 deg pitch, 14 deg roll): support depths
  // z = 70 + tan(6) X - tan(14) Y (X forward, Y right of the body's centre).
  double lb = PARAM(LEG_LB_MM), w = PARAM(LEG_W_MM);
  Pose p;
  p.pitch = 6, p.roll = 14;
  for (int l = 0; l < 4; l++) {
    p.x[l] = leg_front((uint8_t)l) ? 20 : -20;
    double X = (leg_front((uint8_t)l) ? lb / 2 : -lb / 2) + p.x[l], Y = leg_left((uint8_t)l) ? -w / 2 : w / 2;
    p.z[l] = std::round(70 + std::tan(6 * D2R) * X - std::tan(14 * D2R) * Y);
  }
  Pose q0 = p;  // all four on the plane
  p.z[LEG_LF] = 66, p.sup = 0xE;  // LF lifted, 20 mm above the floor
  int abc[3] = {LEG_RF, LEG_RB, LEG_LB};
  double want = plane_z(p, abc, LEG_LF), mean = (p.z[LEG_RF] + p.z[LEG_RB] + p.z[LEG_LB]) / 3;
  settle_run(p);
  int got = b.stream.cur.v[7 + LEG_LF] / 4;
  std::printf("stream: settle on a leaning body: LF at %d mm (the support plane %.2f, their mean %.2f)\n", got, want,
              mean);
  CHECKF(std::fabs(got - want) <= 0.5, "LF settled at %d, plane %.2f", got, want);
  CHECK(std::fabs(want - mean) > 10);  // the mean would have left it ~20 mm off the floor
  CHECK((b.stream.cur.v[3 + LEG_LF] / 4) == 20);
  // Each leg lifted in turn: on the plane of the other three.
  for (int lift = 0; lift < 4; lift++) {
    Pose q = q0;
    q.z[lift] = 60, q.sup = (uint8_t)(0xF & ~(1u << lift));
    int sup[3], k = 0;
    for (int l = 0; l < 4; l++)
      if (l != lift) sup[k++] = l;
    double wz = plane_z(q, sup, lift);
    settle_run(q);
    int g = b.stream.cur.v[7 + lift] / 4;
    CHECKF(std::fabs(g - wz) <= 0.5 && std::fabs(g - q0.z[lift]) <= 1, "leg %d settled at %d, plane %.2f", lift, g,
           wz);
  }
  // Two support feet (a diagonal) define no plane: their mean depth.
  Pose d = q0;
  d.z[LEG_LF] = 60, d.z[LEG_RB] = 60, d.sup = 0xA;  // RF, LB down
  settle_run(d);
  int m2 = (int)std::lround((d.z[LEG_RF] + d.z[LEG_LB]) / 2);
  CHECK((b.stream.cur.v[7 + LEG_LF] / 4) == m2 && (b.stream.cur.v[7 + LEG_RB] / 4) == m2);
  // Three support feet on no plane: with Lb = 80 mm, RF 40 mm back and RB
  // 40 mm forward stand on the same spot (D = 0): their mean.
  Pose c;
  c.x[LEG_RF] = -40, c.x[LEG_RB] = 40, c.x[LEG_LB] = 40;
  c.z[LEG_RF] = 70, c.z[LEG_RB] = 80, c.z[LEG_LB] = 70, c.z[LEG_LF] = 60, c.sup = 0xE;
  settle_run(c, 80);
  CHECK((b.stream.cur.v[7 + LEG_LF] / 4) == 73);
  // A thin triangle (RB 1 mm further forward): the plane is steep, the
  // quotient is capped and the depth kept in 30..95 mm.
  c.x[LEG_RB] = 41;
  settle_run(c, 80);
  CHECK((b.stream.cur.v[7 + LEG_LF] / 4) == 95);
  c.z[LEG_RB] = 60;
  settle_run(c, 80);
  CHECK((b.stream.cur.v[7 + LEG_LF] / 4) == 30);
}

// ---- The end: a posture, an epoch bump, a reflex ------------------------------------------
static void test_end() {
  Pose p;
  // SET_POSTURE: STREAM_STOPPED 0, IDLE takes the legs (STAND) from where they are.
  stance();
  Sender st = start_stream(p);
  for (int t = 0; t < 20; t++) stream_tick(st, p);
  posture(POSTURE_STAND);
  tick();
  CHECK(count_ev(EV_STREAM_STOPPED, 0) == 1 && !body_stream_on(b) && b.stream.n == 0);
  CHECK(body_mode(b) == KILO_MODE_IDLE && arbiter_idle_posture(b.arb) == POSTURE_STAND);
  tick(40);
  CHECK(b.arb.owner[3] == OWN_IDLE && b.arb.out[3] == posture_angle(POSTURE_STAND, 3));
  // A fall (an epoch bump): STREAM_STOPPED 0 with the new epoch, the old
  // epoch's POSE refused.
  stance();
  st = start_stream(p);
  for (int t = 0; t < 20; t++) stream_tick(st, p);
  uint8_t e0 = b.epoch;
  in.att.roll = 80 * 16;
  for (int t = 0; t < 8; t++) {  // the mind keeps sending with the epoch it knows
    feet((uint16_t)(b.tick + 1 + st.lookahead), p, e0);
    tick();
  }
  CHECK(count_ev(EV_FELL) == 1 && b.epoch == (uint8_t)(e0 + 1));
  bool ep = false;
  for (const Ev& e : evlog) ep = ep || (e.code == EV_STREAM_STOPPED && e.arg == 0 && e.epoch == e0 + 1);
  CHECK(ep && count_ev(EV_STREAM_STOPPED) == 1 && !body_stream_on(b));
  CHECK(count_ev(EV_GOAL_REFUSED, (KILO_MSG_POSE << 8) | KILO_GOAL_REFUSED_REASON_STALE) == 1);
  in.att.roll = 0;
  // The link watchdog's stop (an epoch bump) while a stream holds: no frame
  // for 500 ms; the stream underran and settled first.
  stance();
  st = start_stream(p);
  for (int t = 0; t < 20; t++) stream_tick(st, p);
  heartbeat = false;
  tick(KILO_PARAM_WD_STOP_MS_DEFAULT / 20 + 5);
  CHECK(count_ev(EV_STREAM_STOPPED, 1) == 1 && count_ev(EV_WATCHDOG) == 1 && count_ev(EV_STREAM_STOPPED) == 1);
  // A reflex (low battery: an epoch bump and REST) ends it with arg 0.
  stance();
  st = start_stream(p);
  for (int t = 0; t < 20; t++) stream_tick(st, p);
  b.arb.reflex_active = 1;
  b.arb.reflex.posture = POSTURE_HOLD;
  stream_tick(st, p);
  CHECK(count_ev(EV_STREAM_STOPPED, 0) == 1 && !body_stream_on(b));
  b.arb.reflex_active = 0;
}

// ---- Keys far apart ---------------------------------------------------------------------
// One key 40 ticks ahead: the legs reach it exactly on its tick, in a
// straight line (in joint space for the first key of a stream: it starts
// from the joints' outputs), or along a cosine (EASE: slow at both ends).
// Then keys between feet far apart: x moves the same each tick.
static void test_sparse() {
  for (int eased = 0; eased <= 1; eased++) {
    stance();
    int16_t from = b.arb.out[3];
    Pose p;
    p.x[LEG_LF] = 20;
    p.flags = eased ? KILO_POSE_FLAGS_EASE : 0;
    int16_t want_sh, want_kn;
    ik_leg(LEG_LF, 80, 304, &want_sh, &want_kn);
    uint16_t t = (uint16_t)(b.tick + 40);
    feet(t, p);
    std::vector<int16_t> sh;
    for (int i = 0; i < 40; i++) {
      tick();
      sh.push_back(b.arb.out[3]);
    }
    CHECKF(b.tick == t && b.arb.out[3] == want_sh && b.arb.out[7] == want_kn, "eased %d: %d %d, want %d %d", eased,
           b.arb.out[3], b.arb.out[7], want_sh, want_kn);
    CHECK(stream_feet(b.stream) && b.stream.n == 0);
    double first = std::fabs(sh[0] - from), mid = std::fabs(sh[20] - sh[19]), d = std::fabs(want_sh - from);
    std::printf("stream: one key 40 ticks ahead (%s): the first tick moves %.2f deg, the middle one %.2f, of %.1f\n",
                eased ? "cosine" : "straight", first / 16, mid / 16, d / 16);
    if (eased)
      CHECK(first < d / 40 / 4 && mid > d / 40 * 1.3);
    else
      CHECK(std::fabs(first - d / 40) <= 2 && std::fabs(mid - d / 40) <= 2);
    // Then two keys 20 ticks apart, all feet: x itself moves 1 mm a tick.
    if (eased) continue;
    Pose q = p;
    q.x[LEG_LF] = 0;
    feet((uint16_t)(b.tick + 20), q);
    tick(10);
    CHECK(b.stream.cur.v[3] == 40);  // halfway, 10 mm in q2
    tick(10);
    CHECK(b.stream.cur.v[3] == 0 && at_pose(q));
    // Nothing more: hold (no foot up: nothing to settle), then the stream
    // of feet ends in STANCE.
    tick(KILO_POSE_HOLD_TICKS + 2);
    CHECK(count_ev(EV_POSE_UNDERRUN) == 1 && count_ev(EV_STREAM_STOPPED, 1) == 1 && !body_stream_on(b));
  }
}

// ---- Joint angles, the head, the joint-space balance, limits --------------------------------
// A trick's first key from SIT (26 deg nose up), joint angles on four feet and the model's attitude:
// the reference starts there, not at level, so the joint-space correction does not run toward level.
static void test_the_reference_starts_at_the_first_key() {
  posture(POSTURE_SIT);
  tick(40);
  in.att.pitch = (int16_t)(-26 * 16);
  in.att.roll = 8;
  tick(20);
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  Pose j;
  j.flags = 0x0F;
  for (int l = 0; l < 4; l++)
    j.sh[l] = posture_angle(POSTURE_SIT, (uint8_t)(3 + l)) / 16.0, j.kn[l] = posture_angle(POSTURE_SIT, (uint8_t)(7 + l)) / 16.0;
  j.pitch = -20, j.roll = 0.5;  // the key's end: where the move takes him
  feet((uint16_t)(b.tick + 40), j);
  tick();
  // from where he is: SIT's attitude by the model, on toward the key's
  CHECKF(std::abs(b.stream.cur.pitch - posture_pitch(POSTURE_SIT)) <= 4 && std::abs(b.stream.cur.roll - 8) <= 1,
         "the reference starts at %d %d", b.stream.cur.pitch, b.stream.cur.roll);
  in.att.pitch = (int16_t)(-20 * 16);  // he went where the model said
  tick(60);
  CHECKF(std::abs(b.bal.ax[BAL_PITCH].corr) < 16 && tlog.back().ref_pitch == -20 * 16, "corr %d ref %d",
         b.bal.ax[BAL_PITCH].corr, tlog.back().ref_pitch);
  in.att.pitch = in.att.roll = 0;
}

static void test_joints() {
  // The original's SIT's legs as joint angles (its hind shoulders -90, past their -80 limit), the pan
  // driven: reached on the key's tick, tail and tilt left to IDLE (STANCE: STAND's 0).
  stance();
  Pose j;
  j.flags = 0x0F;
  for (int l = 0; l < 4; l++)
    j.sh[l] = posture_angle(POSTURE_SIT, (uint8_t)(3 + l)) / 16.0, j.kn[l] = posture_angle(POSTURE_SIT, (uint8_t)(7 + l)) / 16.0;
  j.sh[LEG_RB] = j.sh[LEG_LB] = -90;
  j.head[0] = 25;
  feet((uint16_t)(b.tick + 30), j);
  tick(30);
  bool sit = true;
  for (uint8_t k = 3; k < DRIVEN_COUNT; k++)
    sit = sit && b.arb.out[k] == joint_clamp(joint_id(k), posture_angle(POSTURE_SIT, k));
  CHECK(sit && b.arb.out[0] == 25 * 16 && b.arb.out[2] == 0 && b.arb.owner[0] == OWN_STREAM &&
        b.arb.owner[2] == OWN_IDLE);
  // The back shoulders asked for -90, below their -80 limit: TELEMETRY
  // limited says so (RB, LB).
  CHECK((tlog.back().limited & 0xF) == (KILO_LIMITED_FLAGS_RB | KILO_LIMITED_FLAGS_LB));
  // The last key reached with joint-angle legs: held, never settled or ended.
  tick(KILO_POSE_HOLD_TICKS + 40);
  CHECK(body_stream_on(b) && b.stream.state == ST_SETTLE && count_ev(EV_STREAM_STOPPED) == 0 && sit);
  // Back to four feet: the legs move in joint space to the feet's IK, and
  // the leg is a foot again on the key's tick.
  Pose f;
  feet((uint16_t)(b.tick + 25), f);
  tick(12);
  CHECK(b.stream.cur.flags == 0x0F);
  tick(13);
  CHECK(at_pose(f) && stream_feet(b.stream) && b.stream.cur.flags == 0);
  // A posture ends it over its ticks (from where the stream left the joints,
  // even when IDLE already had that posture): SIT over 50 ticks from STANCE.
  feet((uint16_t)(b.tick + 3), j);
  tick(3);
  posture(POSTURE_STANCE, 0, 50);
  tick();
  CHECK(!body_stream_on(b) && arbiter_idle_moving(b.arb) && b.arb.idle.n == 50);
  // The joint-space balance: on four feet (the keys' support) the correction
  // acts toward the key's attitude (a steady 6 deg roll read: it builds); with
  // nothing on the floor that can push (support 0) it decays.
  stance(KILO_POSTURE_FLAGS_BALANCE);
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  Pose s = j;
  s.head[0] = NAN;
  for (int l = 0; l < 4; l++) s.sh[l] = posture_angle(POSTURE_STAND, (uint8_t)(3 + l)) / 16.0, s.kn[l] = posture_angle(POSTURE_STAND, (uint8_t)(7 + l)) / 16.0;
  s.flags = 0x0F;
  in.att.roll = 6 * 16;
  feet((uint16_t)(b.tick + 10), s);
  tick(60);
  int16_t c = b.bal.ax[BAL_ROLL].corr;
  CHECKF(b.bal.active && c < -32 && !b.stream.geo, "joint-space corr %d", c);
  CHECK(b.arb.out[3] == joint_clamp(joint_id(3), (int16_t)(posture_angle(POSTURE_STAND, 3) + balance_joint(b.bal, 3))));
  CHECK(tlog.back().ref_roll == 0 && tlog.back().corr_roll == c);
  // On three feet (the left hind one up) the correction is held as it is, neither grown nor decayed: through
  // the feet he would pivot on it would push him further over.
  s.sup = 0x07;
  feet((uint16_t)(b.tick + 3), s);
  tick(60);
  CHECK(b.bal.ax[BAL_ROLL].corr == c && stream_balance(b.stream) == BAL_HOLD);
  s.sup = 0x0F;
  feet((uint16_t)(b.tick + 3), s);
  tick(3);
  s.sup = 0;
  feet((uint16_t)(b.tick + 3), s);
  tick(80);
  CHECK(b.bal.ax[BAL_ROLL].corr == 0 && !b.bal.active);
  in.att.roll = 0;
}

// ---- The end of a servo's travel ------------------------------------------------------------
// Kilo's left hind shoulder (joint 11, servo zero 82 in his EEPROM, a2p
// 10.963, b 600) ends its pulse range at 91.375 deg: the get-up's throw
// mirrored asks it for 97 and it stops there. Within the joint limits (-80..100) and the
// slew, so only the pulse clamp cuts it: TELEMETRY limited says LB while it
// is cut, and one EVENT JOINT_TRAVEL per run says joint 11, 5.625 deg (22
// quarter degrees). At 90 nothing is cut.
static void test_travel() {
  stance();
  cfg.img.cal.zero_a16[11] = 82 * 16;
  for (uint8_t id = 0; id < 16; id++) cfg.img.cal.a2p[id] = 10963;
  cfg.img.cal.b_offset_counts = 600;
  int16_t cut = 0;
  CHECK(joint_counts(cfg.img.cal, 11, 91 * 16, &cut) < 2500 && cut == 0);
  CHECK(joint_counts(cfg.img.cal, 11, 97 * 16, &cut) == 2500 && cut == 90);
  CHECK(joint_counts(cfg.img.cal, 11, -80 * 16, &cut) > 500 && cut == 0);
  Pose j;
  j.flags = 0x0F;
  for (int l = 0; l < 4; l++) j.sh[l] = 30, j.kn[l] = -30;
  auto travel_events = [] {
    int n = 0;
    for (const Ev& e : evlog) n += e.code == KILO_EVENT_JOINT_TRAVEL;
    return n;
  };
  j.sh[3] = 90;
  feet((uint16_t)(b.tick + 20), j);
  tick(30);
  CHECK(b.arb.out[6] == 90 * 16 && (tlog.back().limited & KILO_LIMITED_FLAGS_LB) == 0 && travel_events() == 0);
  j.sh[3] = 97;
  feet((uint16_t)(b.tick + 3), j);
  tick(2);
  size_t mark = evlog.size();
  tick(40);
  // the stream's output is the asked angle; the servo stops at its end
  CHECK(b.arb.out[6] == 97 * 16 && counts[joint_channel(11)] == 2500);
  CHECK((tlog.back().limited & 0xF) == KILO_LIMITED_FLAGS_LB);
  CHECKF(travel_events() == 1, "%d JOINT_TRAVEL", travel_events());
  for (size_t i = mark; i < evlog.size(); i++) {
    const Ev& e = evlog[i];
    if (e.code != KILO_EVENT_JOINT_TRAVEL) continue;
    uint16_t a = (uint16_t)e.arg;
    int16_t q = (int16_t)(int16_t)(a << 4) >> 4;
    CHECKF((a >> 12) == 11 && q == 22, "arg %04x", a);
  }
  // back within it: told, nothing more; a second run past it is told again
  j.sh[3] = 90;
  feet((uint16_t)(b.tick + 3), j);
  tick(10);
  CHECK((tlog.back().limited & KILO_LIMITED_FLAGS_LB) == 0 && travel_events() == 1);
  j.sh[3] = 97;
  feet((uint16_t)(b.tick + 3), j);
  tick(10);
  CHECK(travel_events() == 2);
}

// ---- The correction's shares --------------------------------------------------------------
// With the balance on and the body reading a steady 6 deg of roll, the
// correction builds on four feet. Then LB's support bit clears (the same
// pose otherwise): the correction is held, and LB lets go of its share a
// quarter per tick; the other three keep theirs. Back down: it takes it back
// the same way.
static void test_shares() {
  stance(KILO_POSTURE_FLAGS_BALANCE);
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  in.att.roll = 6 * 16;
  Pose p;
  Sender st = start_stream(p);
  for (int t = 0; t < 60; t++) stream_tick(st, p);
  int16_t c = b.bal.ax[BAL_ROLL].corr;
  CHECKF(c < -40, "corr %d", c);  // -Kp (6 - 2) with the IK's own effect taken out: the body reads 6 whatever
  double z0[4], x;
  for (int l = 0; l < 4; l++) out_foot(l, &x, &z0[l]);
  Pose q = p;
  q.sup = 0x7;  // LB "up" (same z: only the bit)
  // The ticks already queued play first; then q.
  for (int t = 0; t < (int)KILO_POSE_LOOKAHEAD_TICKS; t++) stream_tick(st, q);
  // LB, a left leg, carried -(W/2) sin(corr) (corr < 0: longer); it gives that back.
  double term = PARAM(LEG_W_MM) / 2.0 * std::sin(c / 16.0 * D2R);
  double prev = z0[LEG_LB], steps[6];
  for (int t = 0; t < 6; t++) {
    stream_tick(st, q);
    double z;
    out_foot(LEG_LB, &x, &z);
    steps[t] = z - prev;
    prev = z;
  }
  CHECK(b.bal.ax[BAL_ROLL].corr == c && body_balance_held(b));
  // (0.3 mm: the share is applied in q2, 0.25 mm, and the IK rounds)
  for (int t = 0; t < 4; t++) CHECKF(std::fabs(steps[t] - term / 4) < 0.3, "step %d: %.2f of %.2f", t, steps[t], term);
  CHECK(std::fabs(steps[4]) < 0.05 && std::fabs(steps[5]) < 0.05);
  double z;
  for (int l = 0; l < 3; l++) {
    out_foot(l, &x, &z);
    CHECKF(std::fabs(z - z0[l]) < 0.05, "leg %d moved %.2f", l, z - z0[l]);
  }
  in.att.roll = 0;
}

// ---- TELEMETRY at 50 Hz with FEET at 50 Hz ------------------------------------------------
// The TX ring drains as the UART does at 250 kbaud: 500 B per 20 ms tick
// (the fake's ring is 95 B, as the firmware's 96 B).
static void test_budget() {
  stance(KILO_POSTURE_FLAGS_BALANCE);
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  send(KILO_MSG_SET_STREAM, {1, 0, 0});
  tick();
  g_lh.drain = 0;
  size_t t0 = tlog.size(), rx0 = 0;
  Pose p;
  p.roll = -3;
  p.pitch = 1.5;
  Sender st = start_stream(p);
  int frames = 0;
  for (int t = 0; t < 200; t++) {
    g_lh.ring_used = std::max(0, g_lh.ring_used - 500);
    size_t before = g_lh.tx.size();
    rx0 += KILO_POSE_LEN + KILO_FRAME_OVERHEAD;
    stream_tick(st, p);
    frames += (int)(g_lh.tx.size() - before);
  }
  g_lh.drain = 1000;
  size_t n = tlog.size() - t0;
  const kilo_telemetry_t& m = tlog.back();
  std::printf("stream: 4 s of POSE and TELEMETRY at 50 Hz: %zu TELEMETRY, body->Pi %d B (%.0f B/s of 25000), Pi->body "
              "%zu B (%.0f B/s)\n",
              n, frames, frames / 4.0, rx0, rx0 / 4.0);
  CHECK(n == 200 && link_counters().tx_dropped == 0 && count_ev(EV_TX_DROPPED) == 0);
  CHECK(m.mode == KILO_MODE_STREAM && m.pose_queued == KILO_POSE_LOOKAHEAD_TICKS && m.support == 0xF);
  CHECK(m.ref_pitch == 24 && m.ref_roll == -48);  // the POSE prediction (the body pose is 0)
  CHECK((m.flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE) && !(m.flags & KILO_TELEMETRY_FLAGS_BALANCE_HELD));
  // On two support feet: held, the reference still reported.
  p.sup = 0x5;
  for (int t = 0; t < 8; t++) stream_tick(st, p);
  CHECK((tlog.back().flags & KILO_TELEMETRY_FLAGS_BALANCE_HELD) && tlog.back().support == 0x5 &&
        tlog.back().ref_roll == -48);
  // Balance off: no reference, the correction decays to 0.
  CHECK(body_goal_balance(b, (const uint8_t[]){0, 253, 30, 2, 15}) == GOAL_OK);
  posture(POSTURE_LIMP);
  tick(60);
  CHECK(tlog.back().ref_roll == 0 && tlog.back().corr_roll == 0 && tlog.back().support == 0 &&
        tlog.back().mode == KILO_MODE_LIMP);
}

// ---- The tipping plant -----------------------------------------------------------------
static TipPlant plant;
// One tick: the plant answers the last tick's outputs, the IMU reads it,
// then run_tick.
static void plant_tick() {
  plant.step(b.arb.out);
  in.att.pitch = (int16_t)std::lround(plant.pitch * 16);
  in.att.roll = (int16_t)std::lround(plant.roll * 16);
  in.att.rate_pitch = (int16_t)std::lround(plant.rate_pitch * 16);
  in.att.rate_roll = (int16_t)std::lround(plant.rate_roll * 16);
  in.att.gz = (int16_t)std::lround(16384 * std::cos(plant.pitch * D2R) * std::cos(plant.roll * D2R));
  tick();
}

// The joint angles (canonical, a16) of a pose, for the plant alone.
static void pose_out(const Pose& p, int16_t out[DRIVEN_COUNT]) {
  for (uint8_t k = 0; k < DRIVEN_COUNT; k++) out[k] = 0;
  for (int l = 0; l < 4; l++)
    ik_leg((uint8_t)l, (int16_t)std::lround(p.x[l] * 4), (int16_t)std::lround(p.z[l] * 4), &out[3 + l], &out[7 + l]);
}

// The plant's time constant: three feet with the mass 3 mm outside their
// triangle (LB lifted 41 mm, the mass moved toward it): the tilt from 2 to
// 30 deg.
static void test_plant_tip() {
  reset();
  Pose p;
  p.z[LEG_LB] = 35;
  int16_t out[DRIVEN_COUNT];
  pose_out(p, out);
  plant = TipPlant();
  // The mass toward LB, 3 mm past the LF-RB diagonal.
  double diag = std::hypot(PARAM(LEG_LB_MM), PARAM(LEG_W_MM));
  plant.com_x = -3 * PARAM(LEG_W_MM) / diag, plant.com_y = 3 * PARAM(LEG_LB_MM) / diag;
  plant.init(out);
  int t2 = -1, t30 = -1;
  for (int t = 0; t < 50 && t30 < 0; t++) {
    plant.step(out);
    double tilt = plant.tilt();
    if (t2 < 0 && tilt >= 2) t2 = t;
    if (tilt >= 30) t30 = t;
  }
  std::printf("stream: tipping plant: three feet, the mass 3 mm outside: 2 to 30 deg in %d ms (roll %+.1f pitch %+.1f; "
              "the floor 2026-10-14: about 30 deg in 0.2 s)\n",
              (t30 - t2) * 20, plant.roll, plant.pitch);
  CHECK(t2 >= 0 && t30 > t2 && (t30 - t2) * 20 >= 160 && (t30 - t2) * 20 <= 300);
  CHECK(plant.roll > 0 && plant.pitch < 0);  // toward LB: left side down (+roll: right side up), nose up
  // On four feet the same mass offset rests: level, no tip.
  plant = TipPlant();
  plant.com_x = -3, plant.com_y = 3;
  pose_out(Pose(), out);
  plant.init(out);
  for (int t = 0; t < 25; t++) plant.step(out);
  CHECK(plant.tips == 0 && std::fabs(plant.roll) < 1e-6 && std::fabs(plant.pitch) < 1e-6);
}

// A static walk planned the way the mind is to plan it: the legs
// swing one at a time in the lateral sequence LB, LF, RB, RF (each 19
// ticks, 0.38 s), stride S, step height 15 mm, over a 2.4 s cycle; before
// the two left legs swing the body rolls right by A (the mass ~13 mm right
// at A = 10 deg, inside the triangles of the three feet left), and before
// the two right legs left by A. The roll is made with the leg lengths (no
// sideways leg on this cat); the predicted attitude is the planned roll
// through the servo lag (tau 0.15 s), the support bits the feet not in
// their swing. A = 0: the same steps with no body shift.
struct Walk {
  double A = 10, S = 20, step = 15, H = 76;
  int T = 120, sw = 19;
};
static const int SW_START[4] = {40, 100, 80, 20};  // LF RF RB LB: in-cycle tick of each lift-off
static double walk_roll(const Walk& w, int k) {
  auto blend = [](double a, double c, double u) { return a + (c - a) * (1 - std::cos(M_PI * u)) / 2; };
  int c = k % w.T;
  if (c < 20) return blend(k < w.T ? 0 : w.A, -w.A, c / 20.0);
  if (c < 60) return -w.A;
  if (c < 80) return blend(-w.A, w.A, (c - 60) / 20.0);
  return w.A;
}
static std::vector<Pose> walk_plan(const Walk& w, int ticks) {
  std::vector<Pose> v(ticks);
  double pred = 0, lag = 1 - std::exp(-1 / 7.5);
  for (int k = 0; k < ticks; k++) {
    Pose& p = v[k];
    double roll = walk_roll(w, k), S = w.S * std::fmin(1.0, k / (double)w.T);
    p.sup = 0;
    for (int l = 0; l < 4; l++) {
      int u = ((k % w.T) - SW_START[l] + w.T) % w.T;
      double lift = 0;
      if (u <= w.sw) {
        double sv = u / (double)w.sw;
        p.x[l] = -S / 2 + S * (1 - std::cos(M_PI * sv)) / 2;
        lift = w.step * (1 - std::cos(2 * M_PI * sv)) / 2;
      } else {
        p.x[l] = S / 2 - S * (u - w.sw) / (double)(w.T - w.sw);
      }
      if (lift < 0.5) p.sup |= (uint8_t)(1 << l);
      p.z[l] = w.H + (leg_left((uint8_t)l) ? -1 : 1) * PARAM(LEG_W_MM) / 2 * std::sin(roll * D2R) - lift;
    }
    pred += (roll - pred) * lag;
    p.roll = pred;
  }
  return v;
}

struct WalkResult {
  bool fell;           // the plant passed 80 deg or the body sent FELL
  double max_tilt;     // largest |roll| or |pitch|, deg
  double max_res;      // largest |measured - reference| on the played ticks, deg
  double max_corr;     // largest |correction|, deg
  int tips;            // the plant's tips of more than 1 deg (a support lost under the mass)
  double max_turn;     // the largest such turn, deg
};
// STANCE (balance per `bal`, null = off), the plant at rest, then `plan`
// streamed through the link at 50 Hz, 5 ticks ahead.
static WalkResult walk_run(const std::vector<Pose>& plan, const uint8_t* bal, double com_up = 0) {
  stance(bal ? KILO_POSTURE_FLAGS_BALANCE : 0);
  if (bal) CHECK(body_goal_balance(b, bal) == GOAL_OK);
  plant = TipPlant();
  plant.com_up = com_up;
  plant.init(b.arb.out);
  for (int t = 0; t < 25; t++) plant_tick();
  WalkResult r = {false, 0, 0, 0, 0, 0};
  plant.reset_max();
  plant.tips = 0;
  uint16_t t0 = (uint16_t)(b.tick + 1);
  int n = (int)plan.size();
  for (int a = 0; a < (int)KILO_POSE_LOOKAHEAD_TICKS && a < n; a++) feet((uint16_t)(t0 + a), plan[a]);
  for (int k = 0; k < n; k++) {
    int ahead = k + (int)KILO_POSE_LOOKAHEAD_TICKS;
    if (ahead < n) feet((uint16_t)(t0 + ahead), plan[ahead]);
    plant_tick();
    if (b.stream.state == ST_PLAY) {
      r.max_res = std::fmax(r.max_res, std::fabs(plant.roll - plan[k].roll));
      r.max_corr = std::fmax(r.max_corr, std::fmax(std::fabs(b.bal.ax[BAL_ROLL].corr), std::fabs(b.bal.ax[BAL_PITCH].corr)) / 16.0);
    }
    if (plant.fallen || count_ev(EV_FELL)) break;
  }
  r.fell = plant.fallen || count_ev(EV_FELL) > 0;
  r.max_tilt = plant.max_tilt;
  r.tips = plant.tips;
  r.max_turn = plant.max_turn;
  return r;
}

// (a) and (b): the walk plan with the body shift stays up with small
// corrections; the same steps with no shift tip at every lift-off.
static void test_walk_plant() {
  Walk w;
  std::vector<Pose> plan = walk_plan(w, 4 * w.T);
  // The plan itself: the mass's margin inside each support (the plant's
  // static check on the planned feet, no lag).
  WalkResult on = walk_run(plan, BAL_KP99), off = walk_run(plan, nullptr);
  std::printf("stream: walk plan with the body shift (A %.0f deg), 4 cycles: balance Kp 0.99: %s, tilt %.1f, residual "
              "%.2f, corrections %.2f deg, %d tips; balance off: %s, tilt %.1f, %d tips\n",
              w.A, on.fell ? "FELL" : "up", on.max_tilt, on.max_res, on.max_corr, on.tips, off.fell ? "FELL" : "up",
              off.max_tilt, off.tips);
  CHECK(!on.fell && !off.fell && on.tips == 0 && off.tips == 0);
  // residual 3: 2.7 with the 70 mm track (the plan's lean is the same angle over wider feet)
  CHECKF(on.max_corr <= 2.0 && on.max_res <= 3.0, "corrections %.2f, residual %.2f", on.max_corr, on.max_res);
  Walk w0 = w;
  w0.A = 0;
  std::vector<Pose> plan0 = walk_plan(w0, 4 * w.T);
  WalkResult on0 = walk_run(plan0, BAL_KP99), off0 = walk_run(plan0, nullptr);
  std::printf("stream: the same walk with no body shift: balance Kp 0.99: %s, %.1f deg off the plan, corrections %.2f deg; "
              "balance off: %s, %.1f deg off the plan\n",
              on0.fell ? "FELL" : "up", on0.max_res, on0.max_corr, off0.fell ? "FELL" : "up", off0.max_res);
  // The plant is honest: with the mass over the diagonal a lifting foot
  // takes the body down with it, loop or no loop.
  CHECK(on0.max_res > 5 && off0.max_res > 5);
}

// (f) A three-foot stance (LB lifted 15 mm, the body rolled right by A so
// the mass is inside LF RF RB), held by a stream whose prediction is that
// roll; a shove toward LB (a turn about the LF-RB diagonal at `rate`). The
// peak deviation from the plan, how many times it swings past the dead
// band, and the deviation 1 s later; with the balance off, at Kp 0.99 with
// the plan as the reference, and at Kp 0.99 with a level reference (what
// the walk on the floor had before the sway: the loop fighting the lean).
struct ShoveResult {
  bool fell;
  double peak, last, corr;  // deg: largest |dev|, |dev| after 1 s, largest |correction|
  int swings;               // sign changes of the deviation beyond 2 deg
};
static ShoveResult shove_run(double A, double rate, const uint8_t* bal, bool level_ref) {
  stance(bal ? KILO_POSTURE_FLAGS_BALANCE : 0);
  if (bal) CHECK(body_goal_balance(b, bal) == GOAL_OK);
  plant = TipPlant();
  plant.init(b.arb.out);
  for (int t = 0; t < 25; t++) plant_tick();
  // The plan: roll to -A on four feet over 0.5 s, lift LB, then hold.
  Walk w;
  w.A = A;
  auto pose_at = [&](int k, double* pred) {
    Pose p;
    double roll = -A * std::fmin(1.0, k / 25.0), lift = k < 40 ? 0 : 15 * std::fmin(1.0, (k - 40) / 10.0);
    for (int l = 0; l < 4; l++)
      p.z[l] = w.H + (leg_left((uint8_t)l) ? -1 : 1) * PARAM(LEG_W_MM) / 2 * std::sin(roll * D2R) -
               (l == LEG_LB ? lift : 0);
    p.sup = lift > 0.5 ? 0x7 : 0xF;
    *pred += (roll - *pred) * (1 - std::exp(-1 / 7.5));
    p.roll = level_ref ? 0 : *pred;
    return p;
  };
  double pred = 0;
  std::vector<Pose> plan;
  for (int k = 0; k < 220; k++) plan.push_back(pose_at(k, &pred));
  uint16_t t0 = (uint16_t)(b.tick + 1);
  for (int a = 0; a < (int)KILO_POSE_LOOKAHEAD_TICKS; a++) feet((uint16_t)(t0 + a), plan[a]);
  ShoveResult r = {false, 0, 0, 0, 0};
  int sign = 0;
  double dir_x = -PARAM(LEG_LB_MM), dir_y = PARAM(LEG_W_MM), dl = std::hypot(dir_x, dir_y);
  for (int k = 0; k < 220; k++) {
    int ahead = k + (int)KILO_POSE_LOOKAHEAD_TICKS;
    if (ahead < 220) feet((uint16_t)(t0 + ahead), plan[ahead]);
    if (k == 100) plant.shove(dir_x / dl, dir_y / dl, rate);
    plant_tick();
    if (plant.fallen || count_ev(EV_FELL)) break;
    if (k < 100) continue;
    double dev = plant.roll - (level_ref ? -A : plan[k].roll);
    r.peak = std::fmax(r.peak, std::fabs(dev));
    r.corr = std::fmax(r.corr, std::fabs(b.bal.ax[BAL_ROLL].corr) / 16.0);
    int sg = dev > 2 ? 1 : dev < -2 ? -1 : 0;
    if (sg && sign && sg != sign) r.swings++;
    if (sg) sign = sg;
    r.last = std::fabs(dev);
  }
  r.fell = plant.fallen || count_ev(EV_FELL) > 0;
  return r;
}

static void test_three_foot_shove() {
  static const uint8_t BAL_KP50[5] = {1, 128, 30, 2, 15};
  bool any_worse = false;
  for (double A : {10.0, 5.0})
    for (double rate : {30.0, 60.0}) {
      ShoveResult off = shove_run(A, rate, nullptr, false), plan = shove_run(A, rate, BAL_KP99, false),
                  half = shove_run(A, rate, BAL_KP50, false), lvl = shove_run(A, rate, BAL_KP99, true);
      std::printf("stream: three feet, mass %.0f deg of roll inside, a %.0f deg/s shove toward LB: peak / after 1 s / "
                  "swings past 2 deg: off %.1f / %.1f / %d%s; Kp 0.99 ref = plan %.1f / %.1f / %d%s (corr %.1f); "
                  "Kp 0.5 %.1f / %.1f / %d%s; Kp 0.99 ref level %.1f / %.1f / %d%s (corr %.1f)\n",
                  A, rate, off.peak, off.last, off.swings, off.fell ? " FELL" : "", plan.peak, plan.last, plan.swings,
                  plan.fell ? " FELL" : "", plan.corr, half.peak, half.last, half.swings, half.fell ? " FELL" : "",
                  lvl.peak, lvl.last, lvl.swings, lvl.fell ? " FELL" : "", lvl.corr);
      CHECK(!off.fell);
      // The finding this test guards: with the plan as the reference, and
      // held while a foot is up, the loop does not turn a shove into a
      // growing swing, a larger lean or a fall.
      CHECKF(!plan.fell && plan.swings <= off.swings && plan.peak <= off.peak + 0.5 && plan.last <= off.last + 0.5,
             "A %.0f rate %.0f: Kp 0.99 vs off: peak %.1f / %.1f, swings %d / %d, after 1 s %.1f", A, rate, plan.peak,
             off.peak, plan.swings, off.swings, plan.last);
      any_worse = any_worse || lvl.fell || lvl.last > plan.last + 1;
    }
  std::printf("stream: three-foot shove: a level reference (the loop fighting the planned lean) %s\n",
              any_worse ? "does worse than the plan as the reference" : "does no worse here");
}

// ---- The per-tick cost -------------------------------------------------------------------
// fx calls in one tick of a stream of feet with the balance on (4 legs of
// IK, the pose and the correction terms) against one STANCE tick.
static void test_cost() {
  stance(KILO_POSTURE_FLAGS_BALANCE);
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  FxOps a = g_fx_ops;
  tick();
  FxOps c = g_fx_ops;
  uint32_t s0 = c.sin - a.sin, t0 = c.atan2 - a.atan2, q0 = c.isqrt - a.isqrt;
  Pose p;
  Sender st = start_stream(p);
  for (int t = 0; t < 10; t++) stream_tick(st, p);
  a = g_fx_ops;
  stream_tick(st, p);
  c = g_fx_ops;
  uint32_t sn = c.sin - a.sin, at = c.atan2 - a.atan2, sq = c.isqrt - a.isqrt;
  std::printf("stream: one tick of feet: %u sin/cos, %u atan2, %u isqrt (+ 4 IK int32 divisions); STANCE: %u, %u, %u\n", sn,
              at, sq, s0, t0, q0);
  CHECK(at == 12 && sq == 4 && sn <= s0 + 2);
}

// ---- The tripod: the hind feet and the tail's tip --------------------------------------------
// A stand on the two hind feet and the tail's tip (support RB LB TAIL): the front paws folded
// up (-15, 0), the hind legs (sh, kn), 59.5 deg nose up as the rear-up's.
static Pose tripod_pose(double sh, double kn) {
  Pose s;
  s.flags = 0x0F;
  s.sup = SUPPORT_TRIPOD;
  for (int l = 0; l < 4; l++) {
    bool front = leg_front((uint8_t)l);
    s.sh[l] = front ? -15 : sh;
    s.kn[l] = front ? 0 : kn;
  }
  s.pitch = -59.5;
  s.roll = 0.5;
  return s;
}

// A plant for the roll on the tripod: he rolls about the body's x axis through the tail's tip, so the
// two hind feet's depths below their hips (the joints' outputs through the model's FK, against where
// they were) turn him by asin(difference / W), right side up when the right hind foot is the deeper;
// the servos follow with a first-order lag of 0.12 s (the model's 50 + 70 ms); `give` deg: the right
// hind leg folding (the recorded lean). The IMU reads the key's roll plus that.
struct TripodPlant {
  double z0[4] = {}, lagged = 0, give = 0, last = 0;
  void start() {
    for (int l = 2; l < 4; l++) {
      double x;
      out_foot(l, &x, &z0[l]);
    }
    lagged = 0;
    last = in.att.roll / 16.0;
  }
  void step(double ref_roll) {
    double x, zr, zl;
    out_foot(LEG_RB, &x, &zr);
    out_foot(LEG_LB, &x, &zl);
    double legs = std::asin(((zr - z0[LEG_RB]) - (zl - z0[LEG_LB])) / PARAM(LEG_W_MM)) / D2R;
    lagged += (legs - lagged) * 0.02 / 0.12;
    double roll = ref_roll + lagged - give;
    in.att.roll = i16(roll * 16);
    in.att.rate_roll = i16((roll - last) / 0.02 * 16);
    last = roll;
  }
};

// Onto the tripod from STANCE, the IMU reading the key's attitude.
static void onto_tripod(const Pose& s) {
  stance();
  CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);  // the mind's gains on Kilo
  in.att.pitch = i16(s.pitch * 16);
  in.att.roll = i16(s.roll * 16);
  feet((uint16_t)(b.tick + 20), s);
  tick(19);
  // on the way from STANCE (four feet) the support both keys declare is the hind feet: the roll through the
  // hind legs, never the pitch (the IMU reads 59.5 deg nose up against a reference that only gets there on
  // the key's tick: the joint-space balance, made for four feet, does not take it); the roll as the model's
  CHECK(b.stream.support == SUPPORT_HIND && b.stream.tri && b.bal.ax[BAL_PITCH].corr == 0 &&
        b.bal.ax[BAL_ROLL].corr == 0);
  tick(1);
  CHECK(b.stream.support == SUPPORT_TRIPOD && b.stream.tri && b.stream.geo);
  tick(30);
}

static bool legs_as(const Pose& s) {
  bool as = true;
  for (int l = 0; l < 4; l++)
    as = as && b.arb.out[3 + l] == joint_clamp(joint_id((uint8_t)(3 + l)), i16(s.sh[l] * 16)) &&
         b.arb.out[7 + l] == joint_clamp(joint_id((uint8_t)(7 + l)), i16(s.kn[l] * 16));
  return as;
}

static void test_tripod() {
  // A tripod with the hind knees bent 30 deg (room to fold either way).
  Pose s = tripod_pose(30, -60);
  onto_tripod(s);
  // The model exact: nothing corrected, the legs exactly as played; TELEMETRY says the tripod, the
  // reference at 59.5 deg nose up.
  CHECK(b.bal.active && b.bal.ax[BAL_ROLL].corr == 0 && b.bal.ax[BAL_PITCH].corr == 0 && legs_as(s));
  CHECKF(tlog.back().support == SUPPORT_TRIPOD && tlog.back().ref_pitch == -952 && tlog.back().ref_roll == 8 &&
             (tlog.back().flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE),
         "support %u ref %d %d", tlog.back().support, tlog.back().ref_pitch, tlog.back().ref_roll);
  // The right hind leg gives 5 deg (he leans to his right): the left hind foot comes up, under the same
  // x (the right leg stays as played), and takes back the tripod's share of Kp of what is past the dead
  // band (2 deg); no pitch correction; the correction's steps within the slew (1 deg a tick); then it
  // stays put (no ringing). The same mirrored. The give gone, back to the played pose.
  for (double give : {5.0, -5.0}) {
    TripodPlant pl;
    pl.start();
    pl.give = give;
    double xr0, zr0, xl0, zl0, xr, zr, xl, zl;
    out_foot(LEG_RB, &xr0, &zr0);
    out_foot(LEG_LB, &xl0, &zl0);
    int16_t prev = b.bal.ax[BAL_ROLL].corr, lo = 32767, hi = -32768;
    int big_step = 0;
    for (int t = 0; t < 200; t++) {
      pl.step(s.roll);
      tick();
      int16_t c = b.bal.ax[BAL_ROLL].corr;
      big_step = std::max(big_step, std::abs(c - prev));
      prev = c;
      CHECK(b.bal.ax[BAL_PITCH].corr == 0);
      if (t >= 150) lo = std::min(lo, c), hi = std::max(hi, c);
    }
    double off = in.att.roll / 16.0 - s.roll;
    out_foot(LEG_RB, &xr, &zr);
    out_foot(LEG_LB, &xl, &zl);
    int16_t c = b.bal.ax[BAL_ROLL].corr;
    std::printf("stream: tripod, the right hind leg giving %+.0f deg: corr %+.2f deg, %+.2f deg off the model "
                "(the dead band 2); the hind feet drawn up RB %+.2f mm, LB %+.2f mm (x %+.2f, %+.2f); last second's "
                "corr %d..%d a16\n",
                give, c / 16.0, off, zr0 - zr, zl0 - zl, xr - xr0, xl - xl0, lo, hi);
    bool right = give > 0;  // he leans right: the left foot comes up
    double up = right ? zl0 - zl : zr0 - zr, other = right ? zr0 - zr : zl0 - zl, dx = right ? xl - xl0 : xr - xr0;
    // the residual loop's rest: corr = Kp (give - the dead band), at the tripod's share of Kp
    double kp = BAL_KP99[1] / 256.0 * BAL_TRIPOD_SHARE_256 / 256.0, want = kp * (std::fabs(give) - 2);
    CHECKF(std::fabs(std::fabs(c / 16.0) - want) < 0.2 && std::fabs(std::fabs(off) - (std::fabs(give) - want)) < 0.2 &&
               (right ? c > 0 && off < 0 : c < 0 && off > 0) && up > 1.5 && std::fabs(other) < 0.3 && std::fabs(dx) < 0.5,
           "give %g: off %g corr %d up %g other %g dx %g", give, off, c, up, other, dx);
    CHECK(big_step <= BAL_SLEW_A16 && hi - lo <= 1 && tlog.back().corr_roll == c && tlog.back().limited == 0);
    pl.give = 0;
    for (int t = 0; t < 200; t++) pl.step(s.roll), tick();
    CHECK(std::fabs(in.att.roll / 16.0 - s.roll) <= 2.1);
    in.att.roll = i16(s.roll * 16);
    in.att.rate_roll = 0;
    tick(150);
    CHECK(b.bal.ax[BAL_ROLL].corr == 0 && legs_as(s));
  }
  // The nose 10 deg low: the pitch is never corrected on the tripod.
  in.att.pitch = i16((s.pitch + 10) * 16);
  tick(50);
  CHECK(b.bal.ax[BAL_PITCH].corr == 0 && b.bal.ax[BAL_ROLL].corr == 0);
  in.att.pitch = i16(s.pitch * 16);
  // The hand-over: the next key the same pose with nothing that can push on the floor (support 0), from a
  // correction built up: it decays through the hind legs, and ends at 0 with the legs exactly as played;
  // only then is the tripod's balance over.
  {
    TripodPlant pl;
    pl.start();
    pl.give = 6;
    for (int t = 0; t < 100; t++) pl.step(s.roll), tick();
    Pose o = s;
    o.flags = 0x0F;
    o.sup = 0;
    int16_t c0 = b.bal.ax[BAL_ROLL].corr;
    int16_t prev[DRIVEN_COUNT];
    memcpy(prev, b.arb.out, sizeof prev);
    feet((uint16_t)(b.tick + 3), o);
    double worst = 0;
    int ticks_tri = 0;
    for (int t = 0; t < 120; t++) {
      tick();
      worst = std::fmax(worst, max_step(prev));
      memcpy(prev, b.arb.out, sizeof prev);
      ticks_tri += b.stream.tri;
    }
    std::printf("stream: tripod hand-over: from %+.1f deg the correction decays over %d ticks, the joints' largest "
                "step %.2f deg a tick\n", c0 / 16.0, ticks_tri, worst);
    CHECK(c0 > 16 && ticks_tri > 3 && !b.stream.tri && !b.stream.geo && legs_as(o) && worst < 3);
    CHECK(tlog.back().support == 0 && !(tlog.back().flags & KILO_TELEMETRY_FLAGS_BALANCE_ACTIVE));
  }
  // On the tripod with SET_BALANCE off nothing is corrected.
  {
    static const uint8_t off[5] = {0, 253, 30, 2, 15};
    CHECK(body_goal_balance(b, off) == GOAL_OK);
    Pose n = s;
    feet((uint16_t)(b.tick + 3), n);
    in.att.roll = i16((s.roll - 6) * 16);
    tick(60);
    CHECK(b.stream.support == SUPPORT_TRIPOD && b.bal.ax[BAL_ROLL].corr == 0 && !b.bal.active);
    CHECK(body_goal_balance(b, BAL_KP99) == GOAL_OK);
  }
  // The rear-up's stand (hind legs 45 / -110: the knee bent 20 deg, nearly straight) with Kilo's
  // calibration ([model.servo] czp, the right hind shoulder re-seated): his left hind knee's servo ends
  // its travel near -115, so the left foot comes up less than a millimetre. Leaning right 5 deg, the
  // left knee stops at its travel (TELEMETRY limited LB), the foot stays under the same x (the shoulder
  // does not swing it), the correction stops growing there (no wind-up), and he stays leaning: the
  // mind's watch sees it.
  {
    Pose r = tripod_pose(45, -110);
    onto_tripod(r);
    static const int16_t czp[JOINT_COUNT] = KILO_MODEL_SERVO_CZP_INIT;
    for (uint8_t j = 0; j < JOINT_COUNT; j++) cfg.img.cal.zero_a16[j] = (int16_t)(czp[j] * 16);
    cfg.img.cal.zero_a16[10] = KILO_MODEL_SERVO_RESEATED_RB_SHOULDER_CZP * 16;
    tick(5);
    CHECK(legs_as(r) && b.bal.ax[BAL_ROLL].corr == 0);
    TripodPlant pl;
    pl.start();
    pl.give = 5;
    double x0, z0, x, z;
    out_foot(LEG_LB, &x0, &z0);
    int16_t most = 0;
    for (int t = 0; t < 200; t++) pl.step(r.roll), tick(), most = std::max(most, b.bal.ax[BAL_ROLL].corr);
    out_foot(LEG_LB, &x, &z);
    double off = in.att.roll / 16.0 - r.roll;
    std::printf("stream: the rear-up's stand, the right hind leg giving 5 deg: the left knee at %.2f, the left foot "
                "up %.2f mm (x %+.2f), corr %+.2f deg (at most %+.2f), %+.2f deg off the model\n",
                b.arb.out[7 + LEG_LB] / 16.0, z0 - z, x - x0, b.bal.ax[BAL_ROLL].corr / 16.0, most / 16.0, off);
    CHECKF(b.arb.out[7 + LEG_LB] > -116 * 16 && b.arb.out[7 + LEG_LB] < -113 * 16 &&
               (tlog.back().limited & KILO_LIMITED_FLAGS_LB) && std::fabs(x - x0) < 0.5 && z0 - z < 1.5 &&
               most < 2 * 16 && off < -3,
           "knee %d corr %d roll %d", b.arb.out[7 + LEG_LB], most, in.att.roll);
    fixture_config(cfg);
  }
  in.att = fixture_upright().att;
}

int main() {
  test_stance_pose();
  test_stance_balance();
  test_queue();
  test_refusals();
  test_play();
  test_underrun();
  test_settle_plane();
  test_end();
  test_sparse();
  test_the_reference_starts_at_the_first_key();
  test_joints();
  test_tripod();
  test_travel();
  test_shares();
  test_budget();
  test_plant_tip();
  test_walk_plant();
  test_three_foot_shove();
  test_cost();
  return report("stream");
}
