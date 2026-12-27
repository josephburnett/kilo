#include "joints.h"
#include "pgm.h"
#include "../proto/kilo_protocol.h"

// One row per legacy joint id, straight from the legacy src/OpenCat.h (git history; pwm_pin[],
// rotationDirection[], middleShift[]); the limits (angleLimit[], whole
// degrees, int8) come from the spec's [[joints]] (protocol/model.toml), which
// the mind's trick validator reads too. test_joints.cpp checks every row's
// limits against KILO_JOINT_LIMITS_INIT (id order). Rows 3-7 are the unused
// 12-DoF slots, never driven.
//
// Exception: the tail (row 2) is dir +1, the Nybble value up to
// N_240702. Upstream commit b152455 ("support robotic arm", N_240907) flipped
// the shared rotationDirection[2] to -1 for Bittle's arm clip, and Nybble
// inherited it. Kilo was calibrated and run with +1 (spec [model.servo] dir).
struct JointRow {
  uint8_t ch;
  int8_t dir;
  int8_t mid;
  int8_t lo;
  int8_t hi;
};

static const JointRow JOINTS[JOINT_COUNT] PROGMEM = {
    {12, 1, 0, KILO_JOINT_HEAD_PAN_LO, KILO_JOINT_HEAD_PAN_HI},  // 0 head pan
    {11, -1, 15, KILO_JOINT_HEAD_TILT_LO, KILO_JOINT_HEAD_TILT_HI},  // 1 head tilt
    {4, 1, 0, KILO_JOINT_TAIL_LO, KILO_JOINT_TAIL_HI},  // 2 tail (+1: see note above)
    {3, 1, 0, KILO_JOINT_UNUSED_3_LO, KILO_JOINT_UNUSED_3_HI},  // 3 unused
    {13, 1, -45, KILO_JOINT_UNUSED_4_LO, KILO_JOINT_UNUSED_4_HI},  // 4 unused
    {10, -1, -45, KILO_JOINT_UNUSED_5_LO, KILO_JOINT_UNUSED_5_HI},  // 5 unused
    {5, 1, -45, KILO_JOINT_UNUSED_6_LO, KILO_JOINT_UNUSED_6_HI},  // 6 unused
    {2, -1, -45, KILO_JOINT_UNUSED_7_LO, KILO_JOINT_UNUSED_7_HI},  // 7 unused
    {14, 1, 10, KILO_JOINT_LF_SHOULDER_LO, KILO_JOINT_LF_SHOULDER_HI},  // 8 LF shoulder
    {9, -1, 10, KILO_JOINT_RF_SHOULDER_LO, KILO_JOINT_RF_SHOULDER_HI},  // 9 RF shoulder
    {6, -1, -10, KILO_JOINT_RB_SHOULDER_LO, KILO_JOINT_RB_SHOULDER_HI},  // 10 RB shoulder
    {1, 1, -10, KILO_JOINT_LB_SHOULDER_LO, KILO_JOINT_LB_SHOULDER_HI},  // 11 LB shoulder
    {15, -1, -30, KILO_JOINT_LF_KNEE_LO, KILO_JOINT_LF_KNEE_HI},  // 12 LF knee
    {8, 1, -30, KILO_JOINT_RF_KNEE_LO, KILO_JOINT_RF_KNEE_HI},  // 13 RF knee
    {7, 1, 30, KILO_JOINT_RB_KNEE_LO, KILO_JOINT_RB_KNEE_HI},  // 14 RB knee
    {0, -1, 30, KILO_JOINT_LB_KNEE_LO, KILO_JOINT_LB_KNEE_HI},  // 15 LB knee
};

#define RB_SHOULDER 10  // re-seated since the rest were calibrated (spec [model.servo])

static const uint8_t CANONICAL[DRIVEN_COUNT] PROGMEM = {0,  1,  2,  8,  9, 10,
                                                        11, 12, 13, 14, 15};

uint8_t joint_id(uint8_t k) { return PGM_U8(&CANONICAL[k]); }
uint8_t joint_channel(uint8_t j) { return PGM_U8(&JOINTS[j].ch); }
int8_t joint_dir(uint8_t j) { return PGM_I8(&JOINTS[j].dir); }
int8_t joint_mid_shift(uint8_t j) { return PGM_I8(&JOINTS[j].mid); }
int16_t joint_zero_a16(uint8_t j) {
  static const uint8_t ZERO[JOINT_COUNT] PROGMEM = KILO_MODEL_SERVO_CZP_INIT;
  return (int16_t)((j == RB_SHOULDER ? KILO_MODEL_SERVO_RESEATED_RB_SHOULDER_CZP : PGM_U8(&ZERO[j])) * 16);
}
int16_t joint_offset_a16(uint8_t j) {
  int8_t dir = joint_dir(j);
  return (int16_t)(dir * (joint_zero_a16(j) - 90 * 16) - joint_mid_shift(j) * 16);
}
int16_t joint_lo_a16(uint8_t j) { return (int16_t)(PGM_I8(&JOINTS[j].lo) * 16); }
int16_t joint_hi_a16(uint8_t j) { return (int16_t)(PGM_I8(&JOINTS[j].hi) * 16); }

// The legacy formula works in degrees with a float slope a2p/1000. Here the
// servo angle is a16 (x16) and the slope stays x1000, so everything is
// scaled by 16000 and one integer division does the rest:
//   counts = floor((a2p * servo_a16 + b * 16000) / 16000)
// floor, not round: legacy assigns the float to an int, which truncates, and
// the value is positive wherever it is not clamped to 500 anyway.
#define SCALE ((int32_t)16000)

KILO_NOINLINE uint16_t joint_counts(uint8_t j, int16_t angle_a16, int16_t* cut) {
  // The servo angle fits int16: a zero within 0..180 deg (gen.py) and any clamped joint angle.
  int8_t dir = joint_dir(j);
  int16_t servo = (int16_t)(joint_zero_a16(j) + dir * angle_a16);
  const int16_t a2p = KILO_MODEL_SERVO_A2P_X1000;
  const int32_t b = KILO_MODEL_SERVO_B_US * SCALE;
  // int16 x int16 -> int32: avr-gcc's cheap 16x16 multiply.
  int32_t num = (int32_t)a2p * servo + b;
  uint16_t out;
  int16_t s = servo;  // the servo angle the pulse sent stands for
  if (num < 500 * SCALE) {
    // clamped: the smallest servo angle whose pulse reaches 500
    int32_t n = 500 * SCALE - b;
    s = (int16_t)(n / a2p);
    if ((int32_t)s * a2p < n) s++;
    out = 500;
  } else {
    int32_t c = num / SCALE;
    out = (uint16_t)c;
    if (c > 2500) {
      // clamped: the largest servo angle whose pulse stays within 2500
      s = (int16_t)((2501 * SCALE - 1 - b) / a2p);
      out = 2500;
    }
  }
  if (cut) *cut = (int16_t)(dir * (servo - s));
  return out;
}

int16_t joint_angle_from_counts(uint8_t j, uint16_t counts) {
  if (counts & PCA_FULL_OFF) return JOINT_OFF;
  // The count rises monotonically with the servo angle (zero + dir*angle),
  // so bisect on the servo angle for the smallest one that reaches `counts`
  // using the forward function itself. Boot-time only, so 16 forward
  // evaluations are fine, and the round trip is exact by construction.
  int8_t dir = joint_dir(j);
  int16_t zero = joint_zero_a16(j);
  int16_t lo = -5760, hi = 5760;  // servo a16: +-360 deg, the valid range
  while (lo < hi) {
    int16_t mid = (int16_t)(lo + ((hi - lo) >> 1));
    // joint_counts takes a joint angle: servo = zero + dir * angle, so
    // angle = dir * (servo - zero) since dir is +-1.
    if (joint_counts(j, (int16_t)(dir * (mid - zero))) >= counts) hi = mid;
    else lo = (int16_t)(mid + 1);
  }
  return (int16_t)(dir * (lo - zero));
}

int16_t joint_clamp(uint8_t j, int16_t a) {
  if (a == JOINT_OFF) return a;
  int16_t lo = joint_lo_a16(j), hi = joint_hi_a16(j);
  return a < lo ? lo : (a > hi ? hi : a);
}

uint8_t pca_prescale(uint32_t osc_hz, uint16_t freq_hz) {
  // floor(x + 0.5) - 1 with x = osc / (freq * 4096)
  uint32_t div = (uint32_t)freq_hz * 4096;
  uint32_t p = (osc_hz + div / 2) / div;
  p = p ? p - 1 : 0;
  return (uint8_t)(p < 3 ? 3 : (p > 255 ? 255 : p));
}
