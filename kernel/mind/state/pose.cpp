#include "state/pose.h"
#include "link/consts.h"
#include "util/dmath.h"
#include "util/mem.h"

namespace kilo {
namespace state {

namespace {
constexpr uint8_t kJointFlag[4] = {KILO_POSE_FLAGS_JOINT_LF, KILO_POSE_FLAGS_JOINT_RF, KILO_POSE_FLAGS_JOINT_RB,
                                   KILO_POSE_FLAGS_JOINT_LB};

// How far the body moves ahead from key a to key b: as far as the feet planted in both move back under it.
double pushed_mm(const kilo_pose_t& a, const kilo_pose_t& b) {
  int n = 0, q2 = 0;
  for (int leg = 0; leg < 4; leg++) {
    if (!(a.support & b.support & (1u << leg)) || ((a.flags | b.flags) & kJointFlag[leg])) continue;
    q2 += a.leg[2 * leg] - b.leg[2 * leg];
    n++;
  }
  return n == 0 ? 0 : (double)q2 / 4 / n;
}
}  // namespace

void Sent::add(const Way& w) {
  while (n_ > 0 && (int16_t)(ways_[n_ - 1].tick - w.tick) >= 0) n_--;  // (a key for a queued tick replaces it)
  if (n_ == kWays) {
    for (int i = 1; i < kWays; i++) ways_[i - 1] = ways_[i];
    n_--;
  }
  ways_[n_++] = w;
}

Sent::Way Sent::begin(const kilo_telemetry_t& now) {
  if (n_ == 0 || (int16_t)(now.tick - ways_[n_ - 1].tick) > 0) {  // the last command is over: he was still till now
    Way w = n_ == 0 ? Way() : ways_[n_ - 1];
    w.tick = now.tick;
    if (!(now.flags & KILO_TELEMETRY_FLAGS_STREAM)) w.given &= (uint8_t)~(kLegs | kTail);  // a posture had them meanwhile
    add(w);
  }
  return ways_[n_ - 1];
}

void Sent::on_sent(uint64_t at, uint8_t type, const uint8_t* payload, uint8_t len, const kilo_telemetry_t& now) {
  if (type == KILO_MSG_SET_HEAD && len >= sizeof(kilo_set_head_t)) {
    kilo_set_head_t h;
    mem_copy(&h, payload, sizeof h);
    const bool hold = h.mode == KILO_HEAD_MODE_HOLD;
    const int16_t to[2] = {hold ? h.pan : (int16_t)KILO_HEAD_NOT_HELD, hold ? h.tilt : (int16_t)KILO_HEAD_NOT_HELD};
    if (to[0] == held_[0] && to[1] == held_[1]) return;
    held_[0] = to[0], held_[1] = to[1];
    Way w = begin(now);
    const double pan = to[0] == (int16_t)KILO_HEAD_NOT_HELD ? 0 : from_a16(to[0]);  // (every posture looks ahead)
    const double tilt = to[1] == (int16_t)KILO_HEAD_NOT_HELD ? w.tilt : from_a16(to[1]);
    const double deg = d_max(d_fabs(pan - w.pan), d_fabs(tilt - w.tilt));
    w.tick = (uint16_t)(w.tick + 1 + (h.max_speed_dps != 0 ? (int)(deg * 1000 / KILO_TICK_MS / h.max_speed_dps) : 0));
    w.pan = pan, w.tilt = tilt;
    w.given = (uint8_t)((w.given & (kTail | kLegs)) | (to[0] != (int16_t)KILO_HEAD_NOT_HELD ? kPan : 0) |
                        (to[1] != (int16_t)KILO_HEAD_NOT_HELD ? kTilt : 0));
    w.flags &= (uint8_t)~KILO_POSE_FLAGS_EASE;
    add(w);
    return;
  }
  if (type != KILO_MSG_POSE || len < sizeof(kilo_pose_t)) return;
  const kilo_pose_t before = key;
  mem_copy(&key, payload, sizeof(kilo_pose_t));
  Way w = begin(now);
  if (has) w.ahead_mm += pushed_mm(before, key);
  if (key.head[0] != (int16_t)KILO_HEAD_NOT_HELD) w.pan = from_a16(key.head[0]);
  if (key.head[1] != (int16_t)KILO_HEAD_NOT_HELD) w.tilt = from_a16(key.head[1]);
  w.given = kLegs;
  for (int i = 0; i < 2; i++)
    if (key.head[i] != (int16_t)KILO_HEAD_NOT_HELD || held_[i] != (int16_t)KILO_HEAD_NOT_HELD) w.given |= (uint8_t)(kPan << i);
  if (key.head[2] != (int16_t)KILO_HEAD_NOT_HELD) w.given |= kTail, w.tail = key.head[2];
  w.flags = key.flags;
  mem_copy(w.leg, key.leg, sizeof w.leg);
  w.tick = key.tick;
  add(w);
  has = true;
  at_us = at;
}

bool Sent::between(uint16_t tick, const Way** a, const Way** b, double* u) const {
  int i = n_ - 1;
  while (i >= 0 && (int16_t)(ways_[i].tick - tick) > 0) i--;
  if (i < 0) return false;
  *a = &ways_[i];
  *b = &ways_[i == n_ - 1 ? i : i + 1];
  *u = *a == *b ? 0 : (double)(uint16_t)(tick - (*a)->tick) / (uint16_t)((*b)->tick - (*a)->tick);
  return true;
}

Sent::Way Sent::at(uint16_t tick) const {
  const Way *a, *b;
  double u;
  if (!between(tick, &a, &b, &u)) return n_ == 0 ? Way() : ways_[0];
  Way w = *a;
  if (a == b) return w;
  w.tick = tick;
  w.pan += u * (b->pan - a->pan), w.tilt += u * (b->tilt - a->tilt), w.ahead_mm += u * (b->ahead_mm - a->ahead_mm);
  return w;
}

bool Sent::held(int axis, double* deg) const {
  if (held_[axis] == (int16_t)KILO_HEAD_NOT_HELD) return false;
  *deg = from_a16(held_[axis]);
  return true;
}

bool Sent::joint_deg(int k, double* deg) const {
  if (!has || k < 3 || k > 10) return false;
  int leg = (k - 3) % 4;
  if (!(key.flags & kJointFlag[leg])) return false;
  *deg = (double)key.leg[2 * leg + (k >= 7 ? 1 : 0)] / 16;
  return true;
}

}  // namespace state
}  // namespace kilo
