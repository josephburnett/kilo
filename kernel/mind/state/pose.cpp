#include "state/pose.h"
#include "engine/posture.h"
#include "link/consts.h"
#include "tricks/model.h"
#include "util/dmath.h"
#include "util/mem.h"

namespace kilo {
namespace state {

namespace {
constexpr uint8_t kJointFlag[4] = {KILO_POSE_FLAGS_JOINT_LF, KILO_POSE_FLAGS_JOINT_RF, KILO_POSE_FLAGS_JOINT_RB,
                                   KILO_POSE_FLAGS_JOINT_LB};
constexpr uint8_t kAllJoints = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB;
constexpr int16_t kFree = KILO_HEAD_NOT_HELD;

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

// Where a posture has pan, tilt or tail (STANCE: as STAND).
double posture_head(uint8_t posture, int joint) {
  engine::Joints j;
  return engine::posture_joints(posture == KILO_POSTURE_STANCE ? (uint8_t)KILO_POSTURE_STAND : posture, &j) ? to_a16((double)j.a[joint]) : 0;
}

double eased(int i, int n) { return i >= n ? 1 : (double)tricks::eased((planner::real)i / (planner::real)n); }
constexpr int kAnswerTicks = 2;  // a reading this much after a posture was sent has it
bool later(uint16_t a, uint16_t b) { return (int16_t)(a - b) > 0; }

// The board's modes in which a reflex has the joints, or may have.
bool reflex_has(uint8_t mode) { return mode == KILO_MODE_FALLEN || mode == KILO_MODE_LOW_BATT || mode == KILO_MODE_LINK_LOST || mode == KILO_MODE_BOOT; }
}  // namespace

Sent::Sent(const ModelNumbers& n) : slew_(n.params.slew_max_a16), fade_ticks_(n.params.xfade_ticks), move_ticks_(n.params.posture_ticks), balance_(n.balance) {
  for (int k = 0; k < kHead; k++) head_.j[k].out = posture_head(KILO_POSTURE_REST, k);  // (where a board that starts takes an unpowered cat to lie)
}

// ---- the head ---------------------------------------------------------------------------------

void Sent::idle(uint8_t posture, int ticks, bool again) {
  Head& h = head_;
  if (posture == h.posture && !again) return;
  h.posture = posture;
  h.move_i = 0;
  h.move_n = ticks != 0 ? ticks : move_ticks_;
  for (Joint& j : h.j) j.from = j.out, j.from_off = j.off;
}

void Sent::step(Head* h) const {
  h->tick++;
  if (h->move_i < h->move_n) h->move_i++;
  // the key the board moves toward, and how much of what is left of the way it goes now
  const Way* key = n_ > 0 ? &ways_[n_ - 1] : nullptr;
  double part = 0;
  if (h->stream && key != nullptr && !later(h->tick, key->tick)) {
    int i = n_ - 1;
    while (i > 0 && !later(h->tick, ways_[i - 1].tick)) i--;
    key = &ways_[i];
    const int n = i == 0 ? 1 : (uint16_t)(key->tick - ways_[i - 1].tick), at = n - (uint16_t)(key->tick - h->tick);
    const double before = eased(at - 1, n);
    part = at >= n ? 1 : (key->flags & KILO_POSE_FLAGS_EASE) ? (eased(at, n) - before) / (1 - before) : 1.0 / (n - at + 1);
  }
  for (int k = 0; k < kHead; k++) {
    Joint& j = h->j[k];
    if (!h->stream || key == nullptr || key->head[k] == kFree) {
      j.cur_any = false;
    } else {
      if (!j.cur_any) j.cur = j.out, j.cur_any = true;
      j.cur += (key->head[k] - j.cur) * part;
    }
    const Owner own = h->reflex                                     ? Owner::Reflex
                      : j.cur_any                                   ? Owner::Stream
                      : h->hold_left > 0 && h->hold[k] != kFree     ? Owner::Hold
                                                                    : Owner::Idle;
    if (own != j.owner) {
      j.owner = own;
      j.fade = j.out;
      j.fade_i = 0;
      j.fade_n = own == Owner::Idle && !j.off ? fade_ticks_ : 0;
    }
    if (own == Owner::Reflex) {  // (where it takes them no command says)
      j.sure = false;
      continue;
    }
    if (own == Owner::Idle && h->posture == KILO_POSTURE_LIMP) {
      j.off = true;
      j.sure = false;
      continue;
    }
    double to = j.cur;
    bool there = true;
    if (own == Owner::Idle) {
      to = posture_head(h->posture, k);
      if (!j.from_off) to = j.from + (to - j.from) * eased(h->move_i, h->move_n);
      if (j.fade_i < j.fade_n) j.fade_i++, to = j.fade + (to - j.fade) * eased(j.fade_i, j.fade_n);
      there = j.fade_i >= j.fade_n && h->move_i >= h->move_n;
    } else if (own == Owner::Hold) {
      to = d_clamp(h->hold[k], j.out - h->hold_step, j.out + h->hold_step);
      there = to == h->hold[k];
    } else {
      there = part >= 1;
    }
    j.out = d_clamp(to, j.out - slew_, j.out + slew_);
    j.off = false;
    j.sure = j.sure || (there && j.out == to);
    j.ever = j.ever || j.sure;
  }
  if (h->hold_left > 0) h->hold_left--;
}

Sent::Was Sent::say(const Head& h) {
  Was w;
  w.tick = h.tick;
  for (int k = 0; k < kHead; k++) {
    const bool own = h.j[k].owner == Owner::Idle || h.j[k].owner == Owner::Stream;
    if (h.j[k].ever) w.a[k] = (int16_t)d_iround(h.j[k].out + (own ? h.lean[k] : 0));
    if (h.j[k].sure && !h.j[k].off) w.given |= (uint8_t)(1u << k);
  }
  return w;
}

// The balance in joint space (body/src/core/balance.cpp balance_map), of the head. Where the board corrects through the feet
// or the hind legs (a stream of feet, STANCE, the hind feet alone) the head has none of it.
void Sent::leans(const kilo_telemetry_t& t) {
  const uint8_t front = KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF, hind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB;
  const bool through_feet = head_.stream ? head_.stream_feet || ((t.support & hind) != 0 && (t.support & front) == 0)
                                         : head_.posture == KILO_POSTURE_STANCE;
  for (int k = 0; k < kHead; k++) {
    const double by_roll = balance_.joint_gain[k][0], by_pitch = balance_.joint_gain[k][1];
    const double roll = k != kTilt ? t.corr_roll : t.corr_roll < 0 ? -t.corr_roll * balance_.high_side_fifths / 5.0 : t.corr_roll;
    head_.lean[k] = through_feet ? 0 : (by_roll * roll + by_pitch * t.corr_pitch) * (planner::kPi / 180);
  }
}

void Sent::to(uint16_t tick) {
  if (!began_ || (int16_t)(tick - head_.tick) < 0) {  // the first there is, or the board started again
    began_ = true;
    head_.tick = tick;
    for (Was& w : was_) w = say(head_), w.tick = tick;
    return;
  }
  while (head_.tick != tick) {
    step(&head_);
    was_[head_.tick % kKept] = say(head_);
  }
}

void Sent::on_reading(const Reading& r) {
  if (began_ && (int16_t)(r.t.tick - head_.tick) < 0 && (int16_t)(head_.tick - r.t.tick) <= (int)KILO_POSE_LOOKAHEAD_TICKS) return;
  to(r.t.tick);
  Head& h = head_;
  if (r.t.epoch != epoch_) {  // a new one ends what was asked before it
    epoch_ = r.t.epoch;
    h.hold_left = 0;
    h.stream = false;
  }
  const bool had = h.reflex;
  h.reflex = reflex_has(r.t.mode);
  if (h.reflex) {  // it holds him as he is, then lays him down: when, no reading says
    h.stream = false;
    reflex_tick_ = r.t.tick;
  } else if (had) {  // ... and leaves him so, but for what was asked since
    for (int k = 0; k < kHead; k++) h.j[k].out = posture_head(KILO_POSTURE_REST, k);
    if (!later(asked_, reflex_tick_)) h.posture = KILO_POSTURE_REST;
  }
  if (!h.reflex && in_limp(r.t) && later(r.t.tick, (uint16_t)(asked_ + kAnswerTicks))) h.posture = KILO_POSTURE_LIMP;
  leans(r.t);
  was_[h.tick % kKept] = say(h);
}

// ---- the frames ---------------------------------------------------------------------------------

void Sent::add(const Way& w) {
  while (n_ > 0 && !later(w.tick, ways_[n_ - 1].tick)) n_--;  // (a key for a queued tick replaces it)
  if (n_ == kWays) {
    for (int i = 1; i < kWays; i++) ways_[i - 1] = ways_[i];
    n_--;
  }
  ways_[n_++] = w;
}

Sent::Way Sent::begin(uint16_t tick) {
  if (n_ == 0 || later(tick, ways_[n_ - 1].tick)) {  // the last command is over: he was still till now
    Way w = n_ == 0 ? Way() : ways_[n_ - 1];
    w.tick = tick;
    if (!head_.stream) w.legs = false;  // a posture had them meanwhile
    add(w);
  }
  return ways_[n_ - 1];
}

void Sent::on_sent(uint64_t at, uint8_t type, const uint8_t* payload, uint8_t len, const Reading& now) {
  if (!takes(type)) return;
  // the board has it in the tick after the one it is in when it comes
  const uint64_t since = at > now.at_us ? (at - now.at_us) / kTickUs : 0;
  const uint16_t tick = (uint16_t)(now.t.tick + (since < KILO_POSE_LOOKAHEAD_TICKS ? since : 0));
  Head& h = head_;
  if (!began_ || later(tick, h.tick)) to(tick);
  if (type == KILO_MSG_SET_HEAD && len >= sizeof(kilo_set_head_t)) {
    kilo_set_head_t m;
    mem_copy(&m, payload, sizeof m);
    h.hold_left = m.mode == KILO_HEAD_MODE_HOLD ? (int)(KILO_HEAD_HOLD_MS / KILO_TICK_MS) : 0;
    if (h.hold_left == 0) return;
    h.hold[kPan] = m.pan, h.hold[kTilt] = m.tilt, h.hold[kTail] = m.tail;
    h.hold_step = m.max_speed_dps != 0 ? d_max(1, (double)(m.max_speed_dps * 16 * KILO_TICK_MS / 1000)) : slew_;
  } else if (type == KILO_MSG_SET_POSTURE && len >= sizeof(kilo_set_posture_t)) {
    kilo_set_posture_t m;
    mem_copy(&m, payload, sizeof m);
    asked_ = tick;
    idle(m.posture, m.transition_ticks, h.stream && !h.stream_feet);
    h.stream = false;
  } else if (type == KILO_MSG_POSE && len >= sizeof(kilo_pose_t)) {
    const kilo_pose_t before = key;
    mem_copy(&key, payload, sizeof key);
    Way w = begin(tick);
    if (has) w.ahead_mm += pushed_mm(before, key);
    w.tick = key.tick;
    w.legs = true;
    w.flags = key.flags;
    mem_copy(w.head, key.head, sizeof w.head);
    mem_copy(w.leg, key.leg, sizeof w.leg);
    add(w);
    h.stream_feet = (key.flags & kAllJoints) == 0;
    if (!h.stream && h.stream_feet) idle(KILO_POSTURE_STANCE, 0, false);  // (a stream of feet ends in it)
    h.stream = true;
    has = true;
    at_us = at;
  }
}

bool Sent::between(uint16_t tick, const Way** a, const Way** b, double* u) const {
  int i = n_ - 1;
  while (i >= 0 && later(ways_[i].tick, tick)) i--;
  if (i < 0) return false;
  *a = &ways_[i];
  *b = &ways_[i == n_ - 1 ? i : i + 1];
  *u = *a == *b ? 0 : (double)(uint16_t)(tick - (*a)->tick) / (uint16_t)((*b)->tick - (*a)->tick);
  return true;
}

Sent::Own Sent::at(uint16_t tick) const {
  Own o;
  const Way *a, *b;
  double u;
  if (between(tick, &a, &b, &u)) o.ahead_mm = a->ahead_mm + u * (b->ahead_mm - a->ahead_mm);
  else if (n_ > 0) o.ahead_mm = ways_[0].ahead_mm;
  Was w = say(head_);
  if (began_ && later(tick, head_.tick)) {
    Head on = head_;
    for (int i = 0; i < kKept && on.tick != tick; i++) step(&on);  // (as far as what was sent reaches)
    w = say(on);
  } else if (began_ && tick != head_.tick) {
    const Was& was = was_[tick % kKept];
    w = was.tick == tick ? was : was_[(uint16_t)(head_.tick + 1) % kKept];  // (longer ago: the oldest kept)
  }
  for (int k = 0; k < kHead; k++) o.head[k] = from_a16((double)w.a[k]);
  o.given = w.given;
  return o;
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
