#include "state/pose.h"
#include "link/consts.h"
#include "util/dmath.h"
#include "util/mem.h"

namespace kilo {
namespace state {

namespace {
constexpr uint8_t kJointFlag[4] = {KILO_POSE_FLAGS_JOINT_LF, KILO_POSE_FLAGS_JOINT_RF, KILO_POSE_FLAGS_JOINT_RB,
                                   KILO_POSE_FLAGS_JOINT_LB};
constexpr uint8_t kAllJoints = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB;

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

constexpr int kAnswerTicks = 2;  // a reading this much after a posture was sent has it
bool later(uint16_t a, uint16_t b) { return (int16_t)(a - b) > 0; }

// The board's modes in which a reflex has the joints, or may have.
bool reflex_has(uint8_t mode) { return mode == KILO_MODE_FALLEN || mode == KILO_MODE_LOW_BATT || mode == KILO_MODE_LINK_LOST || mode == KILO_MODE_BOOT; }
}  // namespace

// ---- the head ---------------------------------------------------------------------------------

Sent::Was Sent::say(const BoardHead& h) {
  Was w;
  w.tick = h.tick();
  for (int k = 0; k < kHead; k++) {
    if (h.ever(k)) w.a[k] = h.a16(k);
    if (h.given(k)) w.given |= (uint8_t)(1u << k);
  }
  return w;
}

void Sent::to(uint16_t tick) {
  if (!began_ || (int16_t)(tick - head_.tick()) < 0) {  // the first there is, or the board started again
    began_ = true;
    head_.at_tick(tick);
    asked_ = (uint16_t)(tick - kAnswerTicks - 1);
    before_ = head_;
    for (Was& w : was_) w = say(head_);
    return;
  }
  while (head_.tick() != tick) {
    before_ = head_;
    head_.step();
    was_[tick_of(head_)] = say(head_);
  }
}

void Sent::on_reading(const Reading& r) {
  if (began_ && (int16_t)(r.t.tick - head_.tick()) < 0 && (int16_t)(head_.tick() - r.t.tick) <= (int)KILO_POSE_LOOKAHEAD_TICKS) return;
  to(r.t.tick);
  // what it corrects is this tick's: the tick again with it, unless something was sent in it
  if (before_.tick() != head_.tick()) {
    head_ = before_;
    head_.corrects(r.t.corr_roll, r.t.corr_pitch);
    head_.step();
  }
  head_.corrects(r.t.corr_roll, r.t.corr_pitch);
  head_.epoch(r.t.epoch);  // a new one ends what was asked before it
  const bool had = head_.reflex(), has = reflex_has(r.t.mode);
  if (has) {
    if (!had) head_.reflex_begins();
    reflex_tick_ = r.t.tick;
  } else if (had) {
    head_.reflex_ends(later(asked_, reflex_tick_));
  }
  if (!has && later(r.t.tick, (uint16_t)(asked_ + kAnswerTicks))) in_limp(r.t) ? head_.limp() : head_.not_limp();
  was_[tick_of(head_)] = say(head_);
  before_ = head_;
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
    if (!head_.streams()) w.legs = false;  // a posture had them meanwhile
    add(w);
  }
  return ways_[n_ - 1];
}

void Sent::on_sent(uint64_t at, uint8_t type, const uint8_t* payload, uint8_t len, const Reading& now) {
  if (!takes(type)) return;
  // the board has it in the tick after the one it is in when it comes
  const uint64_t since = at > now.at_us ? (at - now.at_us) / kTickUs : 0;
  const uint16_t tick = (uint16_t)(now.t.tick + (since < KILO_POSE_LOOKAHEAD_TICKS ? since : 0));
  if (!began_ || later(tick, head_.tick())) to(tick);
  if (type == KILO_MSG_SET_HEAD && len >= sizeof(kilo_set_head_t)) {
    kilo_set_head_t m;
    mem_copy(&m, payload, sizeof m);
    head_.head(m);
  } else if (type == KILO_MSG_SET_POSTURE && len >= sizeof(kilo_set_posture_t)) {
    kilo_set_posture_t m;
    mem_copy(&m, payload, sizeof m);
    asked_ = tick;
    head_.posture(m);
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
    head_.pose(key);
    has = true;
    at_us = at;
  }
  before_ = head_;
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

bool Sent::legs_moved(uint16_t from, uint16_t to) const {
  for (int i = 1; i < n_; i++) {
    const Way &a = ways_[i - 1], &b = ways_[i];
    if (!later(b.tick, from) || !later(to, a.tick)) continue;  // (over before then, or begun after)
    bool same = a.legs == b.legs && a.flags == b.flags;
    for (int k = 0; k < 8; k++) same = same && a.leg[k] == b.leg[k];
    if (!same) return true;
  }
  return false;
}

Sent::Own Sent::at(uint16_t tick) const {
  Own o;
  const Way *a, *b;
  double u;
  if (between(tick, &a, &b, &u)) o.ahead_mm = a->ahead_mm + u * (b->ahead_mm - a->ahead_mm);
  else if (n_ > 0) o.ahead_mm = ways_[0].ahead_mm;
  Was w = say(head_);
  if (began_ && later(tick, head_.tick())) {
    BoardHead on = head_;
    for (int i = 0; i < kKept && on.tick() != tick; i++) on.step();  // (as far as what was sent reaches)
    w = say(on);
  } else if (began_ && tick != head_.tick()) {
    const Was& was = was_[tick % kKept];
    w = was.tick == tick ? was : was_[(uint16_t)(head_.tick() + 1) % kKept];  // (longer ago: the oldest kept)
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
