#include "state/board_head.h"
#include <string.h>

// The board's core as it is, in a namespace of its own: its names (Body, Stream, Balance) are the mind's too.
namespace board {
#include "../../../body/src/core/arbiter.cpp"
#include "../../../body/src/core/attitude.cpp"
#include "../../../body/src/core/balance.cpp"
#include "../../../body/src/core/battery.cpp"
#include "../../../body/src/core/body.cpp"
#include "../../../body/src/core/events.cpp"
#include "../../../body/src/core/fx.cpp"
#include "../../../body/src/core/ik.cpp"
#include "../../../body/src/core/joints.cpp"
#include "../../../body/src/core/notes.cpp"
#include "../../../body/src/core/posture.cpp"
#include "../../../body/src/core/reflex.cpp"
#include "../../../body/src/core/stream.cpp"
void times_lap(uint8_t) {}  // (the board's own time for its steps: not these)
}  // namespace board

#if defined(__arm__) || defined(KILO_AS_THE_PI)
// The whole numbers the board's core has here. kernel/host/tests/board_arith.cpp runs it with these over his recordings and
// holds it to the laptop's build, which is held to what the board's own chip reported.
enum Short { kShort };
static_assert(sizeof(int) == 4 && sizeof(long) == 4 && sizeof(Short) == 1 && (char)-1 < 0 && (-3 >> 1) == -2, "the Pi's whole numbers");
#endif

namespace kilo {
namespace state {

namespace {
board::Body& of(uint8_t* b) { return *reinterpret_cast<board::Body*>(b); }
const board::Body& of(const uint8_t* b) { return *reinterpret_cast<const board::Body*>(b); }
}  // namespace

BoardHead::BoardHead() {
  static_assert(sizeof(board::Body) <= sizeof body_ && alignof(board::Body) <= 8, "board_head.h body_");
  static_assert(__is_trivially_copyable(board::Body), "copied as bytes");
  memset(body_, 0, sizeof body_);
  board::body_init(of(body_), nullptr, true, 0);
}

uint16_t BoardHead::tick() const { return of(body_).tick; }
void BoardHead::at_tick(uint16_t tick) { of(body_).tick = tick; }

void BoardHead::pose(const kilo_pose_t& p) {
  board::Body& b = of(body_);
  not_limp();  // (it takes a pose from a posture alone)
  b.epoch = p.epoch;
  kilo_pose_t key = p;
  key.flags &= (uint8_t)~KILO_POSE_OLD_FLAGS;  // (an older mind's, out of a recording)
  board::body_pose(b, reinterpret_cast<const uint8_t*>(&key));
  if (board::arbiter_idle_posture(b.arb) == board::POSTURE_STANCE) guess_ = false;
}

void BoardHead::posture(const kilo_set_posture_t& p) {
  guess_ = false;
  board::body_goal_posture(of(body_), of(body_).epoch, p.posture, p.transition_ticks, p.flags);
}

void BoardHead::head(const kilo_set_head_t& p) {
  of(body_).epoch = p.epoch;
  board::body_goal_head(of(body_), reinterpret_cast<const uint8_t*>(&p));
}

void BoardHead::corrects(int16_t roll, int16_t pitch) {
  of(body_).bal.ax[board::BAL_ROLL].corr = roll;
  of(body_).bal.ax[board::BAL_PITCH].corr = pitch;
}

void BoardHead::epoch(uint8_t epoch) {
  board::Body& b = of(body_);
  if (epoch == b.epoch) return;
  const board::Balance was = b.bal;
  board::body_epoch_bump(b);
  b.bal = was;  // (the readings say what it corrects)
  b.epoch = epoch;
}

void BoardHead::reflex_begins() {
  board::Body& b = of(body_);
  reflex_ = true;
  board::stream_stop(b.stream);
  board::arbiter_reflex(b.arb, board::POSTURE_HOLD, 0);
}

void BoardHead::reflex_ends(bool posture_kept) {
  board::Arbiter& a = of(body_).arb;
  reflex_ = false;
  board::arbiter_reflex_release(a);
  for (int k = 0; k < kJoints; k++) a.out[k] = a.last_on[k] = board::posture_angle(board::POSTURE_REST, (uint8_t)k);
  if (!posture_kept) board::arbiter_set_idle(a, board::POSTURE_REST, 1), guess_ = false;
}

void BoardHead::limp() {
  board::arbiter_set_idle(of(body_).arb, board::POSTURE_LIMP, 0);
  guess_ = false;
}

void BoardHead::not_limp() {
  board::Arbiter& a = of(body_).arb;
  if (board::arbiter_idle_posture(a) != board::POSTURE_LIMP) return;
  board::arbiter_set_idle(a, board::POSTURE_STAND, 0);
  guess_ = true;
}

bool BoardHead::streams() const { return board::stream_on(of(body_).stream); }

// The order of the board's own tick (body.cpp body_tick), from its stream on: what comes before is the reflexes' and the
// balance's controller, which the readings stand in for.
void BoardHead::step() {
  board::Body& b = of(body_);
  board::Stream& s = b.stream;
  b.tick++;
  if (board::stream_step(s, b.tick, b.arb.last_on) & STREAM_EV_SETTLED) {
    board::stream_stance_default(s);
    board::stream_stop(s);
  }
  const bool on = board::stream_on(s), stance = board::arbiter_idle_posture(b.arb) == board::POSTURE_STANCE;
  const bool joints = on && !board::stream_feet(s) && !b.arb.reflex_active;
  s.tri = joints && board::stream_tripod(s);
  geo_ = !b.arb.reflex_active && (s.tri || (!joints && (on || (stance && !board::arbiter_idle_moving(b.arb)))));
  s.geo = geo_;
  int16_t j[DRIVEN_COUNT];
  if (on || stance) board::stream_joints(s, b.bal.ax[board::BAL_ROLL].corr, b.bal.ax[board::BAL_PITCH].corr, j);
  uint16_t counts[JOINT_COUNT];
  board::arbiter_run(b.arb, counts, geo_ ? nullptr : &b.bal, on || stance ? j : nullptr, on);
  for (int k = 0; k < kJoints; k++) {
    const uint8_t bit = (uint8_t)(1u << k);
    if (reflex_ || b.arb.out[k] == JOINT_OFF) sure_ = (uint8_t)(sure_ & ~bit);
    else if (there(k, on ? j : nullptr)) sure_ |= bit, ever_ |= bit;
  }
}

// It is where who has it wants it: no hand-over, no move and no limit of its speed between.
bool BoardHead::there(int k, const int16_t* stream) const {
  const board::Body& b = of(body_);
  const board::Arbiter& a = b.arb;
  if (a.xi[k] < a.xn[k]) return false;
  int16_t to;
  if (a.owner[k] == board::OWN_PI_HOLD) {
    to = a.head_tgt[k];
  } else if (a.owner[k] == board::OWN_STREAM) {
    if (b.stream.state == board::ST_PLAY && b.stream.cur.tick != b.tick) return false;  // on its way to a key
    to = stream[k];
  } else {
    if (guess_ || board::arbiter_idle_moving(a)) return false;
    to = board::posture_angle(a.idle.posture, (uint8_t)k);
  }
  if (a.owner[k] != board::OWN_PI_HOLD && !geo_) to = (int16_t)(to + board::balance_joint(b.bal, (uint8_t)k));
  return a.out[k] == board::joint_clamp(board::joint_id((uint8_t)k), to);
}

int16_t BoardHead::a16(int k) const { return of(body_).arb.last_on[k]; }
bool BoardHead::given(int k) const { return (sure_ >> k & 1) != 0 && of(body_).arb.out[k] != JOINT_OFF; }

}  // namespace state
}  // namespace kilo
