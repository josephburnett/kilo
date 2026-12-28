#include "cross/settle.h"
#include "state/kilo.h"
#include "util/dmath.h"

namespace kilo {
namespace cross {

namespace {
constexpr int kReadingTicks = KILO_TELEMETRY_DEFAULT_DIV;  // from one reading to the next at rest
constexpr uint32_t kSeenLateTicks = kReadingTicks + 1;     // a start is seen this late at most
int16_t q8(double v) { return (int16_t)d_iround(d_clamp(v * 256, -32767, 32767)); }
uint16_t u16(uint32_t v) { return (uint16_t)(v > 0xFFFF ? 0xFFFF : v); }
}  // namespace

bool gravity_agrees(const ModelNumbers& n, const double accel[3], double pitch, double roll, Gravity* off) {
  *off = {};
  off->g = d_sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  if (off->g == 0) return false;
  const Up up = up_of(pitch, roll), read = {accel[0] / off->g, accel[1] / off->g, accel[2] / off->g};
  apart(read, up, &off->pitch, &off->roll);
  const double most = n.loops.cross.disagree_gravity_deg;
  return read.x * up.x + read.y * up.y + read.z * up.z > 0 && d_fabs(off->pitch) < most && d_fabs(off->roll) < most;
}

// The reading before against the newest sample of its tick. It speaks for the ticks up to the reading after it, `step`, but
// for no more than lie between two at rest: what was lost was not compared.
void Settle::compare(const ModelNumbers& n, const Samples& raw, int step) {
  int i = raw.size() - 1;
  while (i >= 0 && raw[i].tick > tick_) i--;
  if (i < 0 || raw[i].tick != tick_ || !raw[i].raw) return;
  Gravity off;
  const bool agrees = gravity_agrees(n, raw[i].accel, pitch_, roll_, &off);
  agreed_ticks_ = agrees ? agreed_ticks_ + (step < kReadingTicks ? step : kReadingTicks) : 0;
  record.compared = u16(record.compared + 1u);
  if (agrees && record.failed != 0) return;  // (the last that failed stays said)
  if (!agrees) record.failed = u16(record.failed + 1u);
  record.off_tick = (uint16_t)tick_;
  record.off_pitch = q8(off.pitch), record.off_roll = q8(off.roll);
  record.gravity = (uint16_t)d_iround(off.g * 1000);
}

void settle(const state::Body& body, const state::Reading& r, const Samples& raw, const BoardClock& clock, const BoardProto& board, Settle* s) {
  const auto& n = body.numbers;
  const uint32_t most = (uint32_t)n.board_imu.settled_most_ticks;
  const bool flag = board.tells_settling() && (r.t.flags & KILO_TELEMETRY_FLAGS_SETTLING);
  const bool fault = state::sensor_failed(r.t);
  const int step = (int16_t)(uint16_t)(r.t.tick - s->raw_tick_);
  s->due = false;
  // the first reading, or the board started again; or its sensor alone did
  const bool first = !s->any_ || step < 0, again = !first && ((flag && !s->flag_ && s->settled) || (s->failed() && !fault));
  if (first || again) {
    *s = Settle();
    s->any_ = true;
    const bool young = r.t.tick < most;
    s->waited_ = young ? r.t.tick : 0;
    s->began_ = flag && (again || young);
    s->from_ = again ? clock.clock.tick() : 0;
    s->record.how = KILO_SETTLED_HOW_WAITS;
    s->due = true;
  } else {
    s->waited_ += (uint32_t)step;
    if (!s->settled || s->unproven()) s->compare(n, raw, step);
  }
  s->flag_ = flag;
  s->raw_tick_ = r.t.tick;
  s->tick_ = clock.clock.tick();
  s->pitch_ = from_a16((double)r.t.pitch), s->roll_ = from_a16((double)r.t.roll);

  uint8_t how = s->record.how;
  if (fault) {
    how = KILO_SETTLED_HOW_FAULT;
  } else if (how == KILO_SETTLED_HOW_WAITS) {
    if (!board.tells_settling()) {
      if ((double)(s->tick_ - s->from_) * KILO_TICK_MS >= n.sources.gyro.attitude_settle_ms)
        how = board.minor == 0 ? KILO_SETTLED_HOW_UNSEEN : KILO_SETTLED_HOW_AGREED;  // (0: its HELLO is still to come)
    } else if (flag) {  // (its own most is the same, so it says so sooner)
      if (s->waited_ >= most) how = KILO_SETTLED_HOW_TAKEN;
    } else {  // it believes the attitude: they agreed, or the most is over there
      const bool agreed = s->agreed_ticks_ + kReadingTicks >= n.board_imu.settled_ticks;  // (this reading's own sample is still to come)
      how = agreed ? KILO_SETTLED_HOW_AGREED : !s->began_ ? KILO_SETTLED_HOW_UNSEEN
            : s->waited_ + kSeenLateTicks > most ? KILO_SETTLED_HOW_TAKEN : KILO_SETTLED_HOW_AGREED;
    }
  } else if (s->unproven() && s->agreed_ticks_ >= n.board_imu.settled_ticks) {
    how = KILO_SETTLED_HOW_PROVEN;
  }
  if (how != s->record.how) s->due = true;
  s->record.how = how;
  s->settled = how != KILO_SETTLED_HOW_WAITS && how != KILO_SETTLED_HOW_FAULT;
  if (!s->due) return;
  s->record.tick = r.t.tick;
  s->record.waited_ms = u16(s->waited_ * KILO_TICK_MS);
}

}  // namespace cross
}  // namespace kilo
