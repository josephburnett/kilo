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

// Every sample since the reading before (its own tick's too) up to this one, whose own is still to come: the newest of each
// tick, as the board counts. Of the tick between two readings the attitude is taken halfway; over a longer gap it is not known,
// and only the reading's own sample is compared.
void Settle::compare(const ModelNumbers& n, const Samples& raw, int64_t tick, double pitch, double roll) {
  const int64_t over = tick - tick_, until = over <= kReadingTicks ? tick : tick_ + 1;
  const Up from = up_of(pitch_, roll_), to = up_of(pitch, roll);
  int i = raw.size();
  while (i > 0 && raw[i - 1].tick >= tick_) i--;
  for (; i < raw.size() && raw[i].tick < until; i++) {
    const Sample& x = raw[i];
    if (!x.raw || x.older) continue;
    const double u = (double)(x.tick - tick_) / (double)over;
    double at_pitch, at_roll;
    attitude_of({from.x + u * (to.x - from.x), from.y + u * (to.y - from.y), from.z + u * (to.z - from.z)}, &at_pitch, &at_roll);
    Gravity off;
    const bool agrees = gravity_agrees(n, x.accel, at_pitch, at_roll, &off);
    agreed_ticks_ = agrees ? agreed_ticks_ + 1 : 0;
    record.compared = u16(record.compared + 1u);
    if (agrees && record.failed != 0) continue;  // (the last that failed stays said)
    if (!agrees) record.failed = u16(record.failed + 1u);
    record.off_tick = (uint16_t)x.tick;
    record.off_pitch = q8(off.pitch), record.off_roll = q8(off.roll);
    record.gravity = (uint16_t)d_iround(off.g * 1000);
  }
}

void settle(const state::Body& body, const state::Reading& r, const Samples& raw, const BoardClock& clock, const BoardProto& board, Settle* s) {
  const auto& n = body.numbers;
  const uint32_t most = (uint32_t)n.board_imu.settled_most_ticks;
  const bool flag = board.tells_settling() && (r.t.flags & KILO_TELEMETRY_FLAGS_SETTLING);
  const bool fault = state::sensor_failed(r.t);
  const int step = (int16_t)(uint16_t)(r.t.tick - s->raw_tick_);
  const double pitch = from_a16((double)r.t.pitch), roll = from_a16((double)r.t.roll);
  s->due = false;
  // the first reading, or the board started again; or its sensor alone did
  const bool first = !s->any_ || step < 0, again = !first && ((flag && !s->flag_ && s->settled) || (s->failed() && !fault));
  if (first || again) {
    *s = Settle();
    s->any_ = true;
    // (a sensor started again begins now, unless the tick jumped: then the board did, half its range or more after the last
    // reading. Of a board whose tick has wrapped, or that waits for nothing, the tick says no age)
    const bool young = (first || step > (int)most) && r.t.tick < most && !board.tick_wrapped() && (flag || !board.tells_settling());
    s->waited_ = s->before_ = young ? r.t.tick : 0;
    s->began_ = flag && (again || young);
    s->from_ = again ? clock.clock.tick() : 0;
    s->record.how = KILO_SETTLED_HOW_WAITS;
    s->due = true;
  } else {
    if (s->before_ != 0 && board.tick_wrapped()) {  // (its age is heard within a second of it: it was no start)
      s->waited_ -= s->before_;
      s->before_ = 0, s->began_ = false;
    }
    s->waited_ += (uint32_t)step;
    if (!s->settled || s->unproven()) s->compare(n, raw, clock.clock.tick(), pitch, roll);
  }
  s->flag_ = flag;
  s->raw_tick_ = r.t.tick;
  s->tick_ = clock.clock.tick();
  s->pitch_ = pitch, s->roll_ = roll;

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
      const bool agreed = s->agreed_ticks_ + 1 >= n.board_imu.settled_ticks;  // (this reading's own sample is still to come)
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
