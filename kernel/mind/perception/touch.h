// touch: what somebody does to him, as a loop of the model: where he should be and how still if nobody touched him
// (touch_expect), and how far he is off that (touch_residual); what it is, percepts.h says. Both on every TELEMETRY. The
// numbers are spec [loops.percepts]. Attitude: nose down = +pitch, right side up = +roll, degrees.
//
// touch_expect    The model of nobody touching him is that he stays where he is. Where that is, is learned: the attitude he
//                 rests in, once it has been calm for settle_s after the start, after each change of the board's mode, after
//                 a move of his own and after he is put down; and where he was the moment before, the median of a window
//                 that ended before_gap_s ago. A move of his own is not predicted as an attitude here (the watch does
//                 that, watch/stages.h): while the board moves him, or the mind said it would (OWN_MOVE), and for settle_s
//                 after, nothing that differs is anybody's: `judged` is off. A look moves his head alone and tips him
//                 little: that he is picked up is judged through it (`judged_body`).
//                 A fall takes him from his feet to a side, his back or an end, rocks him there and has the reflex lay
//                 his legs down; it never brings him out of those attitudes. So while the reflex holds him in one (and
//                 before it, past the fall's angles, for as long as the board takes to say so) the way he goes is the fall's:
//                 `fall`. Out of them under the reflex, somebody has him.
// touch_residual  the reading less that: the tilt from where he rests; the jolt from where he just was, and from how little it
//                 rose how fast; how far the attitude went over a window; how fast he turns; and whether the last
//                 seconds rock to and fro.
//
// The largest of a second's residuals are recorded (TOUCH_RESIDUAL), and what is expected when it changes (TOUCH_EXPECTED).
#ifndef KILO_MIND_PERCEPTION_TOUCH_H
#define KILO_MIND_PERCEPTION_TOUCH_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "util/dmath.h"

namespace kilo {
namespace state {
struct Body;
struct Reading;
struct Sensed;
}  // namespace state
namespace perception {
class Percepts;

// The moves of his own the mind has said come (OWN_MOVE), t in seconds.
struct OwnMove {
  double last = 0;                // the last one is over then ...
  double latest = -1e300;         // ... and the one that takes longest
  double latest_body = -1e300;    // ... of those that move more than his head (enum own_move BODY)
  uint32_t count = 0;
  void comes(double t, double seconds, uint8_t what = KILO_OWN_MOVE_BODY) {
    last = t + seconds;
    latest = d_max(latest, last);
    if (what != KILO_OWN_MOVE_HEAD) latest_body = d_max(latest_body, last);
    count++;
  }
};

struct TouchExpected {
  bool judged = false;           // nothing of his own moves him, nor did a moment ago
  bool judged_body = false;      // ... nothing but his head: a look does not tip him as a hand does, so a pick-up is judged through it
  bool own = false;              // the board moves him now
  bool fall = false;             // a fall moves him: no pick-up
  double pitch = 0, roll = 0;    // where he rests, by the calm since he last moved
  bool before = false;           // where he was the moment before is known:
  double before_pitch = 0, before_roll = 0;
  double before_moved = 0;       // ... and how far the attitude went in that window

  // The attitudes of the last seconds, oldest first.
  struct At {
    double t, pitch, roll;
  };
  static constexpr int kKept = 256;  // 4.5 s at up to 56 a second
  int size() const { return n_; }
  bool known() const { return n_ != 0; }  // false: the board's attitude has not settled yet, and nothing is expected of it
  const At& operator[](int i) const { return kept_[(head_ + i) % kKept]; }
  const At& now() const { return (*this)[n_ - 1]; }
  int from(double seconds) const;  // the first of the last `seconds`
  At beside(int i, const At& from) const;  // (*this)[i] as an attitude that runs on from another's, past 180 degrees too (util/angle.h)

  kilo_rec_touch_expected_t record(uint16_t tick) const;

 private:
  friend void touch_expect(const state::Body&, const state::Reading&, const state::Sensed&, const OwnMove&, const Percepts&, TouchExpected*);
  At kept_[kKept];
  int head_ = 0, n_ = 0;
  int mode_ = -1;
  double quiet_from_ = -1e300, quiet_body_from_ = -1e300;
  int past_ = 0;                 // ticks he has been past the fall's angles, and the board does not say he fell
  uint16_t tick_ = 0;            // the last reading's
  bool falls(const state::Body& body, const state::Reading& r, const state::Sensed& s);
  bool learns_ = true;           // where he rests is to be learned, from the calm after:
  double learns_from_ = 0;
  uint32_t own_moves_ = 0, put_downs_ = 0;
};
// before: the percepts of the reading before (picked up, nothing is learned).
void touch_expect(const state::Body& body, const state::Reading& reading, const state::Sensed& sensed, const OwnMove& own_move, const Percepts& before,
                  TouchExpected* out);

struct TouchResidual {
  double t = 0;
  double tilt_pitch = 0, tilt_roll = 0;  // from where he rests
  double moved = 0;                      // how far the attitude went over pickup_window_s, peak to peak ...
  uint32_t moved_readings = 0;           // ... in so many readings
  double turns = 0;                      // deg/s, by the gyro about all three axes
  bool jolt_known = false;
  double jolt = 0;                       // from where he was the moment before ...
  bool jolt_from_calm = false, jolt_from_quiet = false;  // ... and it was under calm_deg within startle_rise_s; under half a tap within tap_rise_s
  // The last pet_window_s, of pitch or roll the one that swings more: how far, how often across its middle and how
  // long each half lasts (0: not known), and how fast at most.
  bool rock_known = false;
  double rock = 0, rock_rate = 0, rock_half_s = 0;
  int rock_crossings = 0;

  // The largest since the record before: the tilt, the way over a window, the jolt (deg), the turning; of judged readings.
  bool due = false;  // a second is full
  kilo_rec_touch_residual_t second = {};

 private:
  friend void touch_residual(const state::Body&, const state::Reading&, const state::Sensed&, const TouchExpected&, TouchResidual*);
  struct Was {
    double t, jolt;
  };
  static constexpr int kJolts = 32;
  bool under(double t, double below, double within) const;
  void rocking(const ModelNumbers::Loops::Percepts& n, const TouchExpected& e);
  Was jolts_[kJolts];
  int head_ = 0, n_ = 0;
  double said_ = 0;
  // (members: too big for a small stack)
  double x_[TouchExpected::kKept], best_[TouchExpected::kKept];
};
void touch_residual(const state::Body& body, const state::Reading& reading, const state::Sensed& sensed, const TouchExpected& expected, TouchResidual* out);

}  // namespace perception
}  // namespace kilo

#endif
