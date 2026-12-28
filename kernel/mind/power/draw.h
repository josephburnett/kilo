// draw: what the pack should read, given what draws on it, and how far off it is: two stages of the control loop
// (protocol/streams.toml), run on every TELEMETRY after the state estimate.
//
//   load_of        what draws on him now (enum pack_load), the one rule: the mind, the replay of a recording and what
//                  the recordings teach (learn/pack.h) all go by it.
//   pack_expect    the prediction. The model's pack is one number, open: what it would read with only the electronics
//                  on it. What he does draws the reading down by its sag ([battery.draw]: learned from the
//                  recordings), through the board's own filter ([board_battery]).
//   pack_residual  the reading less that.
//
// The loop: the next prediction moves `open` toward what the readings say by the last residual, over follow_s. So open
// follows the charge as it falls, and a load that draws more than the model has shows as a residual while it lasts. There
// is no current sensor: a draw is known only as what it does to the voltage.
//
// Nothing is decided by it: the marks judge the pack at rest (battery.h), which is a reading. open is the model's.
#ifndef KILO_MIND_POWER_DRAW_H
#define KILO_MIND_POWER_DRAW_H
#include <stdint.h>
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "state/owner.h"
#include "state/pose.h"
#include "state/reading.h"
#include "state/sensed.h"

namespace kilo {
namespace state {
struct Body;
}
namespace power {

constexpr int kLoads = KILO_PACK_LOAD_MOVE + 1;

// asked: the posture asked, or left in (it says how he holds himself when nothing moves him, for lying level he reads as
// he stands); with none, what the estimate has him in.
uint8_t load_of(const state::Reading& reading, const state::Owner& owner, const state::Prior& prior, const state::Sent& sent,
                const state::Sensed& sensed);

struct PackExpected {
  bool any = false;    // false: no pack to read (USB power, no reading)
  uint64_t at_us = 0;  // the reading it is for
  uint16_t tick = 0;
  uint8_t load = KILO_PACK_LOAD_LIMP;
  double open_mv = 0, drop_mv = 0;  // drop: what the board's filter has let through of the sag
  double mv() const { return open_mv - drop_mv; }
};
struct PackResidual {
  bool any = false;
  double off_mv = 0;
};

// before, off: what they made of the reading before.
void pack_expect(const state::Body& body, const state::Reading& reading, const state::Owner& owner, const state::Prior& prior,
                 const state::Sent& sent, const state::Sensed& sensed, const PackExpected& before, const PackResidual& off, PackExpected* out);
void pack_residual(const state::Body& body, const state::Reading& reading, const PackExpected& expected, PackResidual* out);

// What the board's filter has let through, dt_s after a step of the pack, of what was left to come (0 to 1).
double filtered(const ModelNumbers& n, double dt_s);

kilo_rec_pack_expected_t expected_record(const PackExpected& e);
kilo_rec_pack_residual_t residual_record(const PackExpected& e, const PackResidual& r);

}  // namespace power
}  // namespace kilo

#endif
