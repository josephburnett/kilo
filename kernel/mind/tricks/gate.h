// gate: one wait of a trick with gates (model.h TrickGate): the readings it has had and how it opens. The
// trick player (player.cpp) asks it of Kilo's TELEMETRY, the trick dynamics (sim/dynamics.cpp) of the model's
// own, so a play worked out beforehand waits as the real one does.
#ifndef KILO_MIND_TRICKS_GATE_H
#define KILO_MIND_TRICKS_GATE_H
#include <stdint.h>
#include "perception/stillness.h"
#include "proto/kilo_protocol.h"
#include "tricks/model.h"

namespace kilo {
namespace tricks {

class GateWait {
 public:
  // The next gate: nothing read yet.
  void reset() { *this = GateWait(); }
  // A TELEMETRY since the gate's frame's move began; still has had it already.
  void feed(const TrickGate& g, const kilo_telemetry_t& t, bool mirror, const perception::Stillness& still);
  // How the gate opens now (kGateNotYet: it holds). waited: ticks since its frame's last key was reached
  // (< 0: not yet).
  GateHow how(const TrickGate& g, const perception::Stillness& still, int64_t waited) const;

 private:
  // Still by this bound for g.still_readings in a row, all of them this gate's.
  bool at_rest(const TrickGate& g, perception::Still s, const perception::Stillness& still) const {
    return n_ >= g.still_readings && still.readings(s) >= g.still_readings;
  }
  uint32_t n_ = 0;        // readings it has had
  bool met_ = false;      // kGateRollPast: he has passed ...
  bool stalled_ = false;  // ... or come to rest short of it
};

}  // namespace tricks
}  // namespace kilo

#endif
