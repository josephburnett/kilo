// low: what the hardware survived on a low pack and where it failed ([battery.bounds]), and the floor of the move rule
// ([battery] move_floor_mv): from each boot's lowest true voltage and its signs of a failure (kilo.logs.lowpack reads both
// out of a recording).
#ifndef KILO_MIND_LEARN_LOW_H
#define KILO_MIND_LEARN_LOW_H
#include <stdint.h>
#include <array>
#include <vector>

namespace kilo {
namespace learn {

// The kinds of [battery.bounds], in its order.
enum class Fails : uint8_t { BoardLimp, BoardRestart, PiUndervoltage, PiRestart, ServoGaveWay, kCount };
constexpr int kFails = (int)Fails::kCount;

struct LowSign {
  Fails kind = Fails::BoardLimp;
  int mv = 0;            // the true voltage at it; 0: not known
  int64_t ms = 0;        // the mind's clock
  bool at_low = false;   // it came with the boot's lowest: that low was not survived
};
struct LowBoot {
  uint32_t boot = 0;
  int low_mv = 0;        // the lowest; 0: none read
  int held_low_mv = 0;   // the lowest during a play whose servos held; 0: none
  bool flag_read = false;  // his mind asked for the Pi's under-voltage flag
  std::vector<LowSign> signs;
};
struct LowBound {
  int survived_mv = 0, survived_boot = 0;  // the lowest with no failure of the kind; 0: no recording
  int failed_mv = 0, failed_boot = 0;      // the highest at a failure of it; 0: none yet
  int64_t failed_ms = 0;
  int boot_at = -1, sign_at = -1;  // which sign that was, of the boots given; -1: `had`'s
};
using LowBounds = std::array<LowBound, kFails>;

// The boots in their order. had: the spec's now: it stands in for boots not given and for no other: where the boot a bound came
// from is here, its recording says what it was. (The Pi's restart in a boot is told by the next boot.)
LowBounds low_bounds(const std::vector<LowBoot>& boots, const LowBounds& had);
// raises[k]: a failure of the kind raises the floor over the cells' bottom.
int low_floor(int cell_floor_mv, const std::array<bool, kFails>& raises, const LowBounds& b);

// Each sign put to what the other boots survived: how many there are with a voltage, and at how many of them the others had said
// that he goes lower than that unharmed.
struct LowJudged {
  int signs = 0, unforeseen = 0;
};
LowJudged low_judged(const std::vector<LowBoot>& boots);

}  // namespace learn
}  // namespace kilo

#endif
