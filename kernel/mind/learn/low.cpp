#include "learn/low.h"
#include <algorithm>

namespace kilo {
namespace learn {

namespace {
const LowBoot* find(const std::vector<LowBoot>& boots, uint32_t boot) {
  for (const LowBoot& b : boots)
    if (b.boot == boot) return &b;
  return nullptr;
}
bool has(const LowBoot& b, Fails kind, bool at_low) {
  return std::any_of(b.signs.begin(), b.signs.end(), [&](const LowSign& s) { return s.kind == kind && (!at_low || s.at_low); });
}
// The lowest the boot survived without a failure of the kind; 0: it cannot say.
int survived(const std::vector<LowBoot>& boots, const LowBoot& b, Fails kind) {
  if (b.low_mv == 0) return 0;
  if (kind == Fails::ServoGaveWay) return b.held_low_mv;
  if (kind == Fails::PiRestart) {  // (told by the next boot, of a mind that reads the flag)
    const LowBoot* next = find(boots, b.boot + 1);
    return next != nullptr && next->flag_read && !has(*next, kind, false) ? b.low_mv : 0;
  }
  if (kind == Fails::PiUndervoltage && !b.flag_read) return 0;
  return has(b, kind, true) ? 0 : b.low_mv;
}
}  // namespace

LowBounds low_bounds(const std::vector<LowBoot>& boots, const LowBounds& had) {
  LowBounds out = had;
  for (int k = 0; k < kFails; k++) {
    const Fails kind = (Fails)k;
    LowBound& o = out[(size_t)k];
    const auto here = [&](int boot) {
      return find(boots, (uint32_t)boot) != nullptr && (kind != Fails::PiRestart || find(boots, (uint32_t)boot + 1) != nullptr);
    };
    o.boot_at = o.sign_at = -1;
    if (here(o.failed_boot)) o.failed_mv = o.failed_boot = 0, o.failed_ms = 0;
    if (here(o.survived_boot)) o.survived_mv = o.survived_boot = 0;
    for (size_t i = 0; i < boots.size(); i++) {
      const LowBoot& b = boots[i];
      for (size_t j = 0; j < b.signs.size(); j++) {
        const LowSign& s = b.signs[j];
        if (s.kind != kind || s.mv <= o.failed_mv) continue;
        o.failed_mv = s.mv, o.failed_boot = (int)b.boot - (kind == Fails::PiRestart), o.failed_ms = s.ms;
        o.boot_at = (int)i, o.sign_at = (int)j;
      }
      if (const int low = survived(boots, b, kind); low != 0 && (o.survived_mv == 0 || low < o.survived_mv)) o.survived_mv = low, o.survived_boot = (int)b.boot;
    }
  }
  return out;
}

int low_floor(int cell_floor_mv, const std::array<bool, kFails>& raises, const LowBounds& b) {
  int mv = cell_floor_mv;
  for (size_t k = 0; k < b.size(); k++)
    if (raises[k]) mv = std::max(mv, b[k].failed_mv);
  return mv;
}

LowJudged low_judged(const std::vector<LowBoot>& boots) {
  LowJudged j;
  for (const LowBoot& b : boots) {
    std::array<int, kFails> least{};  // what the others survived
    for (const LowBoot& other : boots)
      for (int k = 0; k < kFails; k++)
        if (other.boot != b.boot)
          if (const int low = survived(boots, other, (Fails)k); low != 0 && (least[(size_t)k] == 0 || low < least[(size_t)k])) least[(size_t)k] = low;
    for (const LowSign& s : b.signs)
      if (s.mv != 0) j.signs++, j.unforeseen += least[(size_t)s.kind] != 0 && s.mv > least[(size_t)s.kind];
  }
  return j;
}

}  // namespace learn
}  // namespace kilo
