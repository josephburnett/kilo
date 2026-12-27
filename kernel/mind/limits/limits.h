// limits: what Kilo may be asked, by what he has been shown to do. A limit that refuses a move is not a typed
// number: it is the recorded plays (spec [limits], written by kilo.logs.limits from every recording), and a move is
// judged against them:
//   HELD     plays that asked as much held, more than gave way under no more: it plays;
//   FAILS    as many gave way or more: refused;
//   PROBE    nothing recorded says either way, and it is a step past what held: it plays, recorded as a probe, with
//            the watch on. Its recording is what moves the limit;
//   UNTRIED  further than a step: refused, so that the limit is come up to and not jumped past.
// What a move asks is a curve (engine/servo_load.h): how long each group of leg servos carries more than each load
// level. A curve asks as much as another where it is no shorter at any level. A step is one load level heavier and
// [model.servo] probe_step_s longer; what another group held is a step too (the servos are of one kind). Plays that
// gave way under what more plays held are left out: it was not the load.
#ifndef KILO_MIND_LIMITS_LIMITS_H
#define KILO_MIND_LIMITS_LIMITS_H
#include <stdint.h>
#include "engine/servo_load.h"

namespace kilo {
namespace limits {

struct LoadRow {
  const char* move;
  uint8_t group;  // enum servo_group
  uint8_t gave;   // 1: they gave way
  uint16_t plays, first_boot, last_boot;
  uint16_t past_cs[engine::kLoadLevels];
};

struct BalanceRow {
  const char* move;
  uint16_t design, held, off, fell;  // off: stopped by the watch, neither held nor fell
};

// The mind judges by the one its MindConfig gives (MindConfig::limits): on Kilo spec_evidence().
struct Evidence {
  const LoadRow* loads;
  uint32_t n_loads;
  const BalanceRow* balance;
  uint32_t n_balance;
};
Evidence spec_evidence();

struct Verdict {
  uint8_t says = KILO_LIMIT_SAYS_NONE;  // enum limit_says
  uint8_t group = 0;                    // the servos it is about (load())
  uint16_t held = 0, gave = 0;          // the plays that held as much, that gave way under no more
  engine::real kgcm = 0, asks_s = 0;    // where it is furthest past what its group held: more than kgcm for asks_s
  bool refuses() const { return says == KILO_LIMIT_SAYS_UNTRIED || says == KILO_LIMIT_SAYS_FAILS; }
};
// The servos: the worst of the groups. NONE: no group is past the first level.
Verdict load(const Evidence& e, const engine::ServoLoad& asks, engine::real step_s);
// The balance of `move` as `design`: HELD or FAILS (he fell); NONE: neither recorded.
Verdict balance(const Evidence& e, const char* move, uint16_t design);

}  // namespace limits
}  // namespace kilo

#endif
