// limits: what Kilo is expected to hold, by what he has been shown to do. A limit is not a typed number: it is the
// recorded plays (spec [limits], written by kilo.logs.limits from every recording), and a move is judged against them:
//   HELD     plays that asked as much held, more than gave way under no more;
//   FAILS    as many gave way or more;
//   PROBE    nothing recorded says either way, and it is a step past what held;
//   UNTRIED  nothing recorded says, and it is further than a step.
// None refuses a move: it is what the check expects of it (expects(); engine/check.h), and each play tests that. Its
// recording is what moves the limit.
// How many plays are enough, and how many falls outweigh them, is [loops.evidence]'s, for the servos and for his balance alike.
// What a move asks is a curve (engine/servo_load.h): how long each group of leg servos carries more than each load
// level. A curve asks as much as another where it is no shorter at any level. A step is one load level heavier and
// [model.servo] probe_step_s longer; what another group held is a step too (the servos are of one kind). Plays that
// gave way under what more plays held are left out: it was not the load.
// The evidence is of the body he has ([[bodies]]): what another one held or fell in is history (spec [limits] plays)
// and no credit. Whether he keeps his balance in a move is shown by the plays of that move in its design now
// ([designs]) from the posture he is in: from sitting he throws himself up where from standing he only leans. So a new body,
// a new design or another posture starts with none and its first play is a probe. A play the watch stopped off balance failed
// as one he fell in did: the watch stops him where the board can no longer take the error back, and whether he would have
// come back is not known.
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

constexpr uint8_t kAnyPosture = 0xFF;
struct BalanceRow {
  const char* move;
  uint8_t from;                      // enum posture: he began it there; kAnyPosture: evidence that does not say
  uint16_t design, held, off, fell;  // off: the watch stopped it, or would have: neither held nor fell
};

// The mind judges by the one its MindConfig gives (MindConfig::limits): on Kilo spec_evidence().
// ... with the rule it is judged by, [loops.evidence]'s: how many plays that held are enough, how many falls outweigh them, and
// under how many plays what is shown is thin.
struct Rule {
  int held_min, thin_plays;
  engine::real fell_share;
};
inline Rule rule_of(const ModelNumbers& n) { return {n.loops.evidence.held_min, n.loops.evidence.thin_plays, (engine::real)n.loops.evidence.fell_share}; }
struct Evidence {
  const LoadRow* loads;
  uint32_t n_loads;
  const BalanceRow* balance;
  uint32_t n_balance;
  Rule rule = rule_of(kSpec);  // (until whoever judges by it gives the numbers he goes by)
};
Evidence spec_evidence(const ModelNumbers& n = kSpec);

struct Verdict {
  uint8_t says = KILO_LIMIT_SAYS_NONE;  // enum limit_says
  uint8_t group = 0;                    // the servos it is about (load())
  uint16_t held = 0, gave = 0;          // the plays that held as much, that gave way under no more; of his balance: held, failed
  engine::real kgcm = 0, asks_s = 0;    // where it is furthest past what its group held: more than kgcm for asks_s
  // What it lets one expect of a play (enum move_expects; HOLDS too where it asks nothing a limit is about).
  uint8_t expects() const {
    return says == KILO_LIMIT_SAYS_FAILS ? KILO_MOVE_EXPECTS_FAILS : says >= KILO_LIMIT_SAYS_PROBE ? KILO_MOVE_EXPECTS_PROBE : KILO_MOVE_EXPECTS_HOLDS;
  }
  // Shown by so few plays that the next can turn it ([loops.evidence] thin_plays): told, nothing goes by it.
  bool thin() const { return (says == KILO_LIMIT_SAYS_HELD || says == KILO_LIMIT_SAYS_FAILS) && held + gave < thin_plays; }
  int thin_plays = 0;  // the rule's
};
// The servos: the worst of the groups. NONE: no group is past the first level.
Verdict load(const Evidence& e, const engine::ServoLoad& asks, engine::real step_s);
// The balance of `move` (tricks/model.h MoveId) as `design` (0: a move with none) from posture `from` (kAnyPosture: not known,
// the plays from all of them): HELD, or FAILS (gave: he fell, or had to be stopped off balance). Neither recorded: PROBE, but
// where the model says he tips (tips) and not only with his centre of mass off by what it may be (in_a_corner): NONE.
Verdict balance(const Evidence& e, const char* move, uint16_t design, uint8_t from, bool tips, bool in_a_corner);

}  // namespace limits
}  // namespace kilo

#endif
