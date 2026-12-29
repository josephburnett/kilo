// play: what a play shows of the model: whether his legs held or gave way, whether he kept his balance. The definitions
// the evidence of what he can do rests on ([limits], limits/limits.h), the strength of his servos against the pack's
// voltage and the margin a move keeps are all from here. Its numbers are [loops.plays]'s.
//
// A play (record/plays.h Play) counts when it began on the body and neither failed nor was refused. A fall in it is
// kernel/host/core/falls.h's; whether he went off balance the watch's stop on Kilo (Play::off_balance, as the run card
// counts them).
#ifndef KILO_MIND_LEARN_PLAY_H
#define KILO_MIND_LEARN_PLAY_H
#include <stdint.h>
#include <vector>
#include "learn/stats.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace learn {

// How it ended, for his balance: he fell in it (he went over, or came down hard: falls.h); the watch stopped it; it ran to its end; a newer key's move
// took its place; a stop was asked for (a key, the guard, the behaviour, the battery), which says nothing of him.
// Held: it ran to its end, he did not go over, and today's watch, run over his readings, would have let it. One that ran to
// its end past what the watch allows Lurched: nobody stopped it and he came back, which is no evidence that the move is
// safe. (A recording whose keys are not in it cannot be judged so: what is known of its play is kl_play worst_deg.)
enum class Outcome : uint8_t { Held, OffBalance, Fell, Replaced, Stopped, Lurched, kCount };
const char* outcome_name(Outcome o);  // "held", "off balance", ...
// rule: enum watch_rule, that would have stopped it (one about his legs, NOT_UP, says nothing of his balance).
Outcome outcome_of(bool fell, bool off_balance, bool done, bool replaced, uint8_t rule = KILO_WATCH_RULE_NONE);
inline bool tells_balance(Outcome o) { return o == Outcome::Held || o == Outcome::OffBalance || o == Outcome::Fell || o == Outcome::Lurched; }

// What it says of the servos: GaveWay: the watch's rule NOT_UP (his front feet lifted and he did not rise); Held: it ran
// to its end and no rule of the watch, on Kilo or run again, had him off the model; None: anything else.
enum class Legs : uint8_t { None, Held, GaveWay };
Legs legs_of(uint8_t rule, Outcome o);  // rule: enum watch_rule, that stopped it or would have

// ---- the strength of his servos against the pack ---------------------------------------------------------------------
// Of the plays whose peak load is high_load of hold_kgcm or more, with the pack at rest known: P(gave way) =
// 1 / (1 + exp(-(w0 + w1 load + w2 (V - at_mv)))), when there are enough of each over enough of the pack.
struct Pull {
  double kgcm;
  int rested_mv;  // 0: not known
  Legs legs;
};
struct Strength {
  double high_kgcm = 0;
  int held = 0, gave = 0, span_mv = 0;
  double held_most = NAN, gave_least = NAN;
  bool enough = false, separates = false;  // separates: the load alone parts them, so there is no finite fit
  double kgcm = NAN, kgcm_sd = NAN, per_volt = NAN, per_volt_sd = NAN;  // he gives way at, with the pack at at_mv
};
Strength strength(const std::vector<Pull>& plays, double hold_kgcm);

// ---- the margin a move keeps -------------------------------------------------------------------------------------------
struct Kept {
  double margin_mm;
  bool held;      // else he fell or went off balance
  bool own_path;  // a move with checks of its own (the rear-up): counted apart
  int8_t tips;    // today's predictor says he tips; -1: not asked
};
struct Margin {
  int held = 0, over = 0, own_held = 0, own_over = 0;
  int asked = 0, over_refused = 0, over_passed = 0, held_refused = 0, held_passed = 0;
  double over_most = NAN, held_least = NAN;
  bool known = false, overlap = false, enough = false;  // known: some held and some did not
  int between = 0;  // plays in the overlap
  double rule = NAN;  // halfway, where a margin separates them
};
Margin margin(const std::vector<Kept>& plays);

}  // namespace learn
}  // namespace kilo

#endif
