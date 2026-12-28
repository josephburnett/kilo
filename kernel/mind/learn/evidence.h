// evidence: what a learned number rests on, and what that allows: the one place that says when it is written, told or held
// back, and what makes little of it. Its numbers are [loops.evidence]'s; how well the number tells a boot it was not learned
// from is learn/held_out.h's.
//
// Two kinds of number. A tally says what happened (what he held, what the hardware survived, the battery a move took): it
// is written whatever it leaves over. An estimate says what will happen (a turn, a share): one that came to tell the boots
// left out worse than when it was last written, by more than worse_sds of its own spread, is told and not written.
#ifndef KILO_MIND_LEARN_EVIDENCE_H
#define KILO_MIND_LEARN_EVIDENCE_H
#include "learn/held_out.h"

namespace kilo {
namespace learn {

struct Rests {
  int boots = 0;
  bool his_body = false;   // a boot of the body he has now is among them
  bool tally = false;
  bool by_hand = false;    // its file is kept by a person: told, never written
  int boots_min = numbers().loops.evidence.boots_min;
  double told = NAN, value = NAN;  // the model's now, the recordings' (NAN: a table)
  double tolerance = 0;            // this close is the same
  double left_out = NAN, left_out_sd = NAN, nothing = NAN;  // HeldOut's
};

// What makes little of it, for the reader; nothing goes by it.
enum Caution : uint8_t { kFewBoots = 1, kNotHisBody = 2, kNoBetterThanNone = 4 };

struct Ruling {
  bool differs = false;   // the recordings put it elsewhere
  bool enough = false;    // from boots enough to be written
  bool worse = false;     // it tells the boots left out worse than when it was last written
  bool refused = false;   // ... and is an estimate nobody accepted
  bool writes = false;    // differs, enough, not refused, and not by hand
  uint8_t cautions = 0;   // enum Caution
};
// was: as it stood when it was last written (left_out NAN: never); accepted: a person took it although it is worse.
Ruling ruled(const Rests& now, const Rests& was, bool accepted);

}  // namespace learn
}  // namespace kilo

#endif
