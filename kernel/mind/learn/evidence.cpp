#include "learn/evidence.h"
#include "learn/numbers.h"

namespace kilo {
namespace learn {

Ruling ruled(const Rests& now, const Rests& was, bool accepted) {
  Ruling r;
  r.differs = !isnan(now.value) && fabs(now.value - now.told) > now.tolerance;
  r.enough = now.boots >= now.boots_min;
  // (NAN on either side compares false: nothing to compare is not worse)
  r.worse = now.left_out > was.left_out + numbers().loops.evidence.worse_sds * (isnan(was.left_out_sd) ? 0 : was.left_out_sd);
  r.refused = r.worse && !now.tally && !accepted;
  r.writes = r.differs && r.enough && !r.refused && !now.by_hand;
  if (now.boots < numbers().loops.evidence.boots_min) r.cautions |= kFewBoots;
  if (now.boots > 0 && !now.his_body) r.cautions |= kNotHisBody;
  if (now.left_out >= now.nothing) r.cautions |= kNoBetterThanNone;
  return r;
}

}  // namespace learn
}  // namespace kilo
