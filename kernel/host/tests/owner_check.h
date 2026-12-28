// Who had the body, told again: a Mind test's recording run through the arbiter on the laptop (core/replay.h) says at
// every ACTIVITY what the mind recorded, refuses what was refused then and for the same reason, and ends where the
// mind is.
#ifndef KILO_HOST_TESTS_OWNER_CHECK_H
#define KILO_HOST_TESTS_OWNER_CHECK_H
#include <cstring>
#include <memory>
#include <vector>
#include "core/replay.h"
#include "tests/check.h"
#include "tests/records.h"

namespace kilo {

struct OwnerTally {
  uint32_t turns = 0, activities = 0, refused = 0;
};

inline OwnerTally check_who_had_him(const std::vector<Rec>& rs, const state::Owner& live, const char* what) {
  OwnerTally n;
  auto run = std::make_unique<Replay>();
  const state::Owner& o = run->owner();
  uint8_t refusal = KILO_KEY_REASON_NONE;  // the arbiter's, not answered yet
  auto same = [&](const kilo_now_activity_t& a, const std::string& name, const char* when, uint64_t t) {
    const kilo_now_activity_t b = o.now();
    CHECKF(a.holder == b.holder && a.asker == b.asker && a.flags == b.flags && name == o.name(),
           "%s, %s %.3f s: %s asker %u flags 0x%x '%s'; replayed %s asker %u flags 0x%x '%s'", what, when, (double)t / 1e6,
           kilo_activity_name(a.holder), a.asker, a.flags, name.c_str(), kilo_activity_name(b.holder), b.asker, b.flags,
           o.name());
  };
  for (const Rec& r : rs) {
    run->feed(r.kind, r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
    if (r.kind == KILO_WALK_RECORD_TURN) {
      n.turns++;
      if (run->ruled()) refusal = o.ruling().reason;
    } else if (r.kind == KILO_WALK_RECORD_ACTIVITY) {
      n.activities++;
      same(fields<kilo_now_activity_t>(r), texts(r, sizeof(kilo_now_activity_t))[0], "at", r.t_us);
    } else if (r.kind == KILO_WALK_RECORD_REQUEST && refusal != KILO_KEY_REASON_NONE) {
      const kilo_rec_request_t q = fields<kilo_rec_request_t>(r);
      CHECKF(!q.accepted && q.reason == refusal, "%s: a request answered %u, the arbiter's word %u", what, q.reason, refusal);
      refusal = KILO_KEY_REASON_NONE;
      n.refused++;
    }
  }
  CHECKF(n.turns > 0 && n.activities > 0, "%s: %u turns, %u activities", what, n.turns, n.activities);
  same(live.now(), live.name(), "at the end", rs.empty() ? 0 : rs.back().t_us);
  CHECKF(live.left_lying() == o.left_lying(), "%s: left lying %d, replayed %d", what, live.left_lying(), o.left_lying());
  return n;
}

}  // namespace kilo

#endif
