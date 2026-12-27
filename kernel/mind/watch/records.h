// records: the watch's streams as they are recorded (protocol/wire.toml rec_path, rec_way, rec_expected,
// rec_residual, rec_judged) and back: what goes in, so that the same stages run again over a recording
// (kernel/host/core/replay.h) get what they got on Kilo; and what comes out, so that the two compare byte for byte.
#ifndef KILO_MIND_WATCH_RECORDS_H
#define KILO_MIND_WATCH_RECORDS_H
#include "watch/stages.h"

namespace kilo {
namespace watch {

kilo_rec_path_t path_record(const Path& p, bool fresh);
kilo_rec_way_t way_record(const Path& p, uint8_t i);
// A path from its records: the PATH begins it, each WAY fills one place. False: a WAY of none, or out of order.
void begin_path(const kilo_rec_path_t& r, Path* out);
bool add_way(const kilo_rec_way_t& r, Path* out);  // out->n counts them up to the PATH's

kilo_rec_expected_t expected_record(const Path& p, const At& at, const Expected& e);
At at_of(const kilo_rec_expected_t& r);
kilo_rec_residual_t residual_record(const At& at, const Residual& r);
kilo_rec_judged_t judged_record(const At& at, const Judged& j);
// It is recorded when a rule applied or something was asked.
inline bool says_something(const Judged& j) { return j.flags != 0 || j.action != KILO_WATCH_ACTION_NONE; }

// The attitude a walk's one way has for a reading: the pitch PLAN gives (the feet's plane) for the tick whose key the
// servos show then, their dead time earlier (a16, as recorded), on TELEMETRY's zero.
uint16_t plan_tick(const BodyModel& m, uint16_t reading_tick);
int16_t walk_pitch(const BodyModel& m, int16_t plan_a16);

}  // namespace watch
}  // namespace kilo

#endif
