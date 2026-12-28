// walk_records: the walk's streams as they are recorded (protocol/wire.toml walk_plan, rec_walk_ask, rec_sway, rec_lean,
// rec_heading, rec_gyro_offset), and what was asked back from its record: one conversion for Kilo and for the laptop's
// run of the same stages over a recording (kernel/host/core/replay.h), so that the two compare byte for byte.
#ifndef KILO_MIND_ENGINE_WALK_RECORDS_H
#define KILO_MIND_ENGINE_WALK_RECORDS_H
#include "engine/heading.h"
#include "engine/solve.h"
#include "engine/sway.h"

namespace kilo {
namespace engine {

kilo_walk_plan_t plan_record(const TickPlan& p, bool sent);
kilo_rec_walk_ask_t ask_record(uint32_t tick, const Asked& a, bool begins);
Asked asked_of(const kilo_rec_walk_ask_t& r);
kilo_rec_sway_t sway_record(const Sway& s);
kilo_rec_lean_t lean_record(const Lean& l);
kilo_rec_heading_t heading_record(const HeadingHold& h);
kilo_rec_gyro_offset_t gyro_offset_record(uint16_t tick, const GyroBias& b);
// It is recorded when it says something else than the last one recorded.
bool says_else(const kilo_rec_gyro_offset_t& now, const kilo_rec_gyro_offset_t& said);

}  // namespace engine
}  // namespace kilo

#endif
