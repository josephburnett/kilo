// move_records: what is recorded of a move as it is made (MAKE, MADE), before it plays (FORESEE, FORESEEN, CHECK) and of its stops (STOP_WAYS), made
// here alone, for the recorder and for the laptop's run of the same stages over a recording (kernel/host/core/moves.cpp).
#ifndef KILO_MIND_ENGINE_MOVE_RECORDS_H
#define KILO_MIND_ENGINE_MOVE_RECORDS_H
#include "engine/check.h"
#include "engine/make.h"
#include "engine/predict.h"
#include "engine/stops.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace engine {

kilo_rec_make_t make_record(const MakeAsk& a);
MakeAsk make_of(const kilo_rec_make_t& r, const char* name);  // back again; name: kept by the caller
kilo_rec_made_t made_record(uint32_t id, const Making& m);
kilo_rec_foresee_t foresee_record(uint32_t run, const Foresee& a, uint8_t speed_q6, bool kept);
Foresee foresee_of(const kilo_rec_foresee_t& r);  // back again, without its trick
kilo_rec_foreseen_t foreseen_record(uint32_t run, const Predictor& p);
kilo_rec_check_t check_record(uint32_t run, const Checked& c);
kilo_rec_stop_ways_t stop_ways_record(uint32_t run, const StopFound& s);

}  // namespace engine
}  // namespace kilo

#endif
