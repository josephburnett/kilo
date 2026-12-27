// path: a trick as what the watch compares him with (watch/stages.h Path): each frame's way and stay on the watch's
// clock, with the attitude the model predicts at its end, the bend on the way, what he stands on and the room there.
//
// The attitudes are the move's own where it has them (Trick.track_a16, track_roll_a16), else the predictor's
// (engine/predict.h); the support and the rooms always the predictor's. A get-up has its own band and no room.
#ifndef KILO_MIND_TRICKS_PATH_H
#define KILO_MIND_TRICKS_PATH_H
#include <stdint.h>
#include "engine/predict.h"
#include "tricks/model.h"
#include "watch/stages.h"

namespace kilo {
namespace tricks {

// One frame more on a path: s's attitude, bend, support and rooms, its way `dur` ticks and its stay `hold` from
// tick *acc on, its band the watch's own and `wide` (a16). A path that is full is cut there.
void lay(const planner::BodyModel& m, watch::Segment s, int16_t wide, uint32_t dur, uint32_t hold, uint32_t* acc,
         watch::Path* out);
// The whole trick as it plays (mirrored with `mirror`, at speed_q6), its frames in play order. p: its prediction
// (mirrored as it plays), null when it has none (a get-up). m: the body it was planned on.
void play_path(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, bool mirror, const engine::Prediction* p,
               watch::Path* out);
// Its planned way down: the frames from `first` to the last, the first way beginning at at_us. (From any play path:
// what play_path gave, less what is not played any more.)
void landing_path(const planner::BodyModel& m, const Trick& t, uint8_t speed_q6, bool mirror, const engine::Prediction* p,
                  uint8_t first, uint32_t at_us, watch::Path* out);
// Straight back to a pose of this attitude (TELEMETRY a16) on all four feet, eased, over `ticks` from at_us.
void way_back_path(int16_t roll, int16_t pitch, uint32_t ticks, uint8_t frame, uint32_t at_us, watch::Path* out);

}  // namespace tricks
}  // namespace kilo

#endif
