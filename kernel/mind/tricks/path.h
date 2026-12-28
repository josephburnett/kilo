// path: a trick as what the watch compares him with (watch/stages.h Path): each frame's way and stay on the watch's
// clock, with the attitude the model predicts at its end, the bend on the way, what he stands on and the room there.
//
// Each is the prediction's moment (engine/predict.h): the predictor's, or a get-up's own (Trick.own), which has a band
// and no room.
#ifndef KILO_MIND_TRICKS_PATH_H
#define KILO_MIND_TRICKS_PATH_H
#include <stdint.h>
#include "engine/predict.h"
#include "tricks/model.h"
#include "watch/stages.h"

namespace kilo {
namespace tricks {

// The whole trick as it plays (at speed_q6), its frames in play order. p: its prediction, mirrored as it plays; one of
// no frames: nothing to compare with.
void play_path(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, watch::Path* out);
// The frames of a further trick, played once straight after what `out` has, predicted from where that ends (a move of
// more frames than a trick holds, its loop written out: the laptop's).
void play_on(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, watch::Path* out);
// Its planned way down: the frames from `first` to the last, the first way beginning at at_us. (From any play path:
// what play_path gave, less what is not played any more.)
void landing_path(const Trick& t, uint8_t speed_q6, const engine::Prediction& p, uint8_t first, uint32_t at_us,
                  watch::Path* out);
// Straight back to `to` (a posture's moment), eased, over `ticks` from at_us.
void way_back_path(const state::Moment& to, uint32_t ticks, uint8_t frame, uint32_t at_us, watch::Path* out);

}  // namespace tricks
}  // namespace kilo

#endif
