// way_out: the way out of a move: what plays from a stop on. A stop (a guard, a key) goes on into the planned way down
// where the frame he is in has one (tricks/model.h Trick.land_to), or straight back to the end posture. It begins at the
// first tick that can still be changed (link/body_clock.h open_tick()), from where the move has him then, standing on what he has on
// the floor there (state/moment.h between()).
//
// It is one description for the two who need it: the player sends its keys (tricks/player.cpp leave()), and the check
// of the stops (engine/stops.h) puts the same frames to the predictor, from the same moments.
#ifndef KILO_MIND_ENGINE_WAY_OUT_H
#define KILO_MIND_ENGINE_WAY_OUT_H
#include <stdint.h>
#include "engine/predict.h"
#include "state/moment.h"
#include "tricks/model.h"

namespace kilo {
namespace engine {

struct WayOut {
  uint8_t frame = 0;                      // the move's he was in, or on the way to ...
  uint8_t first = tricks::kNoLanding;     // ... and the one it goes on from; none: straight back
  uint8_t n = 0;                          // its frames; 0: there is no way
  uint8_t speed_q6 = tricks::kSpeedUnity;
  uint8_t end_posture = 0;
  state::Moment from;                     // where he is as it begins
  tricks::Keyframe frames[tricks::kMaxFrames] = {};
  state::Moment at[tricks::kMaxFrames];   // where the model has him at each one's end
  bool landing() const { return first != tricks::kNoLanding; }
  tricks::Trick trick() const;            // the frames as a move of their own, played once; it points into this
};

// Out of `t` (as it plays: p its prediction, mirrored with it), in frame `frame` and at `from`. ticks: the straight way's.
// False: no way (the end posture has no joints of its own).
bool way_out(const tricks::Trick& t, uint8_t speed_q6, const Prediction& p, uint8_t frame, const state::Moment& from, uint32_t ticks,
             WayOut* out);

// Its keys, `at` ticks after it begins, the first one `from` itself at 0.
struct WayKey {
  int32_t at;
  uint8_t frame;  // of the way
  bool eased;     // the way to it
  state::Moment m;
};
constexpr int kMostQueued = 8;  // more than the board holds
constexpr int kPieces = 8;      // a way eased along a cosine, sent as straight ones: within a degree of it over 90
constexpr int kMostWayKeys = (tricks::kMaxFrames << 1) + 1 + kMostQueued * (kPieces + 1);  // (each may cut a way of its own)
// queued: ticks (as `at`, ascending, kMostQueued at most) of keys of the move the body holds already. Each must be replaced, or he plays it: by where
// the way has him at that tick. How many keys.
int way_keys(const WayOut& w, const int32_t* queued, int n_queued, WayKey out[kMostWayKeys]);

}  // namespace engine
}  // namespace kilo

#endif
