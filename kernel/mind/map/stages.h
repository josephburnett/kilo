// stages: the estimator of where he is and the map (map/estimate.h, map/adjust.h) as the two stages the mechanism runs
// on sight's second core (protocol/streams.toml [stages]), and what it hands everything above it.
//
//   where_now    once a picture: makes of the body's streams what the estimator takes (how far the gyro turned him
//                about up and his feet pushed him since the picture before, how the camera stood by his attitude and
//                the head's joints, what the distance sensor read (its own reading, when it is fresh and an echo: the range the
//                loop filters goes by what only the loop knows, and the estimator holds each reading against the map itself),
//                and whether something his steps do not explain moves him (OFF_FEET, the mind's word),
//                takes in what map_adjust last worked out, and
//                runs the estimator. Its records are in Estimate::told: WHERE and SEEN_RESIDUAL every picture, the
//                rest when they change.
//   map_adjust   after a picture at which a keyframe was taken, or while he is lost: the slow side. It gives way
//                first: a run left out leaves the map as it was, and WHERE as good as the filter alone has it.
//   grid_now     after where_now, each picture: the grid of the floor (map/grid.h).
//   act_choose   after the grid: what he would best do next to know more (map/choose.h). It gives way first of all.
//   around_of    what is around Kilo now (state/around.h), from these: where he is, the landmarks, the grid and the choice.
//
// A picture's moment is its FRAME's, less the camera's lag ([sources.camera]); the gyro's samples and the keys sent
// are taken up to it. What the body's streams do not reach (a gap in the samples, a picture nobody dated) is said
// (WHERE NO_BODY) and costs him his heading's sureness, not his place.
//
// What a track looks like comes with TRACKS, once for each track (vision/tracks.h); the stage keeps the looks of the
// tracks that go on, by their numbers, so the estimator has a look for every track that was told of.
#ifndef KILO_MIND_MAP_STAGES_H
#define KILO_MIND_MAP_STAGES_H
#include "camera/camera.h"
#include "cross/samples.h"
#include "map/adjust.h"
#include "map/choose.h"
#include "map/estimate.h"
#include "map/grid.h"
#include "state/around.h"
#include "state/pose.h"
#include "state/reading.h"

namespace kilo {
namespace map {

void where_now(const state::Body& body, const vision::Tracks& tracks, const camera::Frame& frame, const cross::Samples& imu_raw,
               const state::Reading& telemetry, const state::Sent& pose, const state::OffFeet& off_feet, const Adjusted& map_adjusted, Estimate* out);
void map_adjust(const state::Body& body, const Estimate& where, AdjustWork& work, Adjusted* out);
// Whether map_adjust has anything to do after this picture.
inline bool adjust_due(const Estimate& where) { return where.key_new || where.astray(); }

void around_of(const Estimate& e, const Gridded& grid, const Chosen& chosen, uint64_t t_us, state::Around* out);

// How high his body's origin is, as where_now takes it: by the legs' keys at that tick while a stream has them, else as he
// stands (pitch, roll: the body's own, state/view.h Where).
double height_at(const state::Body& body, const state::Sent& sent, const state::Reading& r, uint16_t tick, double pitch, double roll);

}  // namespace map
}  // namespace kilo

#endif
