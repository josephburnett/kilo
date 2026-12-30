// follow: the points he follows from picture to picture (vision/tracks.h: what the back half of sight reads, and all it
// reads). Its inputs are the working picture, its corners (points.h), and what the gyro and the head's keys say of how the
// camera turned since the picture before; what it keeps from one picture to the next lies in its output, as a check's does.
//
// For each track, once a picture:
//   1. Predict. Where the camera's turn puts the place it had (cross/checks.h picture_turned, the piece sight_check
//      holds the whole picture to; cross/turn.h picture_place and the lens of state/view.h for one pixel), and on
//      from there by what the track itself did beyond the turn in the picture before, for as long as this picture
//      came after it (the pictures come less often while the camera's frame is long): a near thing he walks past
//      goes on as it went. When the gyro or the head's keys do not say how he turned (none heard, a gap), the
//      picture's own motion stands in (MOTION of the same two pictures); when that cannot be used either, the place
//      it had. A track that is not found where the gyro has it is looked for once more where the picture's own
//      motion has it, when that is another place: the lens's scale and the delays between the gyro, the head and the
//      camera are not measured, and in a fast turn a wrong one of them puts every track pixels off.
//   2. Search. The track's look, a patch kept from when it began, turned by how far the picture has rolled since
//      (the gyro's sum: no orientation is worked out from the picture), is held against the picture at every
//      `search_every_px` within `search_px` of the predicted place (`search_new_px` for a track begun in the picture
//      before, whose own motion is not known yet), unless it matches where it is predicted well enough to need no new
//      look. The measure is
//      match.h's cost: one less the correlation squared, so neither brightness nor contrast counts; the same as a
//      block of self_motion.
//   3. Refine. From the best of those to a fraction of a pixel by the brightness gradients (match.h align, the same
//      code).
//   4. Accept. The match there is at least `match_pct`; else the track is not seen in this picture. One not seen
//      for more than `lost_pictures` in a row is dropped; until then it is carried on by the turn and looked for
//      again, with the number it had.
// A picture his turning smeared by more than `blur_px` shows no track (the gyro's rate over the time the sensor gathered
// light, as points has it); one smeared less, but too far for points to take new corners from, still does.
// A track's look is the one it began with, so it cannot creep onto something else a little a picture. It is taken
// again, at the place just found, only when the match has fallen under `refresh_pct` and is still accepted: the
// thing has come nearer or is seen from another side. Each taking adds one refinement's error to the place, no
// more.
// What a track looks like (describe, below) is said once, in the picture it began in or one soon after: at most
// Tracks::kLooks a picture, the oldest track without one first, so that the stage's time stays bounded. Upright is by
// the board's attitude at the last reading and the head's keys: it need be right to a few degrees only.
// Two tracks that have come within `merge_px` of each other are one: the younger goes. A corner of points with
// no track within `apart_px` begins a new one, while there are fewer than `tracks_most`: the stage's time goes with
// how many it follows, and that number is its bound.
//
// What a track did beyond the camera's turn says what it is: nothing (far, and still), a near thing he is passing,
// or a thing that moves by itself. One further off the turn's place than `own_px` is marked (Tracks::moved), not
// dropped: the back half tells which it is.
//
// The tracks' shared motion (self_motion.h shared_motion: the consensus the blocks have) is held against MOTION by
// tracks_check; what is left is TRACKS_RESIDUAL.
#ifndef KILO_MIND_VISION_FOLLOW_H
#define KILO_MIND_VISION_FOLLOW_H
#include <stdint.h>

#include "cross/samples.h"
#include "proto/kilo_protocol.h"
#include "state/pose.h"
#include "state/reading.h"
#include "vision/points.h"
#include "vision/self_motion.h"

namespace kilo {
namespace vision {

// A look is so many pixels a side (the patch compared and its rim, turned any way), and so is the patch: they size the
// memory, so they are the compiled model's.
constexpr int kLook = int(Numbers<float>().model.follow.look_px), kPatch = int(Numbers<float>().model.follow.patch_px);
static_assert(kLook % 2 == 1 && kPatch % 2 == 1, "a look and a patch have a middle pixel");
static_assert(kPointEdge >= kLook / 2 + 2, "a point's look lies in the picture");

// A track as follow keeps it.
struct Kept {
  uint16_t id;
  uint8_t age, lost;   // pictures it was followed over (held at 255); pictures in a row it was not seen in
  uint8_t match;       // Track's, when it was last seen
  bool seen;           // in this picture
  bool both;           // ... and in the one before
  bool moved;          // off the place the turn has for it
  int32_t x, y;        // where it is, or where the turn carried it to, 1/256 px from the picture's top left corner
  int32_t was_x, was_y;  // ... in the picture before
  int32_t own_x, own_y;  // what it did beyond the turn, the last time it was seen, 1/256 px a picture
  int32_t roll;        // how far the picture had rolled when its look was taken (Followed::roll then)
  bool described;      // what it looks like has been said (Tracks::look)
  uint8_t look[kLook * kLook];
};

// follow's output: TRACKS, and what it keeps for the next picture.
struct Followed {
  Tracks tracks = {};
  uint64_t t_us = 0;      // the picture's; 0: none yet
  uint32_t period_us = 0; // from the picture before to it; 0: not known
  uint32_t seq = 0;
  bool turn_known = false;  // the gyro and the head said how the camera turned since the picture before
  bool by_motion = false;   // they did not, and the tracks were looked for where the picture's own motion (MOTION) has them
  int16_t turn[3] = {};   // ... and how: what he sees to the right, down, clockwise, deg/256
  int32_t roll = 0;       // the sum of those rolls since the first picture, deg/256
  uint16_t next_id = 0;
  uint16_t ids = 0;       // tracks begun since the start (it wraps as next_id does)
  uint8_t n = 0;          // of `kept`, in the order of their numbers' giving: the oldest first
  // The tracks seen in this picture and the one before: what they did together, MOTION's way (of the reduced picture).
  bool shared_any = false;
  Shared shared = {};
  uint8_t both = 0;       // how many those were
  int16_t off_x = 0, off_y = 0;  // where they are, less where the turn has them: the middle one of them, 1/256 px
  Kept kept[Tracks::kMost];
};

struct FollowWork {
  Block blocks[Tracks::kMost];
};

// telemetry: the last reading, for which way is up in the picture (what a track looks like is said upright).
// How fast the camera may turn (deg/s, sideways or up and down) while the sensor gathers light for gathered_us, for a
// picture to be smeared no further than `blur_px`: the rate at which a look still shows its tracks.
double follow_dps(const state::Body& body, double gathered_us);
// The other way: how long the sensor may gather light (us) while the picture moves at px_s (px of the working picture a
// second: points.h smeared_px over the time) for it to be smeared no further than that.
double follow_us(const state::Body& body, double px_s);

void follow(const state::Body& body, const Working& picture, const Points& points, const SelfMotionResult& motion,
            const cross::Samples& imu_raw, const state::Reading& telemetry, const state::Sent& sent, FollowWork& work, Followed* io);

// The tracks' shared motion less the picture's own (MOTION, when it is of the same picture and can be used), and how
// far they lie from where the camera's turn has them.
struct TracksOff {
  bool any = false;
  kilo_rec_tracks_residual_t residual = {};
};
void tracks_check(const state::Body& body, const Followed& followed, const SelfMotionResult& motion, TracksOff* out);

// TRACKS as it is recorded, and what the back half is handed, from its record.
void record_of(const Followed& f, kilo_rec_tracks_t* out);
void tracks_of(const kilo_rec_tracks_t& r, Tracks* out);

// What a point looks like, for finding the place again much later, from another side or in other light: kDescribed
// bytes of bits, each whether one small spot near it is brighter than another (the spots: the same pairs every time,
// within kDescribedReach pixels). The pairs are turned by `upright_deg`, how far clockwise the picture is turned from
// upright (his roll and the head's), so the bits are of the thing and not of how he held his head. Two looks of one
// place differ in few bits, two places in about half (described_apart counts them).
// False: the point is too near the picture's edge.
constexpr int kDescribed = Tracks::kLookBytes;
constexpr int kDescribedReach = 12;
bool describe(const Working& picture, uint16_t x, uint16_t y, double upright_deg, uint8_t out[kDescribed]);
int described_apart(const uint8_t a[kDescribed], const uint8_t b[kDescribed]);

}  // namespace vision
}  // namespace kilo

#endif
