// tracks.h: what the front half of sight hands the back half, once a picture: the points he follows, where each is
// in the working picture, and what each looks like. `follow` makes it; the estimator (map/) reads it and nothing else
// of sight. docs/how-it-works.md, "Sight, the map and where he is".
//
// A track's number. The same point keeps its number from picture to picture, also over the [model.follow]
// lost_pictures in a row it may not be seen in. Once it has not been seen for longer the track has ended, and its
// number is free: the numbers come round after 65536 tracks (some quarter of an hour), and follow gives none that a
// track still has. So a number names a track only while that track is followed, and whoever keeps a number (the
// estimator: a landmark's track, a track set aside) lets it go once more than lost_pictures frames have passed since
// it was last seen with it (map/estimate.h).
#pragma once
#include <stdint.h>

namespace kilo::vision {

constexpr uint16_t kNoTrack = 0xFFFF;  // no track has this number

// One followed point in one picture.
struct Track {
  uint16_t id;      // the track's number (above)
  uint16_t x, y;    // where it is in the working picture, in 1/16 of a pixel from its top left corner
  uint8_t age;      // pictures it has been followed over, held at 255
  uint8_t match;    // how alike the patch was to the track's, 0 (not at all) to 255 (the same); a new track has 255
};

// Why a picture gave no tracks, or fewer.
enum class TracksSay : uint8_t { OK = 0, BLURRED = 1, DARK = 2, NO_PICTURE = 3 };

// All of one picture's.
struct Tracks {
  static constexpr unsigned kMost = 160;
  static constexpr unsigned kLooks = 8;     // looks said in one picture at most: describing one takes time
  static constexpr unsigned kLookBytes = 32;
  uint32_t frame;      // the picture's number (FRAME), which dates it
  TracksSay say;
  uint8_t n;           // tracks in `of`
  uint8_t begun;       // of them, new in this picture
  uint8_t dropped;     // tracks of the picture before that were not found again
  Track of[kMost];
  // Bit i (of byte i / 8): `of[i]` is not where the camera's turn alone would have it: it is near and he is passing it,
  // or it moves by itself. Nothing is marked in a picture the gyro did not say the turn of.
  uint8_t moved[kMost / 8];
  // What a track looks like (follow.h describe: 256 bits, of the thing and not of how he held his head), for finding
  // the place again much later. Each track's look is said once, in this picture or one soon after it began: the
  // oldest track that has none first, kLooks a picture at most. look[k] is of the track of[look_of[k]].
  uint8_t looks;
  uint8_t look_of[kLooks];
  uint8_t look[kLooks][kLookBytes];
};

}  // namespace kilo::vision
