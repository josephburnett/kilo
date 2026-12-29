// tracks.h: what the front half of sight hands the back half, once a picture: the points he follows
// and where each is in the working picture. `follow` makes it; the estimator (map/) reads it and
// nothing else of sight. docs/how-it-works.md, "Sight, the map and where he is".
#pragma once
#include <stdint.h>

namespace kilo::vision {

// One followed point in one picture.
struct Track {
  uint16_t id;      // the track's number: the same point keeps it from picture to picture; never reused in a boot
  uint16_t x, y;    // where it is in the working picture, in 1/16 of a pixel from its top left corner
  uint8_t age;      // pictures it has been followed over, held at 255
  uint8_t match;    // how alike the patch was to the track's, 0 (not at all) to 255 (the same); a new track has 255
};

// Why a picture gave no tracks, or fewer.
enum class TracksSay : uint8_t { OK = 0, BLURRED = 1, DARK = 2, NO_PICTURE = 3 };

// All of one picture's.
struct Tracks {
  static constexpr unsigned kMost = 160;
  uint32_t frame;      // the picture's number (FRAME), which dates it
  TracksSay say;
  uint8_t n;           // tracks in `of`
  uint8_t begun;       // of them, new in this picture
  uint8_t dropped;     // tracks of the picture before that were not found again
  Track of[kMost];
  // Bit i (of byte i / 8): `of[i]` is not where the camera's turn alone would have it: it is near and he is passing it,
  // or it moves by itself. Nothing is marked in a picture the gyro did not say the turn of.
  uint8_t moved[kMost / 8];
};

}  // namespace kilo::vision
