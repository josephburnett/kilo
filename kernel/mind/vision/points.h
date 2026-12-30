// points: the corners of one working picture (320 x 240 grey): places where the brightness turns sharply in two
// directions, so that a small patch around one can be found again to a fraction of a pixel whichever way the picture
// went. follow (follow.h) begins its tracks at them. The picture, the tracks there are, the gyro's samples, the keys sent
// and how the sensor exposes are the only inputs; nothing is kept from one picture to the next.
//
// The method: the gradient matrix. Over the patch about a place (`patch_px` a side) the brightness gradients' products are summed;
// the smaller of the matrix's two own values is the mean squared gradient in the patch's weakest direction (match.h
// Texture::weakest, the measure self_motion's blocks have as their texture). A flat place has none, an edge has it
// in one direction only, a corner in both. It is also the matrix the alignment by gradients (match.h align) solves
// with: a place scores high exactly when a patch there can be put back to a fraction of a pixel. The picture is cut
// into squares `cell_px` a side. Of each square the place with the highest score counts, if that is at least
// the bound and no place beside it scores higher, so one bright thing does not take them all; of those the best
// Tracks::kMost. Its place is the score's top among its neighbours, to a fraction of a pixel.
//
// The bound is the picture's own (corner_least): `corner_min` in a picture whose levels spread over `corner_spread` grey
// levels or more (from the level a hundredth is darker than to the bright level, light.h), less in a flatter one by the
// square of its spread, since every gradient of a dim picture is as much smaller; and never under `corner_noise`
// times what the sensor's noise alone scores at the gain and level in force ([model.camera] noise_read, noise_shot),
// so a dim scene gives its corners and a noisy black picture gives none.
//
// Only the squares that hold no track of the picture before are asked (follow would begin none there), and of those
// at most `cells_most` a picture, each in its turn by the picture's number: what the stage costs is so many squares'
// work and no more, whatever the picture holds. A picture with no tracks yet is covered in cells / cells_most pictures.
//
// Why this one: three were run on the same made pictures, a far wall of random patches turned, rolled and brought nearer
// by known amounts, with noise (kernel/host/tests/test_points.cpp holds this one to what it gives on made rooms). The segment test (16 pixels on a ring,
// 9 in a row brighter or darker, scored by how far) found 57 to 82 % of its places again at 2 grey levels of noise
// and 14 to 47 % within half a pixel, its places a median 0.6 to 0.8 px off: its score is the contrast of one ring,
// which says little of where a patch can be held. The gradient matrix found 61 to 88 % again, 32 to 81 % within half
// a pixel, 0.14 to 0.53 px off. The segment test as a sieve for the gradient matrix gave the matrix's places but no
// better, and its time goes with what the picture holds: on a wall busy all over it passed most pixels and took twice
// the whole matrix's time. The matrix costs the same for every square.
//
// A picture gives none, and says why: too dark to hold any (its levels spread over less than `dark_spread` times the
// sensor's noise: nothing in it but noise), or smeared by his own turning: how far the gyro and the head's keys say the
// picture turned in the time the sensor gathered light for it (cross/checks.h picture_turned; smeared_px), by the lens,
// is more than `blur_px`.
//
// Places are in 1/16 of a pixel from the picture's top left corner (a pixel's middle is half a pixel in). Whole
// numbers only past the settings; the same picture gives the same points on the Pi and on the laptop.
#ifndef KILO_MIND_VISION_POINTS_H
#define KILO_MIND_VISION_POINTS_H
#include <stdint.h>

#include "camera/camera.h"
#include "proto/kilo_model.h"
#include "cross/samples.h"
#include "state/pose.h"
#include "vision/light.h"
#include "vision/tracks.h"
#include "vision/working.h"

namespace kilo {
namespace state {
struct Body;
}
namespace vision {

constexpr int kPlace = 16;  // a place is in 1/16 of a pixel
// A point keeps this far from the picture's edge: the look follow takes of it (follow.h kLook), between the pixels, lies in
// the picture.
constexpr int kPointEdge = int(Numbers<float>().model.follow.look_px) / 2 + 2;

struct Point {
  uint16_t x, y;   // 1/16 px
  uint16_t score;  // the mean squared gradient in its weakest direction, (grey levels a pixel)^2 in 1/16; at most 65535
};

struct Points {
  uint32_t seq;   // the picture's
  uint64_t t_us;
  TracksSay say;
  uint8_t n;
  uint8_t level;     // the picture's mean brightness
  uint16_t blur;     // how far his turning smeared it, 1/16 px; 0xFFFF: the gyro or the sensor did not say
  Point of[Tracks::kMost];
};

struct Followed;

struct PointsWork {
  static constexpr int kCells = 24 * 18;  // the finest grid: 320 x 240 in squares of 13.3 px
  static constexpr int kCellMost = 32;    // ... and the coarsest's square
  static constexpr int kAsked = kCellMost + 2, kWide = kAsked + int(Numbers<float>().model.points.patch_px) - 1;
  bool taken[kCells];
  int32_t product[3][kWide * kWide];  // a square's pixels and those around: the gradients' products
  int32_t sum[3][kAsked * kAsked];    // ... summed over the patch about each of its places
};

// before: the tracks of the picture before (follow's output as it stands). light: of this picture.
void points(const state::Body& body, const Working& picture, const Followed& before, const cross::Samples& imu_raw,
            const state::Sent& sent, const Light& light, PointsWork& work, Points* out);

// How far a turn of the picture (deg: to the right, down, clockwise, cross/turn.h picture_turn) takes it, in pixels of
// the working picture: across by the lens, a roll as far as it takes the picture's corner. The one measure of smear.
double smeared_px(const state::Body& body, const double way[3]);
// The least score a corner has in a picture of this light, (grey levels a pixel)^2: the bound described above.
double corner_least(const state::Body& body, const Light& light);
// The picture holds nothing but noise.
bool too_dark(const state::Body& body, const Light& light);

}  // namespace vision
}  // namespace kilo

#endif
