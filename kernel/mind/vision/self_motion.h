// self_motion: how the picture moved between two consecutive reduced grey pictures: a shift, a turn about the
// optical axis, and how far to trust them. The pictures are the only input. What moved (his head, his body or
// the thing he looks at) is not decided here: that takes the gyro and the commanded head, which are other streams.
//
// The method: matching blocks of the picture, and a consensus among them.
//   1. Search. Both pictures shrunk to 40 x 30 (the small picture). Each block of the grid is compared (normalised
//      correlation, so neither brightness nor contrast matters) with every place within the search range. For
//      every shift and turn the blocks' costs at the places it sends them to are averaged, each cost cut off at
//      kCostCap. The lowest average wins. The cut-off keeps a block that moved by itself from outvoting
//      the rest, and the second lowest average, somewhere else, tells a repeated texture.
//   2. Refine. Each block is searched around that answer at 80 x 60 (the middle picture), then aligned to a
//      fraction of a pixel in the picture itself by its brightness gradients (Lucas-Kanade). A block that is
//      not found there is looked for where the search saw it best by itself. That gives one measured
//      displacement a block.
//   3. Agree. Pairs of blocks each propose a shift and a turn; the proposal most blocks agree with, within
//      agree_width_pct, wins and is fitted again to all that agree by least squares. The blocks left are asked
//      the same, which tells whether something else moves as one.
//
// Why this one: three methods were run on the same made pictures. Phase correlation gives no turn, was off by
// over a pixel in many pairs that turn, and takes the motion of a thing that covers a quarter of the picture.
// Aligning the whole picture by its gradients, coarse to fine, is the finest while all of it moves as one (a few
// thousandths of a pixel, against two to three hundredths here), but a thing over a quarter of the picture pulls it
// five times further off than it does here, and one over 40 % takes it over with nothing to show for it. Here
// such a thing is outvoted or told, and the blocks are what later stages (features, geometry) need anyway.
//
// Whole numbers only, no floating point, no allocation, no state kept between calls: the same two pictures
// and settings give the same result, bit for bit, on the Pi and on the laptop. It needs the body
// model's header and nothing else.
//
// Axes: x to the right, y down, from the picture's middle. A thing at p in the first picture is at
// R(roll) p + shift in the second; roll is positive clockwise as the picture is seen.
//
// What it cannot tell: a thing that moves by itself and fills the picture looks like his own motion;
// a texture that repeats further apart than the search range can match one repeat off when the
// motion is larger than the range. The gyro settles both.
#ifndef KILO_MIND_VISION_SELF_MOTION_H
#define KILO_MIND_VISION_SELF_MOTION_H
#include <stdint.h>

#include "planner/model.h"

namespace kilo {
namespace vision {

// The reduced picture is 80 x 60 or 160 x 120: its size comes with it. The method shrinks either to the same
// middle and small picture, so the grid, the search range (a share of the picture) and the tests are the same,
// and what is in pixels is in those of the picture given.
constexpr int kSmallW = 40, kSmallH = 30;
constexpr int kMidW = 2 * kSmallW, kMidH = 2 * kSmallH;
constexpr int kMaxWidth = 2 * kMidW, kMaxHeight = 2 * kMidH;
using Settings = planner::BodyModel::CameraMotion;  // the model's numbers for this stage (spec [model.camera_motion])
constexpr int kCols = Settings::kCols, kRows = Settings::kRows;
constexpr int kBlocks = kCols * kRows;
constexpr int kSubPx = 256;    // shifts and places are in 1/256 of a pixel
constexpr int kSubDeg = 256;   // turns are in 1/256 of a degree

// 8-bit grey, row after row, each `stride` bytes after the one before.
struct Picture {
  const uint8_t* px;
  int width, height, stride;
};

enum class BlockState : uint8_t {
  AGREES,    // measured, and moves as the picture does
  DIFFERS,   // measured, and moves otherwise: it moves by itself, is near while the rest is far, or is wrong
  NO_MATCH,  // it has texture, but nothing within reach in the second picture looks like it
  FLAT,      // no texture, or only along one direction: its motion cannot be measured
  OUTSIDE,   // masked, or the motion takes it out of the picture or under the mask
};

struct Block {
  int16_t x, y;      // where it is in the first picture, from the middle, 1/256 px (AGREES, DIFFERS, NO_MATCH)
  int16_t dx, dy;    // how far it went, 1/256 px (AGREES, DIFFERS; else 0)
  uint16_t texture;  // mean squared gradient in its weakest direction, (grey levels a pixel)^2 in 1/16; at most 65535
  uint8_t match;     // how alike the two places look, percent (100: the same up to brightness and contrast)
  BlockState state;
};

// Which test holds the quality down most. NONE: quality is 100.
enum class Doubt : uint8_t {
  NONE,
  BAD_INPUT,    // the pictures are not of one of the two sizes, or not of the same one
  FLAT,         // too few blocks with texture: dark, blurred, or a bare wall
  NO_MATCH,     // no shift within the range makes the two pictures alike: too large a motion, or another view
  REPEATED,     // another shift fits nearly as well: a repeated or striped texture
  DISAGREE,     // too few of the measured blocks move together
  TWO_MOTIONS,  // many blocks share another motion: something large moves by itself, and either may be it
};

struct SelfMotion {
  int16_t shift_x, shift_y;  // 1/256 px
  int16_t roll;              // 1/256 degree
  uint8_t quality;           // 0..100: the worst of the tests below; 0: do not use the motion (it is then zero)
  Doubt doubt;               // the test that gave it
  uint8_t textured;          // blocks that could be measured: AGREES, DIFFERS and NO_MATCH
  uint8_t agreeing;          // blocks that AGREE
  uint8_t others;            // blocks that share another motion (the most that do; 0 below three)
  uint8_t fit;               // how alike the pictures are at the best shift of the search, percent
  uint8_t margin;            // how much better that is than the best shift elsewhere, percent
  uint16_t spread;           // rms distance of the agreeing blocks from the fitted motion, 1/256 px
};

struct SelfMotionResult {
  SelfMotion motion;
  Block blocks[kBlocks];  // row after row from the top left
};

// The working memory: the caller's, fixed, nothing in it is kept from one call to the next.
struct SelfMotionWork {
  static constexpr int kReach = kSmallW * Settings::kSearchPct / 100;  // small-picture pixels
  static constexpr int kSide = 2 * kReach + 1;
  static constexpr uint8_t kNowhere = 255;  // cost: that place is outside the picture or masked
  uint16_t mid[2][kMidW * kMidH];
  uint16_t small[2][kSmallW * kSmallH];
  uint16_t masked[(kMaxWidth + 1) * (kMaxHeight + 1)];  // masked pixels above and left of each corner
  struct Place {  // a block's place in the second small picture
    uint32_t sum, var;
    bool clear;  // inside, nothing masked
  } place[kSmallW * kSmallH];
  uint8_t cost[kBlocks][kSide * kSide];
  static constexpr int kBlockPx = kMaxWidth / kCols * (kMaxHeight / kRows);
  int16_t patch[kBlockPx], gx[kBlockPx], gy[kBlockPx];  // one block: the second picture's, the first's gradients x 2
};

// The picture's motion from `before` to `after` (same size). mask: a byte a pixel, `mask_stride` bytes a row,
// not zero where the picture is to be ignored in both (nullptr: nothing is); what is under it has no effect on
// the result.
void self_motion(const Picture& before, const Picture& after, const uint8_t* mask, int mask_stride,
                 const Settings& set, SelfMotionWork& work, SelfMotionResult& out);

}  // namespace vision
}  // namespace kilo

#endif
