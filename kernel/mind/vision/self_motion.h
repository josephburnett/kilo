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
// Whole numbers only past its settings, no allocation, no state kept between calls: the same two pictures and
// numbers give the same result, bit for bit, on the Pi and on the laptop.
//
// His own face: the corner of the picture it covers ([model.camera]) is left out of both pictures; what is
// under it has no effect on the result.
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

#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "vision/match.h"
#include "vision/stages.h"

namespace kilo {
namespace vision {

// The reduced picture is 80 x 60 or 160 x 120: its size comes with it. The method shrinks either to the same
// middle and small picture, so the grid, the search range (a share of the picture) and the tests are the same,
// and what is in pixels is in those of the picture given.
constexpr int kSmallW = 40, kSmallH = 30;
constexpr int kMidW = 2 * kSmallW, kMidH = 2 * kSmallH;
constexpr int kMaxWidth = 2 * kMidW, kMaxHeight = 2 * kMidH;
// The grid and the reach size the memory below, so they are the compiled model's; the stage's other numbers
// (spec [model.camera_motion]) come with the body it is given.
constexpr int kCols = int(Numbers<float>().model.camera_motion.cols), kRows = int(Numbers<float>().model.camera_motion.rows);
constexpr int kSearchPct = int(Numbers<float>().model.camera_motion.search_pct);
constexpr int kBlocks = kCols * kRows;
constexpr int kSubDeg = 256;   // turns are in 1/256 of a degree

struct Block {
  int16_t x, y;      // where it is in the first picture, from the middle, 1/256 px (AGREES, DIFFERS, NO_MATCH)
  int16_t dx, dy;    // how far it went, 1/256 px (AGREES, DIFFERS; else 0)
  uint16_t texture;  // mean squared gradient in its weakest direction, (grey levels a pixel)^2 in 1/16; at most 65535
  uint8_t match;     // how alike the two places look, percent (100: the same up to brightness and contrast)
  uint8_t state;     // enum block_state
};

// The stage's output: the picture's motion, as it is recorded (MOTION; what each value is: the spec), and what each
// block did.
using SelfMotion = kilo_rec_motion_t;
struct SelfMotionResult {
  SelfMotion motion;
  uint64_t t_us = 0, before_us = 0;  // when the later picture came, and the earlier (Reduced's)
  Block blocks[kBlocks];  // row after row from the top left
};
// ... those as they are recorded (BLOCKS).
void record_of(const SelfMotionResult& r, kilo_rec_blocks_t* out);

// What several places of a picture did together: the consensus self_motion's blocks have, for anything measured as they
// are (follow's tracks). blocks: n of them (kMostShared at most), each with its x, y, dx, dy and the state DIFFERS;
// those that go with the motion are AGREES after. width: of the picture their pixels are of (80 or 160). False: no
// two of them go together.
constexpr int kMostShared = 255;
struct Shared {
  int16_t shift_x, shift_y, roll;  // MOTION's
  uint16_t spread;
  uint8_t agreeing;
};
bool shared_motion(const state::Body& body, Block* blocks, int n, int width, Shared* out);

// The working memory: the caller's, fixed, nothing in it is kept from one call to the next.
struct SelfMotionWork {
  static constexpr int kReach = kSmallW * kSearchPct / 100;  // small-picture pixels
  static constexpr int kSide = 2 * kReach + 1;
  static constexpr uint8_t kNowhere = 255;  // cost: that place is outside the picture or under his face
  uint16_t mid[2][kMidW * kMidH];
  uint16_t small[2][kSmallW * kSmallH];
  struct Place {  // a block's place in the second small picture
    uint32_t sum, var;
    bool clear;  // inside, and not under his face
  } place[kSmallW * kSmallH];
  uint8_t cost[kBlocks][kSide * kSide];
  static constexpr int kBlockPx = kMaxWidth / kCols * (kMaxHeight / kRows);
  int16_t patch[kBlockPx], gx[kBlockPx], gy[kBlockPx];  // one block: the second picture's, the first's gradients x 2
};

// The picture's motion from `before` to `after`.
void self_motion(const state::Body& body, const Reduced& after, const Reduced& before, SelfMotionWork& work,
                 SelfMotionResult* out);

}  // namespace vision
}  // namespace kilo

#endif
