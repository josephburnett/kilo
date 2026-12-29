// stages: the first stages of sight (protocol/streams.toml [stages]), each a function of its declared inputs:
// no clock, no hardware, nothing kept from one frame to the next. Their settings are the model's
// ([loops.sight]), in the body they are given.
#ifndef KILO_MIND_VISION_STAGES_H
#define KILO_MIND_VISION_STAGES_H
#include <stdint.h>
#include "camera/camera.h"
#include "vision/working.h"

namespace kilo {
namespace state {
struct Body;
}
namespace vision {

using camera::Frame;
using camera::kHeight;
using camera::kWidth;

// The smallest square a reduced pixel may be the mean of ([loops.sight] picture_bin: this, or twice it).
constexpr uint32_t kMinBin = 4;
// The square a pixel of the working picture is: one of each colour and the green twice, the least that is a brightness.
constexpr uint32_t kHalfBin = 2;
static_assert(kWorkingW * kHalfBin == kWidth && kWorkingH * kHalfBin == kHeight, "the working picture is half the frame");
constexpr uint32_t kPackedBytes = kWidth * kHeight / 4u * 5u;

// GREY8, row after row: each pixel the mean of a square of raw ones (half of them green, a quarter red, a
// quarter blue: brightness, near enough), its high 8 bits; what is left over at the right and the bottom is not
// used. What the whole picture's motion is found on.
struct Reduced {
  uint32_t seq;  // the frame's
  uint16_t width, height;
  uint64_t t_us;  // the frame's
  uint8_t px[(kWidth / kMinBin) * (kHeight / kMinBin)];
};

// GBRG10P: the whole frame as the sensor sent it.
struct Packed {
  uint32_t seq;
  uint16_t width, height;
  uint8_t data[kPackedBytes];
};

// A frame is at most kWidth x kHeight (camera.h); a larger one is cut to it by neither: they leave out empty.
void reduce(const state::Body& body, const Frame& frame, Reduced* out);
// The working picture (working.h), made the same way at half the frame's width.
void half(const state::Body& body, const Frame& frame, Working* out);
void pack_raw(const state::Body& body, const Frame& frame, Packed* out);

}  // namespace vision
}  // namespace kilo

#endif
