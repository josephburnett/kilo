// stages: the first stages of sight (protocol/streams.toml [stages]), each a function of its declared inputs:
// no clock, no hardware, nothing kept from one frame to the next.
#ifndef KILO_MIND_CAMERA_STAGES_H
#define KILO_MIND_CAMERA_STAGES_H
#include <stdint.h>
#include "camera/camera.h"

namespace kilo {
namespace state {
struct Body;
}
namespace camera {

constexpr uint32_t kBin = KILO_HOST_PICTURE_BIN;
constexpr uint32_t kReducedBytes = (kWidth / kBin) * (kHeight / kBin);
constexpr uint32_t kPackedBytes = kWidth * kHeight / 4u * 5u;

// GREY8: each pixel the mean of a kBin x kBin square of raw ones (half of them green, a quarter red, a quarter
// blue: brightness, near enough), its high 8 bits; what is left over at the right and the bottom is not used.
struct Reduced {
  uint32_t seq;  // the frame's
  uint16_t width, height;
  uint8_t px[kReducedBytes];
};

// GBRG10P: the whole frame as the sensor sent it.
struct Packed {
  uint32_t seq;
  uint16_t width, height;
  uint8_t data[kPackedBytes];
};

// A frame is at most kWidth x kHeight (camera.h); a larger one is cut to it by neither: they leave out empty.
void reduce(const state::Body& body, const Frame& frame, Reduced* out);
void pack_raw(const state::Body& body, const Frame& frame, Packed* out);

}  // namespace camera
}  // namespace kilo

#endif
