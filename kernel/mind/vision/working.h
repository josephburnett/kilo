// working: the working picture, 320 x 240 grey, 8 bits: what points and follow see by.
#ifndef KILO_MIND_VISION_WORKING_H
#define KILO_MIND_VISION_WORKING_H
#include <stdint.h>

namespace kilo {
namespace vision {

constexpr int kWorkingW = 320, kWorkingH = 240;

struct Working {
  uint32_t seq;  // the frame's
  uint16_t width, height;
  uint64_t t_us;  // the frame's
  uint8_t px[kWorkingW * kWorkingH];
};

}  // namespace vision
}  // namespace kilo

#endif
