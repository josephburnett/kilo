#include "camera/camera.h"

namespace kilo {
namespace camera {

bool State::step(const kilo_now_camera_t& found, const Counters& c, uint64_t now_us, uint32_t quiet_ms) {
  kilo_now_camera_t n = found;
  if (found.state == KILO_CAMERA_STATE_STARTING) {
    uint64_t since = c.t_us != 0 ? c.t_us : c.started_us;
    if (now_us > since && now_us - since > quiet_ms * 1000ull) {
      n.state = KILO_CAMERA_STATE_FAILED;
      n.error = KILO_CAMERA_ERROR_NO_FRAMES;
    } else if (c.t_us != 0) {
      n.state = KILO_CAMERA_STATE_CAPTURING;
    }
  }
  bool changed = !looked_ || n.state != now_.state || n.error != now_.error;
  looked_ = true;
  now_ = n;
  return changed;
}

void pack(const Frame& f, uint32_t offset, uint8_t* out, uint32_t n) {
  uint32_t pixel = offset / 5u * 4u;
  uint32_t row = pixel / f.width, col = pixel % f.width;
  for (; n >= 5; n -= 5, out += 5) {
    const uint16_t* p = f.pixels + row * f.stride + col;
    out[0] = (uint8_t)(p[0] >> 2);
    out[1] = (uint8_t)(p[1] >> 2);
    out[2] = (uint8_t)(p[2] >> 2);
    out[3] = (uint8_t)(p[3] >> 2);
    out[4] = (uint8_t)((p[0] & 3u) | (p[1] & 3u) << 2 | (p[2] & 3u) << 4 | (p[3] & 3u) << 6);
    col += 4;
    if (col >= f.width) {
      col = 0;
      row++;
    }
  }
}

}  // namespace camera
}  // namespace kilo
