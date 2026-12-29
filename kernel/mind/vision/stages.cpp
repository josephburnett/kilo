#include "vision/stages.h"
#include "state/kilo.h"

namespace kilo {
namespace vision {

namespace {

bool fits(const Frame& f) { return f.width <= kWidth && f.height <= kHeight; }

// The one way the sensor's pixels are read into a grey picture: each square of kBin a side its mean, the high 8 bits.
// Two pixels are added at a time, each in its half of a word: a square's half sum stays within 16 bits.
template <uint32_t kBin, class Picture>
void bin(const Frame& f, Picture* out) {
  static_assert(kBin % 2 == 0 && (kWidth / kBin) * (kHeight / kBin) <= sizeof out->px && kBin * kBin / 2 * 1023u <= 0xFFFFu,
                "the picture has room, a square's sum fits");
  out->seq = f.seq;
  out->t_us = f.t_us;
  out->width = out->height = 0;
  if (!fits(f)) return;
  out->width = (uint16_t)(f.width / kBin);
  out->height = (uint16_t)(f.height / kBin);
  uint8_t* px = out->px;
  for (uint32_t y = 0; y < out->height; y++) {
    uint32_t sum[kWidth / kBin] = {};
    for (uint32_t r = 0; r < kBin; r++) {  // row by row, as the memory lies
      const uint16_t* p = f.pixels + (y * kBin + r) * f.stride;
      for (uint32_t x = 0; x < out->width; x++) {
        uint32_t s = sum[x];
        for (uint32_t k = 0; k < kBin; k += 2, p += 2) {
          uint32_t two;
          __builtin_memcpy(&two, p, sizeof two);
          s += two;
        }
        sum[x] = s;
      }
    }
    for (uint32_t x = 0; x < out->width; x++)
      *px++ = (uint8_t)(((sum[x] & 0xFFFFu) + (sum[x] >> 16)) / (kBin * kBin * 4u));
  }
}

}  // namespace

void reduce(const state::Body& body, const Frame& f, Reduced* out) {
  if (body.numbers.loops.sight.picture_bin == (int32_t)kMinBin) bin<kMinBin>(f, out);
  else bin<2 * kMinBin>(f, out);
}

void half(const state::Body&, const Frame& f, Working* out) { bin<kHalfBin>(f, out); }

void pack_raw(const state::Body&, const Frame& f, Packed* out) {
  out->seq = f.seq;
  out->width = out->height = 0;
  if (!fits(f)) return;
  out->width = f.width;
  out->height = f.height;
  camera::pack(f, 0, out->data, camera::packed_bytes(f));
}

}  // namespace vision
}  // namespace kilo
