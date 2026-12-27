#include "flash/crc32.h"

namespace kilo {

namespace {

struct Table {
  uint32_t v[256];
  constexpr Table() : v() {
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
      v[i] = c;
    }
  }
};
constexpr Table kTable;

}  // namespace

void Crc32::update(const uint8_t* data, uint32_t len) {
  uint32_t c = state_;
  for (uint32_t i = 0; i < len; i++) c = (c >> 8) ^ kTable.v[(c ^ data[i]) & 0xFFu];
  state_ = c;
}

uint32_t crc32(const uint8_t* data, uint32_t len) {
  Crc32 c;
  c.update(data, len);
  return c.value();
}

}  // namespace kilo
