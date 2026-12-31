#include "camera/sensor.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace camera {
namespace sensor {

namespace {

// n registers from `reg` on, the high byte first.
bool read_n(Camera& bus, uint16_t reg, int n, uint32_t* left_us, uint32_t* value) {
  *value = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = 0;
    if (!bus.reg_read((uint16_t)(reg + i), &b, left_us)) return false;
    *value = *value << 8 | b;
  }
  return true;
}
bool write_n(Camera& bus, uint16_t reg, int n, uint32_t value, uint32_t* left_us) {
  for (int i = 0; i < n; i++)
    if (!bus.reg_write((uint16_t)(reg + i), (uint8_t)(value >> (8 * (n - 1 - i))), left_us)) return false;
  return true;
}

}  // namespace

bool read(Camera& bus, uint16_t line_ns, uint32_t* left_us, Exposure* out) {
  *out = Exposure();
  // The exposure's registers twice: another value the second time, and the sensor (its automatics) changed it in between: again.
  uint32_t lines = 0, again = 0, gain = 0, frame = 0, own = 0;
  do {
    if (!read_n(bus, kExposure, 3, left_us, &lines) || !read_n(bus, kGain, 2, left_us, &gain) || !read_n(bus, kFrameLines, 2, left_us, &frame) ||
        !read_n(bus, kOwn, 1, left_us, &own) || !read_n(bus, kExposure, 3, left_us, &again))
      return false;
  } while (again != lines);
  out->lines_q4 = lines & 0xFFFFFu;
  out->gain_q4 = (uint16_t)(gain & 0x3FFu);
  out->frame_lines = (uint16_t)frame;
  out->by_hand = (uint8_t)(own & (kExposureByHand | kGainByHand));
  out->line_ns = line_ns;
  return true;
}

Setting taken(const Setting& ask) {
  Setting t = ask;
  if (t.frame_lines > kFrameMost) t.frame_lines = (uint16_t)kFrameMost;
  if (t.frame_lines < kFrameSpare + 1) t.frame_lines = (uint16_t)(kFrameSpare + 1);
  uint32_t lines = t.lines_q4 / 16u, most = t.frame_lines - kFrameSpare;
  lines = lines < 1 ? 1 : lines > most ? most : lines;
  t.lines_q4 = lines * 16u;
  t.gain_q4 = (uint16_t)(t.gain_q4 < kGainLeast ? kGainLeast : t.gain_q4 > kGainMost ? kGainMost : t.gain_q4);
  return t;
}

uint8_t set(Camera& bus, const Setting& ask, const Exposure& now, uint32_t* left_us) {
  const Setting t = taken(ask);
  const bool longer = t.frame_lines > now.frame_lines;
  bool ok = true;
  if (longer) ok = write_n(bus, kFrameLines, 2, t.frame_lines, left_us);
  // by hand before the values: its automatics would write over them
  if (ok && now.by_hand != (kExposureByHand | kGainByHand)) {
    uint32_t own = 0;
    ok = read_n(bus, kOwn, 1, left_us, &own) && write_n(bus, kOwn, 1, own | kExposureByHand | kGainByHand, left_us);
  }
  if (ok && t.lines_q4 != now.lines_q4) ok = write_n(bus, kExposure, 3, t.lines_q4, left_us);
  if (ok && t.gain_q4 != now.gain_q4) ok = write_n(bus, kGain, 2, t.gain_q4, left_us);
  if (ok && !longer && t.frame_lines != now.frame_lines) ok = write_n(bus, kFrameLines, 2, t.frame_lines, left_us);
  return ok ? KILO_EXPOSE_RESULT_SET : KILO_EXPOSE_RESULT_REFUSED;
}

bool own(Camera& bus, uint32_t frame_lines, uint32_t* left_us) {
  uint32_t now = 0;
  return write_n(bus, kFrameLines, 2, frame_lines, left_us) && read_n(bus, kOwn, 1, left_us, &now) &&
         write_n(bus, kOwn, 1, now & ~(uint32_t)(kExposureByHand | kGainByHand), left_us);
}

}  // namespace sensor
}  // namespace camera
}  // namespace kilo
