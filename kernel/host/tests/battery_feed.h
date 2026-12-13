// A Kilo battery (power/battery.h Battery) fed from a link's TELEMETRY as the Mind feeds its own, for the
// tests of the parts that read it without a Mind (the card flash check, the host server's flash refusal).
#ifndef KILO_HOST_TESTS_BATTERY_FEED_H
#define KILO_HOST_TESTS_BATTERY_FEED_H
#include "link/serial_link.h"
#include "power/battery.h"

namespace kilo {

struct BatteryFeed {
  power::BatteryMarks marks = power::battery_marks(power::spec_moves());
  power::Battery battery{marks};
  uint64_t seen_us = 0;
  // After the link's poll: a TELEMETRY that arrived since goes in.
  void poll(uint64_t now_us, const BodyState& b) {
    if (b.has_telemetry && b.telemetry_at_us != seen_us) {
      seen_us = b.telemetry_at_us;
      battery.on_telemetry(now_us, b.telemetry);
    }
    battery.tick(now_us);
  }
};

}  // namespace kilo

#endif
