// A Kilo battery (power/battery.h Battery) fed from a link's TELEMETRY through the stage battery_now, as the Mind
// feeds its own, for the tests of the parts that read it without a Mind (the card flash check, the host
// server's flash refusal).
#ifndef KILO_HOST_TESTS_BATTERY_FEED_H
#define KILO_HOST_TESTS_BATTERY_FEED_H
#include "link/serial_link.h"
#include "power/battery.h"
#include "state/kilo.h"

namespace kilo {

struct BatteryFeed {
  state::Body body{power::spec_moves()};
  power::BatteryMarks& marks = body.battery;
  power::Battery battery{body.numbers, body.battery};
  state::Reading reading;
  power::BoardSaid said;
  // After the link's poll: a TELEMETRY that arrived since goes in.
  void poll(uint64_t now_us, const BodyState& b) {
    if (b.has_telemetry && b.telemetry_at_us != reading.at_us) {
      reading.at_us = b.telemetry_at_us;
      reading.count++;
      reading.t = b.telemetry;
    }
    said.at_us = now_us;
    power::battery_now(body, reading, said, &battery);
  }
};

}  // namespace kilo

#endif
