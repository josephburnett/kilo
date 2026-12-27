// Battery filter and hysteresis.
#include "../src/core/battery.h"
#include "../src/core/params.h"
#include "check.h"

static Battery b;

static BattLevel feed(uint16_t mv, int samples) {
  BattLevel l = b.level;
  for (int i = 0; i < samples; i++) l = battery_sample(b, mv);
  return l;
}

int main() {
  // Scale: legacy 99 counts per volt; 650 counts ~ 6.57 V.
  CHECK(battery_counts_to_mv(650, 646) == 6561);
  CHECK(battery_counts_to_mv(832, 646) == 8398);

  // The supply: the bandgap's counts at 5 V (225) are the lowest; as the
  // supply sags to 4.5 V (250 counts) the pack's reading is scaled by 225/250
  // (less the slack of a count).
  battery_init(b);
  CHECK(b.cut_q10 == 0 && battery_scale_pm(b) == 1000);
  battery_supply(b, 180);  // a first sample off (the bandgap settling): not its lowest
  for (int i = 0; i < 20; i++) battery_supply(b, 225);
  CHECK(b.cut_q10 == 0 && b.bg_min_q4 == 225 * 16);
  battery_supply(b, 226);  // a count of noise: not scaled
  CHECK(b.cut_q10 == 0);
  for (int i = 0; i < 40; i++) battery_supply(b, 250);
  CHECKF(battery_scale_pm(b) >= 900 && battery_scale_pm(b) <= 908, "scale %u pm", battery_scale_pm(b));
  CHECK(feed(7000, 1) == BATT_OK && battery_mv(b) >= 6300 && battery_mv(b) <= 6360);  // as read against 4.5 V
  for (int i = 0; i < 40; i++) battery_supply(b, 225);  // back to 5 V: the reading as it is
  CHECK(b.cut_q10 == 0);

  battery_init(b);
  CHECK(feed(7400, 1) == BATT_OK && battery_mv(b) == 7400);  // seeded, not ramped
  // Motion sag: 1 s dips to 4.9 V every 3 s for a minute never trip.
  for (int cycle = 0; cycle < 20; cycle++) {
    feed(4900, 10);
    feed(7400, 20);
  }
  CHECK(b.level == BATT_OK);
  // At 5.15 V: WARN after ~5 s (plus the filter's settling time).
  int n = 0;
  while (battery_sample(b, 5150) == BATT_OK && n < 1000) n++;
  CHECKF(b.level == BATT_WARN && n >= 50 && n <= 120, "warn after %d samples", n);
  // Recovery to 5.35 V is inside the hysteresis band: stays WARN.
  feed(5350, 300);
  CHECK(b.level == BATT_WARN);
  // Above 5.4 V for 10 s clears.
  n = 0;
  while (battery_sample(b, 5500) != BATT_OK && n < 1000) n++;
  CHECKF(n >= 100 && n <= 200, "warn cleared after %d samples", n);
  // LOW at 5.05 V; clears only above 5.4 V for 10 s, and WARN with it.
  feed(5050, 200);
  CHECK(b.level == BATT_LOW);
  feed(5350, 300);
  CHECK(b.level == BATT_LOW);
  feed(5500, 300);
  CHECK(b.level == BATT_OK);
  // CRITICAL: < 5.0 V for 1 s, latched even if the voltage recovers.
  feed(4900, 100);
  CHECK(b.level == BATT_CRITICAL);
  feed(8400, 1000);
  CHECK(b.level == BATT_CRITICAL);
  // USB bench power: no battery, reflexes off.
  battery_init(b);
  CHECK(feed(100, 50) == BATT_OK && b.no_battery);
  feed(4000, 100);
  CHECK(b.no_battery);  // still inside the 3..5 V hysteresis
  feed(7400, 200);
  CHECK(!b.no_battery && b.level == BATT_OK);
  return report("battery");
}
