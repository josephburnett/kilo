#include "battery.h"
#include "params.h"
#include "pgm.h"

// Thresholds are live params: BATT_WARN_MV, BATT_LOW_MV,
// BATT_CRIT_MV and the two clear levels.
// Everything else is spec [board_battery].
#define NOBATT_BELOW KILO_BOARD_BATTERY_NO_BATTERY_BELOW_MV
#define NOBATT_ABOVE KILO_BOARD_BATTERY_NO_BATTERY_ABOVE_MV
// Dwell times in samples.
#define TRIP_N KILO_BOARD_BATTERY_TRIP_SAMPLES
#define CLEAR_N KILO_BOARD_BATTERY_CLEAR_SAMPLES
#define CRIT_N KILO_BOARD_BATTERY_CRIT_SAMPLES
// The bandgap's counts wander by about a count; the scale starts this far (x16)
// above their lowest, so noise alone never scales the reading.
#define BG_SLACK_Q4 KILO_BOARD_BATTERY_SUPPLY_SLACK_Q4
// The first samples after power-up are not trusted (the bandgap and the
// filter settling): its lowest counts from this many on.
#define BG_SETTLE KILO_BOARD_BATTERY_SUPPLY_SETTLE

void battery_init(Battery& b) {
  b.raw = b.raw_bg = 0;
  b.fresh = 0;
  b.filt_q1 = 0;
  b.bg_q4 = b.bg_min_q4 = b.cut_q10 = 0;
  b.on_bandgap = 0;
  b.bg_n = 0;
  b.seeded = 0;
  b.no_battery = 0;
  b.warn.active = b.warn.count = 0;
  b.low.active = b.low.count = 0;
  b.crit.active = b.crit.count = 0;
  b.level = BATT_OK;
}

uint16_t battery_counts_to_mv(uint16_t counts, uint16_t mv_per_64) {
  return (uint16_t)(((uint32_t)counts * mv_per_64 + 32) >> 6);
}

// Count consecutive samples on the "other side" of the threshold that would
// change the state, and flip once the dwell time is reached. A sample on the
// wrong side restarts the count, so a brief sag (or spike) never accumulates.
KILO_NOINLINE static void hyst_step(Hyst& h, uint16_t mv, uint16_t trip, uint16_t clear, uint8_t trip_n,
                      uint8_t clear_n, bool latch) {
  bool toward = h.active ? (!latch && mv > clear) : (mv < trip);
  if (!toward) {
    h.count = 0;
    return;
  }
  if (++h.count >= (h.active ? clear_n : trip_n)) {
    h.active = !h.active;
    h.count = 0;
  }
}

void battery_supply(Battery& b, uint16_t bg_counts) {
  b.raw_bg = bg_counts;
  uint16_t x = (uint16_t)(bg_counts << 4);
  if (b.bg_n < BG_SETTLE) {  // settling: the filter starts from the last of these
    b.bg_n++;
    b.bg_q4 = x;
    return;
  }
  // (alpha 1/4) the counts' noise down, the supply's sag under a stride kept
  b.bg_q4 = (uint16_t)(b.bg_q4 + ((int16_t)(x - b.bg_q4) >> KILO_BOARD_BATTERY_SUPPLY_FILTER_SHIFT));
  if (b.bg_min_q4 == 0 || b.bg_q4 < b.bg_min_q4) b.bg_min_q4 = b.bg_q4;
  uint16_t ref = (uint16_t)(b.bg_min_q4 + BG_SLACK_Q4);
  b.cut_q10 = b.bg_q4 > ref ? (uint16_t)(1024u - (((uint32_t)ref << 10) / b.bg_q4)) : 0;
}

BattLevel battery_sample(Battery& b, uint16_t mv) {
  mv = (uint16_t)(mv - (((uint32_t)mv * b.cut_q10) >> 10));
  if (!b.seeded) {
    // Start the filter at the first reading, not at 0 V, so boot does not
    // look like a dead battery for the first few seconds.
    b.filt_q1 = (uint16_t)(mv << 1);
    b.seeded = 1;
  } else {
    // alpha = 1 / 2^FILTER_SHIFT (1/16): f += (x - f) / 16. mv <= 10.4 V, so x2 values and their
    // differences fit 16 bits. The arithmetic shift rounds toward -inf: the
    // steady-state bias is under 8 mV, far below the thresholds' spacing.
    int16_t d = (int16_t)((int16_t)(mv << 1) - (int16_t)b.filt_q1);
    b.filt_q1 = (uint16_t)(b.filt_q1 + (d >> KILO_BOARD_BATTERY_FILTER_SHIFT));
  }
  // USB bench power reads near 0 V: switch the battery reflexes off rather
  // than declare a critical battery. Decided on the raw sample, with its own
  // wide hysteresis; when a pack appears, restart the filter at its voltage
  // so the climb from 0 V does not look like a discharged pack.
  if (b.no_battery ? mv > NOBATT_ABOVE : mv < NOBATT_BELOW) {
    b.no_battery = !b.no_battery;
    b.filt_q1 = (uint16_t)(mv << 1);
  }
  if (b.no_battery) {
    b.warn.count = b.low.count = b.crit.count = 0;
    b.level = b.crit.active ? BATT_CRITICAL : BATT_OK;
    return b.level;
  }
  uint16_t f = battery_mv(b);
  hyst_step(b.warn, f, (uint16_t)PARAM(BATT_WARN_MV), (uint16_t)PARAM(BATT_WARN_CLEAR_MV), TRIP_N, CLEAR_N, false);
  hyst_step(b.low, f, (uint16_t)PARAM(BATT_LOW_MV), (uint16_t)PARAM(BATT_LOW_CLEAR_MV), TRIP_N, CLEAR_N, false);
  hyst_step(b.crit, f, (uint16_t)PARAM(BATT_CRIT_MV), 0, CRIT_N, 0, true);  // latched until reboot
  b.level = b.crit.active ? BATT_CRITICAL
            : b.low.active ? BATT_LOW
            : b.warn.active ? BATT_WARN
                            : BATT_OK;
  return b.level;
}
