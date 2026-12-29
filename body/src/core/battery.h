// battery: filtered pack voltage and the WARN / LOW / CRITICAL levels with
// hysteresis. Pure logic: one call per 10 Hz ADC sample.
//
// Why filter: servos pull amps when they move, and the pack sags by several
// hundred mV for a moment. Thresholds on raw samples would trip on every
// stride. An IIR low-pass (alpha = 1/16 at 10 Hz, tau ~ 1.6 s) plus "must
// stay below for 5 s" means only a real discharge trips a level.
//
// Why hysteresis: once tripped, a level clears only well ABOVE its trip
// voltage, for longer. A resting pack recovers a little; without the gap,
// Kilo would lie down, recover, stand, sag and lie down again forever.
//
// Why the supply: the ADC reads the pack (through a divider on A7) against
// the board's own 5 V, which an LM1117 low-dropout regulator makes from the
// pack through a diode (Petoi's NyBoard V1 notes). Below about 6.4 V of pack
// (the two drops; inference from the parts' datasheets) that 5 V sags with
// the pack, and a reading against it climbs as the pack falls. So the board
// also reads its 1.1 V bandgap against the same 5 V: the counts rise as the
// supply sags. Their lowest (filtered) since boot is the supply regulated;
// above that the pack's reading is scaled down by lowest / now. The bandgap
// is not calibrated (1.0 to 1.2 V by the datasheet), so only the ratio is
// used. A board started on a pack already below the regulator's drop never
// sees its regulated supply, and its reading is scaled less than it should be.
#ifndef KILO_CORE_BATTERY_H
#define KILO_CORE_BATTERY_H
#include <stdint.h>
#include "../proto/kilo_protocol.h"

enum BattLevel : uint8_t { BATT_OK = 0, BATT_WARN = 1, BATT_LOW = 2, BATT_CRITICAL = 3 };

// One threshold with its own trip/clear voltages and dwell times (samples).
struct Hyst {
  uint8_t active;
  uint8_t count;  // consecutive samples beyond the threshold in play
};

// All zero is a valid start (a Body is zeroed, not battery_init'ed).
struct Battery {
  uint16_t raw, raw_bg;  // the last ADC counts, pack and bandgap (BATTERY_RAW)
  uint8_t fresh;         // the pack was sampled this tick
  uint16_t filt_q1;  // filtered mV x 2 (a fraction bit; x2 keeps differences in int16)
  uint16_t bg_q4;      // the bandgap's counts against the supply, filtered, x16 (0: none yet)
  uint16_t bg_min_q4;  // ...their lowest since boot: the supply regulated (0: none yet)
  uint16_t cut_q10;    // the pack's reading is cut by this / 1024 (0: the supply regulated)
  uint8_t on_bandgap;  // the converter's input is the bandgap (0: the pack, as it starts)
  uint8_t bg_n;        // bandgap samples so far, to BG_SETTLE (the first are not trusted)
  uint8_t seeded;
  uint8_t no_battery;  // < 3 V: running from USB; battery reflexes off
  Hyst warn, low, crit;
  BattLevel level;
};

#define BATT_SAMPLE_TICKS KILO_BOARD_BATTERY_SAMPLE_TICKS  // spec [board_battery]: 10 Hz

// A conversion starts at the end of this tick: the pack's at phase 0 of BATT_SAMPLE_TICKS, the bandgap's at phase 3,
// each only with its own input switched in, at least two ticks before. So the two take turns, whatever the tick does:
// 65535 and the 0 after it are both phase 0, and the second is not the pack's turn.
inline bool battery_due(const Battery& b, uint16_t tick) {
  return (uint8_t)(tick % BATT_SAMPLE_TICKS) == (b.on_bandgap ? 3 : 0);
}

void battery_init(Battery& b);

// ADC counts (0..1023, A7 through the divider) -> mV with the stored scale.
uint16_t battery_counts_to_mv(uint16_t counts, uint16_t mv_per_64);

// One reading of the 1.1 V bandgap against the board's supply (ADC counts,
// about 225 at 5 V): updates the scale.
void battery_supply(Battery& b, uint16_t bg_counts);

// Feed one sample, as the pack reads against the supply (battery_counts_to_mv):
// scaled, then filtered. Returns the new level (BATT_OK when no_battery).
BattLevel battery_sample(Battery& b, uint16_t mv);

// The scale in permille (STATS batt_scale_pm).
inline uint16_t battery_scale_pm(const Battery& b) {
  return (uint16_t)(1000u - (((uint32_t)b.cut_q10 * 1000u + 512u) >> 10));
}

inline uint16_t battery_mv(const Battery& b) { return (uint16_t)((b.filt_q1 + 1) >> 1); }

#endif
