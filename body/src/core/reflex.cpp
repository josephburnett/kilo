#include "reflex.h"
#include "fx.h"
#include "pgm.h"

// -lim < v < lim (one shared copy: cheaper on the AVR than inlined abs()).
KILO_NOINLINE static bool under(int16_t v, int16_t lim) { return v < lim && v > -lim; }

static const int16_t LIM = FALL_DEG * A16_PER_DEG + 1;  // over = |angle| > 75 deg
static inline int16_t pitch_lim(bool tripod) { return tripod ? (int16_t)(FALL_TRIPOD_PITCH_DEG * A16_PER_DEG + 1) : LIM; }

KILO_NOINLINE bool fall_past(const Attitude& a, bool tripod) {
  return !(under(a.roll, LIM) && under(a.pitch, pitch_lim(tripod)));
}

int8_t fall_detect(uint8_t& over, const Attitude& a, bool tripod) {
  const int16_t plim = pitch_lim(tripod);
  if (!fall_past(a, tripod)) {
    over = 0;
    return 0;
  }
  if (++over < FALL_SAMPLES) return 0;
  over = 0;
  // Pitch fall: plim < |pitch| < 180 - plim (|pitch| folded about 90 deg).
  if (!under(a.pitch, plim) && under(a.pitch, (int16_t)(A16_180 - plim + 1))) return a.pitch < 0 ? -2 : 2;
  return a.roll < 0 ? -1 : 1;
}


bool fall_still(const Attitude& a) {
  const int16_t lim = FALL_STILL_DPS * A16_PER_DEG;
  return under(a.rate_roll, lim) && under(a.rate_pitch, lim) && under(a.rate_yaw, lim);
}
