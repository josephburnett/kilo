#include "posture.h"
#include "joints.h"
#include "pgm.h"

// The table is the spec's (protocol/model.toml [[postures]], KILO_POSTURE_TABLE_INIT): whole degrees,
// canonical joint order [0,1,2,8,9,10,11,12,13,14,15] (pan, tilt, tail, 4 shoulders LF RF RB LB, 4 knees
// LF RF RB LB), then the attitude the one body model predicts TELEMETRY reads there (a16, roll then
// pitch): the balance reference in that posture, and what TELEMETRY ref_* reports while the body holds
// it, the balance on or not. Rows rest, sit, up (STAND), calib (ZERO is identical).
struct PostureRow {
  int8_t ang[11];
  int16_t roll, pitch;
};

static const PostureRow POSTURES[KILO_POSTURE_ROWS] PROGMEM = KILO_POSTURE_TABLE_INIT;

// Posture id -> table row, or -1 (LIMP and STANCE have no angles). A
// table in flash rather than a switch, which avr-gcc turns into a table in RAM.
static const int8_t ROW[POSTURE_COUNT] PROGMEM = {-1, 0, 1, 2, -1, 3, 3};

static int8_t row_of(uint8_t id) { return id < POSTURE_COUNT ? PGM_I8(&ROW[id]) : -1; }

KILO_NOINLINE int16_t posture_angle(uint8_t id, uint8_t k) {
  int8_t r = row_of(id);
  return r < 0 ? 0 : (int16_t)(PGM_I8(&POSTURES[r].ang[k]) * 16);
}

int16_t posture_pitch(uint8_t id) {
  if (id == POSTURE_STANCE) return KILO_POSTURE_STANCE_PITCH_A16;
  int8_t r = row_of(id);
  return r < 0 ? 0 : PGM_I16(&POSTURES[r].pitch);
}

int16_t posture_roll(uint8_t id) {
  if (id == POSTURE_STANCE) return KILO_POSTURE_STANCE_ROLL_A16;
  int8_t r = row_of(id);
  return r < 0 ? 0 : PGM_I16(&POSTURES[r].roll);
}
