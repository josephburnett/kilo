// cross: his sources against each other over a recording (kernel/mind/learn/lag.h, kernel/mind/cross), as calls and structs
// the laptop's Python reads from this header (core.h says how). A recording is recording.h's. NAN is "not known".
#ifndef KILO_HOST_CORE_CROSS_H
#define KILO_HOST_CORE_CROSS_H
#include <stdint.h>

struct kl_lag {  // learn/lag.h Pair and Lag
  char name[16], source[16], against[48], unit[8];
  double told_ms;
  int32_t n, parts;
  double lag_ms, pm_ms, corr, scale, offset, noise, moved, worst, worst_at_s;
};
struct kl_quiet {  // learn/lag.h Quiet
  char name[16], source[16], unit[8];
  int32_t n;
  double middle, noise;
};
// The samples of him still in one posture (which way up he is by the attitude) against that attitude: what the board's settle
// test had to go by (kernel/mind/cross/settle.h), and what the accelerometer's zeros are worked out from.
struct kl_gravity {
  char lies[16];       // LEVEL, NOSE_UP, NOSE_DOWN, LEANED; down: enum estimate_state's name
  int32_t n, over;     // samples; of them past loops.cross disagree_gravity_deg
  double off_deg, off_p99_deg, off_worst_deg;  // the middle one, the 99th in a hundred, the worst
  double g, zeroed_g;  // how long it has gravity, the middle one; and with sources.gyro accel_offset_counts taken off
  double accel[3];     // g, the middle one's axes
};
struct kc_replay;

extern "C" {
int kl_lags(const void* r, kl_lag* o, int cap);      // how many; the first cap of them in o
int kl_quiets(const void* r, kl_quiet* o, int cap);
int kl_gravities(const void* r, kl_gravity* o, int cap);
// The records of the check that ran on the record just fed to a replay (core.h kc_replay_feed), k from 0: its kind (enum
// walk_record) and its payload's bytes in out; 0: no more. BOARD_CLOCK: once its second is full.
int kc_replay_checked(const kc_replay* r, int k, uint8_t* out, int cap, int* bytes);
}

#endif
