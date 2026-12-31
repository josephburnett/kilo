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
// The neck as a recording's pictures show it (kernel/mind/learn/neck.h NeckSeen and NeckFit). A neck is six numbers: the
// pan's axis tipped forward and leaned to his left (deg), the share of what they are told the pan and the tilt turn, the
// lens over the model's, and how much later than the model has it the head is where it was told (ms).
struct kl_neck {
  int32_t by_points;           // from the points two pictures share (TRACKS); 0: from each picture's own motion (MOTION)
  int32_t pairs, stretches;    // pairs of pictures with his body still and the head told to turn
  double pan_deg, tilt_deg;    // how far apart the pan and the tilt were told over them
  double far_mm;               // how far off what he looked at was, by the distance sensor (as far as it hears when nothing answered)
  double off_axis;             // the lens's distance from the neck over that: the share near things may add to a turn; it is in each sd
  int32_t any, rounds;         // any 0: too few of them to say a neck
  double is[6], sd[6];         // sd NAN: the pairs do not tell that number (it is the plain one), or too few stretches
  double held[6], held_sd[6];  // the same with the lens held at the model's: each servo's share is then what shows of it by that lens
  double moved_deg;            // rms of the pictures' turn a pair
  double left_deg;             // ... of what the fitted neck leaves of it
  double left_held_deg;        // ... the one with the lens held
  double left_plain_deg;       // ... a neck upright that turns all it is told, with the model's lens
  double left_with_deg;        // ... the neck asked about (`with`); NAN: none asked
  int32_t tied[2];             // the two numbers the pairs tie most to each other (their places in `is`)
  double tied_by;              // -1 to 1
};
// One of its pairs of pictures: what the picture did and what a neck says it should have (deg: to the right, down, clockwise).
struct kl_neck_pair {
  double at_s;                 // the later picture's stamp
  int32_t stretch;
  double pan[2], tilt[2];      // what the head was told at the two, as the model's servos follow
  double seen[3], said[3];
};
// The floor's echo as a recording has it (kernel/mind/learn/floor.h FloorSeen and FloorFit). A rule is two numbers: the part
// of the cone that answers (deg off the axis, + towards the floor) and how much later the echo reads (mm).
struct kl_floor {
  int32_t looked, readings, looks;  // new readings standing with the beam at the floor; of them from where a floor can answer; looks down
  double down_lo, down_hi;     // how steeply the beam looked over those
  int32_t any, told_answer;    // any 0: too few to say; told_answer 0: the answering part is the model's
  double is[2], sd[2];         // sd NAN: not told, or too few looks
  double under, over;          // mm: all but [loops.floor] band_pct of the readings lay no further below and above the rule
  double left_mm;              // the mean distance of a reading from the fitted rule
  double left_model_mm;        // ... from the model's
  double left_with_mm;         // ... from the rule asked about (`with`); NAN: none asked
  double tied;                 // how the two numbers go together over the draws
};
// One of its readings: what it read and what a rule says it should have.
struct kl_floor_heard {
  double at_s, mm, down, high, said;
  int32_t look;
};
struct kc_replay;

extern "C" {
int kl_lags(const void* r, kl_lag* o, int cap);      // how many; the first cap of them in o
int kl_quiets(const void* r, kl_quiet* o, int cap);
int kl_gravities(const void* r, kl_gravity* o, int cap);
// motions_only: as if the recording had no points. steady_only: only the pairs about which the head was told to turn
// steadily. with: null, or six numbers. Always 1.
int kl_neck_of(const void* r, int motions_only, int steady_only, const double* with, kl_neck* o);
// The pairs with what the neck `with` (six numbers) says of each; how many, the first cap of them in o.
int kl_neck_pairs(const void* r, int motions_only, int steady_only, const double* with, kl_neck_pair* o, int cap);
// with: null (the model's rule), or two numbers. Always 1.
int kl_floor_of(const void* r, const double* with, kl_floor* o);
// The readings with what the rule `with` (two numbers; null: the model's) says of each; how many, the first cap of them in o.
int kl_floor_heard_of(const void* r, const double* with, kl_floor_heard* o, int cap);
// The records of the check that ran on the record just fed to a replay (core.h kc_replay_feed), k from 0: its kind (enum
// walk_record) and its payload's bytes in out; 0: no more. BOARD_CLOCK: once its second is full.
int kc_replay_checked(const kc_replay* r, int k, uint8_t* out, int cap, int* bytes);
}

#endif
