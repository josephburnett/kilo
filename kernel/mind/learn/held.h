// held: the poses he holds still: how far the board corrected him there and how far he was from its reference. A correction
// that always goes the same way in a pose is an error of the model in that direction. Its numbers are [loops.held]'s.
//
// Reads: TELEMETRY (attitude, reference, correction, mode); SET_POSTURE; the runs, WALK_GOAL, the plays and their
// PLAY_FRAMEs (record/plays.h).
#ifndef KILO_MIND_LEARN_HELD_H
#define KILO_MIND_LEARN_HELD_H
#include <stdint.h>
#include <string>
#include <vector>
#include "learn/stats.h"
#include "record/plays.h"

namespace kilo {
namespace learn {

// The attitude a posture had in a boot (TELEMETRY's, deg): the model's, or what the board held it at then ([[old_postures]]).
// False: a posture without one.
bool attitude_in(uint32_t boot, uint8_t posture, double* pitch, double* roll);
// The posture (enum posture: STAND, SIT, REST) whose attitude in that boot is nearest a reading's (deg).
uint8_t nearest_posture(uint32_t boot, double nose_up, double roll);

// A stretch in which the board held one pose: a posture (the last SET_POSTURE, or the nearest by the attitude; settle_s
// after the last move, the servos on, still), a walk's stance by gait and speed asked, or a trick's frame.
struct Hold {
  std::string pose, kind;  // kind: "posture", "walk", "frame"
  int64_t t_us = 0;
  double s = 0;
  int n = 0;
  bool as_asked = true;  // a posture's: he was in it (nearest_posture), and not still in another
  double corr_nose_up = 0, corr_roll = 0;       // means, deg; nose up +, the right side up +
  double nose_up = NAN, roll = NAN;             // measured, deg
  double off_nose_up = NAN, off_roll = NAN;     // measured less the reference; NAN: none (the balance off, or past POSE's range)
};
std::vector<Hold> holds_of(const recording::Recording& r);

// What the holds of a pose (or the runs of a move) say together.
struct Lasting {
  double mean = NAN, sd = NAN;
  bool off_zero = false;  // enough of them, and further off than their spread explains
};
Lasting lasting(const Values& v);

}  // namespace learn
}  // namespace kilo

#endif
