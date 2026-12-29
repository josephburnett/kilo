// held: the poses he holds still: how far the board corrected him there and how far he was from its reference. A correction
// that always goes the same way in a pose is an error of the model in that direction. Its numbers are [loops.held]'s.
//
// Reads: TELEMETRY (attitude, reference, correction, mode); SET_POSTURE; the runs, WALK_GOAL, the plays and their
// PLAY_FRAMEs (record/plays.h).
#ifndef KILO_MIND_LEARN_HELD_H
#define KILO_MIND_LEARN_HELD_H
#include <stdint.h>
#include <string>
#include <utility>
#include <vector>
#include "learn/stats.h"
#include "record/plays.h"

namespace kilo {
namespace learn {

// The postures as a recording's board held them. Its protocol says which: the HELLO before that time, else the first after it
// (a boot that flashed the board has two boards). A recording with no HELLO: the model's.
class BoardPostures {
 public:
  explicit BoardPostures(const recording::Recording& r);
  // The attitude of a posture then (TELEMETRY's, deg): the model's, or what the board held it at ([[old_postures]]). False: a
  // posture without one.
  bool attitude(int64_t t_us, uint8_t posture, double* pitch, double* roll) const;
  // The posture (enum posture: STAND, SIT, REST) whose attitude then is nearest a reading's (deg).
  uint8_t nearest(int64_t t_us, double nose_up, double roll) const;

 private:
  std::vector<std::pair<int64_t, int>> spoke_;  // each HELLO's time, and its protocol: major x 100 + minor
};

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
  double at_nose_up = NAN, at_roll = NAN;       // a posture's: the attitude its board held it at; NAN: none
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
