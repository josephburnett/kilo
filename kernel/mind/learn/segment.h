// segment: a run of a recording in which the mind streamed poses, as the model is judged on it (learn/fit.h): the posture
// he started in, the keys it sent, and what the board read and corrected at each tick.
//
// Reads, of the run's span (learn/walk.h): POSE (FEET in protocol 2, as the POSE the board takes today); TELEMETRY's
// attitude, correction and mode; WALK_TIMING and WALK_GOAL, or the play's name, for what it was.
#ifndef KILO_MIND_LEARN_SEGMENT_H
#define KILO_MIND_LEARN_SEGMENT_H
#include <math.h>
#include <string>
#include <vector>
#include "learn/walk.h"

namespace kilo {
namespace learn {

struct Segment {
  std::string what;  // the gaits it walked with ("walk", "trot+crawl"; "?": none said), "measure" or "trick:NAME"
  int64_t from = 0;  // the first tick
  uint8_t start = KILO_POSTURE_STANCE;  // enum posture: where he was before it (a play: by his first reading; else STANCE)
  bool lying = false;                   // a get-up: he starts as he lay, `start` REST's joints
  // The keys. A walk's: the one sent last for each tick, at_s NAN. A play's: each as it was sent, and when: a key sent anew
  // (a hold, a stop, a landing) takes the place of those after it on the board, so what he played hangs on both.
  struct Key {
    double at_s;   // seconds from the first tick, by the reading before it
    int64_t tick;
    kilo_pose_t pose;
  };
  std::vector<Key> keys;
  struct At {
    double pitch = NAN, roll = NAN;     // TELEMETRY's, deg; NAN: nothing read, or not while streaming
    double corr_pitch = 0, corr_roll = 0;  // the board's correction, held between readings
    double ref_pitch = NAN, ref_roll = NAN;  // what the board had him at by its keys (TELEMETRY's reference); NAN: as pitch
  };
  std::vector<At> ticks;
  // The self-measurement's steps: from which tick, the experiment and its phase.
  struct Step {
    int at;
    std::string experiment, phase;
  };
  std::vector<Step> steps;
};
// The walk's or the self-measurement's (four feet a tick), or with `tricks` a trick's too (a key a frame, every leg as
// joint angles). False: no such run, or streamed under min_ticks. A play ends where its recording has a gap: what he was
// sent in it is not known.
bool segment_of(const Recording& r, const Run& run, bool tricks, int min_ticks, Segment* out);
// A play without a run of its own (the alive layer's small moves), the same way.
bool segment_of(const Recording& r, const recording::Play& play, int min_ticks, Segment* out);

}  // namespace learn
}  // namespace kilo

#endif
