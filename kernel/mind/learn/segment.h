// segment: a run of a recording in which the mind streamed poses, as the model is judged on it (learn/fit.h): the keys
// it sent, and what the board read and corrected at each tick.
//
// Reads, of the run's span (learn/walk.h): POSE (FEET in protocol 2, as the POSE the board takes today); TELEMETRY's
// attitude, correction and mode; WALK_TIMING and WALK_GOAL, or the play's name, for what it was.
#ifndef KILO_MIND_LEARN_SEGMENT_H
#define KILO_MIND_LEARN_SEGMENT_H
#include <math.h>
#include <map>
#include <string>
#include <vector>
#include "learn/walk.h"

namespace kilo {
namespace learn {

struct Segment {
  std::string what;  // the gaits it walked with ("walk", "trot+crawl"; "?": none said), "measure" or "trick:NAME"
  int64_t from = 0;  // the first tick
  std::map<int64_t, kilo_pose_t> keys;  // the one sent last for each tick
  struct At {
    double pitch = NAN, roll = NAN;     // TELEMETRY's, deg; NAN: nothing read, or not while streaming
    double corr_pitch = 0, corr_roll = 0;  // the board's correction, held between readings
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
// joint angles). False: no such run, or streamed under min_ticks.
bool segment_of(const Recording& r, const Run& run, bool tricks, int min_ticks, Segment* out);

}  // namespace learn
}  // namespace kilo

#endif
