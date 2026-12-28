// wall: how far he really went in a walk toward a flat wall, by the distance sensor in his eyes, against how far the
// plan's feet pushed him: the share of it that was ground ([model.travel] *_ground_frac).
//
// Reads, of the walk's span (learn/walk.h): the range as the mind's state estimate has it (RANGE), TELEMETRY's pitch, yaw rate and mode; the plan's feet;
// SET_HEAD and SET_POSTURE; WALK_TIMING, WALK_GOAL and WALK_ODOMETRY. Its numbers are [loops.wall]'s.
//
// The model says what each reading should be: the beam tilts with the body (the pitch less what the IMU reads level;
// the head is held level), the sensor sits at the model's nose, and a beam turned from the wall's normal reads
// 1/cos further. So each reading is the body origin's distance to the wall, and what the readings stray from one wall
// is the residual that says whether it was one.
//
// What it cannot know: whether he started square to the wall, the speed of sound the sensor assumes, and whether the
// wall echoes cleanly. The first two are terms of the error it gives, each named.
#ifndef KILO_MIND_LEARN_WALL_H
#define KILO_MIND_LEARN_WALL_H
#include <string>
#include <vector>
#include "learn/stats.h"
#include "learn/walk.h"
#include "perception/range.h"
#include "planner/model.h"

namespace kilo {
namespace learn {

// A reading as the body origin's distance to a flat wall ahead (mm), and how much of it each correction is.
struct Ranged {
  double wall, by_pitch, by_heading;
};
Ranged ranged(const planner::BodyModel& m, double raw_mm, double pitch_deg, double heading_deg);

// What the mind made of a TELEMETRY's range (perception/range.h: its one filter), the state estimate run over the recording.
struct Sighted {
  int64_t t_us;
  perception::Seen seen;  // what the last new reading was
  bool has;               // it brought the range a new value: mm, the median of the last three
  double mm;
};

// Why a reading is not used. Alone: the filter has too few near it in time for a range.
enum class Left : uint8_t { No, Posture, NoEcho, TooFar, Head, NotStill, Floor, Turned, Alone, kCount };
const char* left_name(Left l);

// What makes a walk no measurement of a wall.
enum class NoWall : uint8_t { Is, NotOneWall, Turned, NotForward };

// Where the travel's error comes from (mm each).
enum class Term : uint8_t { Start, End, Sound, Square, Heading, NoHeading, Pitch, kCount };
const char* term_name(Term t);

// The wall's distance at an end of the walk: from readings standing still, or else from the line through all of them.
struct End {
  double mm = NAN;
  bool still = false;
  int n = 0;  // readings standing still there
};

// A stretch of the walk at one setting; NAN: too short to say.
struct AtSpeed {
  std::string gait;
  double speed_set, steer, period_ms, from_s, to_s;  // speed_set: backward -
  int n = 0;
  double speed = NAN, speed_se = NAN;  // mm/s, against the wall
  double feet = NAN;                   // ... and what the plan's feet pushed in the same time
  double per_cycle = NAN, feet_per_cycle = NAN;  // mm a step cycle
};

struct WallWalk {
  std::string gait;
  double speed_set = 0;
  bool steered = false;
  double seconds = 0, cycles = 0;  // its first step to its last
  int readings = 0, used = 0, left[(int)Left::kCount] = {};
  NoWall no_wall = NoWall::Is;
  double noise = NAN;                       // one reading's own
  double fit_rms = NAN;                     // the readings about one wall
  End start, end;
  double travel = NAN, travel_err = NAN;
  double err[(int)Term::kCount];            // NAN: no such term
  double commanded = 0;                     // the support feet's push, first step to last
  double commanded_speed = 0;               // the set speed x the time
  double ground = NAN, ground_err = NAN;    // travel / commanded (1: no slip)
  double fit_ground = NAN, fit_ground_se = NAN;  // the same by the line through every reading
  double mind_pushed = NAN, mind_travel = NAN, mind_ground = NAN;  // his own odometry's
  bool offset_known = false;                // the gyro's
  double offset = NAN, heading = NAN, heading_err = NAN;  // deg/s; deg at the last step (+ left)
  double drift = NAN;                       // mm sideways at the end, + left
  double pitch_corr = 0, heading_corr = 0;  // the largest made to one reading
  std::vector<AtSpeed> stretches;           // none: the travel was not measured
};

// offset: the gyro's as the walk begins, deg/s (GYRO_OFFSET); NAN: not known.
// taped: the distances were measured with a tape too, so the speed of sound is no error of theirs.
// False: not a walk forward with planned steps.
bool wall_walk(const Walk& w, const std::vector<Sighted>& ranges, double offset, const planner::BodyModel& m, bool taped, WallWalk* out);

// It says how far one gait goes of what its feet push: one gait straight at one wall, with enough readings used.
bool says_ground(const WallWalk& w);

}  // namespace learn
}  // namespace kilo

#endif
