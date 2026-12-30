// sensed: what Kilo is, from what the board senses: the one belief of his attitude and of what is ahead of him
// (Kilo::now.sensed), made by the stage state_estimate (protocol/streams.toml) of every TELEMETRY and of what the
// mind asked of him then (Prior) and last commanded of his joints (Sent). It is a function of those alone, in their order, and of the model's numbers it
// is given: a recording has both, so the laptop can run it over one (kernel/host/core/replay.h).
//
//   still      how still he is and since when, by each bound anyone asks with (perception/stillness.h)
//   range      how far off what is ahead of him is, and in which zone (perception/range.h); where the head's tilt
//              and his pitch put the floor in view, or he lies with the head down, the floor is no reading
//   approach   whether what is ahead comes at him, or his own motion hides it (perception/approach.h)
//   estimator  which posture he is in, with what was asked as its prior (intent/estimate.h)
//   reflex     the board's fall reflex holds him (mode FALLEN)
//   board_rest the board holds a pose without balancing: IDLE, its servos on, no stream, no feet it balances on
//
// Each idea is defined here once:
//   down()      the fall reflex holds him; or, laying him down on a low pack or a lost link, the board says he went over
//               (`laid`: from its first word until the estimate has him at rest); or the estimate has him on a side, his back or his end, or moving
//               since it last had him so (carried, or the get-up under way); the behaviour's "fallen", its
//               startle, the automatic righting, the remote's refusals and the request path's rule read it
//   fell        he went down as he was up: down() began with his servos on, and not in the calibration pose, where a person has
//               his legs in hand; until he is upright() again. Turned over limp he is down() and has not fallen; the get-up he
//               starts by himself goes by it (mind.cpp righting_step)
//   upright()   the estimate has him standing, sitting or resting
//   where()     what he is as a posture code (STAND, SIT, REST; 0 for none): what a move is made from
//   as_held()   his attitude is the one he has in that posture by himself: nobody holds or pushes him off it
#ifndef KILO_MIND_STATE_SENSED_H
#define KILO_MIND_STATE_SENSED_H
#include <stdint.h>
#include "intent/estimate.h"
#include "perception/approach.h"
#include "perception/range.h"
#include "perception/stillness.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"
#include "state/pose.h"
#include "state/reading.h"
#include "state/view.h"

namespace kilo {
namespace state {

struct Body;

// What the estimate is told besides the reading, as it is recorded (PRIOR).
using Prior = kilo_rec_prior_t;

struct Sensed {
  Sensed(const planner::BodyModel& m, const ModelNumbers& n) : still(n), range(n), approach(n), estimator(m, n) {}

  perception::Stillness still;
  perception::Range range;
  perception::Approach approach;
  intent::Estimator estimator;
  // From where on a reading of the distance sensor is the floor (floor_seen()): 0 no floor in view, < 0 every reading
  // (he lies, or his head is as near the floor as lying has it).
  double floor_mm = 0;
  bool reflex = false;
  bool board_rest = false;
  // The board's own word that he is down (flag DOWN), what its attitude then makes of him, and whether down() goes by it:
  // where the mode hides the fall reflex (a get-up and a roll are past its angles by design). Recorded (BOARD_DOWN).
  struct Said {
    bool down = false, would = false;
    uint8_t mode = 0;
    intent::State lies = intent::State::Unknown;
  } board_says;
  bool laid = false;  // down by the board's word: down()
  bool fell = false;
  // The reading at which the estimate's state changed last, and the state before it.
  struct Turn {
    intent::State before = intent::State::Unknown;
    uint8_t confidence = 0;
    int16_t pitch = 0, roll = 0;
  } turn;

  intent::State is() const { return estimator.state(); }
  bool down() const;
  bool upright() const;
  uint8_t where() const;  // KILO_POSTURE_STAND, _SIT or _REST; 0 for none
  bool as_held(intent::State posture) const { return estimator.as_held(posture); }
  // For a person: "he lies on his left side", "he is on his back", ...; null when not down.
  const char* down_words() const;
  // The board has him, laying him down on a low pack or a lost link, and he went over: no move of the mind's starts into it.
  bool board_has_him() const { return board_says.would; }
};

// The stage. sensed: what it made of the readings before.
void state_estimate(const Body& body, const Reading& reading, const Prior& prior, const Sent& sent, Sensed* sensed);
// The floor's echo for the beam at a reading (state/view.h floor_echo, the one rule): the sensor as high above the floor
// as the keys of his legs have him stand. Nothing: the beam does not look at the floor.
FloorEcho floor_seen(const Body& body, const Reading& r, const Sent& sent, const Beam& beam);
// What the stage says at that reading, as it is recorded: how still he is (STILL), how far off what is ahead is
// (RANGE), whether it comes at him (APPROACH: when its state changes), how far his attitude is from the model's for the
// posture he is held to be in (POSTURE_ERROR: intent/estimate.h Residual).
kilo_rec_still_t still_record(const Reading& reading, const Sensed& sensed);
kilo_rec_range_t range_record(const Reading& reading, const Sensed& sensed);
kilo_rec_approach_t approach_record(const Reading& reading, const Sensed& sensed);
kilo_rec_posture_error_t posture_error_record(const Reading& reading, const Sensed& sensed);
kilo_rec_board_down_t board_down_record(const Reading& reading, const Sensed& sensed);
// Whether it is to be recorded after the one recorded last: it is of another state, or step_deg further off or nearer.
bool moved(const kilo_rec_posture_error_t& a, const kilo_rec_posture_error_t& said, double step_deg);
// A record that says something else than the one before it (STILL, RANGE: a change), whatever its tick.
template <class T>
bool says_else(const T& a, T b) {
  b.tick = a.tick;
  return __builtin_memcmp(&a, &b, sizeof a) != 0;
}

}  // namespace state
}  // namespace kilo

#endif
