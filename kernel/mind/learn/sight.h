// sight: what the estimator's residuals (kernel/mind/map/) say of the model's numbers, over the records of a boot.
// On the laptop, as the rest of learn/ is.
//
//   step_share   from STEP_RESIDUAL: the share of his feet's push he goes ([model.travel] *_ground_frac): sight's way
//                along his heading over the push, over the stretches in which the map's size was held by something that
//                knows a real length (the floor, the distance sensor), he was not lost and the body's streams reached.
//                The gait is not in the record (it is WALK_GOAL's): the caller hands the stretches of one gait.
//   lens_wide    from SEEN_RESIDUAL and WHERE: how much further what he sees goes than the camera's turn says, over
//                the pictures in which he neither stepped nor was lost: a lens longer than [model.camera] focal has it
//                reads above nothing. It says which way the focal length is off and roughly how far (a longer lens
//                moves things less than in proportion away from the picture's middle); the number itself is found by
//                running the estimator over the recording with other focal lengths.
#ifndef KILO_MIND_LEARN_SIGHT_H
#define KILO_MIND_LEARN_SIGHT_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace learn {

struct StepShare {
  int stretches = 0;       // that count
  double push_mm = 0;      // his feet's push in them, each way counted
  double share = 0;        // sight's way over it
  double sd = 0;           // of that: by how the stretches differ from each other
};
// least_mm: a stretch counts from this much push.
StepShare step_share(const kilo_rec_step_residual_t* r, int n, double least_mm);

struct LensWide {
  int pictures = 0;
  double px2 = 0;          // what it rests on (SEEN_RESIDUAL wide_px2, added up)
  double wide = 0;         // the share
};
// where[i] is the WHERE of seen[i]'s picture. least_px2: a picture counts from this much turn.
LensWide lens_wide(const kilo_rec_seen_residual_t* seen, const kilo_rec_where_t* where, int n, double least_px2);

}  // namespace learn
}  // namespace kilo

#endif
