// adjust: the slow side of the estimator (map/estimate.h), run after a picture when there is time, and the first to
// give way. It changes nothing itself: what it works out (Adjusted) the estimator takes in at its next picture.
//
//   The adjustment, when a keyframe was taken: the last [loops.map] adjust_keys keyframes' places and the inverse
//     distances of the landmarks seen from them, solved together (Gauss-Newton, adjust_rounds times) so that every
//     landmark lands where each of those keyframes saw it. The oldest of them stays where it is, and so does every
//     keyframe outside them; each of the others is held to where the filter put it by adjust_hold_mm and
//     adjust_hold_deg, which is what keeps the size (one camera's pictures say nothing of it). A landmark has one
//     unknown, so its part of the equations is taken out one landmark at a time (the Schur complement) and what is
//     left to solve is three numbers a keyframe: at most 21 x 21.
//   Finding himself again, when he is lost, has just taken a keyframe, or follows only what he took since he was last
//     lost (Estimate::apart) or what has held him for a short while only (Estimate::held_lately): the looks of the picture's tracks against the looks of placed landmarks he does not
//     follow now: those that should be in the picture or near it from where he holds himself to be, and all of them
//     when he is lost. Adrift, every picture is looked through for the map he had, where he may be anywhere, and then
//     for the piece he makes, as for any map he goes by: found in the piece, he goes on by it. Where enough are alike (found_min), one place
//     of his is looked for that puts them where the tracks are, starting from where he holds himself to be and from
//     the place of the keyframe most of them were first seen from. When found_min land: he is where he held himself
//     to be, and follows them again; or he is somewhere else, which is believed when he was lost or when more
//     landmarks say so than hold now (Adjusted says where, and which track is which landmark).
#ifndef KILO_MIND_MAP_ADJUST_H
#define KILO_MIND_MAP_ADJUST_H
#include "map/estimate.h"

namespace kilo {
namespace map {

// The memory the adjustment works in: nothing in it is kept from one run to the next.
struct AdjustWork {
  static constexpr int kPoses = 3 * (Adjusted::kKeysMost - 1);
  static constexpr int kObs = Adjusted::kKeysMost * kSeen;
  int16_t first[kLandmarks];  // a landmark's first sighting in the keyframes adjusted, or kNone
  int16_t next[kObs];
  uint8_t obs_key[kObs];      // which of the keyframes adjusted
  float obs_u[kObs], obs_v[kObs];
  float rho[kLandmarks], var[kLandmarks];
  float hpr[kLandmarks][kPoses];  // each landmark's part of the equations, kept for its own answer
  float hrr[kLandmarks], br[kLandmarks];
  bool free_rho[kLandmarks];      // (and, finding himself again, which landmarks are tried)
};

// What the slow side has to do after this picture: nothing (false), or work whose answer is in `out`, its serial
// counted on.
bool adjust(const state::Body& body, const Estimate& e, AdjustWork* work, Adjusted* out);

}  // namespace map
}  // namespace kilo

#endif
