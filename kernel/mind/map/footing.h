// footing: the floor about his feet as he knows it from where he stands (state/around.h Footing; docs/how-it-works.md,
// "Sight, the map and where he is": the floor a foot may go on). It is what lets a foot go anywhere in the exploring mode:
// the map and the grid say where it is worth looking and which way to go, this says whether there is floor to go on.
//
// The rule. A foot is put only on ground that something has said is floor as it lies from his own body:
//   STOOD  where his four feet stand, [loops.footing] stood_mm about them, while he stands level;
//   HEARD  where the distance sensor, looking down, heard the floor (map/grid.h says what an echo of the floor is): as far
//          ahead of the sensor as the echo is long, and off by no more than the sensor's cone is wide there;
//   SEEN   where a mark on the floor is in the picture now: the place its ray meets the floor. The map says only that it
//          is on the floor, and the two must agree on where it lies from him ([loops.footing] seen_off_mm);
// and on the ground between such places: what lies between places that are floor is taken as floor (a table's top and a
// room's floor have no hole and no notch that he could tell: he cannot see a drop). So the floor he knows is the ground
// those places enclose, and each line about it is as unsure as the places it runs between.
//
// None of it goes through where the map has him. The places lie in a frame of their own that his feet's push and the
// gyro's turn alone carry him through, and each is as much further off as those may have carried him wrong since it was
// taken: a share of the way pushed ([loops.map] share_sd of the model's share), and for a turn on the spot the way between
// his shoulders and the middle of his feet for each radian, since what a turn turns him about is not measured. A place
// that may be further off than [loops.footing] carry_most_mm is let go. Everything is let go when something his steps do
// not explain moves him (a fall, a hand, a trick, a get-up: Estimate::thrown), when nothing says how he went, and whenever
// he is tipped further off level than level_deg: a hand that rocks him is seen by that even while the mind's own moves hide
// it from what he feels (so a sit costs him what he knew, too).
//
// What it holds, for whoever would move him (map/choose.h, behaviour/explore.h, the mind for the guard's back-off and
// a trick): each of his four feet (the model's legs) is asked along its whole way, and a step's length further
// (half the longest stride of any gait), and must lie inside every line by what that line may be off.
#ifndef KILO_MIND_MAP_FOOTING_H
#define KILO_MIND_MAP_FOOTING_H
#include <stdint.h>
#include "map/estimate.h"
#include "state/around.h"

namespace kilo {
namespace map {

using state::Footing;

// The floor's echo at a picture, as it lies from him (map/grid.h makes it of the beam).
struct FloorEcho {
  bool any = false;
  double ahead = 0, left = 0;  // mm from his body's origin
  double reading = 0;          // mm along the beam
};

// What the stage keeps from picture to picture.
struct Footed {
  Footing now;
  bool began = false;
  double ahead = 0, turned = 0;  // Estimate::stepped as the last picture had it
  uint32_t breaks = 0, thrown = 0;
  double stood_at = -1;          // Footing::carried when his feet's places were last taken; < 0: never
  bool vertex[Footing::kSpots] = {};
  bool changed = false;          // its places or what they enclose are not as the picture before had them
  // ---- what the last picture made, as its record ----
  bool told = false;
  kilo_rec_footing_t r = {};
  bool said = false;
  kilo_rec_footing_t last = {};  // as last said
};

// One picture (part of the stage grid_now).
void footing_now(const state::Body& body, const Estimate& e, const FloorEcho& echo, Footed* out);

// How far inside the ground it encloses a place lies, beyond what each line about it may be off (mm; under 0: not known
// to be floor). The place as it lies from him: ahead and to the left of his body's origin.
double footing_room(const Footing& f, double ahead, double left);
// How far his four feet may go straight ahead (back: straight back), mm, no further than `most`: what his own way there
// may carry him wrong is kept clear as well. turned_deg: after a turn on the spot by that much (+ left), about his shoulders.
double footing_ahead(const ModelNumbers& n, const Footing& f, double most, bool back = false, double turned_deg = 0);
// How far off his steps may carry him for each mm they push him, and for each radian of a turn on the spot.
double carry_mm_mm(const ModelNumbers& n);
double carry_mm_rad(const ModelNumbers& n);
// How far of a turn on the spot by `deg` (+ left) his four feet may go, degrees of it (0 to |deg|), whether he turns about
// his shoulders or about the middle of his feet.
double footing_turn(const ModelNumbers& n, const Footing& f, double deg);
// The least room about any of his four feet as he stands.
double footing_about(const ModelNumbers& n, const Footing& f);
// A step's length: a foot lands no further ahead of where it is asked than this.
double step_mm(const ModelNumbers& n);
// Whether what is around him is of now: where he is was told no longer ago than [loops.explore] fresh_s. Nothing that moves
// him goes by an older one.
inline bool place_fresh(const state::Around& a, uint64_t now_us, const ModelNumbers& n) {
  return a.here.any && now_us >= a.here.t_us && (double)(now_us - a.here.t_us) <= n.loops.explore.fresh_s * 1e6;
}

}  // namespace map
}  // namespace kilo

#endif
