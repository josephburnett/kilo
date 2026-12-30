// footing: the floor about his feet as he knows it from where he stands (state/around.h Footing; docs/how-it-works.md,
// "Sight, the map and where he is": the floor a foot may go on). It is what lets a foot go anywhere in the exploring mode:
// the map and the grid say where it is worth looking and which way to go, this says whether there is floor to go on.
//
// The rule. A foot is put only on ground that something has said is floor as it lies from his own body:
//   STOOD  where his four feet stand, [loops.footing] stood_mm about them, while he stands level;
//   HEARD  where the distance sensor, looking down, heard the floor (map/grid.h says what an echo of the floor is): as far
//          ahead of the sensor as the echo is long, and off by no more than the sensor's cone is wide there;
//   SEEN   where a mark on the floor is in the picture now: the place its ray meets the floor, when the map agrees on
//          where it lies from him ([loops.footing] seen_off_mm). That it lies on the floor is known only through the map
//          and where it has him: so a mark says floor only on a floor that gives the sensor no echo (Footing::silent),
//          and there as ground taken on assumption, recorded so. Where the sensor can answer, the echo is the evidence;
//   ASSUMED  on a floor that gives the sensor no echo, and only there: the ground [loops.footing] assumed_mm about his
//          feet, once he has looked steeply down from side to side at this stand and heard nothing. Nothing says it is
//          floor: he walks on it in short legs with the distance guard as for a key's walk, and nothing holds him at an
//          edge of such a floor. It is recorded as its own kind (FOOTING assumed, the grid's cells ASSUMED), never as heard;
//          and on a floor that answers the steepest look alone: the ground beside what that look hears, as wide as his
//          feet stand. The steep beam meets the floor between his front feet's ways and never on them (with the head
//          turned to a side its patch lies no further from his middle than the sensor is long before the neck and the
//          cone is wide: less than half his feet's width), so it says there is floor ahead of him and cannot say how
//          wide. A floor that answers steeply and is silent to a shallow beam is a smooth one, which throws the shallow
//          sound away: that is no evidence that it ends. So the width is assumed, and said so (FOOTING ASSUMED beside
//          ANSWERS); an edge that crosses his way is still heard before his feet come to it, one that runs along beside
//          him is not;
// and on the ground between such places: what lies between places that are floor is taken as floor (a table's top and a
// room's floor have no hole and no notch that he could tell: he cannot see a drop). So the floor he knows is the ground
// those places enclose, and each line about it is as unsure as the places it runs between.
//
// Whether a floor answers is itself learned from the readings (Footing::heard_share, answers). The steepest look down hears
// a floor where any look can (a smooth floor throws a shallow beam away), and little else can stand where its echo is
// expected: so its echo says the floor he is on answers, until a hand has him again; and so does a shallower look's echo
// over as many readings at one stand as a silent floor is assumed after. The floor's echo of a look is taken as floor only while
// that look's share of echoes says the floor answers it here: one echo from something that stands where the floor would
// answer makes no floor. And where a look that the floor answers gets no echo, or one from beyond, the floor ends
// (map/grid.h marks it): on a floor that answers he never goes past where he heard it end.
//
// How far off a place may be has a direction. An echo is as far from the sensor as it is long, and somewhere across the
// beam, as far as the cone is wide there. And none of it goes through where the map has him: the places lie in a frame of
// their own that his feet's push, at the model's share, and the gyro's turn alone carry him through (the gyro's only while
// his feet push him or it turns him as fast as a turn on the spot does: else his feet stand and he has not turned), and
// each is as much further off as those may have carried him wrong since it was taken: along the way he went by a share of that way (the
// furthest a recorded walk's share lay from the model's: [loops.map] share_off_most), aside of the way he headed in a turn
// on the spot by the way between his shoulders and the middle of his feet for each radian (what a turn turns him about
// is not measured), and by how unsure the gyro's rest reading is for as long as it lasts. A line about what he knows is
// drawn in by what its two ends may be off across it. A place that may be further off than [loops.footing] carry_most_mm
// is let go. So the floor he knows is not kept for long: it is renewed by looking (map/choose.h: the look down from side
// to side at each stand). Everything is let go when something his steps do
// not explain moves him (a fall, a hand, a trick, a get-up: Estimate::thrown), when nothing says how he went, and whenever
// he is tipped further off level than level_deg while no posture of his own has him so (a sit keeps his feet where they
// stand: what he knew is kept, and nothing is taken until he is up again).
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

// What a new reading of the distance sensor says of the floor at a picture (map/grid.h makes it of the beam and the one
// rule of the floor's echo, state/view.h floor_echo).
struct Sounding {
  bool fresh = false;          // a new reading came with his head at rest in one of the looks down ...
  int look = -1;               // ... this one (0: the first of them)
  bool any = false;            // it was the floor's echo; then where it came from, as it lies from him:
  double ahead = 0, left = 0;  // mm from his body's origin
  double from_ahead = 0, from_left = 0;  // ... and the sensor, over the floor
  double reading = 0;          // mm along the beam
  double swept_deg = 0;        // how far the head has moved since the picture before: the beam was somewhere between
};

// What the stage keeps from picture to picture.
struct Footed {
  Footing now;
  bool began = false;
  double ahead = 0, turned = 0;  // Estimate::stepped as the last picture had it
  double time_s = 0;             // ... and Estimate::time_s
  double swung_said = 0;         // how far the gyro's turn may be off more since the lines about what he knows were last drawn
  uint32_t breaks = 0, thrown = 0;
  double stood_at = -1;          // Footing::carried when his feet's places were last taken; < 0: never
  bool stepped = false;          // his feet have pushed him, or he has turned, since then: the next stand is another one
  double assumed_at = -1;        // ... and when the ground about them was last taken as floor on assumption
  bool vertex[Footing::kSpots] = {};
  // Since he last stepped: the new readings taken in each look down, and how many of them were the floor's echo
  uint16_t sounded[Footing::kLooks] = {}, echoed[Footing::kLooks] = {};
  uint32_t lifted = 0;           // Estimate::Heard::lifted as the last picture had it
  uint32_t let_go = 0;           // counts on each time all he knew was let go: what he looked at down at the floor is to be looked at again
  bool changed = false;          // its places or what they enclose are not as the picture before had them
  bool unsaid = false;           // ... nor as the record was last worked out from
  // ---- what the last picture made, as its record ----
  bool told = false;
  kilo_rec_footing_t r = {};
  bool said = false;
  kilo_rec_footing_t last = {};  // as last said
};

// One picture (part of the stage grid_now).
void footing_now(const state::Body& body, const Estimate& e, const Sounding& echo, Footed* out);
// How far below level the distance sensor's beam looks with his head told so (degrees; under 0: up), by the neck as the
// model has it. how: his height, pitch and roll.
double beam_down_deg(const state::Body& body, const state::Where& how, const state::Head& head);
// Which of the looks down a beam is of, by how far below level it looks (0: the shallowest; -1: it does not look at the
// floor, state/view.h floor_echo): [loops.explore] look_down_deg, each look's beams being those nearer its own angle than
// the next one's. Whether a floor answers is a matter of how steeply the beam meets it, whatever the head was told.
int look_down(const ModelNumbers& n, double beam_down_deg);
// The tilt to tell his head, panned to `pan`, for the beam to look down_deg below level: found on the neck as the model
// has it; where the tilt servo does not go so far down, the lowest it goes.
double tilt_for(const state::Body& body, const state::Where& how, double pan, double down_deg);
// Whether the floor is taken to answer that look here: its share of echoes is at least [loops.footing] answer_share.
inline bool answers(const ModelNumbers& n, const Footing& f, int look) {
  return look >= 0 && look < Footing::kLooks && f.heard_share[look] >= n.loops.footing.answer_share;
}
// The floor answers the steepest look alone: it has answered that one, and a shallower look, held from side to side at
// one stand, got not one echo of the floor, nor has one answered for sure since a hand last had him (Footing::smooth).
// Not so where a shallower look hears the floor to one side and not to another: there the floor ends.
inline bool steep_alone(const Footing& f) { return f.answers && f.smooth && !f.wide; }

// How far inside the ground it encloses a place lies, beyond what each line about it may be off (mm; under 0: not known
// to be floor). The place as it lies from him: ahead and to the left of his body's origin.
double footing_room(const Footing& f, double ahead, double left);
// ... inside the ground his feet have stood on alone (the places where he stood, and the ground between them).
double footing_stood(const Footing& f, double ahead, double left);
// How far he may ask his steps to take him straight ahead (back: straight back), mm, no further than `most`: the ground holds
// his four feet as far as his steps may then really carry them, and a step's length on. Straight back it is the ground
// his own feet have stood on that must hold them, and no other: nothing looks behind him. turned_deg: after a turn on the
// spot by that much (+ left), about his shoulders or the middle of his feet. mm_s: walking that fast (under 0: as fast as
// the exploring mode walks at most, or faster: a step as long as any gait's).
double footing_ahead(const ModelNumbers& n, const Footing& f, double most, bool back = false, double turned_deg = 0, double mm_s = -1);
// A leg straight ahead (back: straight back) over the floor he knows: how fast, and how far he may ask his steps to take
// him. What must lie within that floor beyond the way asked is a step's length, the share his steps may carry him
// further, and what he goes before a stale place is seen to be one ([loops.explore] fresh_s): each is shorter the slower
// he walks, since the walk's stride goes by its speed (engine/gait.h). So on a floor that answers the steepest look
// alone, where what he hears ahead is short, he walks slower: the fastest, up to [loops.explore] walk_mm_s, at which it
// holds the least leg (leg_least_mm at walk_mm_s, shorter in proportion), and no slower than the walk's shortest stride
// makes him (walk_least_mm_s). On every other floor a leg is walked at walk_mm_s or not at all: where a shallow look is
// answered, ground heard by the steep look alone is too narrow to go by (it lies between his feet's ways), and a
// missing shallow echo says the floor may end. mm 0: no leg.
struct Leg {
  double mm_s = 0, mm = 0;
};
Leg footing_leg(const ModelNumbers& n, const Footing& f, double most, bool back = false, double turned_deg = 0);
// Whether going `go` mm of such a leg is worth beginning: no shorter than the least leg at its speed (to the millimetre:
// a leg at the speed the floor just holds is the least one exactly).
bool leg_worth(const ModelNumbers& n, const Leg& leg, double go);
// The slowest he walks: the walk's shortest stride ([loops.walk] stride_min_mm) a cycle of the gait.
double walk_least_mm_s(const ModelNumbers& n);
// What a leg's lengths come to at a speed: [loops.explore] leg_least_mm, stop_short_mm and the like are as long at
// walk_mm_s and shorter in proportion below it (a stride, and so the stop's own way, goes by the speed).
double at_speed(const ModelNumbers& n, double mm, double mm_s);
// How far off his steps may carry him for each mm they push him, and for each radian of a turn on the spot.
double carry_mm_mm(const ModelNumbers& n);
double carry_mm_rad(const ModelNumbers& n);
// How far of a turn on the spot by `deg` (+ left) his four feet may go, degrees of it (0 to |deg|), whether he turns about
// his shoulders or about the middle of his feet.
double footing_turn(const ModelNumbers& n, const Footing& f, double deg);
// The least room about any of his four feet as he stands.
double footing_about(const ModelNumbers& n, const Footing& f);
// A step's length: a foot lands no further ahead of where it is asked than this (half the longest stride of any gait);
// at a walk's speed: in proportion shorter below the exploring mode's own (at_speed).
double step_mm(const ModelNumbers& n);
double step_mm(const ModelNumbers& n, double mm_s);
// Whether what is around him is of now: where he is was told no longer ago than [loops.explore] fresh_s. Nothing that moves
// him goes by an older one.
inline bool place_fresh(const state::Around& a, uint64_t now_us, const ModelNumbers& n) {
  return a.here.any && now_us >= a.here.t_us && (double)(now_us - a.here.t_us) <= n.loops.explore.fresh_s * 1e6;
}

}  // namespace map
}  // namespace kilo

#endif
