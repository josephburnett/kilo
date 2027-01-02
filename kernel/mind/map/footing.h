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
//          edge of such a floor. It is recorded as its own kind (FOOTING assumed, the grid's cells ASSUMED), never as heard.
//          And on a floor that answers the steep look alone (a smooth one): that echo is of the ground under his head and
//          says nothing of where his feet go, so the same ground is assumed there once that look has answered all the way
//          across at this stand; where it stops answering under his head the floor ends, and nothing is assumed there.
//          On a floor that answers a flatter look nothing is assumed: not its width either;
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
// not explain moves him (a fall, a hand, a trick, a get-up: Estimate::thrown), when nothing says how he went, when he is
// tipped or turned as only a hand does it (Estimate::handled; a sit keeps his feet where they stand: what he knew is kept,
// and nothing is taken until he is up again), and when a mode that goes by this floor begins (nothing watched it while the
// mode was off: state/reading.h OffFeet::began).
//
// A hand that lifts him and keeps him level, or slides him, shows in neither his steps nor his attitude. Sight is the one
// witness to it: where the landmarks he has held since he came to stand have him by themselves (Estimate::says) against
// where they had him then. So no foot goes on floor taken before a time in which a hand may have moved him unseen:
//   he stands where he stood, to same_mm, by landmarks that fix it that well: it is his floor;
//   he does not, for lost_pictures in a row: it is let go, and he looks down anew from where he stands now;
//   sight cannot say, for as many in a row (Footing::unseen): it holds no foot. It is his again when sight says as many
//   times in a row that he stands where he stood, or cannot say now and first could not [loops.map] unseen_wait_s ago: that he
//   then sets off on floor a hand may have moved him from is the owner's choice. (Had he been on his way, it is let go.)
// With nothing placed to go by yet, as at a start, there is no witness and the floor is taken as it is heard.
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
  bool near = false;           // it came from where a floor could answer from (the wide window of state/view.h floor_echo) ...
  bool any = false;            // ... and was the echo of the floor he stands on (FloorEcho::own); then where it came from, as it lies from him:
  double ahead = 0, left = 0;  // mm from his body's origin
  double from_ahead = 0, from_left = 0;  // ... and the sensor, over the floor
  double reading = 0;          // mm from the sensor to that place (the cone's near rim: state/view.h FloorEcho::ground)
  double swept_deg = 0;        // how far the head has moved since the picture before: the beam was somewhere between
};

// What the stage keeps from picture to picture.
struct Footed {
  // The new readings taken in each look down at one stand, how many of them were the floor's echo, and how many came from
  // where a floor could answer from at all (Sounding::near): a floor is silent only when none did.
  struct Readings {
    uint16_t sounded[Footing::kLooks] = {}, echoed[Footing::kLooks] = {}, neared[Footing::kLooks] = {};
  };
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
  Readings stood;                // since he last stepped
  // Since a hand last had him, of the looks between the shallowest and the steepest: whether each has been held from side
  // to side at one stand (assume_readings readings), and whether one of them had the floor's echo over as many
  bool between_tried = false, between_heard = false;
  uint32_t lifted = 0;           // Estimate::Heard::lifted as the last picture had it
  uint32_t mode_began = 0;       // ... and Estimate::Heard::mode_began
  // Where sight had him at a moment: Estimate's place (map mm, rad) and time_s, and in which map (its adrift and let_go).
  struct At {
    bool any = false, adrift = false;
    uint8_t let_go = 0;
    double x = 0, y = 0, th = 0, time_s = 0;
  } at;                          // as he came to stand as he stands now: further from there with no step of his, he was carried
  uint32_t unseen = 0;           // pictures in a row in which sight could not say whether he stands where he stood (Footing::unseen)
  uint32_t stands = 0;           // ... and in which it said that he does ...
  uint32_t moves = 0;            // ... and that he does not
  double unseen_from_s = 0;      // ... and when (time_s) the first of them was
  uint32_t handled = 0;          // Estimate::handled as the last picture had it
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
// The floor answers, and not the shallowest look: that one, held from side to side at one stand, got not one echo of
// the floor, nor has it answered for sure since a hand last had him (Footing::smooth). What he hears of such a floor
// lies near: the steepest look's places between his front feet's ways, some 9 cm ahead of his shoulders, and the middle
// look's, where the floor answers that, beside and ahead of each front foot. Not so where the shallow look hears the
// floor to one side and not to another: there the floor ends.
inline bool heard_near(const Footing& f) { return f.answers && f.smooth && !f.wide; }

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
// he walks, since the walk's stride goes by its speed (engine/gait.h). So on a floor that does not answer the shallow
// look (heard_near), where what he hears ahead is short, he walks slower: the fastest, up to [loops.explore] walk_mm_s, at which it
// holds the least leg (leg_least_mm at walk_mm_s, shorter in proportion), and no slower than the shortest stride that
// carries him makes him (walk_least_mm_s). On every other floor a leg is walked at walk_mm_s or not at all: where the shallow look
// is answered, a missing shallow echo says the floor may end. mm 0: no leg.
struct Leg {
  double mm_s = 0, mm = 0;
};
Leg footing_leg(const ModelNumbers& n, const Footing& f, double most, bool back = false, double turned_deg = 0);
// Whether going `go` mm of such a leg is worth beginning: no shorter than the least leg at its speed (to the millimetre:
// a leg at the speed the floor just holds is the least one exactly).
bool leg_worth(const ModelNumbers& n, const Leg& leg, double go);
// How fast `go` mm of such a leg is walked: as fast as the leg may be, and on a floor that does not answer the shallow
// look no faster than makes `go` a least leg (a leg chosen when the floor he knew was shorter is walked as slowly as
// it was chosen for, however far that floor holds his feet by the time it begins).
double leg_mm_s(const ModelNumbers& n, const Footing& f, const Leg& leg, double go);
// The slowest he walks: the shortest stride his recordings show carries him ([loops.explore] stride_least_mm) a cycle of
// the gait. Shorter ones his feet push and he does not go (the walker's own least, [loops.walk] stride_min_mm, is one).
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
// Whether what is around him is of now: where he is, and the floor about his feet, were each told no longer ago than
// [loops.explore] fresh_s. Nothing that moves him goes by an older one: not by an old place, and not by a fresh place
// with the floor as it was some pictures ago (the stage that makes it left out while the estimate still runs).
inline bool around_fresh(const state::Around& a, uint64_t now_us, const ModelNumbers& n) {
  const auto told = [&](uint64_t t_us) { return now_us >= t_us && (double)(now_us - t_us) <= n.loops.explore.fresh_s * 1e6; };
  return a.here.any && told(a.here.t_us) && a.footing.t_us != 0 && told(a.footing.t_us);
}

}  // namespace map
}  // namespace kilo

#endif
