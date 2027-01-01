// choose: what he would best do next to know more of what is around him (docs/how-it-works.md, "Sight, the map and
// where he is": choosing where to look), the stage act_choose on the estimator's core, after the grid. It moves
// nothing: its choice lies in what is around him (state/around.h Choice), and the mode that explores
// (behaviour/explore.h) asks for it through the request path.
//
// Every [loops.explore] choose_every pictures each act that could be asked for is given what it is expected to show
// (its gain, in cells' worth of what he does not know) and what it costs (seconds), and the one with the most gain a
// second is the choice, when that is at least least_score:
//   LOOK   the head to one of the model's pans and tilts. Level: the cells nobody has said anything of along the
//          beam, up to the first blocked one, no further than reach_mm. Down (two looks: one shallow, that hears a
//          floor a leg ahead where the floor answers it, and one as steep as his head goes, that hears a smooth floor
//          just ahead of his feet): the ground that is not floor he knows between his feet and where the beam would
//          hear the floor, each cell floor_gain cells; a shallow look the floor does not answer here is not looked
//          again until he has gone [loops.footing] retry_mm; and on a floor that has never answered, the steepest
//          look is worth the ground it lets him take on assumption (map/footing.h). And a way he has not
//          looked from near here, bearing_gain: new points for the camera. A way he has looked from here gives
//          nothing more until he has gone looked_mm or turned looked_deg.
//   TURN   on the spot, by one of the model's angles: the unknown cells within reach_mm that come within the head's
//          reach, each turn_share of a cell (they are still to be looked at).
//   WALK   to a border of the floor he knows: a cell he may stand on (floor all about it for his feet's width, and
//          nothing blocked or no floor's end within that and margin_mm) beside ground nobody has said is floor,
//          reached over such cells only. The gain is the ground not known within see_mm of it; the cost the way
//          there. What is asked for is one straight leg of the way, no longer than leg_most_mm: he looks again then.
//   PASS   a leg aside, base_mm, when he follows weak_min points whose distance he does not know: passing them shows it.
//   FIND   he does not know where he is: a look to where the map has most placed landmarks to know himself by, from
//          where he last knew himself; with none (and adrift in a map he has not found himself in), the ways he has
//          not looked.
// The grid says which way is worth going. Whether his feet may go there is said by the floor he knows from where he
// stands (map/footing.h), and by nothing else: a turn is offered only when that floor holds all four feet through its
// swing; a walk's leg is as long as it holds them, after the turn to face it when it holds them through that, else
// straight ahead when the place lies within the head's reach aside; a leg under leg_least_mm is not offered. Where the
// floor answers the shallow look he walks with his head held so and hears the floor on the way: a leg is then offered as
// far as leg_most_mm and goes on while the floor keeps answering ahead (behaviour/explore.h). A look down is worth the
// ground it would add to that floor.
// While he does not know where he is in the map (Estimate::astray: lost, or adrift in a map he has not found himself
// in and not done looking round for) only FIND is scored, and FIND is a look: no turn and no walk.
//
// What it predicts (the gain) is held against what the act then gave by the mode that carried it out (ACT).
#ifndef KILO_MIND_MAP_CHOOSE_H
#define KILO_MIND_MAP_CHOOSE_H
#include <stdint.h>
#include "map/grid.h"

namespace kilo {
namespace map {

// The looks to choose among: [loops.explore] look_pan_deg; level (look_tilt_deg) and down (look_down_deg).
constexpr int kPans = sizeof kSpec.loops.explore.look_pan_deg / sizeof kSpec.loops.explore.look_pan_deg[0];
constexpr int kTilts = 1 + state::Footing::kLooks;  // the level one, and the looks down ([loops.explore] look_down_deg)

struct Chosen {
  state::Choice now;
  // The ways he has looked, and from where (the map's mm, rad).
  struct Looked {
    bool any = false;
    double x = 0, y = 0, th = 0;
    double time_s = 0;  // when (Estimate::time_s)
  } looked[kPans][kTilts];
  bool astray = false;  // as the last picture had him
  // How fast a look turns his head, as it was last seen to (deg/s; 0: not seen yet, the servo's own rate is taken): the
  // fastest it went between two pictures the last time it moved. While sight is in use the request path turns it slower
  // than the servo goes, so that the points he follows live through the turn; a look is costed at the rate it really has.
  double look_dps = 0, moving_dps = 0;
  bool head_any = false;
  double head_pan = 0, head_tilt = 0, head_s = 0;  // where the head was at the picture before, and when
  // How far aside each look down goes and the tilts told for it, as last worked out, and the attitude it was worked
  // out for: it hangs on how his body is tipped and on nothing else, so it is worked out anew only when that has changed.
  struct SweepKept {
    bool any = false, reaches = false;
    double pitch = 0, roll = 0;
    double wide = 0, tilt = 0, tilt_mid = 0, tilt_side = 0;
  } sweep[state::Footing::kLooks];
  uint32_t floor_let_go = 0;  // Footed::let_go as the last picture had it
  bool told = false;
  kilo_rec_act_choice_t c = {};
};

// What the search for ways over the floor works in: the cells about him, window_cells to each side at most.
struct ChooseWork {
  static constexpr int kHalf = 40, kWin = 2 * kHalf + 1;
  uint8_t ok[kWin][kWin];      // he may stand there
  uint16_t far[kWin][kWin];    // how far from him over such cells, in tenths of a cell; 0xFFFF: not reached
  uint8_t from[kWin][kWin];    // which neighbour the way came from
  uint16_t queue[kWin * kWin];
};

void act_choose(const state::Body& body, const Estimate& where, const Gridded& grid, ChooseWork& work, Chosen* out);

}  // namespace map
}  // namespace kilo

#endif
