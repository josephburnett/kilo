// grid: the floor around him in square cells (state/around.h Grid; docs/how-it-works.md, "Sight, the map and where he
// is": the grid), the stage grid_now on the estimator's core, after where_now. It lies in the map's frame and own mm
// (his steps), so it is only as good as where he is believed to be: while he does not know where he is in the map
// (Estimate::astray) nothing is written into it. It says where it is worth looking and which way to go; what lets a foot
// go anywhere is the floor he knows from where he stands (map/footing.h), which the same stage keeps.
//
// A cell holds steps of evidence, + that something stands there and - that nothing does, at most [loops.grid]
// sure_most either way; from free_at steps towards free it is FREE, from blocked_at towards blocked BLOCKED. Evidence
// goes a step back towards unknown with time, by what it is of: that something stands there or the floor ends there
// each decay_s (a thing may be moved away); that nothing stands there each free_decay_s, much longer (a floor does not
// stop being one: only a thing put there unsays it, and that is heard when he looks).
//
// What tells it, each picture:
//   the beam      a new reading of the distance sensor, along where the beam went at this picture (the view's):
//                 - an echo from something that stands: the cells up to it, clear_deg to each side of the axis, go
//                   towards free, those where it ended (block_deg to each side) towards blocked;
//                 - an echo from the floor (state/view.h floor_echo, the one rule, which the range and so the guard
//                   go by too; and the grid has nothing standing just there): nothing stands between him and there;
//                 - no floor where a look down that the floor answers here (map/footing.h answers) looks at it within
//                   the sensor's reach (no echo, or one from beyond): the nearest ground that should have answered,
//                   where the cone's near rim meets the floor, goes towards "the floor ends" (DROP). On a floor that
//                   does not answer that look, silence says nothing, and an echo from where the floor would answer is
//                   of something that stands;
//                 - no echo with the beam level says nothing: nothing may be there, or a thing that throws it aside.
//   landmarks     placed ones whose place is known to landmark_sd_mm, a few a picture, each in its turn: on the floor
//                 ([loops.map] range_floor_mm) its cell is floor and free; above it and no higher than over_mm, blocked.
//   the floor about his feet  (map/footing.h: where his feet stand, where the floor was heard and where a mark on it is
//                 seen, as they lie from him, and the ground between): floor and free, at where he holds himself to be.
//                 Ground taken as floor on assumption (a floor that gives no echo) is floor of its own kind (ASSUMED),
//                 and a cell heard, seen or stood on is never made that.
//
// FLOOR (state::Cell kFloor) is what a way over the floor is looked for on: a free cell is floor only when it lay in the
// floor about his feet at some picture, or a mark was seen on it. A cell the
// level beam passed over is free and not floor: nothing stands there as high as his head, and whether there is floor
// nobody has said. He cannot see a drop: the edge of a table is where the cells that are floor end.
//
// The check against a source: before a reading is put in, what the grid had along the beam (the first blocked cell)
// is held against it: RANGE_GRID_RESIDUAL.
//
// The grid is only as good as where he holds himself to be, its floor as its free and blocked cells: it says where it is
// worth going, and no foot goes by it. When his place is moved between two pictures by more than his steps carry him and
// jump_mm (he found himself somewhere else, the map's size was told anew) the move is counted (Gridded::jumps,
// state::Here::jumps): whoever moves him by his place stops.
//
// It moves with him: nearer than edge_cells to its edge it is moved by whole cells so that he is at its middle, and
// what leaves is forgotten (GRID_AT). It is recorded as the cells that are no longer what was last said (GRID_CELLS, at
// most told_most a picture: the rest wait their turn), so a reader that follows GRID_AT and GRID_CELLS has the grid.
//
// With a map from the card (map/store.h) comes its grid, and when something his steps do not explain moves him
// (Estimate::thrown) the grid he had is kept the same way. Until he has found himself in that map he is adrift in it and
// writes none; found, the kept one is his; that map let go (Estimate::let_go), the kept one goes with it, and the grid he
// has made with the piece stays his. What the card's grid holds as floor is floor of an earlier boot: every cell's
// floor is taken back, and is floor again when it is heard, seen or stood on in this one; his own grid of this boot keeps
// its floor. With no map to find himself in, the grid begins anew.
#ifndef KILO_MIND_MAP_GRID_H
#define KILO_MIND_MAP_GRID_H
#include <stdint.h>
#include "map/estimate.h"
#include "map/footing.h"
#include "state/around.h"

namespace kilo {
namespace map {

using state::Cell;
using state::Floor;
using state::Grid;

struct Gridded {
  Grid own;              // of the map he is in (adrift: of the piece he makes)
  Grid kept;             // the card's map's, while he is adrift in it
  bool kept_any = false;
  bool kept_own = false; // ... and it is his own of this boot, kept while something had thrown him (not the card's)
  bool adrift = false;   // as the last picture had him
  uint32_t thrown = 0;   // Estimate::thrown as the last picture had it
  uint8_t let_go = 0;    // Estimate::let_go as the last picture had it
  uint8_t jumps = 0;     // counts on each time his place moved by more than his steps carry him
  Footed footed;         // the floor about his feet, as it lies from him (map/footing.h)
  double head_pan = 0, head_tilt = 0;  // how he held his head at the last picture
  double decayed = 0, decayed_free = 0;  // rows gone a step back towards unknown so far: of what stands or ends, and of what is free
  uint8_t said[Grid::kSide][Grid::kSide] = {};  // each cell as last recorded (what it is, floor, assumed)
  uint16_t landmark_at = 0;
  bool was = false;      // where the last picture had him (the map's mm), and when
  double was_x = 0, was_y = 0, was_s = 0;
  uint64_t unsaid[Grid::kSide / 64] = {};  // a bit a row (along x): cells in it are not as last recorded
  // ---- what the last picture made, as its records ----
  struct Told {
    static constexpr int kCellsMost = 3;
    bool at = false, range = false;
    kilo_rec_grid_at_t a = {};
    kilo_rec_range_grid_residual_t r = {};
    uint8_t cells = 0;
    kilo_rec_grid_cells_t c[kCellsMost];
  } told;
};

void grid_now(const state::Body& body, const Estimate& where, Gridded* out);

// Forget it (the map is forgotten): told says so.
void grid_clear(uint32_t frame, Gridded* g);

// ---- for whoever plans on it (map/choose.h), in the map's own mm ----
inline bool cell_at(const Grid& g, double x, double y, int* i, int* j) {
  if (!(g.cell_mm > 0)) return false;
  const double a = (x - g.x0) / g.cell_mm, b = (y - g.y0) / g.cell_mm;
  if (!(a >= 0 && b >= 0 && a < Grid::kSide && b < Grid::kSide)) return false;
  *i = (int)a, *j = (int)b;
  return true;
}
inline double middle(const Grid& g, int i, double x0) { return x0 + (i + 0.5) * g.cell_mm; }

// The distance sensor's beam over the floor for a view of his, as the grid takes it: in the map's own mm over the
// floor, in real mm along the beam.
struct Beam {
  bool any = false;            // false: it looks straight down or up
  double mm = 1;               // how long a map mm is
  double ox = 0, oy = 0;       // where it leaves, over the floor
  double gx = 1, gy = 0;       // which way it goes over the floor
  double flat = 1;             // how much of a way along it is a way over the floor
  double high = 0;             // how high it leaves
  double down_deg = 0;         // how far down it looks
  double floor_mm = 0;         // from where on a reading is the floor's (state/view.h floor_echo: the one rule); 0: no floor in it
  double axis_mm = 0, rim_mm = 0, far_mm = 0;  // where its axis, its near rim and (with the grid's allowance) its far rim meet the floor
  double own_lo_mm = 0, own_hi_mm = 0;  // a reading from the one to the other is the echo of the floor he stands on (FloorEcho::own)
  double at_mm = 0;            // what the sensor is expected to read of the floor (FloorEcho::at)
  double heard_mm = 0;         // real mm over the floor, from under the sensor: the nearest ground a floor's echo can be of (FloorEcho::ground)
  bool floor_in_reach = false; // its axis meets the floor within the sensor's reach
  double ground(double along) const { return along * flat / mm; }
  // Where on the floor its echo is taken to come from: the nearest ground it can be of (heard_mm along the beam's way).
  void floor_at(double* x, double* y) const;
};
Beam beam_of(const state::Body& body, const Estimate& e, const View& v);
// The middle of his feet: half the legs' length behind the shoulders.
void feet_of(const ModelNumbers& num, const Estimate& e, double* x, double* y);

// A record's cell: what a cell is, as GRID_CELLS says it (bits 0-1 enum floor, bit 2 floor he may walk on, bit 3 that
// floor is assumed and not heard, bits 4-7 how sure).
uint8_t said_of(const ModelNumbers& n, const Cell& c);

// ---- the map's file (map/store.h) ----
constexpr uint32_t kGridBytes = 4 * 8 + Grid::kSide * Grid::kSide * 2;
// The grid that belongs to the map as it would be saved now, into out (kGridBytes); false: there is none.
bool grid_pack(const Gridded& g, uint8_t* out);
// A file's grid into the one kept for the card's map. False: it says what cannot be.
bool grid_unpack(const uint8_t* in, Gridded* g);

}  // namespace map
}  // namespace kilo

#endif
