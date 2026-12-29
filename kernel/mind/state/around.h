// around: what is around Kilo now, in one structure, beside what he is (Body) and what he is now (Now): where he is in the
// world, the landmarks, the grid of the floor and the things (docs/how-it-works.md, "Sight, the map and where he is").
// The estimator keeps it (map/, on a core of its own) and everything above reads it: behaviour asks here who and what is where and
// how sure, and never reads a picture. Plain data: what each field is, no logic.
//
// It is large, so it is not copied into Kilo: the estimator hands over a whole one after each picture, and Kilo::around
// points at the newest. A reader takes from it in the pass it looks and keeps no pointer into it.
//
// As with Now, each part is recorded by the stage that makes it whenever it changes, and over a recording the same stages fill the
// same structure on the laptop.
//
// The world is fixed to the floor where he first stood in this boot: x ahead of him then, y to his left, z up, mm; a
// heading is in degrees, + left. (state/view.h has the frames and what the camera sees from a place.) `sd`: one standard
// deviation of the number before it, in its unit; nothing is known more surely than that.
#ifndef KILO_MIND_STATE_AROUND_H
#define KILO_MIND_STATE_AROUND_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

// Where he is: his body's origin over the floor (state/view.h Where, whose attitude and height are the board's and the posture's).
struct Here {
  bool any = false;            // the estimator has said where he is; false: nothing below means anything
  bool lost = false;           // too few landmarks hold it: it is carried on by his steps and the gyro alone, and grows unsure
  uint64_t t_us = 0;           // the moment it is of, by the mind's clock
  uint32_t frame = 0;          // the last picture in it (FRAME)
  double x = 0, x_sd = 0;      // mm
  double y = 0, y_sd = 0;
  double heading = 0, heading_sd = 0;            // degrees
  double speed = 0, speed_sd = 0;                // mm/s, the way he heads
  double gyro_drift_dps = 0, gyro_drift_sd = 0;  // what the gyro reads about up when nothing turns
  double step_share = 0, step_share_sd = 0;      // how far he goes of what his feet push him
};

// A point that can be found again in picture after picture, with its place.
struct Landmark {
  uint16_t id = 0;             // the track that began it (vision/tracks.h); 0: this place in the table is free
  uint16_t thing = 0;          // the thing it is part of (Thing::id); 0: none
  float x = 0, y = 0, z = 0;   // mm
  float cov[6] = {};           // how sure: xx, xy, xz, yy, yz, zz, mm^2
  uint16_t seen = 0;           // pictures it was found in
  uint16_t missed = 0;         // pictures in a row it should have been in and was not
  uint32_t frame = 0;          // the last one it was found in
};
struct Landmarks {
  static constexpr int kMost = 512;
  int n = 0;                   // places of `of` in use: from 0, some of them free
  Landmark of[kMost];
};

// The floor around him in square cells (map/grid.h keeps it). A cell holds steps of evidence, which fall back towards
// unknown with time, and what that makes it now.
enum class Floor : uint8_t {
  UNKNOWN = KILO_FLOOR_UNKNOWN,  // nothing has said, or what was said is too old
  FREE = KILO_FLOOR_FREE,        // nothing stands there
  BLOCKED = KILO_FLOOR_BLOCKED,  // something stands there
  DROP = KILO_FLOOR_DROP,        // the floor did not answer where the beam should have met it: it may end there
};
struct Cell {
  enum : uint8_t { kIs = 0x03, kFloor = 0x04, kNoFloor = 0x08, kSaid = 0x70 };
  int8_t odds = 0;             // steps: + something stands there (kNoFloor: the floor ends there), - nothing does
  uint8_t bits = 0;            // kIs: what it is (Floor); kFloor: floor he has stood on, heard or seen marks on; kSaid: as last recorded
  Floor is() const { return (Floor)(bits & kIs); }
  // Floor he may walk on: nothing stands there, and something has said that there is floor.
  bool walkable() const { return (bits & (kIs | kFloor)) == ((uint8_t)Floor::FREE | kFloor); }
  int sure() const { return odds < 0 ? -odds : odds; }  // steps, of [loops.grid] sure_most
};
struct Grid {
  static constexpr int kSide = 128;
  double cell_mm = 0;          // a cell's side; 0: there is no grid yet
  double x0 = 0, y0 = 0;       // where the corner of cell [0][0] that is least in x and y lies
  // The grid lies in the map's own mm (his steps); `mm` is how long one of those is. Here and the landmarks are in real mm.
  double mm = 1;
  uint16_t known = 0;          // cells that are free, blocked or an end of the floor
  uint16_t walkable = 0;       // cells he may walk on
  Cell at[kSide][kSide];       // [i][j]: from x0 + i and y0 + j cells on, a cell long
  // The cell a place of the world (real mm) lies in. False: outside the grid, or there is none.
  bool cell_of(double x, double y, int* i, int* j) const {
    if (!(cell_mm > 0)) return false;
    const double a = (x / mm - x0) / cell_mm, b = (y / mm - y0) / cell_mm;
    if (!(a >= 0 && b >= 0 && a < kSide && b < kSide)) return false;
    *i = (int)a, *j = (int)b;
    return true;
  }
};

// What he would best do next to know more of what is around him (map/choose.h): for the mode that explores to ask for.
struct Choice {
  uint16_t serial = 0;         // counts on with each; 0: none yet
  uint8_t act = KILO_ACT_NONE; // enum act
  bool lost = false;           // chosen while he did not know where he is
  uint32_t frame = 0;          // the picture it was chosen at
  float pan = 0, tilt = 0;     // LOOK, FIND: degrees
  float turn = 0;              // TURN: degrees, + left; WALK, PASS: the turn to face the target, as he then stood
  float x = 0, y = 0;          // WALK, PASS: where to (mm, the world's)
  float gain = 0, cost_s = 0;  // what it is expected to give (cells' worth), and how long it should take
  uint16_t placed = 0;         // landmarks placed then
};

// What landmarks that stand and move together are: one thing.
enum class Kind : uint8_t { UNKNOWN = 0, PERSON = 1, FACE = 2, CUP = 3, CHARGER = 4 };
struct Thing {
  uint16_t id = 0;             // its number, not used again in a boot; 0: this place in the table is free
  float x = 0, y = 0, z = 0;   // its middle, mm
  float sd = 0;                // mm, of its place
  float deep = 0, wide = 0, high = 0;  // its size along x, y and z, mm
  uint8_t sure = 0;            // %: that it is there and is one thing
  Kind kind = Kind::UNKNOWN;   // what it is, gathered over several looks ...
  uint8_t kind_sure = 0;       // ... %
  uint64_t seen_us = 0;        // when last seen
};
struct Things {
  static constexpr int kMost = 32;
  int n = 0;                   // places of `of` in use: from 0, some of them free
  Thing of[kMost];
};

struct Around {
  Here here;
  Landmarks landmarks;
  Grid grid;
  Things things;
  Choice choice;
};

// Before the estimator has said anything.
extern const Around& kNothingAround;

}  // namespace state
}  // namespace kilo

#endif
