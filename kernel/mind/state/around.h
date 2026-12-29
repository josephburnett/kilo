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

// The floor around him in square cells.
enum class Floor : uint8_t {
  UNKNOWN = 0,                 // nothing has said
  FREE = 1,                    // floor with nothing on it
  BLOCKED = 2,                 // something stands there
  DROP = 3,                    // the floor ends there and nothing stands on it: an edge
};
struct Cell {
  Floor is = Floor::UNKNOWN;
  uint8_t sure = 0;            // %
};
struct Grid {
  static constexpr int kSide = 128;
  double cell_mm = 0;          // a cell's side; 0: there is no grid yet
  double x0 = 0, y0 = 0;       // the world's place of the corner of cell [0][0] that is least in x and y
  Cell at[kSide][kSide];       // [i][j]: from x0 + i and y0 + j cells on, a cell long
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
};

// Before the estimator has said anything.
extern const Around& kNothingAround;

}  // namespace state
}  // namespace kilo

#endif
