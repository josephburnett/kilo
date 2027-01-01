// around: what is around Kilo now, in one structure, beside what he is (Body) and what he is now (Now): where he is in the
// world, the landmarks and the grid of the floor (docs/how-it-works.md, "Sight, the map and where he is").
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
  // He does not know where he is in the map (map/estimate.h Estimate::astray, the one meaning of it): too few landmarks hold, or he
  // has a map (the card's, or his own before something threw him) and has not found himself in it yet and is still looking round for it. What he says of his place is
  // then his steps' and the gyro's alone, and nothing may go by it.
  bool lost = false;
  uint8_t jumps = 0;           // counts on each time his place was moved by more than his steps carry him (map/grid.h): he found himself, the map's size was told anew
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
  enum : uint8_t { kIs = 0x03, kFloor = 0x04, kNoFloor = 0x08, kAssumed = 0x10 };
  int8_t odds = 0;             // steps: + something stands there (kNoFloor: the floor ends there), - nothing does
  // kIs: what it is (Floor); kFloor: floor he may walk on: he has stood on it, heard it or seen marks on it, or (kAssumed
  // with it) nothing has said so and it is taken as floor on assumption (map/footing.h ASSUMED)
  uint8_t bits = 0;
  Floor is() const { return (Floor)(bits & kIs); }
  // Floor he may walk on: nothing stands there, and something has said that there is floor.
  bool walkable() const { return (bits & (kIs | kFloor)) == ((uint8_t)Floor::FREE | kFloor); }
  int sure() const { return odds < 0 ? -odds : odds; }  // steps, of the grid's sure_most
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
  float pan = 0, tilt = 0;     // LOOK, FIND: degrees, as told
  // LOOK, FIND: from as far the other side to pan, down at the floor: its echo is taken on the way. The tilt told goes
  // with the pan so that the beam stays as far below level as the look has it (the neck tips the head as it pans): `tilt`
  // straight ahead, tilt_mid at half of pan, tilt_side at pan.
  bool sweep = false;
  float tilt_mid = 0, tilt_side = 0;
  float turn = 0;              // TURN: degrees, + left; WALK, PASS: the turn to face the target, as he then stood
  float x = 0, y = 0;          // WALK, PASS: where to (mm, the world's), as the map has it: said, not steered by
  float leg_mm = 0;            // WALK, PASS: how far ahead the leg goes once he faces it; under 0: that far straight back, as he stands
  float walk_tilt = 0;         // WALK, PASS: the tilt told for the shallow look down straight ahead: his head is held so on a leg where the floor answers it
  float gain = 0, cost_s = 0;  // what it is expected to give (cells' worth), and how long it should take
  uint16_t placed = 0;         // landmarks placed then
};

// The floor about his feet as he knows it from where he stands (map/footing.h keeps it, and says what it holds): the
// places something has said are floor, each as it lies from his own body, in a frame his steps and the gyro alone carry
// him through. It does not go by where the map has him.
struct Footing {
  static constexpr int kSpots = 64;
  // a foot of his stands or stood there; the distance sensor heard the floor there; a mark on the floor is seen there; nothing
  // has said it: taken as floor on assumption, on a floor that gives the sensor no echo (map/footing.h)
  enum : uint8_t { STOOD, HEARD, SEEN, ASSUMED };
  // The looks down at the floor he chooses among ([loops.explore] look_down_deg: by how far below level the beam looks), the steepest last.
  static constexpr int kLooks = 3;
  struct Spot {
    float x = 0, y = 0;        // mm, in that frame
    float off = 0;             // mm: how far off that its source may have it, any way ...
    float tx = 0, ty = 0;      // ... and how far more along this line alone (mm, the frame's axes): an echo's place lies somewhere across the beam
    float carried = 0, mxx = 0, mxy = 0, myy = 0;  // `carried` and `mxx`, `mxy`, `myy` as it was taken
    float swung = 0;           // `swung` as it was taken
    uint8_t kind = STOOD;
    uint16_t stand = 0;        // the stand it was taken in or after (`stand` then)
  };
  // The moment of the picture it was last worked out at, by the mind's clock (as Here::t_us; 0: never): nothing that
  // moves him goes by one older than [loops.explore] fresh_s, as nothing goes by an older place (map/footing.h around_fresh).
  uint64_t t_us = 0;
  double x = 0, y = 0, th = 0; // his body's origin in the frame (mm, rad + left)
  // How far off his steps may have carried him so far, in all (mm: `carried`), and along which ways: a step may carry
  // him further or less far than the model has it along the way he goes, not aside, and a turn on the spot aside of the
  // way he heads. mxx, mxy, myy add up each such length times its way's own square (the frame's axes), so that between
  // two moments the most he may be off across a line with the normal n is the root of the length carried between them
  // times n' M n of what was added: exactly that along one straight way, whichever way the frame's axes lie, and no
  // less over a bent one. And how far the gyro's turn may be off (rad).
  double carried = 0, mxx = 0, mxy = 0, myy = 0, swung = 0;
  uint16_t stand = 0;          // counts on each time he has come to stand somewhere else
  // Whether the floor answers the sensor here: for each look down, the share of its last readings (head at rest) that were
  // the floor's echo, 0 to 1; whether it has been looked that way at all, and where he had got to when last
  // (`carried` then). And `answers`: the floor has been heard for sure since a hand last had him (the steepest look, which
  // hears the floor where any look can, had its echo; or a shallower one had it all through a look from side to side). On a floor that has answered, a foot goes only where it was heard, and where it stops answering
  // is its end; on one that never has, the ground about him is taken as floor on assumption (ASSUMED).
  float heard_share[kLooks] = {};
  bool looked[kLooks] = {};
  double looked_at[kLooks] = {};
  bool answers = false;
  // The shallowest look has answered for sure since a hand last had him (as many echoes at one stand as a silent floor
  // is assumed after): the floor is heard a leg ahead of him and as wide as he goes, and he walks with his head held
  // so. And `smooth`: it has not, and that look, held from side to side at one stand, got not one echo of the floor:
  // with `answers` the floor answers only steeper looks, which hear it no further than a step or two ahead of his
  // front feet (map/footing.h).
  bool wide = false, smooth = false;
  bool silent = false;         // the steepest look, held from side to side, got no echo of it, and it has not answered since
  bool assumed = false;        // ... and what he knows rests on ground nothing has heard: taken on assumption about his feet, or where a mark on the floor is seen
  // Sight cannot say just now whether he still stands where he took those places (map/footing.h): none of it holds a foot until it can.
  bool unseen = false;
  int n = 0;
  Spot spot[kSpots];
  // The ground those places enclose, taken as floor (what lies between places that are floor is floor): the lines
  // about it, from a to b with the ground to the left; each end may lie off, across the line, by its `off`. Once for the places of
  // this stand, of this and the one before, of the last three, and of all: a place is floor when any of them has it inside
  // (what he knows well from here is not made unsure by an older place beyond it). And once more for the places his
  // feet stood on alone (kStood): the ground he has walked over since those were taken. A walk straight back goes only
  // over that, for nothing looks behind him: what he heard there he heard before he came past it, and what was
  // assumed there nobody has looked at.
  struct Edge {
    float ax = 0, ay = 0, bx = 0, by = 0, a_off = 0, b_off = 0;
  };
  static constexpr int kLevels = 4, kHulls = kLevels + 1, kStood = kLevels;
  int edges[kHulls] = {};
  Edge edge[kHulls][kSpots];
  bool any() const { return edges[0] >= 3 || edges[1] >= 3 || edges[2] >= 3 || edges[3] >= 3; }
};

struct Around {
  Here here;
  // The distance sensor's last reading is of something his grid already has standing there (RANGE_GRID_RESIDUAL flag
  // EXPECTED: no further than a cell beyond it and no nearer than a quarter of one): nothing came close, he looked at
  // what he knows.
  bool range_known = false;
  Landmarks landmarks;
  Grid grid;
  Footing footing;
  Choice choice;
};

// Before the estimator has said anything.
extern const Around& kNothingAround;

}  // namespace state
}  // namespace kilo

#endif
