// store: the map as a file, so that it outlives a boot. The card holds one (record/saver.h: kilomap/map.kmap), written
// when a keyframe was taken (no more often than [loops.map] save_every_s) and when he goes limp or into maintenance,
// and read at the start. It is his own: it is no recording, it is never put into the repository, and a laptop
// that fetches from him backs it up beside the pictures.
//
// What is in it is the map and what belongs to it: the keyframes and the landmarks, each with its look, how long a
// map mm is (the scale), how far a push of his feet carries him in it, and the grid of the floor (map/grid.h), which
// lies in the map's frame. Where he is is not in it: a start is not
// where he was when it was saved, nor at its origin. He begins lost in it (map/estimate.h Estimate::lost), is carried
// on by his steps and the gyro from where he stands, and is in the map from the moment a picture's looks find him in
// it (map/adjust.h); the piece of map he makes until then is let go.
//
// The file: a header (kMagic, kVersion, the counts, its length and the CRC-32 of all that follows the header), the
// keyframes in use, the landmarks in use, then the grid when the header says there is one (kGridBytes), every number by
// itself, low byte first. Another version's, a shorter or
// longer one than it says, one whose CRC is wrong or whose numbers point outside the map is not loaded: the card's
// side sets it aside (map.aside) and he begins with no map. kVersion counts on with every change of what a
// keyframe, a landmark or the grid is; a file of kVersionNoGrid, which had no grid, is loaded as one without.
#ifndef KILO_MIND_MAP_STORE_H
#define KILO_MIND_MAP_STORE_H
#include <stdint.h>
#include "map/estimate.h"
#include "map/grid.h"

namespace kilo {
namespace map {

constexpr uint16_t kVersion = 2, kVersionNoGrid = 1;
constexpr uint32_t kHeaderBytes = 80;
constexpr uint32_t kKeyBytes = 2 + 9 * 4 + 9 * 4 + 3 * 8 + 9 * 8 + 1 + 1 + 2 + 5 * 8 + 1 + kSeen * 12;
constexpr uint32_t kLandmarkBytes = 1 + 1 + 1 + 2 + 2 + 3 * 4 + 6 * 4 + 32;
constexpr uint32_t kFileMost = kHeaderBytes + kMapKeys * kKeyBytes + kLandmarks * kLandmarkBytes + kGridBytes;

// What a file's header says, and whether the file is one he would load (enum map_file_event: LOADED, or why not).
struct Stored {
  uint8_t event = KILO_MAP_FILE_EVENT_NONE;
  uint16_t version = 0, keys = 0, landmarks = 0;
  bool grid = false;  // it has a grid
  uint32_t bytes = 0, crc = 0;
};
Stored stored(const uint8_t* file, uint32_t n);

// The map of `e` with its grid into out (kFileMost bytes of room): its length.
uint32_t pack(const Estimate& e, const Gridded& grid, uint8_t* out);
// A file stored() says is LOADED, into a new estimate: the map, and he lost in it; its grid into the one kept for the
// card's map (null: left). False: its numbers point outside the map; e and grid are then as new.
bool unpack(const uint8_t* file, uint32_t n, Estimate* e, Gridded* grid);

}  // namespace map
}  // namespace kilo

#endif
