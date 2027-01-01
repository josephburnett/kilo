// private: the repository's filter on what of a recording is nobody's but his owner's. The repository is public: its sink has
// the filter DIGEST (protocol/streams.toml) for the pictures (REDUCED, HALF, RAW) and for every record from which the room he lives
// in could be drawn (TRACKS, WHERE, KEYFRAME, LANDMARK, MOVING, FOUND, GRID_AT, GRID_CELLS, FOOTING, ACT_CHOICE: is_of_the_room(), made
// from that table), and this is that filter. The bytes go to the caller, who keeps
// them outside the repository (tools/kilo/private.py); their size and digest stay; with_private() puts them back: the
// recording byte for byte as it was.
//
//   a picture's record    keeps its head; its bytes are replaced by their size and digest (kilo_picture_digest_t)
//   the room's            are taken out of their block whole, all of them together, and the block begins with one record that says
//                         which they were and the digest of them all (kilo_rec_kept_apart_t). Together: a landmark by itself is a
//                         few small numbers, and its own digest would give them away to whoever tries them all.
//
// A block's length and CRC are made to fit what it holds now; a block that was damaged stays exactly as damaged
// (its CRC is wrong by the same bits). In a damaged block, and between blocks, nothing says which bytes are
// private: there the whole stretch goes when it could hold any (picture_flags BLOCK).
#ifndef KILO_MIND_RECORD_PRIVATE_H
#define KILO_MIND_RECORD_PRIVATE_H
#include <stdint.h>
#include <vector>

namespace kilo {
namespace recording {

// The caller's store. put: keep these bytes, give their SHA-256. get: the bytes of a digest, false: not there.
struct PrivateStore {
  void (*put)(uint32_t boot, const uint8_t* data, uint32_t n, uint8_t* sha256);
  int32_t (*get)(uint32_t boot, const uint8_t* sha256, uint8_t* data, uint32_t n);
};

std::vector<uint8_t> without_private(const uint8_t* blocks, uint32_t n, const PrivateStore& store);
// False: the store does not hold something of it.
bool with_private(const uint8_t* kept, uint32_t n, const PrivateStore& store, std::vector<uint8_t>* out);

}  // namespace recording
}  // namespace kilo

#endif
