// pictures: the repository's filter on the picture streams, on a recording's blocks. The repository is public
// and keeps no pictures: the sink "repository" of REDUCED, HALF and RAW has the filter DIGEST (protocol/streams.toml),
// and this is that filter. Each picture record's bytes are replaced by their size and digest
// (kilo_picture_digest_t); the bytes go to the caller, who keeps them elsewhere (mind/kilo/pictures.py), and
// rebuild() puts them back: the recording byte for byte as it was.
//
// A block's length and CRC are made to fit what it holds now; a block that was damaged stays exactly as damaged
// (its CRC is wrong by the same bits). In a damaged block, and between blocks, nothing says which bytes are a
// picture's: there the whole stretch goes when it could hold any (picture_flags BLOCK).
#ifndef KILO_MIND_RECORD_PICTURES_H
#define KILO_MIND_RECORD_PICTURES_H
#include <stdint.h>
#include <vector>

namespace kilo {
namespace recording {

// The caller's store. put: keep these bytes, give their SHA-256. get: the bytes of a digest, false: not there.
struct PictureStore {
  void (*put)(uint32_t boot, const uint8_t* data, uint32_t n, uint8_t* sha256);
  int32_t (*get)(uint32_t boot, const uint8_t* sha256, uint8_t* data, uint32_t n);
};

std::vector<uint8_t> without_pictures(const uint8_t* blocks, uint32_t n, const PictureStore& store);
// False: the store does not hold a picture of it.
bool with_pictures(const uint8_t* kept, uint32_t n, const PictureStore& store, std::vector<uint8_t>* out);

}  // namespace recording
}  // namespace kilo

#endif
