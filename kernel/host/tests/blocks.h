// The flight recorder's blocks read back (protocol/spec.toml "The flight recorder"), for the tests: every
// record of every block, the CRCs checked.
#ifndef KILO_HOST_TESTS_BLOCKS_H
#define KILO_HOST_TESTS_BLOCKS_H
#include <cstring>
#include <string>
#include <vector>
#include "flash/crc32.h"
#include "record/flight.h"
#include "tests/check.h"

namespace kilo {

struct Rec {
  uint8_t kind;
  uint64_t t_us;
  std::string payload;
};

struct Block {
  kilo_record_block_header_t h;
  std::vector<Rec> recs;
};

// Blocks back to back; false if a block is malformed or its CRC is wrong.
inline bool parse_blocks(const uint8_t* b, size_t n, std::vector<Block>* out) {
  size_t at = 0;
  while (at + KILO_RECORD_BLOCK_HEADER_SIZE <= n) {
    Block blk;
    std::memcpy(&blk.h, b + at, sizeof blk.h);
    const kilo_record_block_header_t& h = blk.h;
    if (h.magic != record::kBlockMagic || h.used < sizeof h || at + h.used > n) return false;
    if (h.crc32 != 0) {
      uint32_t c = crc32(b + at + sizeof h, h.used - (uint32_t)sizeof h);
      if (c == 0) c = 1;
      if (c != h.crc32) return false;
    }
    uint64_t t0 = ((uint64_t)h.t0_us_hi << 32) | h.t0_us_lo;
    size_t p = at + sizeof h;
    while (p + KILO_WALK_RECORD_HEADER_SIZE <= at + h.used) {
      bool is_long = b[p] >= KILO_HOST_RECORD_LONG_KIND;
      size_t head = is_long ? KILO_WALK_RECORD_LONG_HEADER_SIZE : KILO_WALK_RECORD_HEADER_SIZE;
      if (p + head > at + h.used) return false;
      kilo_walk_record_long_header_t rh = {};
      std::memcpy(&rh, b + p, head);  // (the short one is its start)
      size_t len = rh.len_lo + (is_long ? rh.len_hi * 256u : 0u);
      p += head;
      if (p + len > at + h.used) return false;
      blk.recs.push_back({rh.kind, t0 + rh.t_us, std::string((const char*)b + p, len)});
      p += len;
    }
    if (p != at + h.used || blk.recs.size() != h.records) return false;
    at += h.used;
    out->push_back(blk);
  }
  return at == n;
}

// Every record in RAM, in order.
inline std::vector<Rec> ram_records(const record::FlightStore& f) {
  std::vector<Rec> out;
  if (f.empty()) return out;
  for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) {
    std::vector<Block> bs;
    CHECK(parse_blocks(f.block(s), f.used(s), &bs) && bs.size() == 1);
    for (Block& b : bs) out.insert(out.end(), b.recs.begin(), b.recs.end());
  }
  return out;
}

}  // namespace kilo

#endif
