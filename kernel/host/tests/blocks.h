// The flight recorder's blocks read back (record/reader.h), for the tests: every record of every block, whole.
#ifndef KILO_HOST_TESTS_BLOCKS_H
#define KILO_HOST_TESTS_BLOCKS_H
#include <cstring>
#include <string>
#include <vector>
#include "record/flight.h"
#include "record/reader.h"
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
  recording::Recording r;
  if (n == 0) return true;
  if (!r.open(b, n) || r.garbage() != 0 || r.bad_records() != 0) return false;
  for (const recording::Block& from : r.blocks()) {
    if (from.problem != recording::Problem::None) return false;
    Block blk;
    const uint8_t* at = r.blocks_bytes() + from.offset;
    std::memcpy(&blk.h, at, sizeof blk.h);
    recording::Raw x;
    for (uint32_t i = 0; recording::next_raw(at + sizeof blk.h, from.used - (uint32_t)sizeof blk.h, i, &x); i = x.at + x.len)
      blk.recs.push_back({x.kind, (uint64_t)from.t0_us + x.t_us, std::string((const char*)at + sizeof blk.h + x.at, x.len)});
    if (blk.recs.size() != from.records) return false;
    out->push_back(blk);
  }
  return true;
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
