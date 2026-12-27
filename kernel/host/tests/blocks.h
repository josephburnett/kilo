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

// The first MARK whose first word is `word`, from `from` on.
inline const Rec* mark(const std::vector<Rec>& rs, const char* word, size_t from = 0) {
  size_t n = std::strlen(word);
  for (size_t i = from; i < rs.size(); i++) {
    const Rec& r = rs[i];
    if (r.kind == KILO_WALK_RECORD_MARK && r.payload.size() >= n && r.payload.compare(0, n, word) == 0 &&
        (r.payload.size() == n || r.payload[n] == ' '))
      return &r;
  }
  return nullptr;
}

// The first typed record of kind from `from` on (record/recorder.h, spec "The typed records").
inline const Rec* typed(const std::vector<Rec>& rs, uint8_t kind, size_t from = 0) {
  for (size_t i = from; i < rs.size(); i++)
    if (rs[i].kind == kind) return &rs[i];
  return nullptr;
}

// Its struct, and its texts (each ended by a 0, the last by the record's end).
template <class T>
T fields(const Rec& r) {
  T t = {};
  std::memcpy(&t, r.payload.data(), r.payload.size() < sizeof t ? r.payload.size() : sizeof t);
  return t;
}
inline std::vector<std::string> texts(const Rec& r, size_t n) {
  std::vector<std::string> out;
  if (r.payload.size() < n) return out;
  std::string rest = r.payload.substr(n);
  size_t a = 0;
  for (;;) {
    size_t z = rest.find('\0', a);
    out.push_back(rest.substr(a, z == std::string::npos ? std::string::npos : z - a));
    if (z == std::string::npos) break;
    a = z + 1;
  }
  return out;
}

inline size_t count_kind(const std::vector<Rec>& rs, uint8_t kind, int type = -1) {
  size_t n = 0;
  for (const Rec& r : rs) n += r.kind == kind && (type < 0 || (!r.payload.empty() && (uint8_t)r.payload[0] == type));
  return n;
}

// How many typed records of kind there are that `is` (its struct, its texts) says yes to.
template <class T, class F>
int count_typed(const std::vector<Rec>& rs, uint8_t kind, F is) {
  int n = 0;
  for (const Rec& r : rs) n += r.kind == kind && is(fields<T>(r), texts(r, sizeof(T)));
  return n;
}

}  // namespace kilo

#endif
