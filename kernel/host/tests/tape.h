// A recording made for a test: the blocks the recorder's own store writes (record/flight.h) of the records given.
#ifndef KILO_HOST_TESTS_TAPE_H
#define KILO_HOST_TESTS_TAPE_H
#include <string>
#include <vector>
#include "record/flight.h"
#include "tests/check.h"

namespace kilo {

// Blocks as the recorder writes them.
struct Tape {
  std::vector<uint8_t> mem = std::vector<uint8_t>(32 * record::kBlockBytes);
  record::FlightStore f;
  explicit Tape(uint16_t format = 0, uint16_t body = 0, uint32_t boot = 7) {  // 0: a mind from before START
    const kilo_rec_start_t s = {1000000, 0, format, body, 0};
    f.attach(mem.data(), (uint32_t)mem.size(), format != 0 ? &s : nullptr);
    f.set_boot(boot);
  }
  void put(uint8_t kind, int64_t t, const std::string& s) { CHECK(f.append(kind, (uint64_t)t, s.data(), (uint32_t)s.size())); }
  template <class T>
  void typed(uint8_t kind, int64_t t, const T& v, const std::string& texts = "", size_t size = sizeof(T)) {
    put(kind, t, std::string((const char*)&v, size) + texts);
  }
  template <class T>
  void frame(int64_t t, uint8_t msg, const T& v, size_t size = sizeof(T), uint8_t kind = KILO_WALK_RECORD_RX) {
    put(kind, t, std::string({(char)msg, (char)9}) + std::string((const char*)&v, size));
  }
  void log(int64_t t, const std::string& s) { put(KILO_WALK_RECORD_LOG, t, "\1" + s); }
  void mark(int64_t t, const std::string& s) { put(KILO_WALK_RECORD_MARK, t, s); }
  std::vector<uint8_t> bytes() const {
    std::vector<uint8_t> out;
    for (uint32_t s = f.first_seq(); s <= f.last_seq(); s++) out.insert(out.end(), f.block(s), f.block(s) + f.used(s));
    return out;
  }
};

}  // namespace kilo

#endif
