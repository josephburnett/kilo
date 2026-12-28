// seeded_random: the choices Kilo makes by chance (which small move, how long until the next, which sound
// of a family). A small generator (SplitMix64) from one seed: the same seed gives the same choices, so a
// test or a recording's seed replays them. Not for secrets: those come from the platform's Random
// (platform.h).
#ifndef KILO_MIND_UTIL_SEEDED_RANDOM_H
#define KILO_MIND_UTIL_SEEDED_RANDOM_H
#include <stdint.h>

namespace kilo {

class SeededRandom {
 public:
  explicit SeededRandom(uint64_t seed = 0) : state_(seed) {}
  uint64_t next() {
    uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  double random() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }  // [0, 1), 53 bits
  double uniform(double a, double b) { return a + (b - a) * random(); }
  uint64_t state() const { return state_; }  // SeededRandom(state()) goes on where this one is

 private:
  uint64_t state_;
};

}  // namespace kilo

#endif
