// not_made: why a move could not be made, from the engine that found it so (engine/paw.h, pee.h, stretch.h, rear.h,
// skill.h, pop.h) to the stage that records it (engine/make.h, MADE) and whoever tells a person. The code is the fact (enum not_made); the
// words are its sentence, kept here once.
#ifndef KILO_MIND_ENGINE_NOT_MADE_H
#define KILO_MIND_ENGINE_NOT_MADE_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace engine {

const char* not_made_words(uint8_t why);

struct NotMade {
  uint8_t why = KILO_NOT_MADE_NONE;
  const char* words = nullptr;  // null: it is made, or nothing was asked
  const char* where = "";       // the frame it is found in ...
  int16_t value = 0;            // ... and by how much (mm, deg: what the code says)
  NotMade() = default;
  explicit NotMade(uint8_t w, const char* say = nullptr) : why(w), words(say != nullptr ? say : not_made_words(w)) {}
};

}  // namespace engine
}  // namespace kilo

#endif
