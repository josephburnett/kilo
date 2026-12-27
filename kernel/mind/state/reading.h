// reading: one TELEMETRY as every stage that takes values of it gets it (protocol/streams.toml [slots]): the
// frame, when it arrived by the mind's clock, and which one it is.
#ifndef KILO_MIND_STATE_READING_H
#define KILO_MIND_STATE_READING_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace state {

struct Reading {
  uint64_t at_us = 0;
  uint32_t count = 0;  // TELEMETRY since the start, this one included (0: none yet)
  kilo_telemetry_t t{};
};

}  // namespace state
}  // namespace kilo

#endif
