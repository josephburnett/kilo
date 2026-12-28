// echo: a TELEMETRY that says nothing but what the distance sensor read (0: no echo), for the tests of the range.
#ifndef KILO_HOST_TESTS_ECHO_H
#define KILO_HOST_TESTS_ECHO_H
#include "proto/kilo_protocol.h"

namespace kilo {
inline kilo_telemetry_t echo(uint16_t mm, bool fresh = true) {
  kilo_telemetry_t t = {};
  t.dist_mm = mm;
  t.flags = fresh ? KILO_TELEMETRY_FLAGS_DIST_FRESH : 0;
  return t;
}
}  // namespace kilo

#endif
