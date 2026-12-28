// numbers: the model's numbers with some of them other than the spec's, by name, for a run of the same code on them: a
// recording through the stages (replay.h), the recorded plays made again (moves.cpp), kilo-mind-host --set.
#ifndef KILO_HOST_CORE_NUMBERS_H
#define KILO_HOST_CORE_NUMBERS_H
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <type_traits>
#include "proto/kilo_model.h"

namespace kilo {

// N: Numbers of either kind. The number of that name ("loops.walk.gate_deg"), one of a row as "battery.draw.sag_mv.3", set to v. False: *why.
template <class N>
bool set_number(N* numbers, const char* name, double v, char (&why)[160]) {
  for (const auto& b : N::kBuiltIn) {
    const size_t n = strlen(b.key);
    if (strncmp(b.key, name, n) == 0 && (name[n] == '\0' || name[n] == '.')) {
      snprintf(why, sizeof why, "%s cannot be set: %s", name, b.why);
      return false;
    }
  }
  bool found = false;
  numbers->each([&](const char* key, auto& field) {
    using T = std::remove_reference_t<decltype(field)>;
    const size_t n = strlen(key);
    if constexpr (std::is_arithmetic_v<T>) {
      if (strcmp(key, name) == 0) field = (T)v, found = true;
    } else if constexpr (std::rank_v<T> == 1) {
      if (strncmp(key, name, n) != 0 || name[n] != '.') return;
      const unsigned long k = strtoul(name + n + 1, nullptr, 10);
      if (k < std::extent_v<T>) field[k] = (std::remove_extent_t<T>)v, found = true;
    }
  });
  if (!found) snprintf(why, sizeof why, "the model has no number %s", name);
  return found;
}
template <class N>
bool set_numbers(N* numbers, const char* const* names, const double* values, int n, char (&why)[160]) {
  for (int i = 0; i < n; i++)
    if (!set_number(numbers, names[i], values[i], why)) return false;
  return true;
}

}  // namespace kilo

#endif
