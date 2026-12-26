// How a struct's fields are described for the laptop (core.h kc_field).
#ifndef KILO_HOST_CORE_FIELDS_H
#define KILO_HOST_CORE_FIELDS_H
#include <stddef.h>
#include <type_traits>
#include "core.h"

namespace kc {
template <class T>
constexpr char type_code() {
  using U = std::remove_all_extents_t<T>;
  if (std::is_same_v<U, float>) return 'f';
  if (std::is_same_v<U, double>) return 'd';
  if (std::is_same_v<U, char>) return 'c';
  if (std::is_same_v<U, bool>) return '?';
  static_assert(std::is_same_v<U, float> || std::is_same_v<U, double> || std::is_integral_v<U>);
  constexpr bool s = std::is_signed_v<U>;
  return sizeof(U) == 1 ? (s ? 'b' : 'B') : sizeof(U) == 2 ? (s ? 'h' : 'H') : sizeof(U) == 4 ? (s ? 'i' : 'I') : (s ? 'q' : 'Q');
}
template <class T>
constexpr int32_t count_of() {
  return std::is_array_v<T> ? (int32_t)std::extent_v<T> : 1;
}
}  // namespace kc

// A field of struct S by its member expression; and the table of a struct written as a core.h list.
#define KC_MEMBER(S, label, member)                                                                   \
  kc_field{label, kc::type_code<decltype(((S*)nullptr)->member)>(), kc::count_of<decltype(((S*)nullptr)->member)>(), \
           (int32_t)offsetof(S, member)}
#define KC_LISTED(T, name) KC_MEMBER(ThisStruct, #name, name),
#define KC_LISTED_ARRAY(T, name, n) KC_MEMBER(ThisStruct, #name, name),
#define KC_DESCRIBE(tag, LIST)     \
  struct tag##_fields {            \
    using ThisStruct = tag;        \
    static const kc_field table[]; \
  };                               \
  const kc_field tag##_fields::table[] = {LIST(KC_LISTED, KC_LISTED_ARRAY)};

namespace kc {
template <class T, int N>
constexpr kc_struct described(const char* name, const kc_field (&t)[N]) {
  return {name, (int32_t)sizeof(T), N, t};
}
}  // namespace kc
#define KC_DESCRIBED(tag) kc::described<tag>(#tag, tag##_fields::table)

#endif
