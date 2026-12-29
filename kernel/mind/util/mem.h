// mem: the only libc the core uses, through the compiler's builtins so that
// no libc header is needed. GCC inlines them or calls memcpy/memset,
// which Circle provides (circle/util.h), as does the host's libc.
#ifndef KILO_MIND_UTIL_MEM_H
#define KILO_MIND_UTIL_MEM_H
#include <stddef.h>

namespace kilo {

// n == 0 allows null pointers (memcpy itself does not: an empty payload is null)
inline void mem_copy(void* dst, const void* src, size_t n) {
  if (n != 0) __builtin_memcpy(dst, src, n);
}
inline void mem_zero(void* dst, size_t n) { __builtin_memset(dst, 0, n); }

struct InPlace {};

}  // namespace kilo

inline void* operator new(size_t, kilo::InPlace, void* at) noexcept { return at; }

namespace kilo {

// *p as a new T, built where it is. `*p = T()` builds the new one on the stack first: a core's stack (kCoreStackBytes,
// platform.h) is smaller than the map, and nothing stops a frame that reaches past its end into the next core's.
template <typename T>
void renew(T* p) {
  p->~T();
  new (InPlace{}, p) T();
}

}  // namespace kilo

#endif
