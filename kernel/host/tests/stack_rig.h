// stack_rig: how much stack a piece of work takes, measured. The work runs on a thread of its own whose stack was filled
// with a mark first; what is no longer the mark afterwards was used. On the Pi a core's stack is kCoreStackBytes
// (mind/platform.h) with nothing behind it but the next core's, so what a worker's turn takes at its deepest is held
// against that here. Only in a test built without sanitizers (they make every frame larger): the frames are then the
// compiler's own, on this machine's pointers, which are twice the Pi's.
#ifndef KILO_HOST_TESTS_STACK_RIG_H
#define KILO_HOST_TESTS_STACK_RIG_H
#include <pthread.h>
#include <sys/mman.h>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>

namespace kilo {

// The bytes of stack `work` used at its deepest (room: the most it may; one that needs more dies there).
inline size_t stack_used(const std::function<void()>& work, size_t room = 16u << 20) {
  constexpr uint8_t kMark = 0xA5;
  void* stack = mmap(nullptr, room, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (stack == MAP_FAILED) std::abort();
  std::memset(stack, kMark, room);
  pthread_attr_t attr;
  pthread_attr_init(&attr);
  pthread_attr_setstack(&attr, stack, room);
  pthread_t thread;
  const auto run = [](void* w) -> void* {
    (*static_cast<const std::function<void()>*>(w))();
    return nullptr;
  };
  if (pthread_create(&thread, &attr, run, const_cast<void*>(static_cast<const void*>(&work))) != 0) std::abort();
  pthread_join(thread, nullptr);
  pthread_attr_destroy(&attr);
  const uint8_t* at = static_cast<const uint8_t*>(stack);
  size_t untouched = 0;
  while (untouched < room && at[untouched] == kMark) untouched++;
  munmap(stack, room);
  return room - untouched;
}

}  // namespace kilo

#endif
