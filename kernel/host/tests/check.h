// Minimal test harness (as body/test/check.h): CHECK records a failure and
// keeps going, so one run reports every broken case; main() returns
// report(), nonzero on any failure. run_cases() does the same with the cases of a
// long test side by side, each in a process of its own.
#ifndef KILO_HOST_TESTS_CHECK_H
#define KILO_HOST_TESTS_CHECK_H
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <new>
#include <string>
#include <vector>

static int g_fail = 0;
static int g_checks = 0;

#define CHECKF(cond, ...)                                                      \
  do {                                                                         \
    g_checks++;                                                                \
    if (!(cond)) {                                                             \
      g_fail++;                                                                \
      if (g_fail <= 30) {                                                      \
        std::printf("%s:%d: CHECK(%s) failed: ", __FILE__, __LINE__, #cond);   \
        std::printf(__VA_ARGS__);                                              \
        std::printf("\n");                                                     \
      }                                                                        \
    }                                                                          \
  } while (0)

#define CHECK(cond) CHECKF(cond, "%s", "")

static int report(const char* name) {
  std::printf("%-12s %6d checks, %d failed\n", name, g_checks, g_fail);
  return g_fail ? 1 : 0;
}

// A T that every process of run_cases() sees: make it before run_cases(), and add to it with __atomic_fetch_add.
template <typename T>
static T* shared_by_cases() {
  void* p = mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  if (p == MAP_FAILED) std::abort();
  return new (p) T();
}

struct Case {
  std::string name;
  std::function<void()> run;
};
#define CASE(fn) Case{#fn, fn}

extern "C" __attribute__((weak)) void __lsan_do_leak_check(void);

// Run every case, as many at once as the machine has processors ($KILO_TEST_JOBS: that many), and add up their
// checks. The cases must not depend on each other: each process takes the next one not yet begun, so which
// ones share a process is not fixed. A process that dies (a sanitizer's report, a crash) fails the case it was in.
static inline int run_cases(const char* name, std::vector<Case> cases) {
  if (const char* only = std::getenv("KILO_TEST_ONLY")) {  // the cases whose names have it
    std::vector<Case> some;
    for (const Case& c : cases)
      if (c.name.find(only) != std::string::npos) some.push_back(c);
    cases = some;
  }
  struct Shared {
    int next, checks, fails;
  };
  Shared* sh = shared_by_cases<Shared>();
  const char* asked = std::getenv("KILO_TEST_JOBS");
  long jobs = asked != nullptr ? std::atol(asked) : sysconf(_SC_NPROCESSORS_ONLN);
  if (jobs > (long)cases.size()) jobs = (long)cases.size();
  if (jobs < 1) jobs = 1;
  std::fflush(stdout);
  std::vector<pid_t> pids;
  std::vector<int*> at;  // the case each process is in
  for (long j = 0; j < jobs; j++) {
    at.push_back(shared_by_cases<int>());
    pid_t pid = fork();
    if (pid < 0) std::abort();
    if (pid > 0) {
      pids.push_back(pid);
      continue;
    }
    setvbuf(stdout, nullptr, _IOLBF, 0);  // whole lines, whoever writes
    g_checks = g_fail = 0;
    for (;;) {
      int i = __atomic_fetch_add(&sh->next, 1, __ATOMIC_SEQ_CST);
      if (i >= (int)cases.size()) break;
      *at.back() = i;
      cases[(size_t)i].run();
    }
    __atomic_fetch_add(&sh->checks, g_checks, __ATOMIC_SEQ_CST);
    __atomic_fetch_add(&sh->fails, g_fail, __ATOMIC_SEQ_CST);
    std::fflush(stdout);
    if (__lsan_do_leak_check != nullptr) __lsan_do_leak_check();
    _exit(0);
  }
  for (size_t j = 0; j < pids.size(); j++) {
    int st = 0;
    if (waitpid(pids[j], &st, 0) != pids[j] || !WIFEXITED(st) || WEXITSTATUS(st) != 0) {
      std::printf("%s: the process running %s died (status %d)\n", name, cases[(size_t)*at[j]].name.c_str(), st);
      sh->fails++;
    }
  }
  g_checks += sh->checks;
  g_fail += sh->fails;
  return report(name);
}

#endif
