// The engine's cost per tick on this machine: Solver::next() timed one
// call at a time over long walks of every gait (with speed, direction,
// cadence and gait changes and a stop), as -O2 builds it without sanitizers.
// The Pi 2 B's figure comes from its boot bench (kernel/src/plannerbench.h);
// the tick is 20 ms.
//
//   make -C kernel/host bench
#include <time.h>
#include <algorithm>
#include <cstdio>
#include <vector>
#include "engine/solve.h"
#include "engine/sway.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"

using namespace kilo::engine;

namespace {

double now_us() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1e6 + ts.tv_nsec / 1e3;
}

const kilo::state::Body g_body(kilo::power::MoveTable{nullptr, 0, 7400});  // the one model as built
Solver g_solver(g_body);  // static storage: a solver is a few KB
double g_start_max = 0;

void run(const char* name, std::vector<double>* all) {
  std::vector<double> us;
  for (int rep = 0; rep < 4; rep++) {
    Solver& p = g_solver;
    double t0 = now_us();
    p.start(*find_gait(name), Direction::Forward, -1, 1000);
    double start_us = now_us() - t0;
    if (start_us > g_start_max) g_start_max = start_us;
    for (int i = 0; i < 6000; i++) {
      if (i == 1500) p.set_speed(rep % 2 ? 6 : 40);
      if (i == 3000) p.set_direction(Direction::Left);
      if (i == 2200) p.set_cadence((real)1.3);
      if (i == 4000) p.set_gait(*find_gait(rep % 2 ? "walk" : "trot"));
      if (i == 5200) p.stop();
      if (p.done()) break;
      double t1 = now_us();
      p.next();
      us.push_back(now_us() - t1);
    }
  }
  std::sort(us.begin(), us.end());
  double sum = 0;
  for (double v : us) sum += v;
  std::printf("  %-6s %6zu ticks: mean %6.2f us, p50 %6.2f, p99 %6.2f, max %7.2f\n", name, us.size(),
              sum / us.size(), us[us.size() / 2], us[us.size() * 99 / 100], us.back());
  all->insert(all->end(), us.begin(), us.end());
}

// The walk's stages as the walker runs them (protocol/streams.toml): each one's time a run, beside its budget.
void stages() {
  using namespace kilo;
  static Solver solver(g_body), before(g_body);
  Asked asked;
  HeadingHold hold(g_body);
  Lean lean;
  Sway sway;
  GyroBias offset;
  const state::Sensed sensed(g_body, g_body.numbers);
  state::Reading reading;
  watch::Residual residual;
  residual.any = true;
  std::vector<double> took[streams::kStages];
  uint32_t n = 0;
  auto timed = [&](uint8_t id, auto run) {
    const double t0 = now_us();
    run();
    took[id].push_back(now_us() - t0);
  };
  for (int g = 0; g < kGaits; g++) {
    asked.gait = &kGaitTable[g];
    asked.speed_mm_s = default_speed(g_body, kGaitTable[g]);
    solver.start(asked, 1000);
    sway = Sway();
    hold.start();
    for (int t = 0; t < 4000; t++, n++) {
      reading.count++;
      reading.t.tick++;
      reading.t.mode = KILO_MODE_STREAM;
      const HeadingHold h0 = hold;
      const Lean l0 = lean;
      const Sway s0 = sway;
      const GyroBias o0 = offset;
      before = solver;
      timed(streams::WalkLean::kId, [&] { streams::WalkLean::run(g_body, reading, s0, l0, &lean); });
      timed(streams::WalkHold::kId, [&] { streams::WalkHold::run(g_body, reading, offset, before, s0, h0, &hold); });
      timed(streams::GyroOffset::kId, [&] { streams::GyroOffset::run(g_body, reading, sensed, o0, &offset); });
      timed(streams::WalkPlan::kId, [&] { streams::WalkPlan::run(g_body, asked, hold, lean, s0, before, &solver); });
      timed(streams::WalkSway::kId, [&] { streams::WalkSway::run(g_body, solver, s0, &sway); });
    }
  }
  const struct {
    uint8_t id;
    const char* name;
  } rows[] = {{streams::WalkPlan::kId, "walk_plan"}, {streams::WalkSway::kId, "walk_sway"}, {streams::WalkLean::kId, "walk_lean"},
              {streams::WalkHold::kId, "walk_hold"}, {streams::GyroOffset::kId, "gyro_offset"}};
  std::printf("the walk's stages (host), %u runs each:\n", (unsigned)n);
  for (const auto& r : rows) {
    std::vector<double>& us = took[r.id];
    std::sort(us.begin(), us.end());
    std::printf("  %-11s p50 %6.2f us, p99 %6.2f, max %7.2f (budget %u)\n", r.name, us[us.size() / 2], us[us.size() * 99 / 100],
                us.back(), (unsigned)streams::kBudgetUs[r.id]);
  }
  std::printf("  in memory: a solver %zu B, a sway %zu B, a hold %zu B\n", sizeof(Solver), sizeof(Sway), sizeof(HeadingHold));
}

}  // namespace

int main() {
  std::printf("engine cost per tick (host):\n");
  std::vector<double> all;
  for (const char* n : {"trot", "walk", "crawl"}) run(n, &all);
  std::sort(all.begin(), all.end());
  std::printf("  all    %6zu ticks: p99 %6.2f us, max %7.2f us (the tick: 20000 us)\n", all.size(),
              all[all.size() * 99 / 100], all.back());
  std::printf("  start: max %.2f us\n", g_start_max);
  stages();
  return 0;
}
