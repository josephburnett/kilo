// What the checks of his sources against each other cost (cross/checks.h), the mean of many runs: as they run on Kilo, on
// a ring of samples that is full and keys that are close.
#include <chrono>
#include <cstdio>
#include <memory>
#include "cross/checks.h"
#include "power/battery.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"

using namespace kilo;
using namespace kilo::cross;

namespace {
template <class F>
void timed(const char* name, unsigned budget_us, F f) {
  constexpr int kRuns = 20000;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kRuns; i++) f(i);
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / kRuns;
  std::printf("%-14s %7.2f us a run, of %u\n", name, us, budget_us);
}
}  // namespace

int main() {
  const state::Body body(power::spec_moves());
  Samples samples;
  state::Sent sent;
  state::Reading r;
  BoardClock clock;
  r.t.flags = KILO_TELEMETRY_FLAGS_STREAM;
  timed("board_clock", streams::BoardClock::kBudgetUs, [&](int i) {
    r.heard_us = 1000000 + (uint64_t)i * 20000, r.count++, r.t.tick = (uint16_t)i;
    streams::BoardClock::run(body, r, &clock);
  });
  const BoardClock before = clock;  // (a reading ago)
  r.heard_us += KILO_TELEMETRY_DEFAULT_DIV * kTickUs, r.count++, r.t.tick = (uint16_t)(r.t.tick + KILO_TELEMETRY_DEFAULT_DIV);
  board_clock(body, r, &clock);
  for (int i = 0; i < Samples::kKept; i++) {
    Sample s;
    s.tick = clock.clock.tick() - Samples::kKept + 1 + i, s.at_us = clock.taken_of(s.tick), s.raw = true;
    s.rate[1] = i % 7 * 0.2, s.accel[2] = 1;
    samples.add(s);
    kilo_pose_t p = {};
    p.tick = (uint16_t)(s.tick + 3);
    p.leg[1] = p.leg[3] = p.leg[5] = p.leg[7] = (int16_t)(320 + i % 5);
    sent.on_sent(0, KILO_MSG_POSE, (const uint8_t*)&p, sizeof p, r);
  }
  Settle settling;
  timed("settle", streams::Settle::kBudgetUs, [&](int i) {  // (the wait's beginning, and the next reading with its samples, in turn)
    const BoardClock& now = i & 1 ? clock : before;
    r.t.flags = KILO_TELEMETRY_FLAGS_SETTLING, r.t.tick = (uint16_t)now.clock.tick();
    streams::Settle::run(body, r, samples, now, {KILO_SETTLING_PROTO_MINOR}, &settling);
    r.t.flags = KILO_TELEMETRY_FLAGS_STREAM, r.t.tick = (uint16_t)clock.clock.tick();
  });
  if (settling.record.compared != KILO_TELEMETRY_DEFAULT_DIV) return std::printf("settle: %u samples compared\n", settling.record.compared), 1;
  Tilt tilt;
  timed("tilt_check", streams::TiltCheck::kBudgetUs, [&](int) {
    tilt.from_any = true, tilt.from_us = clock.taken_us - 400000;  // (a whole window at each)
    streams::TiltCheck::run(body, r, samples, clock, &tilt);
  });
  auto lies = std::make_unique<state::Sensed>(body, body.numbers);
  timed("landing", streams::Landing::kBudgetUs, [&](int) {
    Landing afresh;  // (every sample kept is gone over)
    streams::Landing::run(body, samples, *lies, &afresh);
  });
  Joints j;
  j.m.tick = r.t.tick;
  JointsOff off;
  timed("joints_check", streams::JointsCheck::kBudgetUs, [&](int) { streams::JointsCheck::run(body, j, r, sent, &off); });
  auto m = std::make_unique<vision::SelfMotionResult>();
  m->motion.quality = 90, m->t_us = (uint64_t)clock.taken_us - 100000, m->before_us = m->t_us - 62000;
  Sight sight;
  timed("sight_check", streams::SightCheck::kBudgetUs, [&](int) { streams::SightCheck::run(body, *m, samples, sent, &sight); });
  auto sensed = std::make_unique<state::Sensed>(body, body.numbers);
  perception::OwnMove own;
  auto expected = std::make_unique<perception::TouchExpected>();
  auto touched = std::make_unique<perception::TouchResidual>();
  auto percepts = std::make_unique<perception::Percepts>();
  r.settled = true, r.t.flags = KILO_TELEMETRY_FLAGS_SERVOS_POWERED, r.t.mode = KILO_MODE_IDLE;
  const auto next = [&](int i) {
    r.at_us += 40000, r.count++, r.t.tick = (uint16_t)(r.t.tick + 2);
    r.t.pitch = (int16_t)(i % 25), r.t.roll = (int16_t)(i % 7);
  };
  for (int i = 0; i < 300; i++) {  // (full windows)
    next(i);
    streams::StateEstimate::run(body, r, state::Prior(), sent, sensed.get());
    streams::TouchExpect::run(body, r, *sensed, own, *percepts, expected.get());
  }
  timed("state_estimate", streams::StateEstimate::kBudgetUs, [&](int i) {
    next(i);
    sent.on_reading(r);
    streams::StateEstimate::run(body, r, state::Prior(), sent, sensed.get());
  });
  timed("touch_expect", streams::TouchExpect::kBudgetUs, [&](int i) {
    next(i);
    streams::TouchExpect::run(body, r, *sensed, own, *percepts, expected.get());
  });
  timed("touch_residual", streams::TouchResidual::kBudgetUs, [&](int i) {
    next(i);
    streams::TouchResidual::run(body, r, *sensed, *expected, touched.get());
  });
  timed("percepts", streams::Percepts::kBudgetUs, [&](int) { streams::Percepts::run(body, r, *sensed, *expected, *touched, percepts.get()); });
  std::printf("%d %d %d\n", tilt.any(), off.any, sight.any);  // (1 1 1: each had all it asks)
  return tilt.any() && off.any && sight.any ? 0 : 1;
}
