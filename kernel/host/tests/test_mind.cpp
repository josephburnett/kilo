// The Mind's composition on a scripted body: the remote acting on IR_KEY
// (rows 1-3 ignored), A5 starting the behaviour runner and B6 / A7 / C7
// stopping it, the other keys ignored while it runs; the behaviour layer
// latching its posture through the link; percepts fed by every TELEMETRY;
// liveness stamped per pass, and held back when the runner stops ticking.
#include <cstdio>
#include <cstring>
#include "mind.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "util/pass_watch.h"
#include "tests/moves.h"
#include "remote/client.h"

using namespace kilo;

namespace {

struct Rig : MindRig {
  explicit Rig(const MindConfig& cfg) : MindRig(cfg) { start(); }
};

void test_remote_through_the_mind() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stand
  r.run_ms(40);
  CHECK(r.posture_goal() == KILO_POSTURE_STAND && r.log.has("remote B6 (0x02, stand): posture stand"));
  r.body.event(KILO_EVENT_IR_KEY, 0x1A2);  // a held-key repeat: nothing
  r.body.event(KILO_EVENT_IR_KEY, 0x45);   // another remote's key: nothing
  r.body.event(KILO_EVENT_IR_KEY, 0x52);   // C1: nothing
  r.run_ms(40);
  CHECK(r.posture_goal() == KILO_POSTURE_STAND && r.body.count(KILO_MSG_POSE) == 0);
  CHECK(r.log.has("remote A7 (0xA2, sleep) repeat: ignored") && r.log.has("remote ? (0x45): ignored"));
  CHECK(r.log.has("remote C1 (0x52, none): ignored (no action on this key)"));
  // A1 with the rear-up key off (the default, MindConfig::rear_up_key): like C1; B1 standing: refused, saying
  // why (the get-up is from a side or his back)
  r.body.event(KILO_EVENT_IR_KEY, 0x42);
  r.body.event(KILO_EVENT_IR_KEY, 0x4A);
  r.run_ms(40);
  CHECK(r.log.has("remote A1 (0x42, none): ignored (no action on this key)") && r.body.count(KILO_MSG_POSE) == 0);
  CHECK(r.log.has("remote B1 (0x4A, right himself): righting refused: he is ") &&
        r.log.has(": the get-up is only from a side or his back"));
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);  // A7: rest (the engine's move there, then latched)
  r.run_ms(40);
  CHECK(r.until_posture(KILO_POSTURE_REST) && r.body.count(KILO_MSG_POSE) >= 1);
  // without --remote the keys do nothing
  Rig off{MindConfig()};
  off.body.event(KILO_EVENT_IR_KEY, 0x02);
  off.run_ms(40);
  CHECK(off.posture_goal() == -1);
  // the rear-up key on (KILO_REAR_UP=1, kilo-mind-host --rear-up): A1 goes to the remote
  {
    MindConfig on;
    on.remote = true;
    on.rear_up_key = 1;
    Rig up(on);
    CHECK(remote::rear_up_key() == 1);
    up.body.event(KILO_EVENT_IR_KEY, 0x42);
    up.run_ms(4000);  // made a slice a pass (engine/work.h; after the posture moves worked out ahead), then played
    CHECK(up.log.has("remote A1 (0x42, rear up): rear_up started") && !up.log.has("A1 (0x42, rear up): ignored"));
  }
  {  // any other value is off
    MindConfig on;
    on.remote = true;
    on.rear_up_key = 3;
    Rig up(on);
    CHECK(remote::rear_up_key() == 0);
  }
  Rig after{MindConfig()};  // the next Mind's config sets it again
  CHECK(!remote::rear_up_key());
}

void test_behaviour_through_the_mind() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.behaviour = true;
  cfg.seed = 3;
  Rig r(cfg);
  r.run_ms(400);
  uint32_t ticks = r.mind.runner().ticks();
  CHECKF(ticks >= 4 && ticks <= 6, "%u ticks in 0.5 s", ticks);  // 10 Hz
  CHECK(r.until_posture(KILO_POSTURE_SIT, 3000) && r.log.has("behaviour: idle (free)"));  // (once the estimate settles)
  CHECK(r.log.has("behaviour: posture sit"));
  r.body.event(KILO_EVENT_IR_KEY, 0x68);  // A4: trot, ignored while the runner runs
  r.run_ms(40);
  CHECK(r.log.has("remote A4 (0x68, trot): ignored (behaviour runner active)") && !r.mind.walker().active());
  {  // counted as ignored, not as acted on (boot 22's session said ignored=0 after two ignored keys)
    char line[256];
    r.mind.metric_line(1, line, sizeof line);
    CHECKF(std::strstr(line, "ignored=1") != nullptr, "%s", line);
  }
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5 again: one of the random mode's tricks
  r.run_ms(40);
  CHECK(r.log.has("remote A5 (0xE0, behaviour): random mode: "));
  CHECK(r.mind.stamping());
  // the loop stalls 2 s: the pass after it does not stamp (the runner has not ticked for 1 s), then it does again
  r.body.clock.advance_ms(2000);
  r.mind.poll();
  CHECK(!r.mind.stamping() && r.log.has("no longer stamping"));
  r.pass();
  CHECK(r.mind.stamping() && r.log.has("ticking again"));
  // a fall: the safety branch
  r.body.mode = KILO_MODE_FALLEN;
  r.body.epoch++;
  r.body.event(KILO_EVENT_FELL, 2);
  r.run_ms(300);
  CHECK(r.log.has("behaviour: fallen (safety)"));
}

// A5 starts the runner at run time (off by the config), B6 / A7 / C7 stop it, A5 starts it again.
void test_behaviour_from_the_remote() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.seed = 3;
  Rig r(cfg);
  r.run_ms(400);
  CHECK(!r.mind.behaviour_active() && r.mind.runner().ticks() == 0);
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5
  r.run_ms(500);
  CHECK(r.mind.behaviour_active() && r.log.has("remote A5 (0xE0, behaviour): behaviour runner started"));
  CHECK(r.log.has("behaviour: idle (free)") && r.until_posture(KILO_POSTURE_SIT, 3000));
  uint32_t ticks = r.mind.runner().ticks();
  CHECKF(ticks >= 4 && ticks <= 6, "%u ticks in 0.5 s", ticks);
  CHECK(r.mind.stamping());
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stops it, then stands (the engine's move)
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() && r.until_posture(KILO_POSTURE_STAND));
  CHECK(r.log.has("remote B6 (0x02, stand): behaviour runner stopped, posture stand"));
  ticks = r.mind.runner().ticks();
  r.run_ms(2000);  // stopped: no ticks, and the liveness is stamped without it
  CHECK(r.mind.runner().ticks() == ticks && r.mind.stamping() && !r.log.has("no longer stamping"));
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5: a fresh run
  r.run_ms(300);
  CHECK(r.mind.behaviour_active() && r.mind.runner().ticks() > ticks && r.mind.stamping());
  CHECK(r.until_posture(KILO_POSTURE_SIT));  // its goals re-asserted (sitting down: the engine's move)
  // a trick playing is stopped when C7 stops the runner
  r.mind.runner().stop();
  r.mind.runner().restart();
  r.run_ms(100);
  CHECK(r.until_player_free());
  uint32_t play = r.mind.player().start(test::skill("sniff"));
  CHECK(play != 0);
  r.run_ms(200);
  r.body.event(KILO_EVENT_IR_KEY, 0xE2);  // C7
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() && r.mind.remote().frozen());
  CHECK(r.until_player_free(2000));  // (the stop: back to its posture, streamed)
  CHECK(r.body.count(KILO_MSG_POSE) >= 1 && !r.mind.player().busy() &&
        r.mind.player().result().state == tricks::PlayState::Done && r.mind.player().result().reason == tricks::kStopped);
  CHECK(r.log.has("remote C7 (0xE2, freeze): frozen (behaviour runner stopped"));
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5 while frozen: ignored
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() && r.log.has("remote A5 (0xE0, behaviour): ignored (frozen: B6 or A7 to go on)"));
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);  // A7
  r.run_ms(100);
  CHECK(!r.mind.remote().frozen() && r.until_posture(KILO_POSTURE_REST));
}

void test_percepts_and_snapshot() {
  Rig r{MindConfig()};
  r.body.pitch = 40 * 16;  // nose down 40 deg for 1 s: tilted
  r.run_ms(1000);
  CHECK(r.mind.percepts().tilted() && r.log.has("percept tilted nose_down"));
  r.body.pitch = 0;
  r.body.dist_mm = 300;
  r.run_ms(1000);
  CHECK(!r.mind.percepts().tilted() && r.log.has("percept level"));
  double d;
  CHECK(r.mind.link().state().distance_mm(&d) && d == 300.0);
  // boot 22: the head tilted down, the sensor sees the floor; where the model has the floor (here about 70
  // mm with the head 60 deg down) that is not someone near, for the percepts as for the guard
  CHECK(client_look(r.mind.link(), 0, -60));
  r.body.dist_mm = 75;
  r.body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH;
  r.run_ms(1500);
  CHECKF(!r.mind.percepts().near() && r.mind.guard().floor_mm() > 60, "floor %.0f", r.mind.guard().floor_mm());
  CHECK(client_look(r.mind.link(), 0, 0));  // the head level: the same reading is near
  r.run_ms(1500);
  CHECK(r.mind.percepts().near());
  r.body.dist_mm = 0;
}

// A pass longer than a tick while the link is up is warned of, naming its longest part, at most once a
// second (the rest counted); with the link down it is not; in a quiet pass only one over kQuietUs.
void test_pass_watch() {
  PassWatch w;
  uint64_t t = 1000000;
  w.begin(t);
  w.part("the link", t += 300);
  w.part("the intent", t += 19000);
  w.part("the guard", t += 200);
  CHECK(!w.end(t, true, false) && w.long_passes() == 0);  // 19.5 ms: within a tick
  w.begin(t);
  w.part("the link", t += 300);
  w.part("the intent", t += 25000);
  w.part("the guard", t += 200);
  CHECK(w.end(t, true, false) && std::strcmp(w.worst(), "the intent") == 0 && w.worst_us() == 25000 &&
        w.total_us() == 25500 && w.long_passes() == 1);
  w.begin(t);
  w.part("the walker", t += 30000);
  CHECK(!w.end(t, true, false) && w.long_passes() == 2);  // the same second: counted, not said again
  t += 1000000;
  w.begin(t);
  w.part("the walker", t += 30000);
  CHECK(!w.end(t, false, false) && w.long_passes() == 2);  // the link down: nothing to stall
  w.begin(t);
  w.part("the walker", t += 30000);
  CHECK(w.end(t, true, false) && std::strcmp(w.worst(), "the walker") == 0 && w.max_us() == 30000);
  // A quiet pass (the card saver's: nothing streams): boot 20's 30 ms and 95.6 ms card calls are counted,
  // not warned of; one over the saver's own limit (100 ms) is.
  t += 1000000;
  w.begin(t);
  w.part("the card saver", t += 30000);
  CHECK(!w.end(t, true, true) && w.quiet_stalls() == 1 && w.long_passes() == 3);
  w.begin(t);
  w.part("the card saver", t += 95600);
  CHECK(!w.end(t, true, true) && w.quiet_stalls() == 2 && w.long_passes() == 3);
  w.begin(t);
  w.part("the card saver", t += 120000);
  CHECK(w.end(t, true, true) && w.quiet_stalls() == 3 && w.long_passes() == 4 &&
        std::strcmp(w.worst(), "the card saver") == 0);
}

}  // namespace

int main() {
  test_remote_through_the_mind();
  test_behaviour_through_the_mind();
  test_behaviour_from_the_remote();
  test_percepts_and_snapshot();
  test_pass_watch();
  std::printf("sizeof(Mind) %zu B\n", sizeof(Mind));
  return report("mind");
}
