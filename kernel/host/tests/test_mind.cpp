// The Mind's composition on a scripted body: the remote acting on IR_KEY,
// A5 starting the behaviour runner and B6 / A7 / C7 stopping it, a trick key
// played while it runs (the runner paused meanwhile); every key in every mode
// acting or refused with the signal, never silent (test_every_key_in_every_mode); the behaviour layer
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
  CHECK(r.log.has("remote C1 (0x52, none): no action on this key"));
  // A1 with the rear-up key off (the default, MindConfig::rear_up_key): like C1; B1 standing: refused, saying
  // why (the get-up is from a side or his back)
  r.body.event(KILO_EVENT_IR_KEY, 0x42);
  r.body.event(KILO_EVENT_IR_KEY, 0x4A);
  r.run_ms(40);
  CHECK(r.log.has("remote A1 (0x42, none): no action on this key") && r.body.count(KILO_MSG_POSE) == 0);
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
  r.body.event(KILO_EVENT_IR_KEY, 0x18);  // B3: table, played; the random mode goes on after it
  for (int i = 0; i < 1500 && !r.log.has("remote B3 (0x18, table): trick table started"); i++) r.pass();
  CHECK(r.log.has("remote B3 (0x18, table): trick table started") && r.mind.behaviour_active());
  CHECK(r.log.has("behaviour: paused"));  // the tree holds off while the key's trick is under way
  for (int i = 0; i < 4000 && r.mind.remote().trick_under_way(); i++) r.pass();
  r.run_ms(300);
  CHECK(!r.mind.remote().trick_under_way() && r.mind.behaviour_active() && r.log.has("behaviour: resumed"));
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
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5 while frozen: refused
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() &&
        r.log.has("remote A5 (0xE0, behaviour): refused: frozen (C7): only B6 or A7 act now") &&
        r.log.has("signal refused why=key refused"));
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

// Every key in every mode (2026-12-06, the owner after boot 27: "while he was in random mode he just
// wouldn't do any tricks! No feedback or anything! ... When I push a button that's what I want to
// happen"): a press either does what the key says or is refused with the refused signal, never neither.
// Table-driven: a new key (remote::kKeyTable) or a new mode (kModes) is in it at once.
struct KeyRig : Rig {
  explicit KeyRig(const MindConfig& cfg) : Rig(cfg) {}
  bool until(bool (*cond)(KeyRig&), uint32_t ms) {
    for (uint32_t t = 0; t < ms && !cond(*this); t += 4) pass();
    return cond(*this);
  }
  void press(uint8_t cmd) { body.event(KILO_EVENT_IR_KEY, cmd); }
};

struct Mode {
  const char* name;
  bool (*enter)(KeyRig& r);  // false: the mode could not be reached (a failed check)
};

bool stand_up(KeyRig& r) {
  r.press(0x02);  // B6
  return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_STAND && !k.mind.intent().active(); }, 8000);
}

const Mode kModes[] = {
    {"standing idle", [](KeyRig& r) { return stand_up(r); }},
    {"standing, an idle move playing",
     [](KeyRig& r) { return stand_up(r) && r.until([](KeyRig& k) { return k.mind.alive().move_playing(); }, 30000); }},
    {"sitting",
     [](KeyRig& r) {
       r.mind.posture("sit", -1, "test");
       return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_SIT && !k.mind.intent().active(); }, 8000);
     }},
    {"lying",
     [](KeyRig& r) {
       r.press(0xA2);  // A7
       return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_REST && !k.mind.intent().active(); }, 8000);
     }},
    {"random mode, sitting",
     [](KeyRig& r) {
       r.press(0xE0);  // A5
       return r.until([](KeyRig& k) { return k.mind.alive().sitting() && !k.mind.intent().active(); }, 10000);
     }},
    {"random mode, its trick playing",
     [](KeyRig& r) {
       r.press(0xE0);  // A5, then A5 again: one of its tricks
       if (!r.until([](KeyRig& k) { return k.mind.alive().sitting() && !k.mind.intent().active(); }, 10000)) return false;
       r.press(0xE0);
       return r.until([](KeyRig& k) { return k.mind.alive().trick_playing() && k.mind.player().playing(); }, 10000);
     }},
    {"a trick playing",
     [](KeyRig& r) {
       r.press(0x18);  // B3: table
       return r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.remote().trick_under_way(); }, 10000);
     }},
    {"walking",
     [](KeyRig& r) {
       r.press(0xB0);  // C4
       return r.until([](KeyRig& k) { return k.mind.walker().active() && !k.mind.remote().busy(); }, 6000);
     }},
    {"frozen",
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.press(0xE2);  // C7
       return r.until([](KeyRig& k) { return k.mind.remote().frozen(); }, 1000);
     }},
    {"self-measurement",
     [](KeyRig& r) {
       r.press(0x90);  // C5, C5: the calibration posture, then the self-measurement
       r.run_ms(1500);
       r.press(0x90);
       return r.until([](KeyRig& k) { return k.mind.measure().active(); }, 12000);
     }},
    {"on his back",
     [](KeyRig& r) {
       r.body.follow_model = false;
       r.body.posture_model = false;
       r.body.roll = 170 * 16;
       return r.until([](KeyRig& k) { return k.mind.estimator().state() == intent::State::OnBack; }, 3000);
     }},
    {"the battery too low for the move",
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.body.batt_mv = 6300;  // under what every trick needs (power/battery.h move_min_mv: 6600 at the least)
       r.run_ms(25000);        // the battery at rest follows (power/battery.h RestedBattery)
       return true;
     }},
};

void test_every_key_in_every_mode() {
  int cells = 0, acted = 0, refused = 0;
  for (const Mode& m : kModes) {
    for (int k = 0; k < remote::kKeys; k++) {
      const remote::Key& key = remote::kKeyTable[k];
      MindConfig cfg = MindRig::remote_cfg();
      cfg.rear_up_key = 1;
      cfg.seed = 7;
      KeyRig r(cfg);
      bool in_mode = m.enter(r);
      CHECKF(in_mode, "%s: the mode not reached", m.name);
      if (!in_mode) continue;
      size_t from = r.log.lines.size();
      char head[24];
      std::snprintf(head, sizeof head, "remote %s (", key.grid);
      r.press(key.command);
      // its outcome: the remote's line (a trick is made a slice a pass, a walk's stop waited for ...)
      long at = -1;
      for (int i = 0; i < 12000 / 4; i++) {
        r.pass();
        if (at < 0)
          for (size_t j = from; j < r.log.lines.size(); j++)
            if (r.log.lines[j].find(head) != std::string::npos && r.log.lines[j].find(" repeat") == std::string::npos &&
                r.log.lines[j].find("standing, then the self-measurement") == std::string::npos)
              at = (long)j;
        if (at >= 0 && !r.mind.remote().busy()) break;
      }
      r.run_ms(100);  // the signal: once a pass after the outcome
      cells++;
      const std::string outcome = at >= 0 ? r.log.lines[(size_t)at] : std::string();
      const std::string* line = at >= 0 ? &outcome : nullptr;
      CHECKF(line != nullptr, "%s, %s: no outcome logged", m.name, key.grid);
      if (line == nullptr) continue;
      bool signalled = false;
      for (size_t j = from; j < r.log.lines.size(); j++)
        if (r.log.lines[j].find("signal refused") != std::string::npos) signalled = true;
      const bool no_action = key.kind == remote::Kind::Ignore;
      const bool worded = line->find("refused") != std::string::npos || line->find("failed") != std::string::npos;
      const bool refusal = worded || signalled;
      CHECKF(line->find("ignored") == std::string::npos, "%s, %s: silent: %s", m.name, key.grid, line->c_str());
      if (no_action) {
        CHECKF(line->find("no action on this key") != std::string::npos, "%s, %s: %s", m.name, key.grid, line->c_str());
      } else if (refusal) {
        refused++;
        CHECKF(signalled, "%s, %s: refused without the refused signal: %s", m.name, key.grid, line->c_str());
      } else {
        acted++;
        if (key.kind == remote::Kind::Trick)
          CHECKF(line->find("started") != std::string::npos || line->find("playing already") != std::string::npos,
                 "%s, %s: a trick key that neither played nor was refused: %s", m.name, key.grid, line->c_str());
      }
    }
  }
  std::printf("keys: %d presses (%zu modes x %d keys): %d acted, %d refused with the signal, none silent\n", cells,
              sizeof kModes / sizeof kModes[0], remote::kKeys, acted, refused);
}

}  // namespace

int main() {
  test_remote_through_the_mind();
  test_behaviour_through_the_mind();
  test_behaviour_from_the_remote();
  test_percepts_and_snapshot();
  test_pass_watch();
  test_every_key_in_every_mode();
  std::printf("sizeof(Mind) %zu B\n", sizeof(Mind));
  return report("mind");
}
