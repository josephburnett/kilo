// The Mind's composition on a scripted body: the remote acting on IR_KEY,
// A5 starting the behaviour runner and B6 / A7 / C7 stopping it, a trick key
// played while it runs (the runner paused meanwhile); every key in every mode
// acting or refused with the signal, never silent (test_every_key_in_every_mode); the behaviour layer
// latching its posture through the link; percepts fed by every TELEMETRY;
// liveness stamped per pass, and held back when the runner stops ticking.
#include <cstdio>
#include <cstring>
#include "mind.h"
#include "engine_access.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "util/pass_watch.h"
#include "tests/moves.h"
#include "remote/client.h"
#include "engine/maker.h"
#include "power/battery.h"
#include "remote/keys.h"
#include <string>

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
  // B1 standing: refused, saying why (the get-up is from a side or his back)
  r.body.event(KILO_EVENT_IR_KEY, 0x4A);
  r.run_ms(40);
  CHECK(r.body.count(KILO_MSG_POSE) == 0);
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
  // A1 goes to the remote: the rear-up
  {
    MindConfig on;
    on.remote = true;
    Rig up(on);
    up.body.event(KILO_EVENT_IR_KEY, 0x42);
    up.run_ms(4000);  // made a slice a pass (engine/work.h; after the posture moves worked out ahead), then played
    CHECK(up.log.has("remote A1 (0x42, rear up): rear_up started") && !up.log.has("A1 (0x42, rear up): ignored"));
  }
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
  for (int i = 0; i < 1500 && !r.log.has("remote B3 (0x18, table): table started"); i++) r.pass();
  CHECK(r.log.has("remote B3 (0x18, table): table started") && r.mind.behaviour_active());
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
  uint32_t play = test::play(r.mind.player(), test::skill("sniff"));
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

// Every key in every mode: a press either does what the key says or is refused with the refused signal, never neither.
// Table-driven: a new key (remote::kKeyTable) or a new mode (kModes) is in it at once.
struct KeyRig : Rig {
  explicit KeyRig(const MindConfig& cfg) : Rig(cfg) {}
  // on_his_side: the test's roll lays him down and the board's reflex holds him; a get-up's play that ends
  // leaves him up (the reflex let go, the attitude his posture's), as one that works on the floor does
  bool rises = false;
  bool rising = false;
  void pass() override {
    Rig::pass();
    if (!rises) return;
    if (mind.intent().righting() && mind.player().playing()) rising = true;
    else if (rising && !mind.player().playing()) {
      rising = false;
      body.roll = body.pitch = 0;
      body.mode = KILO_MODE_IDLE;
    }
  }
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

// Standing, then over onto his right side (the board's fall reflex): the state estimate has him there.
bool on_his_side(KeyRig& r) {
  if (!stand_up(r)) return false;
  r.rises = true;
  r.body.roll = -89 * 16;
  r.body.mode = KILO_MODE_FALLEN;
  r.body.event(KILO_EVENT_FELL, -1);
  return r.until([](KeyRig& k) { return k.mind.estimator().state() == intent::State::OnRightSide; }, 3000);
}

const Mode kModes[] = {
    {"standing idle", [](KeyRig& r) { return stand_up(r); }},
    {"standing, an idle move playing",
     [](KeyRig& r) { return stand_up(r) && r.until([](KeyRig& k) { return k.mind.alive().move_playing(); }, 30000); }},
    {"sitting",
     [](KeyRig& r) {
       r.mind.requests().posture(request::Asker::Key, "sit", -1, "test");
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
    {"on his side", [](KeyRig& r) { return on_his_side(r); }},
    {"getting up",
     [](KeyRig& r) {
       if (!on_his_side(r)) return false;
       r.press(0x4A);  // B1: once he lies still, the get-up; the key comes while its move plays
       return r.until([](KeyRig& k) { return k.mind.intent().righting() && k.mind.player().playing(); }, 8000);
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
       r.body.batt_mv = 6300;  // under what the moves need (Requests::move_min_mv), above the body's LOW trip
       r.run_ms(25000);        // the battery at rest follows (power/battery.h RestedBattery)
       return true;
     }},
};

// How the presses of every key in every mode came out, over the processes that share them.
struct KeyTally {
  int cells, acted, refused;
};
KeyTally* g_keys;

// Key k pressed in mode m: it acts, or it is refused with the signal, never silent.
void test_every_key_in_every_mode(const Mode& m, int k) {
  const remote::Key& key = remote::kKeyTable[k];
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  cfg.battery_moves = MindRig::kFreshPack;  // the low-battery mode's 6300 mV is under every move's 7400
  KeyRig r(cfg);
  bool in_mode = m.enter(r);
  CHECKF(in_mode, "%s: the mode not reached", m.name);
  if (!in_mode) return;
  size_t from = r.log.lines.size();
  char head[24];
  std::snprintf(head, sizeof head, "remote %s (", key.grid);
  auto asked_all = [&r]() {
    uint32_t n = 0;
    for (int w = 0; w < request::kAskers; w++) n += r.mind.requests().asked((request::Asker)w);
    return n;
  };
  const uint32_t asked = asked_all();
  r.press(key.command);
  // its outcome: the remote's last line once its wish has ended (a trick is made a slice a pass, a walk's
  // stop waited for, the get-up or the stand first ...)
  long at = -1;
  for (int i = 0; i < 40000 / 4; i++) {
    r.pass();
    if (r.mind.remote().busy()) continue;
    for (size_t j = from; j < r.log.lines.size(); j++)
      if (r.log.lines[j].find(head) != std::string::npos && r.log.lines[j].find(" repeat") == std::string::npos &&
          r.log.lines[j].find("standing, then the self-measurement") == std::string::npos)
        at = (long)j;
    if (at >= 0) break;
  }
  r.run_ms(100);  // the signal: once a pass after the outcome
  __atomic_fetch_add(&g_keys->cells, 1, __ATOMIC_SEQ_CST);
  const std::string outcome = at >= 0 ? r.log.lines[(size_t)at] : std::string();
  const std::string* line = at >= 0 ? &outcome : nullptr;
  CHECKF(line != nullptr, "%s, %s: no outcome logged", m.name, key.grid);
  if (line == nullptr) return;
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
    __atomic_fetch_add(&g_keys->refused, 1, __ATOMIC_SEQ_CST);
    CHECKF(signalled, "%s, %s: refused without the refused signal: %s", m.name, key.grid, line->c_str());
  } else {
    __atomic_fetch_add(&g_keys->acted, 1, __ATOMIC_SEQ_CST);
    if (key.kind == remote::Kind::Trick)
      CHECKF(line->find("started") != std::string::npos || line->find("playing already") != std::string::npos,
             "%s, %s: a trick key that neither played nor was refused: %s", m.name, key.grid, line->c_str());
    // a key that moved him asked the one request path for it (request/request.h), itself or through
    // what it stopped (C5 in the self-measurement: the measurement's own end STAND): a trick, a walk, a
    // posture, the get-up (not one that left a move going on: "playing already", "unchanged", "already")
    const bool kept = line->find("already") != std::string::npos || line->find("unchanged") != std::string::npos;
    // ... and he ends doing what it asked: a walk key walks, B6 and A7 end standing and resting
    if ((key.kind == remote::Kind::Gait || key.kind == remote::Kind::Turn || key.kind == remote::Kind::Speed) &&
        line->find("measurement stopped") == std::string::npos)
      CHECKF(r.mind.walker().active(), "%s, %s: a walk key, and no walk: %s", m.name, key.grid, line->c_str());
    if (key.kind == remote::Kind::Posture && (std::strcmp(key.name, "stand") == 0 || std::strcmp(key.name, "rest") == 0)) {
      // the posture goal, or the get-up's own end standing (B6 while the get-up plays: it goes on)
      const bool stand = std::strcmp(key.name, "stand") == 0;
      r.until([](KeyRig& k) { return !k.mind.intent().active(); }, 15000);
      const bool there = r.posture_goal() == (stand ? KILO_POSTURE_STAND : KILO_POSTURE_REST) ||
                         r.mind.estimator().state() == (stand ? intent::State::Standing : intent::State::Resting);
      CHECKF(there, "%s, %s: ends in posture %d, state %d: %s", m.name, key.grid, r.posture_goal(),
             (int)r.mind.estimator().state(), line->c_str());
    }
    const bool moved = !kept && (key.kind == remote::Kind::Trick || key.kind == remote::Kind::Gait ||
                                 key.kind == remote::Kind::Turn || key.kind == remote::Kind::Speed ||
                                 key.kind == remote::Kind::Posture || key.kind == remote::Kind::Righting);
    if (moved)
      CHECKF(asked_all() > asked, "%s, %s: moved him without a request: %s",
             m.name, key.grid, line->c_str());
  }
}

// ---- the wish: a key sets what he should end up doing, the newest wins --------------------------

bool wish_over(KeyRig& k) { return !k.mind.remote().busy() && !k.mind.intent().active(); }

size_t count_of(const CaptureLog& log, const std::string& text) {
  size_t n = 0;
  for (const std::string& l : log.lines) n += l.find(text) != std::string::npos;
  return n;
}

// Keys in quick succession: only the last is done, every earlier one says it was replaced (none dropped, none
// silent); the same key again goes on; a trick playing gives way the safe way and is recorded as replaced by a
// key (STOPPED, cause REPLACED), not FAILED; from rest a walk stands first; from his side the get-up first;
// C7 clears the wish. Kilo::now.want says where the wish is.
void test_the_newest_key_wins() {
  auto rig = []() {
    MindConfig cfg = MindRig::remote_cfg();
    cfg.seed = 7;
    return cfg;
  };
  {  // two keys: the second wins
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x10);  // A2 scratch
    r.run_ms(8);
    r.press(0x38);  // B2 kick
    CHECK(r.until(wish_over, 15000));
    CHECK(r.log.has("remote A2 (0x10, scratch): replaced by B2") && r.log.has("remote B2 (0x38, kick): kick started") &&
          !r.log.has("scratch started"));
    CHECK(r.mind.kilo().now.want.step() == KILO_WANT_STEP_STARTED &&
          std::strcmp(r.mind.kilo().now.want.name(), "kick") == 0);
  }
  {  // three keys: the third wins
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x30);  // A3 hi
    r.run_ms(8);
    r.press(0x18);  // B3 table
    r.run_ms(8);
    r.press(0x7A);  // C3 handshake
    CHECK(r.until(wish_over, 15000));
    CHECK(r.log.has("remote A3 (0x30, hi (wave)): replaced by B3") && r.log.has("remote B3 (0x18, table): replaced by C3") &&
          r.log.has("remote C3 (0x7A, handshake): handshake started") && !r.log.has("hi started") &&
          !r.log.has("table started"));
  }
  {  // five quick keys: nothing dropped, every earlier one replaced, the last wins
    KeyRig r(rig());
    CHECK(stand_up(r));
    const uint8_t keys[5] = {0x30, 0x18, 0x7A, 0x10, 0x38};  // A3 B3 C3 A2 B2
    for (uint8_t k : keys) {
      r.press(k);
      r.run_ms(8);
    }
    CHECK(r.until(wish_over, 15000));
    CHECKF(count_of(r.log, ": replaced by ") == 4 && !r.log.has("dropped") && !r.log.has("queue"),
           "%zu replaced", count_of(r.log, ": replaced by "));
    CHECK(r.log.has("remote B2 (0x38, kick): kick started") && count_of(r.log, " started: ") == 1);
  }
  {  // the same key again while it is on its way: the first goes on, one hi
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x30);
    r.run_ms(8);
    r.press(0x30);
    CHECK(r.until(wish_over, 15000));
    CHECK(r.log.has("remote A3 (0x30, hi (wave)): already on its way") && count_of(r.log, "hi started") == 1);
  }
  {  // a trick playing: another trick's key ends it the safe way, then plays; recorded as replaced, not FAILED
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x18);  // B3 table
    CHECK(r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.remote().trick_under_way(); }, 10000));
    r.run_ms(500);
    r.press(0x30);  // A3 hi
    CHECK(r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.player().trick() != nullptr &&
                                         std::strcmp(k.mind.player().trick()->name, "table") != 0; }, 15000));
    const tricks::PlayResult& was = r.mind.player().previous();
    CHECKF(was.state == tricks::PlayState::Done && was.reason == tricks::kStopped &&
               was.stop_cause == KILO_STOP_CAUSE_REPLACED && !was.off_balance,
           "state %d reason %d cause %d", (int)was.state, (int)was.reason, (int)was.stop_cause);
    CHECK(r.log.has("remote A3 (0x30, hi (wave)): hi started") && !r.log.has("trick table: stopped"));
  }
  {  // resting: a walk key stands first (the planned stand), then walks
    KeyRig r(rig());
    r.press(0xA2);  // A7
    CHECK(r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_REST && !k.mind.intent().active(); }, 8000));
    r.press(0xB0);  // C4
    CHECK(r.until([](KeyRig& k) { return k.mind.walker().active() && !k.mind.remote().busy(); }, 20000));
    CHECK(r.log.has("remote C4 (0xB0, walk): he rests: the planned stand first, then walk") &&
          r.log.has("remote C4 (0xB0, walk): walk forward (walk)"));
  }
  {  // on his side: the get-up first, then the trick; a key pressed meanwhile replaces it, the get-up goes on
    KeyRig r(rig());
    CHECK(on_his_side(r));
    r.press(0x30);  // A3 hi: the get-up first
    CHECK(r.until([](KeyRig& k) { return k.mind.intent().righting(); }, 8000));
    CHECK(r.mind.kilo().now.want.step() == KILO_WANT_STEP_GETTING_UP);
    r.press(0x38);  // B2 kick, while he gets up
    CHECK(r.mind.intent().righting());
    CHECK(r.until(wish_over, 40000));
    CHECK(r.log.has("remote A3 (0x30, hi (wave)): replaced by B2") && r.log.has("remote B2 (0x38, kick): kick started"));
    CHECK(!r.log.has("signal refused") && !r.log.has("signal done why=righting done"));
  }
  {  // C7 clears the wish on its way
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x30);
    r.run_ms(8);
    r.press(0xE2);  // C7
    r.run_ms(2000);
    CHECK(r.log.has("remote A3 (0x30, hi (wave)): cancelled (C7 froze Kilo)") && !r.log.has("hi started") &&
          r.mind.kilo().now.want.step() == KILO_WANT_STEP_CLEARED);
  }
}

// ---- the battery of a named move: one rule, whoever asks ------------------------------------

uint16_t key_code(const char* grid) {
  for (int k = 0; k < remote::kKeys; k++)
    if (std::strcmp(remote::kKeyTable[k].grid, grid) == 0) return remote::kKeyTable[k].command;
  return 0;
}

// The refusal's why for `move` at `mv` at rest by the table `mind` judges by (power/battery.h
// battery_refusal), as every asker logs it.
std::string battery_why(const Mind& mind, const char* move, uint16_t mv) {
  uint16_t plays = 0;
  uint16_t need = mind.requests().move_min_mv(move, &plays);
  char why[96];
  power::battery_refusal(why, sizeof why, mv, true, need, plays);
  return why;
}

size_t log_count(const CaptureLog& log, const std::string& text) {
  size_t n = 0;
  for (const std::string& l : log.lines) n += l.find(text) != std::string::npos;
  return n;
}

std::string last_run(MindRig& r) {
  const record::Run* x = r.mind.recorder().find(r.mind.recorder().runs_total());
  return x != nullptr ? std::string(x->text, x->text_len) : std::string("-");
}

// Every named move is judged by the one rule (Requests::battery_allows), whoever asks: a key (A3's hi, A1's
// rear-up), the laptop (its TRICK, through the remote: judged once), the behaviour tree (Body::play), the
// idle layer (the maker's Asker::Idle), the get-up (test_intent.cpp). Under the move's limit at rest each
// is refused with the same why (power::battery_refusal) and a REFUSED trick run; the keys' and the
// laptop's refusal flashes the battery's signal, the behaviour's and the idle layer's none. At the limit each
// starts. On USB power the battery passes every move (a key is refused for USB power by the remote itself).
void test_battery_judges_every_asker() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.battery_moves = MindRig::kFreshPack;
  MindRig r(cfg);
  uint16_t hi_need = r.mind.requests().move_min_mv("hi"), rear_need = r.mind.requests().move_min_mv("rear_up");
  uint16_t wash_need = r.mind.requests().move_min_mv("wash_face");
  uint16_t low = hi_need < rear_need ? hi_need : rear_need;
  if (wash_need < low) low = wash_need;
  low = (uint16_t)(low - 100);
  r.attach_recorder();
  r.body.batt_mv = low;  // from the start: the battery at rest is this
  r.start();
  r.key(0x02, 3000);  // B6: stand (a posture: not judged)
  CHECKF(r.posture_goal() == KILO_POSTURE_STAND, "posture %d", r.posture_goal());
  auto signals = [&]() { return log_count(r.log, "signal refused_battery"); };
  const std::string hi_why = battery_why(r.mind, "hi", low);

  // a key: A3's hi and A1's rear-up
  size_t sig0 = signals();
  uint32_t runs0 = r.mind.recorder().runs_total();
  size_t poses = r.body.count(KILO_MSG_POSE);
  r.key(key_code("A3"), 200);
  CHECKF(std::string(r.mind.remote().last()) == "hi refused: " + hi_why, "%s", r.mind.remote().last());
  CHECKF(r.mind.recorder().runs_total() == runs0 + 1 && last_run(r) == "trick=hi end=REFUSED", "%s",
         last_run(r).c_str());
  r.run_ms(500);
  CHECK(signals() == sig0 + 1 && r.body.count(KILO_MSG_POSE) == poses);
  r.key(key_code("A1"), 200);
  CHECKF(std::string(r.mind.remote().last()) == "rear_up refused: " + battery_why(r.mind, "rear_up", low), "%s",
         r.mind.remote().last());
  CHECK(r.mind.recorder().runs_total() == runs0 + 2 && last_run(r) == "trick=rear_up end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 2);

  // the laptop's TRICK: through the remote, judged once (one REFUSED run, one line)
  size_t lines = log_count(r.log, "hi refused: " + hi_why);
  CHECK(r.mind.laptop_trick("hi") == nullptr);
  r.run_ms(200);
  CHECKF(std::string(r.mind.remote().last()) == "hi refused: " + hi_why, "%s", r.mind.remote().last());
  CHECK(log_count(r.log, "hi refused: " + hi_why) == lines + 1);
  CHECK(r.mind.recorder().runs_total() == runs0 + 3 && last_run(r) == "trick=hi end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 3);

  // the behaviour tree: its play fails (the status it has), the same why logged, no signal
  behaviour::BodyIface& b = r.mind.behaviour_body();
  CHECK(b.play("hi") == 0);
  CHECK(r.log.has(("behaviour: trick hi not played: " + hi_why).c_str()));
  CHECK(r.mind.recorder().runs_total() == runs0 + 4 && last_run(r) == "trick=hi end=REFUSED");
  // the idle layer's ask (behaviour/alive.cpp play_trick; test_random_mode_on_a_low_battery: the layer's own)
  engine::MoveAsk a;
  a.name = "wash_face";
  a.who = engine::Asker::Idle;
  a.at = KILO_POSTURE_STAND;
  a.count = 2;
  uint32_t t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) == engine::PlanState::Failed && r.mind.maker().battery_refused(t));
  CHECKF(std::string(r.mind.maker().why(t)) == battery_why(r.mind, "wash_face", low), "%s", r.mind.maker().why(t));
  r.mind.maker().release(t);
  CHECK(r.mind.recorder().runs_total() == runs0 + 5 && last_run(r) == "trick=wash_face end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 3);  // neither the behaviour's nor the idle layer's flashes

  // at the limit: each starts
  uint16_t at = hi_need > rear_need ? hi_need : rear_need;
  r.body.batt_mv = wash_need > at ? wash_need : at;
  r.run_ms(200);
  t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed && !r.mind.maker().battery_refused(t));
  r.mind.maker().release(t);
  uint32_t h = b.play("hi");
  behaviour::Status st = h != 0 ? behaviour::Status::Running : behaviour::Status::Failure;
  for (int i = 0; i < 20000 && st == behaviour::Status::Running; i++) {
    r.pass();
    st = b.play_status(h);
  }
  CHECKF(h != 0 && st == behaviour::Status::Success, "the behaviour's hi: %d", (int)st);
  r.run_ms(1000);
  r.key(key_code("A3"), 40);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECKF(std::strncmp(r.mind.remote().last(), "hi started", 10) == 0, "%s", r.mind.remote().last());
  r.key(0x02, 3000);  // B6 stops it
  while (r.mind.player().busy()) r.pass();
  CHECK(r.mind.laptop_trick("hi") == nullptr);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECKF(std::strncmp(r.mind.remote().last(), "hi started", 10) == 0, "%s", r.mind.remote().last());
  r.key(0x02, 3000);
  while (r.mind.player().busy()) r.pass();
  r.key(key_code("A1"), 40);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECKF(std::strncmp(r.mind.remote().last(), "rear_up started", 15) == 0, "%s", r.mind.remote().last());
  r.key(0x02, 6000);
  while (r.mind.player().busy()) r.pass();
  CHECK(signals() == sig0 + 3);

  // USB power: the battery passes every move (the behaviour's and the idle layer's play; a key is refused by
  // the remote for USB power, not for the battery)
  r.body.batt_mv = 0;
  r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
  r.run_ms(200);
  t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed && !r.mind.maker().battery_refused(t));
  r.mind.maker().release(t);
  a.name = "hi";
  a.who = engine::Asker::Key;
  a.count = 0;
  t = r.mind.requests().ask(request::Request::making(request::Asker::Key, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed && !r.mind.maker().battery_refused(t));
  r.mind.maker().release(t);
  h = b.play("hi");
  CHECK(h != 0);
  r.run_ms(500);
  b.play_cancel(h);
  r.run_ms(3000);
  r.key(key_code("A3"), 200);
  CHECKF(std::string(r.mind.remote().last()) == "hi refused: on USB power (no battery)", "%s", r.mind.remote().last());
  CHECK(signals() == sig0 + 3);
  // each of them asked the one request path (request/request.h), the refusals answered there with the battery's
  // reason: the keys, the laptop, the behaviour, the idle layer, and the intents B6 asked for
  const request::Requests& q = r.mind.requests();
  for (request::Asker who : {request::Asker::Key, request::Asker::Laptop, request::Asker::Behaviour,
                             request::Asker::Idle, request::Asker::Intent})
    CHECKF(q.asked(who) > 0, "%s asked nothing", request::asker_name(who));
  for (request::Asker who : {request::Asker::Key, request::Asker::Laptop, request::Asker::Behaviour, request::Asker::Idle})
    CHECKF(q.refused(who) > 0, "%s: no refusal answered", request::asker_name(who));
}

// After each body boot the mind reads the body (link/body_reading.h): JOINTS and IMU_RAW once a second, the
// calibration and every param into the log (and, as frames, the recording), a request at a time, without holding
// back the ready signal; a param off the spec's default named, a model param's as a warning; a request the body
// does not answer passed over; all of it again after the body restarts.
void test_body_reading_after_each_boot() {
  MindRig r{MindConfig()};
  r.body.cal[3] = 2 * 16;                             // a joint's zero 2 deg off
  r.body.params[KILO_PARAM_LEG_W_MM] = 72;            // a model param off the spec's default
  r.body.params[KILO_PARAM_WD_LIMP_S] = 20;           // and one the model does not read
  r.body.answer = [](const Sent& s) -> uint8_t {      // the body never answers PARAM_GET 5
    return s.type == KILO_MSG_PARAM_GET && !s.payload.empty() && s.payload[0] == 5 ? 0xFF : KILO_ACK_STATUS_OK;
  };
  r.start(100);
  CHECK(r.mind.ready());  // the reading does not hold the ready signal back
  r.run_ms(100);
  // at most one request a body tick (20 ms): the link is not flooded
  size_t early = r.body.count(KILO_MSG_SET_STREAM) + r.body.count(KILO_MSG_CAL_GET) + r.body.count(KILO_MSG_PARAM_GET);
  CHECKF(early >= 3 && early <= 11, "%zu requests in the first 200 ms", early);
  r.run_ms(1500);
  CHECK(r.mind.body_reading().done() && r.mind.body_reading().readings() == 1);
  std::vector<Sent> ss = r.body.of(KILO_MSG_SET_STREAM);
  CHECK(ss.size() == 1 && ss[0].payload.size() == 3 && ss[0].payload[0] == KILO_TELEMETRY_DEFAULT_DIV &&
        ss[0].payload[1] == kRecordStreamDiv && ss[0].payload[2] == kRecordStreamDiv);
  CHECK(r.body.count(KILO_MSG_CAL_GET) == 1);
  CHECKF(r.body.count(KILO_MSG_PARAM_GET) == KILO_PARAM_COUNT + KILO_CMD_MAX_RETRIES, "%zu PARAM_GET",
         r.body.count(KILO_MSG_PARAM_GET));  // id 5 tried 1 + retries times, the rest once
  CHECK(r.log.has("body calibration (deg, joints 0-15): +0.00 +0.00 +0.00 +2.00 +0.00"));
  CHECK(r.log.has("body param LEG_W_MM is 72 mm, but the mind's model uses the spec's default 70: the body and the "
                  "model disagree"));
  CHECK(r.log.has("body param WD_LIMP_S is 20 s (the spec's default 10)"));

  CHECK(r.log.has("body reading: PARAM_GET SLEW_MAX_A16 (id 5) no answer"));
  CHECK(r.log.has("body params: 18 of 19 read, 2 off the spec's default"));
  CHECK(r.mind.body_reading().params_off_default() == 2 && r.mind.body_reading().has_cal());
  // the body restarts (an unsolicited HELLO): read again
  r.body.answer = [](const Sent&) -> uint8_t { return KILO_ACK_STATUS_OK; };
  r.body.cal[3] = 0;
  r.body.hello();
  r.run_ms(1500);
  CHECK(r.mind.body_reading().readings() == 2 && r.body.count(KILO_MSG_SET_STREAM) == 2);
  CHECK(r.body.count(KILO_MSG_CAL_GET) == 2 && r.mind.body_reading().cal()[3] == 0);
  CHECK(r.log.has("body params: 19 of 19 read, 2 off the spec's default"));
}

// Kilo::now.pose: the last TELEMETRY as the link has it, and the last POSE the mind sent, whoever sent it
// (here A7's planned move from standing to rest), byte for byte; a reading pushed past the model shows in it at once.
void test_pose_from_the_stream() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.run_ms(200);
  const state::Pose& pose = r.mind.kilo().now.pose;
  const BodyState& b = r.mind.link().state();
  CHECK(pose.measured().has && pose.measured().count == b.telemetry_count && !pose.sent().has);
  r.body.pitch = 5 * 16;
  r.body.roll = -3 * 16;
  r.run_ms(100);
  const state::Measured& m = pose.measured();
  CHECKF(m.pitch == b.telemetry.pitch && m.roll == b.telemetry.roll && m.rate_yaw == b.telemetry.rate_yaw &&
             m.corr_pitch == b.telemetry.corr_pitch && m.support == b.telemetry.support &&
             m.at_us == b.telemetry_at_us && m.tick == b.telemetry.tick,
         "pose %d %d, link %d %d", m.pitch, m.roll, b.telemetry.pitch, b.telemetry.roll);
  r.body.pitch = r.body.roll = 0;
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stand
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);  // A7: from standing the model's move to rest, POSE keys
  CHECK(r.until_posture(KILO_POSTURE_REST));
  std::vector<Sent> poses = r.body.of(KILO_MSG_POSE);
  CHECK(!poses.empty() && pose.sent().has);
  if (!poses.empty())
    CHECK(poses.back().payload.size() == sizeof(kilo_pose_t) &&
          std::memcmp(poses.back().payload.data(), &pose.sent().key, sizeof(kilo_pose_t)) == 0);
  double d = 0;
  CHECK(pose.sent().joint_deg(3, &d) && d == (double)pose.sent().key.leg[0] / 16);
  CHECK(pose.sent().joint_deg(10, &d) && d == (double)pose.sent().key.leg[7] / 16 && !pose.sent().joint_deg(2, &d));
}

}  // namespace

int main() {
  std::printf("sizeof(Mind) %zu B\n", sizeof(Mind));
  g_keys = shared_by_cases<KeyTally>();
  std::vector<Case> cases = {
      CASE(test_body_reading_after_each_boot),
      CASE(test_remote_through_the_mind),
      CASE(test_behaviour_through_the_mind),
      CASE(test_behaviour_from_the_remote),
      CASE(test_percepts_and_snapshot),
      CASE(test_pass_watch),
      CASE(test_the_newest_key_wins),
      CASE(test_battery_judges_every_asker),
      CASE(test_pose_from_the_stream),
  };
  for (const Mode& m : kModes)
    for (int k = 0; k < remote::kKeys; k++)
      cases.push_back({std::string(m.name) + ", " + remote::kKeyTable[k].grid,
                       [&m, k] { test_every_key_in_every_mode(m, k); }});
  int failed = run_cases("mind", cases);
  std::printf("keys: %d presses (%zu modes x %d keys): %d acted, %d refused with the signal, none silent\n",
              g_keys->cells, sizeof kModes / sizeof kModes[0], remote::kKeys, g_keys->acted, g_keys->refused);
  return failed;
}
