// The Mind's composition on a scripted body: the remote acting on IR_KEY,
// A5 starting the behaviour runner and B6 / A7 / C7 stopping it, a trick key
// played while it runs (the runner paused meanwhile); every key in every mode
// acting or refused with the signal, never silent (test_every_key_in_every_mode); the behaviour layer
// latching its posture through the link; percepts fed by every TELEMETRY;
// liveness stamped per pass, and held back when the runner stops ticking.
#include <cstdio>
#include <cstring>
#include "mind.h"
#include "proto/kilo_names.h"
#include "engine_access.h"
#include "tests/owner_check.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "tests/fake_store.h"
#include "tests/host_rig.h"
#include "update/updater.h"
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
  CHECK(r.posture_goal() == KILO_POSTURE_STAND && r.recs().done("B6"));
  r.body.event(KILO_EVENT_IR_KEY, 0x1A2);  // a held-key repeat: nothing
  r.body.event(KILO_EVENT_IR_KEY, 0x45);   // another remote's key: nothing
  r.body.event(KILO_EVENT_IR_KEY, 0x52);   // C1: nothing
  r.run_ms(40);
  CHECK(r.posture_goal() == KILO_POSTURE_STAND && r.body.count(KILO_MSG_POSE) == 0);
  // (a repeat is its EVENT's record alone)
  CHECK(r.mind.metrics().key_repeats == 1 && r.recs().keys.size() == 3 && r.recs().last("?", KILO_KEY_OUTCOME_IGNORED));
  CHECK(r.recs().last("C1", KILO_KEY_OUTCOME_NO_ACTION));
  // B1 standing: refused, saying why (the get-up is from a side or his back)
  r.body.event(KILO_EVENT_IR_KEY, 0x4A);
  r.run_ms(40);
  CHECK(r.body.count(KILO_MSG_POSE) == 0);
  CHECK(r.recs().last("B1", KILO_KEY_OUTCOME_REFUSED));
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
    CHECK(up.recs().done("A1") && up.recs().played("rear_up") == 1);
  }
}

void test_behaviour_through_the_mind() {
  MindConfig cfg;
  cfg.remote = true;
  cfg.seed = 3;
  Rig r(cfg);
  r.run_ms(400);
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5
  r.run_ms(500);
  uint32_t ticks = r.mind.runner().ticks();
  CHECKF(ticks >= 4 && ticks <= 6, "%u ticks in 0.5 s", ticks);  // 10 Hz
  CHECK(r.until_posture(KILO_POSTURE_SIT, 3000) && r.recs().chose("idle"));  // (once the estimate settles)
  r.body.event(KILO_EVENT_IR_KEY, 0x18);  // B3: table, played; the random mode goes on after it
  for (int i = 0; i < 1500 && !r.mind.kilo().now.owner.asked_trick(); i++) r.pass();
  CHECK(r.mind.kilo().now.owner.asked_trick() && r.mind.behaviour_active());
  for (int i = 0; i < 1500 && !r.mind.player().playing(); i++) r.pass();  // (made first)
  r.run_ms(200);
  CHECK(r.recs().done("B3") && r.recs().played("table") == 1 && r.mind.runner().record().paused);  // the tree holds off
  // while the key's trick is under way
  for (int i = 0; i < 4000 && r.mind.kilo().now.owner.asked_trick(); i++) r.pass();
  r.run_ms(300);
  CHECK(!r.mind.kilo().now.owner.asked_trick() && r.mind.behaviour_active() && !r.mind.runner().record().paused);
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5 again: one of the random mode's tricks
  r.run_ms(40);
  CHECK(r.recs().done("A5") && r.mind.stamping());
  // the loop stalls 2 s: the pass after it does not stamp (the runner has not ticked for 1 s), then it does again
  r.body.clock.advance_ms(2000);
  r.mind.poll();
  CHECK(!r.mind.stamping());
  r.pass();
  CHECK(r.mind.stamping());
  // a fall: the safety branch
  r.body.mode = KILO_MODE_FALLEN;
  r.body.epoch++;
  r.body.event(KILO_EVENT_FELL, 2);
  r.run_ms(300);
  CHECK(r.recs().chose("fallen"));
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
  CHECK(r.mind.behaviour_active() && r.recs().done("A5"));
  CHECK(r.recs().chose("idle") && r.until_posture(KILO_POSTURE_SIT, 3000));
  uint32_t ticks = r.mind.runner().ticks();
  CHECKF(ticks >= 4 && ticks <= 6, "%u ticks in 0.5 s", ticks);
  CHECK(r.mind.stamping());
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stops it, then stands (the engine's move)
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() && r.until_posture(KILO_POSTURE_STAND));
  CHECK(r.recs().done("B6"));
  ticks = r.mind.runner().ticks();
  bool stamped = true;
  for (int i = 0; i < 2000 / 4; i++) {  // stopped: no ticks, and the liveness is stamped without it
    r.pass();
    stamped = stamped && r.mind.stamping();
  }
  CHECK(r.mind.runner().ticks() == ticks && stamped);
  r.body.event(KILO_EVENT_IR_KEY, 0xE0);  // A5: a fresh run
  r.run_ms(300);
  CHECK(r.mind.behaviour_active() && r.mind.runner().ticks() > ticks && r.mind.stamping());
  CHECK(r.until_posture(KILO_POSTURE_SIT));  // its goals re-asserted (sitting down: the engine's move)
  // a trick playing is stopped when B6 stops the runner
  r.mind.runner().stop();
  r.mind.runner().restart();
  r.run_ms(100);
  CHECK(r.until_player_free());
  CHECK(r.mind.requests().ask(request::Request::play(request::Asker::Behaviour, test::skill("sniff"))).accepted);
  r.run_ms(200);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active());
  CHECK(r.until_player_free(2000));  // (the stop: back to its posture, streamed)
  CHECK(r.body.count(KILO_MSG_POSE) >= 1 && r.mind.player().result().state == tricks::PlayState::Done);
  CHECK(r.recs().done("B6"));
  // C7: the same runner in the exploring mode's setting; A5 puts it back into the random mode's; A7 ends it
  r.until_posture(KILO_POSTURE_STAND);
  const auto key_done = [&r](uint16_t key) {  // (what moves him ends first: some seconds)
    r.body.event(KILO_EVENT_IR_KEY, (int16_t)key);
    r.run_ms(40);
    for (int i = 0; i < 20000 / 4 && r.mind.remote().busy(); i++) r.pass();
    r.run_ms(100);
  };
  key_done(0xE2);  // C7
  CHECK(r.mind.behaviour_active() && r.mind.exploring() && r.recs().done("C7") && r.signals(signals::Signal::Refused) == 0);
  key_done(0xE0);  // A5
  CHECK(r.mind.behaviour_active() && !r.mind.exploring() && r.recs().done("A5"));
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);  // A7
  r.run_ms(100);
  CHECK(!r.mind.behaviour_active() && r.until_posture(KILO_POSTURE_REST));
}

void test_percepts_and_snapshot() {
  Rig r{MindConfig()};
  r.body.pitch = 40 * 16;  // nose down 40 deg for 1 s: tilted
  r.run_ms(1000);
  CHECK(r.mind.percepts().tilted() &&
        r.mind.percepts().tilt_direction() == perception::TiltDirection::NoseDown);
  double at = 0;
  CHECK(r.mind.percepts().last_event_time(perception::Percept::Tilted, &at));
  r.body.pitch = 0;
  r.body.dist_mm = 300;
  r.body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH;
  r.run_ms(1000);
  CHECK(!r.mind.percepts().tilted() && r.mind.percepts().last_event_time(perception::Percept::Level, &at));
  CHECK(r.mind.guard().range().mm() == 300.0);
  // boot 22: the head tilted down, the sensor sees the floor; from where the model has the floor's echo begin (by the
  // one rule, state/view.h floor_echo: as he is here, with the head 60 deg down, nearer than the reading) that is
  // not someone near, for the percepts as for the guard
  CHECK(client_look(r.mind.link(), 0, -60));
  r.body.dist_mm = 75;
  r.run_ms(1500);
  CHECKF(!r.mind.percepts().near() && r.mind.kilo().now.sensed.floor_mm > 0 && r.mind.kilo().now.sensed.floor_mm <= 75, "floor %.0f", r.mind.kilo().now.sensed.floor_mm);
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
    if (mind.kilo().now.owner.getting_up() && mind.player().playing()) rising = true;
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
  uint8_t holder;            // who has the body then (enum activity), read off the arbiter's state once there
  bool (*enter)(KeyRig& r);  // false: the mode could not be reached (a failed check)
};

// Until the arbiter says `holder` has the body.
template <uint8_t holder>
bool until_held(KeyRig& r, uint32_t ms) {
  return r.until([](KeyRig& k) { return k.mind.kilo().now.owner.holder() == holder; }, ms);
}
// Standing, and one of the modes the laptop's side sets on the request path (net/host_server.h holds()).
template <uint8_t mode>
bool laptop_side(KeyRig& r);

bool stand_up(KeyRig& r) {
  r.press(0x02);  // B6
  return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_STAND && !k.mind.intent().active(); }, 8000);
}

template <uint8_t mode>
bool laptop_side(KeyRig& r) {
  if (!stand_up(r)) return false;
  r.mind.requests().mode(mode, true);
  return true;
}

// Maintenance switched on as the laptop does (net/host_server.h).
kilo_host_maintenance_status_t maintain(KeyRig& r, uint8_t mode) {
  kilo_host_maintenance_status_t st = {};
  const char* why = r.mind.maintenance(mode, &st);
  CHECKF(why == nullptr, "maintenance %u: %s", mode, why);
  return st;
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
    {"standing idle", KILO_ACTIVITY_IDLE, [](KeyRig& r) { return stand_up(r); }},
    {"standing, an idle move playing", KILO_ACTIVITY_IDLE_MOVE,
     [](KeyRig& r) { return stand_up(r) && r.until([](KeyRig& k) { return k.mind.alive().move_playing(); }, 30000); }},
    {"sitting", KILO_ACTIVITY_IDLE,
     [](KeyRig& r) {
       r.mind.requests().posture(request::Asker::Key, "sit", -1, "test");
       return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_SIT && !k.mind.intent().active(); }, 8000);
     }},
    {"lying", KILO_ACTIVITY_IDLE,
     [](KeyRig& r) {
       r.press(0xA2);  // A7
       return r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_REST && !k.mind.intent().active(); }, 8000);
     }},
    {"random mode, sitting", KILO_ACTIVITY_BEHAVIOUR,
     [](KeyRig& r) {
       r.press(0xE0);  // A5
       return r.until([](KeyRig& k) { return k.mind.alive().sitting() && !k.mind.intent().active() && !k.mind.player().busy(); }, 10000);
     }},
    {"random mode, its trick playing", KILO_ACTIVITY_TRICK,
     [](KeyRig& r) {
       r.press(0xE0);  // A5, then A5 again: one of its tricks
       if (!r.until([](KeyRig& k) { return k.mind.alive().sitting() && !k.mind.intent().active(); }, 10000)) return false;
       r.press(0xE0);
       return r.until([](KeyRig& k) { return k.mind.alive().trick_playing() && k.mind.player().playing(); }, 10000);
     }},
    {"a trick playing", KILO_ACTIVITY_TRICK,
     [](KeyRig& r) {
       r.press(0x18);  // B3: table
       return r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.kilo().now.owner.asked_trick(); }, 10000);
     }},
    {"walking", KILO_ACTIVITY_WALK,
     [](KeyRig& r) {
       r.press(0xB0);  // C4
       return r.until([](KeyRig& k) { return k.mind.walker().active() && !k.mind.remote().busy(); }, 6000);
     }},
    {"a key's walk on its way", KILO_ACTIVITY_POSTURE_MOVE,
     [](KeyRig& r) {
       r.press(0xA2);  // A7, then C4: he stands up first
       if (!r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_REST && !k.mind.intent().active(); }, 8000)) return false;
       r.press(0xB0);
       return r.until([](KeyRig& k) { return k.mind.remote().walk_coming() && k.mind.player().playing(); }, 8000);
     }},
    {"exploring", KILO_ACTIVITY_BEHAVIOUR,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.press(0xE2);  // C7
       return r.until([](KeyRig& k) { return k.mind.exploring() && !k.mind.remote().busy() && !k.mind.intent().active() && !k.mind.player().busy(); }, 10000);
     }},
    {"self-measurement", KILO_ACTIVITY_MEASURE,
     [](KeyRig& r) {
       r.press(0x90);  // C5, C5: the calibration posture, then the self-measurement
       r.run_ms(1500);
       r.press(0x90);
       return r.until([](KeyRig& k) { return k.mind.measure().active(); }, 12000);
     }},
    {"on his side", KILO_ACTIVITY_BOARD, [](KeyRig& r) { return on_his_side(r); }},
    {"getting up", KILO_ACTIVITY_GET_UP,
     [](KeyRig& r) {
       if (!on_his_side(r)) return false;
       r.press(0x4A);  // B1: once he lies still, the get-up; the key comes while its move plays
       return r.until([](KeyRig& k) { return k.mind.kilo().now.owner.getting_up() && k.mind.player().playing(); }, 8000);
     }},
    {"on his back", KILO_ACTIVITY_IDLE,
     [](KeyRig& r) {
       r.body.follow_model = false;
       r.body.posture_model = false;
       r.body.roll = 170 * 16;
       return r.until([](KeyRig& k) { return k.mind.estimator().state() == intent::State::OnBack; }, 3000);
     }},
    {"the battery too low for the move", KILO_ACTIVITY_IDLE,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.body.batt_mv = 6300;  // under what the moves need (Requests::move_min_mv), above the body's LOW trip
       r.run_ms(25000);        // the battery at rest follows (power/battery.h RestedBattery)
       return r.until([](KeyRig& k) { return !k.mind.player().busy(); }, 8000);
     }},
    {"a laptop holds the body", KILO_ACTIVITY_LAPTOP, laptop_side<KILO_ACTIVITY_LAPTOP>},
    {"a body flash", KILO_ACTIVITY_FLASH, laptop_side<KILO_ACTIVITY_FLASH>},
    {"a kernel update", KILO_ACTIVITY_UPDATE, laptop_side<KILO_ACTIVITY_UPDATE>},
    {"maintenance", KILO_ACTIVITY_MAINTENANCE,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       maintain(r, 1);
       return r.until([](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 30000);
     }},
    {"a posture move playing", KILO_ACTIVITY_POSTURE_MOVE,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.mind.requests().posture(request::Asker::Key, "sit", -1, "test");
       return r.until([](KeyRig& k) { return k.mind.player().playing(); }, 8000);
     }},
    {"a posture move settling", KILO_ACTIVITY_POSTURE_CHECK,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       return r.mind.requests().posture(request::Asker::Key, "sit", -1, "test").accepted;
     }},
    {"a key's trick being made", KILO_ACTIVITY_KEY,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.press(0x30);  // A3: hi
       return until_held<KILO_ACTIVITY_KEY>(r, 2000);
     }},
    {"the calibration pose", KILO_ACTIVITY_IDLE,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.press(0x90);  // C5
       return r.until([](KeyRig& k) { return k.body.calib && k.mind.requests().calib(); }, 2000);
     }},
    {"limp", KILO_ACTIVITY_LIMP,
     [](KeyRig& r) {
       r.press(0xA2);  // A7: the servos off once he lies still
       return until_held<KILO_ACTIVITY_LIMP>(r, 20000);
     }},
    {"asleep", KILO_ACTIVITY_ASLEEP,
     [](KeyRig& r) {
       r.press(0xA2);  // A7, then nothing
       return until_held<KILO_ACTIVITY_ASLEEP>(r, 60000);
     }},
    {"the board in a stream of its own", KILO_ACTIVITY_STREAM,
     [](KeyRig& r) {
       if (!stand_up(r)) return false;
       r.body.flags |= KILO_TELEMETRY_FLAGS_STREAM;
       return until_held<KILO_ACTIVITY_STREAM>(r, 500);
     }},
};

// What waits for each holder (state/owner.h): a calibration or param change, the loop's card calls, light sleep's
// count, the alive layer. Each must for the holder alone; another that has him besides may add its own.
struct Gates {
  bool change, card, sleep, alive;
};
constexpr Gates kGates[] = {
    /* IDLE          */ {false, false, false, false},
    /* FLASH         */ {false, true, false, false},
    /* UPDATE        */ {false, true, false, false},
    /* LAPTOP        */ {false, false, false, false},
    /* MEASURE       */ {true, true, true, false},
    /* GET_UP        */ {true, true, true, true},
    /* POSTURE_MOVE  */ {true, true, true, true},
    /* WALK          */ {true, true, true, true},
    /* TRICK         */ {true, true, true, false},
    /* IDLE_MOVE     */ {true, true, true, false},
    /* KEY           */ {true, true, true, true},
    /* BEHAVIOUR     */ {true, false, true, false},
    /* BOARD         */ {false, true, false, false},
    /* ASLEEP        */ {false, false, false, false},
    /* LIMP          */ {false, false, false, false},
    /* STREAM        */ {false, false, false, false},
    /* POSTURE_CHECK */ {true, false, false, true},
    /* FROZEN        */ {false, false, false, false},  // (of recordings made when C7 froze him)
    /* MAINTENANCE   */ {false, false, false, false},
};
constexpr int kHolders = sizeof kGates / sizeof kGates[0];

void check_gates(const char* mode, const state::Owner& o) {
  const Gates& g = kGates[o.holder()];
  const bool got[4] = {o.change_refusal() != nullptr, o.card_busy() != nullptr, o.sleep_busy(), o.alive_waits()};
  const bool want[4] = {g.change, g.card, g.sleep, g.alive};
  const uint16_t f = o.flags();
  const bool alone = (f & (f - 1)) == 0;
  for (int i = 0; i < 4; i++)
    CHECKF(alone ? got[i] == want[i] : got[i] || !want[i], "%s (%s): gate %d says %d", mode,
           state::Owner::words(o.holder()), i, (int)got[i]);
}

// Every state the arbiter has (enum activity) is one of the modes above: a new one fails here until a mode reaches it.
void test_every_owner_has_a_mode() {
  for (int h = 0; h < kHolders || std::strcmp(kilo_activity_name((uint8_t)h), "?") != 0; h++) {
    if (h == KILO_ACTIVITY_FROZEN) continue;  // (no such holder now: enum activity keeps it for the recordings that have it)
    bool have = false;
    for (const Mode& m : kModes) have = have || m.holder == h;
    CHECKF(h < kHolders && have, "no mode where %s has the body", kilo_activity_name((uint8_t)h));
  }
}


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
  cfg.light_sleep = true;                   // as on Kilo
  cfg.battery_moves = MindRig::kFreshPack;  // the low-battery mode's 6300 mV is under every move's 7400
  KeyRig r(cfg);
  bool in_mode = m.enter(r);
  CHECKF(in_mode, "%s: the mode not reached", m.name);
  if (!in_mode) return;
  const state::Owner& owner = r.mind.kilo().now.owner;
  CHECKF(owner.holder() == m.holder, "%s: %s has him, not %s", m.name, kilo_activity_name(owner.holder()),
         kilo_activity_name(m.holder));
  if (k == 0) check_gates(m.name, owner);
  const uint8_t mover = owner.mover();
  const size_t asks = r.recs().asks.size();
  auto asked_all = [&r]() {
    uint32_t n = 0;
    for (int w = 0; w < request::kAskers; w++) n += r.mind.requests().asked((request::Asker)w);
    return n;
  };
  const uint32_t asked = asked_all();
  auto refusals = [&r]() { return r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery); };
  const uint32_t signals = refusals();
  const size_t outcomes = r.recs().keys.size();
  // what is under way already, which the key may leave going on
  const bool measuring = r.mind.measure().active(), walking = r.mind.walker().active();
  const bool same_trick = r.mind.player().busy() && std::strcmp(r.mind.player().trick()->name, key.name) == 0;
  const bool same_way = r.mind.intent().active() &&
                        (key.kind == remote::Kind::Righting || r.mind.intent().goal() == (std::strcmp(key.name, "rest") == 0
                                                                                             ? intent::State::Resting
                                                                                             : intent::State::Standing));
  const engine::WalkGoal goal = r.mind.walker().goal();
  r.press(key.command);
  // its outcome: the last recorded once its wish has ended (a trick is made a slice a pass, a walk's
  // stop waited for, the get-up or the stand first ...)
  r.run_ms(20);  // (the EVENT heard)
  for (int i = 0; i < 40000 / 4 && r.mind.remote().busy(); i++) r.pass();
  r.run_ms(100);  // the signal: once a pass after the outcome
  __atomic_fetch_add(&g_keys->cells, 1, __ATOMIC_SEQ_CST);
  const Records recs = r.recs();
  const Records::Key* out = nullptr;  // (a key still on its way before it has its own outcome)
  for (size_t i = outcomes; i < recs.keys.size(); i++)
    if (recs.keys[i].grid == key.grid) out = &recs.keys[i];
  CHECKF(out != nullptr, "%s, %s: no outcome recorded", m.name, key.grid);
  if (out == nullptr) return;
  const bool signalled = refusals() > signals;
  const bool serviced = m.holder == KILO_ACTIVITY_MAINTENANCE;  // only A7 acts then
  const bool no_action = key.kind == remote::Kind::Ignore && !serviced;
  const bool a7 = key.kind == remote::Kind::Posture && std::strcmp(key.name, "rest") == 0;
  const bool a7_stops = m.holder == KILO_ACTIVITY_LAPTOP && a7;  // A7 stops him whoever has him
  const bool c7 = key.kind == remote::Kind::Behaviour && std::strcmp(key.name, "explore") == 0;
  const bool explored = std::strcmp(m.name, "exploring") == 0;
  const bool refusal = out->outcome == KILO_KEY_OUTCOME_REFUSED || signalled;
  // out of the calibration pose no pose of ours is sent before a posture has led him out (the board refuses it)
  if (std::strcmp(m.name, "the calibration pose") == 0)
    CHECKF(r.body.pose_refused == 0, "%s, %s: %u poses the board refused", m.name, key.grid, r.body.pose_refused);
  // every request it led to that was refused says why, and every end of a hold of the body is said as one
  for (size_t i = asks; i < recs.asks.size(); i++) {
    const kilo_rec_request_t& q = recs.asks[i].r;
    CHECKF(q.what == KILO_REQUEST_WHAT_RELEASE ? q.accepted == 1 : q.accepted == 1 || q.reason != KILO_KEY_REASON_NONE,
           "%s, %s: request %u of %u: accepted %u reason %u", m.name, key.grid, q.what, q.asker, q.accepted, q.reason);
  }
  if (serviced) {
    CHECKF(refusal == !a7 && out->reason == (a7 ? KILO_KEY_REASON_NONE : KILO_KEY_REASON_MAINTENANCE) &&
               owner.holder() == KILO_ACTIVITY_MAINTENANCE,
           "%s, %s: outcome %u reason %u", m.name, key.grid, out->outcome, out->reason);
  }
  if (owner.laptop() && !no_action && !a7_stops)
    CHECKF(out->reason == (m.holder == KILO_ACTIVITY_LAPTOP ? KILO_KEY_REASON_LAPTOP : KILO_KEY_REASON_HELD),
           "%s, %s: reason %u", m.name, key.grid, out->reason);
  CHECKF(out->outcome != KILO_KEY_OUTCOME_IGNORED, "%s, %s: silent", m.name, key.grid);
  if (no_action) {
    // (every key stops the self-measurement, C1 too: MEASURE_END says so, and the key itself does nothing)
    CHECKF(out->outcome == KILO_KEY_OUTCOME_NO_ACTION, "%s, %s: outcome %u", m.name, key.grid, out->outcome);
  } else if (refusal) {
    __atomic_fetch_add(&g_keys->refused, 1, __ATOMIC_SEQ_CST);
    CHECKF(signalled, "%s, %s: refused without the refused signal: reason %u", m.name, key.grid, out->reason);
    CHECKF(out->reason != KILO_KEY_REASON_NONE, "%s, %s: refused without a reason", m.name, key.grid);
  } else {
    CHECKF(!owner.laptop() || a7_stops, "%s, %s: it acted while the laptop's side has the body", m.name, key.grid);
    if (a7_stops) CHECKF(asked_all() == asked && r.mind.kilo().now.want.step() == KILO_WANT_STEP_CLEARED, "%s, %s: it asked for something", m.name, key.grid);
    // C7 puts him into the exploring mode from every mode it acts in; exploring, C7 again leaves him in it, and every
    // other key that acts takes him out
    if (c7) CHECKF(r.mind.exploring(), "%s, %s: not exploring after it", m.name, key.grid);
    else if (explored) CHECKF(!r.mind.exploring(), "%s, %s: still exploring", m.name, key.grid);
    __atomic_fetch_add(&g_keys->acted, 1, __ATOMIC_SEQ_CST);
    if (key.kind == remote::Kind::Trick)
      CHECKF(same_trick || (out->outcome == KILO_KEY_OUTCOME_DONE && r.mind.player().busy() &&
                            std::strcmp(r.mind.player().trick()->name, key.name) == 0),
             "%s, %s: a trick key that neither played nor was refused", m.name, key.grid);
    // a key that moved him asked the one request path for it (request/request.h), itself or through
    // what it stopped (C5 in the self-measurement: the measurement's own end STAND): a trick, a walk, a
    // posture, the get-up (not one that left what was under way going on: the same trick, the same way up, a walk
    // whose goal it did not change)
    const engine::WalkGoal& now = r.mind.walker().goal();
    const bool same_walk = walking && r.mind.walker().active() && now.gait == goal.gait &&
                           now.direction == goal.direction && now.speed_mm_s == goal.speed_mm_s && now.steer == goal.steer;
    const bool kept = same_trick || same_way || same_walk;
    const bool walk_key = key.kind == remote::Kind::Gait || key.kind == remote::Kind::Turn || key.kind == remote::Kind::Speed;
    // ... and he ends doing what it asked: a walk key walks, B6 and A7 end standing and resting
    if (walk_key && !measuring)
      CHECKF(r.mind.walker().active(), "%s, %s: a walk key, and no walk", m.name, key.grid);
    // (A7 while a laptop holds him stops what moves him and asks nothing: he stays as he is)
    if (!a7_stops && key.kind == remote::Kind::Posture && (std::strcmp(key.name, "stand") == 0 || std::strcmp(key.name, "rest") == 0)) {
      // the posture goal, or the get-up's own end standing (B6 while the get-up plays: it goes on)
      const bool stand = std::strcmp(key.name, "stand") == 0;
      r.until([](KeyRig& k) { return !k.mind.intent().active(); }, 15000);
      const bool there = r.posture_goal() == (stand ? KILO_POSTURE_STAND : KILO_POSTURE_REST) ||
                         r.mind.estimator().state() == (stand ? intent::State::Standing : intent::State::Resting);
      CHECKF(there, "%s, %s: ends in posture %d, state %d", m.name, key.grid, r.posture_goal(),
             (int)r.mind.estimator().state());
    }
    const bool moved = !kept && !a7_stops && (key.kind == remote::Kind::Trick || key.kind == remote::Kind::Gait ||
                                 key.kind == remote::Kind::Turn || key.kind == remote::Kind::Speed ||
                                 key.kind == remote::Kind::Posture || key.kind == remote::Kind::Righting);
    // ... and what had him before is recorded as released (not a posture move sent elsewhere, nor a walk changed: the
    // same hold goes on)
    if (moved && mover != KILO_ACTIVITY_IDLE && !(key.kind == remote::Kind::Posture && mover == KILO_ACTIVITY_POSTURE_MOVE) &&
        !(walk_key && mover == KILO_ACTIVITY_WALK))
      CHECKF(recs.asked(KILO_REQUEST_WHAT_RELEASE, true, -1, asks) > 0, "%s, %s: %s not released", m.name, key.grid,
             kilo_activity_name(mover));
    if (moved)
      CHECKF(asked_all() > asked, "%s, %s: moved him without a request", m.name, key.grid);
  }
  check_who_had_him(r.records(), owner, m.name);
}

// ---- the wish: a key sets what he should end up doing, the newest wins --------------------------

bool wish_over(KeyRig& k) { return !k.mind.remote().busy() && !k.mind.intent().active(); }

// Out of the calibration pose and out of limp, a walk's key takes him through the checked request path: the
// board's own change is followed on the model first (JUDGED) and only then asked, or the servos come on in REST where
// he lies (HELD) and the planned stand follows; no posture on the way is UNCHECKED, and the walk is granted last.
void test_the_way_out_is_checked() {
  for (bool limp : {false, true}) {
    MindConfig cfg = MindRig::remote_cfg();
    cfg.light_sleep = limp;
    cfg.seed = 7;
    KeyRig r(cfg);
    CHECK(stand_up(r));
    r.press(limp ? 0xA2 : 0x90);  // A7, C5
    CHECK(r.until([](KeyRig& k) { return k.body.calib || k.body.mode == KILO_MODE_LIMP; }, 20000));
    r.run_ms(1000);
    const size_t from = r.recs().asks.size();
    r.press(0x68);  // A4: trot
    CHECK(r.until([](KeyRig& k) { return k.mind.kilo().now.owner.walking(); }, 15000));
    const Records recs = r.recs();
    int way = -1, walk = -1;
    for (size_t i = from; i < recs.asks.size(); i++) {
      const kilo_rec_request_t& q = recs.asks[i].r;
      if (q.what == KILO_REQUEST_WHAT_POSTURE) {
        CHECKF(q.accepted && q.check != KILO_REQUEST_CHECK_UNCHECKED, "%s: %s check %u reason %u",
               limp ? "limp" : "calib", recs.asks[i].name.c_str(), q.check, q.reason);
        if (way < 0 && q.check == (limp ? KILO_REQUEST_CHECK_HELD : KILO_REQUEST_CHECK_JUDGED)) way = (int)i;
      }
      if (q.what == KILO_REQUEST_WHAT_WALK && q.accepted) walk = (int)i;
    }
    CHECKF(way >= 0 && walk > way && r.body.pose_refused == 0, "%s: way %d walk %d, %u poses refused",
           limp ? "limp" : "calib", way, walk, r.body.pose_refused);
  }
}

// A laptop that takes him while he measures himself and asks a posture at once gets that posture: the
// self-measurement is stopped as the laptop takes the body, before the posture is asked, not after it.
void test_the_laptops_posture_after_its_take() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  KeyRig r(cfg);
  bool in = false;
  for (const Mode& m : kModes)
    if (m.holder == KILO_ACTIVITY_MEASURE) in = m.enter(r);
  CHECK(in);
  r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
  CHECK(r.mind.requests().posture(request::Asker::Laptop, "sit", -1, "laptop").accepted);
  CHECK(r.until([](KeyRig& k) { return k.mind.intent().active(); }, 100));
  CHECK(r.until([](KeyRig& k) { return !k.mind.intent().active(); }, 15000));
  CHECKF(r.mind.kilo().now.asked.now().posture == KILO_POSTURE_SIT, "asked %u", r.mind.kilo().now.asked.now().posture);
}

// A laptop that takes him while he walks by a key: the walk is stopped by its quick stop, and the recording says that
// it gave way (RELEASE, REPLACED). A7 stops what the laptop has him do; the laptop still holds him.
void test_a_laptop_stops_a_keys_walk() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  KeyRig r(cfg);
  CHECK(stand_up(r));
  r.press(0xB0);  // C4
  CHECK(r.until([](KeyRig& k) { return k.mind.walker().phase() == engine::WalkPhase::Streaming && !k.mind.remote().busy(); }, 6000));
  r.run_ms(1500);
  const size_t from = r.recs().asks.size();
  r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
  CHECK(r.until([](KeyRig& k) { return !k.mind.walker().active(); }, 4000));
  const Records recs = r.recs();
  bool gave_way = false;
  for (size_t i = from; i < recs.asks.size(); i++)
    gave_way = gave_way || (recs.asks[i].r.what == KILO_REQUEST_WHAT_RELEASE && recs.asks[i].r.reason == KILO_KEY_REASON_REPLACED);
  CHECK(gave_way);

  CHECK(r.mind.requests().posture(request::Asker::Laptop, "sit", -1, "laptop").accepted);
  CHECK(r.until([](KeyRig& k) { return k.mind.player().playing(); }, 4000));
  r.press(0xA2);  // A7
  r.run_ms(200);
  CHECK(!r.mind.intent().active() && r.recs().done("A7") && r.mind.kilo().now.owner.laptop() && r.signals(signals::Signal::Refused) == 0);
  CHECK(r.posture_goal() != KILO_POSTURE_REST && r.mind.kilo().now.want.step() == KILO_WANT_STEP_CLEARED);
  // every other key is refused while it holds him
  r.press(0x02);  // B6
  r.run_ms(100);
  CHECK(r.recs().last("B6", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_LAPTOP));
}

// The guard's lean back over one of the sitting moves: that is stopped, and he leans back once it has ended.
void test_the_lean_back_waits() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  KeyRig r(cfg);
  r.press(0xE0);  // A5
  CHECK(r.until([](KeyRig& k) { return k.mind.alive().sitting() && k.mind.alive().move_playing() && k.mind.player().playing(); }, 60000));
  CHECK(r.mind.requests().lean_back(request::Asker::Guard));
  CHECK(r.mind.alive().moves_of(behaviour::AliveMove::Flinch) == 0);
  CHECK(r.until([](KeyRig& k) { return k.mind.alive().moves_of(behaviour::AliveMove::Flinch) == 1; }, 3000));
}

// Something comes at him fast in the random mode: he braces every time, whatever the tree or one of his own tricks was
// at. Not while a person's trick, the laptop or a tired battery has him: refused, and the record says by what.
void rush(KeyRig& r) {
  r.body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH;
  for (int mm = 1500; mm > 500; mm -= 4) {  // 1 m/s
    r.body.dist_mm = (uint16_t)mm;
    r.run_ms(4);
  }
  r.body.dist_mm = 0;
}

// hidden: the rush asks nothing (his own trick turns the beam meanwhile, so it is not judged; he lies down, where the
// beam meets the floor; or the random mode is off in it); what a startle would be answered then is asked of the request path itself. still: refused, and nothing at all
// may move him meanwhile, whoever asks.
void test_a_rush_startles(const char* during, uint8_t reason, bool (*enter)(KeyRig& r), bool hidden = false, bool still = false) {
  for (uint64_t seed : {3u, 7u, 11u}) {
    MindConfig cfg = MindRig::remote_cfg();
    cfg.seed = seed;
    if (still) cfg.light_sleep = true, cfg.battery_moves = MindRig::kFreshPack;  // as on Kilo
    KeyRig r(cfg);
    r.press(0xE0);  // A5
    const bool in_mode = r.until([](KeyRig& k) { return k.mind.alive().sitting() && !k.mind.intent().active(); }, 10000) && enter(r);
    CHECKF(in_mode, "%s: not reached", during);
    if (!in_mode) return;
    const size_t asks = r.recs().asks.size(), choices = r.recs().choices.size();
    rush(r);
    if (hidden) {
      const Records none = r.recs();
      for (size_t i = asks; i < none.asks.size(); i++)
        CHECKF(none.asks[i].r.asker != KILO_REQUEST_ASKER_STARTLE, "%s: startled", during);
      r.mind.requests().startle(r.mind.runner().root().safety(), false);
    }
    r.run_ms(200);
    const Records recs = r.recs();
    int asked = 0, startles = 0, granted = 0;
    for (size_t i = asks; i < recs.asks.size(); i++) {
      const kilo_rec_request_t& q = recs.asks[i].r;
      granted += q.accepted && q.what != KILO_REQUEST_WHAT_RELEASE;
      if (q.asker != KILO_REQUEST_ASKER_STARTLE || q.what != KILO_REQUEST_WHAT_POSTURE) continue;
      if (asked++ == 0)
        CHECKF(q.accepted == (reason == KILO_KEY_REASON_NONE) && q.reason == reason, "%s: accepted %u reason %u", during,
               q.accepted, q.reason);
    }
    for (size_t i = choices; i < recs.choices.size(); i++) startles += recs.choices[i] == "startle";
    CHECKF(asked > 0 && startles == (reason == KILO_KEY_REASON_NONE && !hidden), "%s: asked %d, startled %d", during, asked, startles);
    if (still)
      CHECKF(granted == 0 && r.mind.kilo().now.owner.mover() == KILO_ACTIVITY_IDLE && !r.mind.player().playing(),
             "%s: %d granted, %s moves him", during, granted, kilo_activity_name(r.mind.kilo().now.owner.mover()));
    if (reason == KILO_KEY_REASON_NONE)
      CHECKF(r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_STAND && !k.mind.intent().active(); }, 6000),
             "%s: he does not stand", during);
    check_who_had_him(r.records(), r.mind.kilo().now.owner, during);
  }
}

// In the random mode the guard has had him sit (something close as he stood): a rush is the lean back he has, and he
// stays sitting. (The mode is begun by its key: the guard's sit starts nothing of the behaviour.)
void test_a_rush_at_him_sat_down() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  KeyRig r(cfg);
  CHECK(stand_up(r));
  r.press(0xE0);  // A5
  CHECK(r.until([](KeyRig& k) { return k.mind.behaviour_active(); }, 2000));
  // (asked as the guard asks it: with a reading the mode's own first choice may have sat him before the guard does)
  r.mind.sit_and_behave();
  CHECK(r.until([](KeyRig& k) { return k.mind.sitting_variant() && k.mind.alive().sitting() && !k.mind.intent().active(); }, 10000));
  r.body.dist_mm = 0;
  r.run_ms(3000);
  const size_t asks = r.recs().asks.size();
  int leans = 0, others = 0;
  for (int i = 0; i < 6 && leans == 0; i++) {  // (his own looks may hide one)
    rush(r);
    r.run_ms(1500);
    const Records recs = r.recs();
    for (size_t k = asks; k < recs.asks.size(); k++) {
      const kilo_rec_request_t& q = recs.asks[k].r;
      if (q.asker != KILO_REQUEST_ASKER_STARTLE || q.what == KILO_REQUEST_WHAT_RELEASE) continue;
      if (q.what == KILO_REQUEST_WHAT_PLAY && q.accepted) leans++;
      else others++;
    }
  }
  CHECKF(leans == 1 && others == 0, "%d leans, %d other startles", leans, others);
  CHECK(r.mind.alive().moves_of(behaviour::AliveMove::Flinch) == 1);
  CHECK(r.until_posture(KILO_POSTURE_SIT) && r.mind.sitting_variant());
}

const Case kRushes[] = {
    {"a rush: the guard has sat him down", test_a_rush_at_him_sat_down},
    {"a rush: he idles", [] { test_a_rush_startles("idling", KILO_KEY_REASON_NONE, [](KeyRig&) { return true; }); }},
    {"a rush: a small move",
     [] {
       test_a_rush_startles("a small move", KILO_KEY_REASON_NONE, [](KeyRig& r) {
         return r.until([](KeyRig& k) { return k.mind.alive().move_playing() && k.mind.player().playing(); }, 60000);
       });
     }},
    {"a rush: his own trick",
     [] {
       test_a_rush_startles("his own trick", KILO_KEY_REASON_NONE, [](KeyRig& r) {
         if (!r.until([](KeyRig& k) { return !k.mind.player().busy(); }, 10000)) return false;
         if (!r.mind.requests().ask(request::Request::play(request::Asker::Idle, test::skill("table"))).accepted) return false;
         return r.until([](KeyRig& k) { return k.mind.kilo().now.sent.at(k.mind.kilo().now.reading.t.tick).pan() < 0; }, 2000);  // (its head is on its way round)
       }, true);
     }},
    {"a rush: a key's trick",
     [] {
       test_a_rush_startles("a key's trick", KILO_KEY_REASON_HELD, [](KeyRig& r) {
         r.press(0x18);  // B3
         return r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.kilo().now.owner.asked_trick(); }, 10000);
       }, true);
     }},
    {"a rush: the laptop has him",
     [] {
       test_a_rush_startles("the laptop", KILO_KEY_REASON_LAPTOP, [](KeyRig& r) {
         r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
         return true;
       });
     }},
    {"a rush: tired",
     [] {
       test_a_rush_startles("tired", KILO_KEY_REASON_HELD, [](KeyRig& r) {
         r.body.mode = KILO_MODE_LOW_BATT;
         return r.until([](KeyRig& k) { return k.mind.runner().root().safety() != nullptr; }, 5000);
       });
     }},
    {"a rush: the pack low",
     [] {
       test_a_rush_startles("the pack low", KILO_KEY_REASON_HELD, [](KeyRig& r) {
         r.body.batt_mv = 6300;  // under what the moves need; the pack at rest follows
         return r.until([](KeyRig& k) { return k.mind.runner().root().safety() != nullptr; }, 40000) &&
                r.until([](KeyRig& k) { return k.mind.kilo().now.owner.mover() == KILO_ACTIVITY_IDLE; }, 30000);
       }, true, true);
     }},
    {"a rush: on his side",
     [] {
       test_a_rush_startles("on his side", KILO_KEY_REASON_HELD, [](KeyRig& r) {
         if (!r.until([](KeyRig& k) { return k.mind.kilo().now.owner.mover() == KILO_ACTIVITY_IDLE; }, 10000)) return false;
         r.body.roll = -89 * 16;
         r.body.mode = KILO_MODE_FALLEN;
         r.body.event(KILO_EVENT_FELL, -1);
         return r.until([](KeyRig& k) { return k.mind.runner().root().safety() != nullptr; }, 3000);
       }, false, true);
     }},
    {"a rush: maintenance",
     [] {
       test_a_rush_startles("maintenance", KILO_KEY_REASON_MAINTENANCE, [](KeyRig& r) {
         maintain(r, 1);
         return r.until([](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 30000);
       }, true, true);
     }},
    {"a rush: asleep",
     [] {
       test_a_rush_startles("asleep", KILO_KEY_REASON_HELD, [](KeyRig& r) {
         r.press(0xA2);  // A7, then nothing
         return until_held<KILO_ACTIVITY_ASLEEP>(r, 60000);
       }, true, true);
     }},
};

// Maintenance from every state: he is laid down by checked moves and ends limp, the holder says so from the first to
// the last, nobody else is granted anything; after it he stays as he is until a key moves him. Not during a flash or
// an update.
void test_maintenance_from(const Mode& m) {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  cfg.light_sleep = true;
  cfg.battery_moves = MindRig::kFreshPack;
  KeyRig r(cfg);
  const bool in_mode = m.enter(r);
  CHECKF(in_mode, "%s: the mode not reached", m.name);
  if (!in_mode) return;
  const state::Owner& o = r.mind.kilo().now.owner;
  kilo_host_maintenance_status_t st = {};
  if (o.linkless()) {
    CHECKF(r.mind.maintenance(1, &st) != nullptr && !o.maintenance(), "%s: maintenance under it", m.name);
    return;
  }
  const bool down = r.mind.kilo().now.sensed.down_words() != nullptr;
  const size_t asks = r.recs().asks.size();
  st = maintain(r, 1);
  CHECK(st.on == 1);
  r.body.flags &= (uint8_t)~KILO_TELEMETRY_FLAGS_STREAM;  // the board's own stream ends some time
  bool held = true;
  for (int i = 0; i < 60000 / 4 && !(o.limp() && o.mover() == KILO_ACTIVITY_IDLE); i++) {
    r.pass();
    held = held && o.holder() == KILO_ACTIVITY_MAINTENANCE;
  }
  st = maintain(r, 2);
  CHECKF(held && st.on == 1 && st.limp == 1 && st.mover == KILO_ACTIVITY_IDLE, "%s: held %d limp %u, %s moves him", m.name,
         (int)held, st.limp, kilo_activity_name(st.mover));
  for (request::Asker who : {request::Asker::Guard, request::Asker::Mind, request::Asker::Behaviour, request::Asker::Laptop})
    CHECKF(!r.mind.requests().posture(who, "stand", -1, "test").accepted &&
               r.mind.requests().last().reason == KILO_KEY_REASON_MAINTENANCE,
           "%s: asker %d, reason %u", m.name, (int)who, r.mind.requests().last().reason);
  const Records recs = r.recs();
  for (size_t i = asks; i < recs.asks.size(); i++) {
    const kilo_rec_request_t& q = recs.asks[i].r;
    CHECKF(!(q.accepted && q.what == KILO_REQUEST_WHAT_WALK), "%s: a walk granted", m.name);
    // (a posture move's own first step from a pose the model has no way from, and the self-measurement's end, are)
    const bool step = q.asker == KILO_REQUEST_ASKER_INTENT || q.asker == KILO_REQUEST_ASKER_MEASURE;
    CHECKF(step || !(q.accepted && q.what == KILO_REQUEST_WHAT_POSTURE && q.check == KILO_REQUEST_CHECK_UNCHECKED),
           "%s: %s unchecked", m.name, recs.asks[i].name.c_str());
  }
  CHECKF(st.why == KILO_KEY_REASON_NONE, "%s: limp, and why not: %u", m.name, st.why);
  st = maintain(r, 0);
  r.run_ms(3000);
  CHECKF(st.on == 0 && o.limp() && !o.maintenance(), "%s: after it: limp %d", m.name, (int)o.limp());
  if (down || o.laptop()) return;
  char why[96];
  const bool may = r.mind.requests().battery_allows("be_standing", why, sizeof why);
  r.press(0x02);  // B6
  if (!may) {  // the battery too low for the move: refused as any named move is, and he stays limp
    CHECKF(r.until([](KeyRig& k) { return k.recs().last("B6", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BATTERY); }, 3000) && o.limp(),
           "%s: B6 not refused for the battery", m.name);
    return;
  }
  CHECKF(r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_STAND && !k.mind.intent().active(); }, 15000),
         "%s: B6 after it does not stand him up", m.name);
  check_who_had_him(r.records(), o, m.name);
}

// LIE_DOWN from every state, as `kilo update` asks it: he is laid down by checked moves, the laptop holding him, and lies
// until he is let go; or it says why he will not. While he does not lie the gate of a flash and an update is shut.
void test_laid_down_from(const Mode& m) {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  cfg.light_sleep = true;
  cfg.battery_moves = MindRig::kFreshPack;
  KeyRig r(cfg);
  const bool in_mode = m.enter(r);
  CHECKF(in_mode, "%s: the mode not reached", m.name);
  if (!in_mode) return;
  const state::Owner& o = r.mind.kilo().now.owner;
  if (o.linkless()) return;  // (net/host_server.cpp answers it: test_flash.cpp)
  const bool down = r.mind.kilo().now.sensed.down(), was = r.mind.lying().lies();
  const bool lay = m.holder == KILO_ACTIVITY_LIMP || m.holder == KILO_ACTIVITY_ASLEEP || m.holder == KILO_ACTIVITY_MAINTENANCE || std::strcmp(m.name, "lying") == 0;
  CHECKF(was == lay && (r.mind.lie_down(false).lying == KILO_LIES_YES) == lay, "%s: lying %d", m.name, (int)was);
  r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
  r.body.flags &= (uint8_t)~KILO_TELEMETRY_FLAGS_STREAM;  // the board's own stream ends some time
  const size_t asks = r.recs().asks.size();
  kilo_host_lying_t st = r.mind.lie_down(true);
  CHECKF((st.lying == KILO_LIES_YES) == lay, "%s: lying %u as it is asked", m.name, st.lying);
  if (lay) CHECKF(r.recs().asks.size() == asks, "%s: lying already, asked for again", m.name);
  bool gate = true;
  for (int i = 0; i < 60000 / 4 && st.lying == KILO_LIES_NO && st.why == KILO_KEY_REASON_NONE; i++) {
    r.pass();
    st = r.mind.lie_down(false);
    gate = gate && (st.lying == KILO_LIES_YES) == r.mind.lying().lies() && (st.lying == KILO_LIES_NO || (o.mover() == KILO_ACTIVITY_IDLE && r.mind.change_refusal() == nullptr));
  }
  CHECKF(gate, "%s: the gate opened too soon", m.name);
  if (down) {
    CHECKF(st.lying == KILO_LIES_YES || st.why == KILO_KEY_REASON_FALLEN, "%s: lying %u, why %u", m.name, st.lying, st.why);
    return;
  }
  CHECKF(st.lying == KILO_LIES_YES && st.why == KILO_KEY_REASON_NONE, "%s: lying %u, why %u, %s moves him", m.name, st.lying, st.why, kilo_activity_name(st.mover));
  const Records recs = r.recs();
  for (size_t i = asks; i < recs.asks.size(); i++) {
    const kilo_rec_request_t& q = recs.asks[i].r;
    const bool step = q.asker == KILO_REQUEST_ASKER_INTENT || q.asker == KILO_REQUEST_ASKER_MEASURE;
    CHECKF(step || !(q.accepted && q.what == KILO_REQUEST_WHAT_POSTURE && q.check == KILO_REQUEST_CHECK_UNCHECKED),
           "%s: %s unchecked", m.name, recs.asks[i].name.c_str());
  }
  for (int i = 0; i < 3000 / 4 && st.lying == KILO_LIES_YES; i++) r.pass(), st = r.mind.lie_down(false);
  CHECKF(st.lying == KILO_LIES_YES, "%s: up again, held", m.name);
}

// The mind as a laptop's client has it, with a card a kernel can be written to.
struct ServedRig : MindRig {
  FakeRandom random;
  FakeStore store;
  std::vector<uint8_t> room = std::vector<uint8_t>(1u << 16);
  KernelUpdater updater{room.data(), (uint32_t)room.size(), store, body.clock, log};
  FakeConn* laptop = nullptr;
  uint8_t seq = 0;
  uint8_t seems = KILO_MODE_STREAM;  // else: the mode the board says from now on, whatever plays
  ServedRig() : MindRig(remote_cfg(), true) {
    use_test_keys(mind.host(), random);
    mind.host().attach_updater(updater);
  }
  void pass() override {
    if (seems != KILO_MODE_STREAM) body.mode = seems;
    MindRig::pass();
  }
  // The answer to a command: a frame of the type, or its RESULT.
  HostFrame ask(uint8_t type, const void* p, uint32_t n) {
    laptop->send(type, ++seq, p, n);
    for (int i = 0; i < 5; i++) {
      pass();
      for (const HostFrame& f : laptop->take())
        if (f.seq == seq && (f.type == KILO_HOST_MSG_RESULT || f.type == KILO_HOST_MSG_LYING)) return f;
    }
    CHECKF(false, "no answer to %s", kilo_host_msg_name(type));
    return {};
  }
  bool lies(uint8_t mode) { return ask(KILO_HOST_MSG_LIE_DOWN, &mode, 1).payload[0] == KILO_LIES_YES; }
  uint8_t begin_update(uint8_t flags = 0) {
    const kilo_host_update_begin_t b = {100, 0, flags};
    return ask(KILO_HOST_MSG_UPDATE_BEGIN, &b, sizeof b).payload[1];
  }
};

// The board says REST, or LIMP, while the play that lays him down still goes: he does not lie yet, by LIE_DOWN and by an
// update alike; and the first time LIE_DOWN says he lies an update begins, asked for at once. An idle move under him as he
// stands is no other case.
void test_lying_is_one_answer() {
  for (const uint8_t seems : {KILO_MODE_IDLE, KILO_MODE_LIMP}) {
    ServedRig r;
    r.start();
    r.body.support = 0xF;
    r.key(0x02, 200);  // B6
    CHECK(r.until_posture(KILO_POSTURE_STAND));
    for (int i = 0; i < 10000 && !r.mind.alive().move_playing(); i++) r.pass();
    CHECK(r.mind.alive().move_playing());
    r.laptop = &connect_client(r.listener, 0, [&r] { r.pass(); });
    const uint8_t take[2] = {1, 0};
    CHECK(r.ask(KILO_HOST_MSG_CONTROL, take, 2).payload[1] == KILO_HOST_RESULT_CODE_OK);
    CHECK(!r.lies(2) && r.begin_update() == KILO_HOST_RESULT_CODE_NOT_LYING);
    r.lies(1);
    const state::Owner& o = r.mind.kilo().now.owner;
    for (int i = 0; i < 3000 && !(o.posing_to(KILO_POSTURE_REST) && r.mind.player().playing()); i++) r.pass();
    r.run_ms(200);
    // the window: the board already says it, the play has not ended
    CHECK(r.mind.player().playing());
    r.seems = seems;
    r.body.support = 0;
    for (int i = 0; i < 20 && (seems == KILO_MODE_LIMP ? !o.limp() : r.mind.kilo().now.reading.t.mode != seems); i++) r.pass();
    CHECKF(o.mover() != KILO_ACTIVITY_IDLE, "mode %u: no window", seems);
    CHECKF(!r.mind.lying().lies() && r.mind.change_refusal() != nullptr, "mode %u: lying while a move has him", seems);
    bool lies = false;
    for (int i = 0; i < 6000 && !lies; i++) {
      const bool had = o.mover() != KILO_ACTIVITY_IDLE;
      lies = r.lies(2);
      if (lies) CHECKF(r.begin_update() == KILO_HOST_RESULT_CODE_OK, "mode %u: he lies, and an update is refused", seems);
      else if (had && i % 50 == 0) CHECKF(r.begin_update() == KILO_HOST_RESULT_CODE_NOT_LYING || o.mover() == KILO_ACTIVITY_IDLE, "mode %u: begun while a move has him", seems);
    }
    CHECKF(lies && r.updater.receiving(), "mode %u: he never lay", seems);
  }
}

// No board heard: whether he lies is not known, and what is known is said. Never heard, or lost as he lay, an update begins (so
// would the flash that mends it); lost while he was up it does not, unless it is asked for as he is.
void test_lying_with_no_board() {
  struct Case {
    const char* name;
    uint8_t want;
  };
  for (const Case& c : {Case{"never heard", KILO_LIES_NOT_HEARD}, Case{"lost lying", KILO_LIES_LOST_LYING}, Case{"lost up", KILO_LIES_LOST_UP}}) {
    ServedRig r;
    if (c.want == KILO_LIES_NOT_HEARD) {
      r.body.telemetry_on = false;
      r.body.drop_hellos = 1 << 30;
      r.mind.start();
      r.run_ms(3000);
    } else {
      r.start();
      r.body.support = 0xF;
      r.key(0x02, 200);  // B6
      CHECK(r.until_posture(KILO_POSTURE_STAND));
      if (c.want == KILO_LIES_LOST_LYING) {
        r.key(0xA2, 200);  // A7
        CHECK(r.until_posture(KILO_POSTURE_REST));
        r.body.support = 0;
      }
      r.run_ms(3000);
    }
    r.laptop = &connect_client(r.listener, 0, [&r] { r.pass(); });
    const uint8_t take[2] = {1, 0}, down = 1;
    CHECK(r.ask(KILO_HOST_MSG_CONTROL, take, 2).payload[1] == KILO_HOST_RESULT_CODE_OK);
    if (c.want != KILO_LIES_NOT_HEARD) {
      for (int i = 0; i < 5000 && r.mind.kilo().now.owner.mover() != KILO_ACTIVITY_IDLE; i++) r.pass();
      CHECKF(r.mind.lying().lies() == (c.want == KILO_LIES_LOST_LYING), "%s: before it", c.name);
      r.body.telemetry_on = false;
      r.run_ms(KILO_BODY_LOST_MS + 100);
    }
    const size_t asks = r.recs().asks.size();
    const HostFrame said = r.ask(KILO_HOST_MSG_LIE_DOWN, &down, 1);
    const auto& says = said.payload;
    const bool up = c.want == KILO_LIES_LOST_UP;
    CHECKF(says[0] == c.want && says[3] == (up ? KILO_KEY_REASON_NO_BODY : KILO_KEY_REASON_NONE), "%s: lying %u, why %u", c.name, says[0], says[3]);
    CHECKF(r.recs().asks.size() == asks, "%s: asked of a board that does not hear", c.name);
    CHECKF(r.begin_update() == (up ? KILO_HOST_RESULT_CODE_NOT_LYING : KILO_HOST_RESULT_CODE_OK), "%s: an update", c.name);
    CHECKF(!up || r.begin_update(KILO_UPDATE_FLAGS_AS_HE_IS) == KILO_HOST_RESULT_CODE_OK, "%s: as he is", c.name);
  }
}

// The line closed: whether he is limp is what the last reading said, in every answer that has it.
void test_limp_with_the_line_closed() {
  for (const bool limp : {false, true}) {
    ServedRig r;
    r.start();
    r.body.support = 0xF;
    r.key(0x02, 200);  // B6
    CHECK(r.until_posture(KILO_POSTURE_STAND));
    if (limp) CHECK(r.mind.requests().posture(request::Asker::Laptop, "limp", -1, "test").accepted);
    r.run_ms(3000);
    r.body.serial.failed = true;
    r.run_ms(KILO_BODY_LOST_MS + 100);
    kilo_host_maintenance_status_t st = {};
    CHECK(!r.mind.link().connected() && r.mind.maintenance(2, &st) == nullptr);
    const kilo_host_lying_t l = r.mind.lie_down(false);
    CHECKF((l.limp != 0) == limp && (st.limp != 0) == limp, "limp %d: LYING %u, MAINTENANCE_STATUS %u", (int)limp, l.limp, st.limp);
  }
}

// Stopped by A7 on the way down while a laptop holds him, it says so; asked again, he goes on down.
void test_a7_as_he_is_laid_down() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  KeyRig r(cfg);
  CHECK(stand_up(r));
  r.mind.requests().mode(KILO_ACTIVITY_LAPTOP, true);
  r.mind.lie_down(true);
  CHECK(r.until([](KeyRig& k) { return k.mind.player().playing(); }, 4000));
  r.press(0xA2);
  r.run_ms(5000);
  kilo_host_lying_t st = r.mind.lie_down(false);
  CHECKF(st.lying == KILO_LIES_NO && st.why == KILO_KEY_REASON_STOPPED && !r.mind.lying().lies() && !r.mind.intent().active(), "lying %u, why %u", st.lying, st.why);
  r.mind.lie_down(true);
  CHECK(r.until([](KeyRig& k) { return k.mind.lying().lies(); }, 10000));
}

// A7 on the way down in maintenance stops him as he is; asked again, or A7 again, he is laid down.
void test_a7_in_maintenance() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  cfg.light_sleep = true;
  KeyRig r(cfg);
  CHECK(stand_up(r));
  maintain(r, 1);
  CHECK(r.until([](KeyRig& k) { return k.mind.player().playing(); }, 4000));
  r.press(0xA2);
  r.run_ms(10000);
  const state::Owner& o = r.mind.kilo().now.owner;
  CHECK(o.maintenance() && !o.limp() && !r.mind.intent().active() && r.recs().done("A7"));
  kilo_host_maintenance_status_t st = maintain(r, 2);
  CHECKF(st.on == 1 && st.limp == 0 && st.why == KILO_KEY_REASON_STOPPED, "stopped by A7: why %u", st.why);
  st = maintain(r, 1);
  CHECKF(st.why == KILO_KEY_REASON_NONE, "asked again: why %u", st.why);
  CHECK(r.until([](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 30000));
  // stopped again, A7 lays him down as well
  maintain(r, 0);
  CHECK(stand_up(r));
  maintain(r, 1);
  CHECK(r.until([](KeyRig& k) { return k.mind.player().playing(); }, 4000));
  r.press(0xA2);
  r.run_ms(3000);
  CHECK(maintain(r, 2).why == KILO_KEY_REASON_STOPPED);
  r.press(0xA2);
  CHECK(r.until([](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 30000));
  CHECK(maintain(r, 2).why == KILO_KEY_REASON_NONE);
}

// Left lying on his side, nobody having moved him: he stays limp where he lies, long past the time his own get-up
// waits. asks_once: not started, his own get-up is asked and refused once.
void check_he_stays_lying(KeyRig& r, int asks_once) {
  const state::Owner& o = r.mind.kilo().now.owner;
  const size_t asks = r.recs().asks.size();
  bool limp = true;
  for (uint32_t i = 0; i < (kSpec.loops.righting.boot_ms + 10 * kSpec.loops.righting.lie_ms + 60000) / 4; i++) {
    r.pass();
    limp = limp && o.limp() && o.mover() == KILO_ACTIVITY_IDLE;
  }
  const Records recs = r.recs();
  int refused = 0, granted = 0;
  for (size_t i = asks; i < recs.asks.size(); i++) {
    const kilo_rec_request_t& q = recs.asks[i].r;
    granted += q.accepted && q.what != KILO_REQUEST_WHAT_RELEASE;
    refused += !q.accepted && q.asker == KILO_REQUEST_ASKER_MIND && q.reason == KILO_KEY_REASON_LEFT_LYING;
  }
  CHECKF(limp && refused == asks_once && granted == 0, "limp all along %d, refused %d, granted %d", (int)limp, refused, granted);
}

bool getting_up(KeyRig& k) { return k.mind.kilo().now.owner.getting_up(); }

// Switched on, or started again in maintenance by a dip of his supply, while he lies on his side: he stays as he lies
// until a person moves him: B1, B6 or the laptop's stand gets him up, and A5, the random mode, lets him get up himself.
void test_he_stays_lying_after_a_start() {
  struct By {
    const char* name;
    void (*ask)(KeyRig& r);
    int asker;  // whose the get-up is then
  };
  const By kBy[] = {
      {"B1", [](KeyRig& r) { r.press(0x4A); }, KILO_REQUEST_ASKER_KEY},
      {"B6", [](KeyRig& r) { r.press(0x02); }, KILO_REQUEST_ASKER_KEY},
      {"the laptop", [](KeyRig& r) { r.mind.requests().get_up(request::Asker::Laptop, "test"); }, KILO_REQUEST_ASKER_LAPTOP},
      {"A5", [](KeyRig& r) { r.press(0xE0); }, KILO_REQUEST_ASKER_MIND},
  };
  for (const By& by : kBy) {
    MindConfig cfg = MindRig::remote_cfg();
    cfg.seed = 7;
    cfg.light_sleep = true;
    cfg.battery_moves = MindRig::kFreshPack;
    KeyRig r(cfg);
    r.body.follow_model = false;
    r.body.posture_model = false;
    r.body.mode = KILO_MODE_LIMP;
    r.body.roll = -89 * 16;
    CHECK(r.until([](KeyRig& k) { return k.mind.estimator().state() == intent::State::OnRightSide; }, 3000));
    check_he_stays_lying(r, 1);
    // laid down limp by the laptop he is not moved: still not started
    r.mind.requests().posture(request::Asker::Laptop, "limp", -1, "test");
    r.run_ms(5 * kSpec.loops.righting.lie_ms);
    CHECKF(!r.mind.kilo().now.owner.started() && !getting_up(r), "%s: moved by a limp", by.name);
    by.ask(r);
    CHECKF(r.until(getting_up, 3 * kSpec.loops.righting.lie_ms), "%s: he stays lying", by.name);
    CHECKF(r.mind.kilo().now.owner.started() && r.mind.kilo().now.owner.asker() == by.asker, "%s: by %u", by.name,
           r.mind.kilo().now.owner.asker());
  }
}

// Maintenance over while he lies on his side: he was put down so and has not fallen, so he stays until a key asks. He is
// started all the same: once he has been up, his next fall is followed by his own get-up.
void test_he_stays_lying_after_maintenance() {
  MindConfig cfg = MindRig::remote_cfg();
  cfg.seed = 7;
  cfg.light_sleep = true;
  cfg.battery_moves = MindRig::kFreshPack;
  KeyRig r(cfg);
  CHECK(on_his_side(r));
  CHECK(maintain(r, 1).why == KILO_KEY_REASON_NONE);
  const state::Owner& o = r.mind.kilo().now.owner;
  CHECK(r.until([](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 30000));
  r.run_ms(kSpec.loops.righting.boot_ms + 2 * kSpec.loops.righting.lie_ms);  // the first minute after a start is no reason
  maintain(r, 0);
  CHECK(o.started());
  check_he_stays_lying(r, 0);
  r.press(0x4A);  // B1
  CHECK(r.until(getting_up, 5000));
  CHECK(r.until([](KeyRig& k) { return !getting_up(k) && !k.mind.kilo().now.sensed.down(); }, 30000));
  CHECK(on_his_side(r));  // up, he falls
  CHECK(r.until(getting_up, 30000) && o.asker() == KILO_REQUEST_ASKER_MIND);
}

// Up and about, then limp by a key (A7) or held in the calibration pose (C5), a person turns him onto his side: he has not
// fallen, so he stays as he is laid, his own get-up asked and refused once. A5 lets him get up by himself there as after a
// start; once he has been up, a fall is a fall again.
void test_he_stays_as_a_hand_turns_him() {
  for (const bool calib : {false, true}) {
    MindConfig cfg = MindRig::remote_cfg();
    cfg.seed = 7;
    cfg.light_sleep = true;
    cfg.battery_moves = MindRig::kFreshPack;
    KeyRig r(cfg);
    CHECK(stand_up(r));
    const state::Now& he = r.mind.kilo().now;
    r.press(calib ? 0x90 : 0xA2);
    CHECK(r.until(calib ? [](KeyRig& k) { return k.mind.kilo().now.reading.t.mode == KILO_MODE_CALIB; }
                        : [](KeyRig& k) { return k.mind.kilo().now.owner.limp(); }, 60000));
    r.run_ms(kSpec.loops.righting.boot_ms);
    r.body.follow_model = r.body.posture_model = false;
    r.body.roll = -89 * 16;
    CHECK(r.until([](KeyRig& k) { return k.mind.estimator().state() == intent::State::OnRightSide; }, 3000));
    CHECK(he.owner.started() && he.sensed.down() && !he.sensed.fell);
    const size_t asks = r.recs().asks.size();
    bool still = true;
    for (int i = 0; i < 10 * kSpec.loops.righting.lie_ms / 4; i++) r.pass(), still = still && he.owner.mover() == KILO_ACTIVITY_IDLE;
    const Records recs = r.recs();
    int refused = 0, granted = 0;
    for (size_t i = asks; i < recs.asks.size(); i++) {
      const kilo_rec_request_t& q = recs.asks[i].r;
      granted += q.accepted && q.what != KILO_REQUEST_WHAT_RELEASE;
      refused += !q.accepted && q.asker == KILO_REQUEST_ASKER_MIND && q.reason == KILO_KEY_REASON_LEFT_LYING;
    }
    CHECKF(still && refused == 1 && granted == 0, "calibration %d: still %d, refused %d, granted %d", calib, still, refused, granted);
    if (calib) continue;  // (out of it by a posture key)
    r.rises = true;
    r.press(0xE0);
    CHECKF(r.until(getting_up, 3 * kSpec.loops.righting.lie_ms) && he.owner.asker() == KILO_REQUEST_ASKER_MIND, "A5: he stays lying");
    CHECK(r.until([](KeyRig& k) { return !getting_up(k) && !k.mind.kilo().now.sensed.down(); }, 30000));
    r.press(0x02);  // B6: the random mode off
    r.body.follow_model = r.body.posture_model = true;
    CHECK(r.until([](KeyRig& k) {
      const state::Now& n = k.mind.kilo().now;
      return n.owner.holder() == KILO_ACTIVITY_IDLE && n.sensed.is() == intent::State::Standing && !k.mind.remote().busy();
    }, 60000));
    CHECK(on_his_side(r) && he.sensed.fell);
    CHECK(r.until(getting_up, 30000) && he.owner.asker() == KILO_REQUEST_ASKER_MIND);
  }
}

// Every trick key as he sits and as he rests: those that begin standing only (the rear-up, come here) stand him up first by
// the planned stand, the others play from where he is; none is refused, whatever is expected of it.
void test_the_tricks_that_begin_standing() {
  for (const char* from : {"sit", "rest"})
    for (const remote::Key& k : remote::kKeyTable) {
      if (k.kind != remote::Kind::Trick) continue;
      const uint8_t at = from[0] == 's' ? KILO_POSTURE_SIT : KILO_POSTURE_REST;
      MindConfig cfg = MindRig::remote_cfg();
      cfg.seed = 7;
      KeyRig r(cfg);
      CHECK(stand_up(r));
      r.mind.requests().posture(request::Asker::Key, from, -1, "test");
      CHECK(r.until([](KeyRig& q) { return q.posture_goal() != KILO_POSTURE_STAND && q.posture_goal() >= 0 && !q.mind.intent().active(); }, 9000));
      CHECKF(r.posture_goal() == at, "%s", from);
      const size_t stood = r.recs().played("be_standing");
      r.press(k.command);
      for (uint32_t t = 0; t < 12000 && r.recs().played(k.name) == 0; t += 400) r.run_ms(400);
      const bool first = !engine::Maker::starts_from(k.name, at);
      const Records recs = r.recs();
      CHECKF(recs.played(k.name) == 1 && recs.done(k.grid) && recs.played("be_standing") == stood + (first ? 1 : 0) &&
                 recs.wished(k.grid, KILO_WANT_STEP_STANDING_UP) == first,
             "%s (%s) as he does %s: played %zu, stood up %zu times", k.grid, k.name, from, recs.played(k.name), recs.played("be_standing") - stood);
      CHECK(first == (std::strcmp(k.name, "rear_up") == 0 || std::strcmp(k.name, "come_here") == 0));
    }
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
    const Records recs = r.recs();
    CHECK(recs.last("A2", KILO_KEY_OUTCOME_REPLACED) && recs.last("B2", KILO_KEY_OUTCOME_DONE) &&
          recs.played("scratch") == 0);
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
    const Records recs = r.recs();
    CHECK(recs.last("A3", KILO_KEY_OUTCOME_REPLACED) && recs.last("B3", KILO_KEY_OUTCOME_REPLACED) &&
          recs.last("C3", KILO_KEY_OUTCOME_DONE) && recs.played("hi") == 0 && recs.played("table") == 0);
    CHECK(std::strcmp(r.mind.player().trick()->name, "handshake") == 0);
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
    r.run_ms(500);
    const Records recs = r.recs();
    CHECKF(recs.key(nullptr, KILO_KEY_OUTCOME_REPLACED) == 4 && recs.key(nullptr, KILO_KEY_OUTCOME_DROPPED) == 0,
           "%zu replaced", recs.key(nullptr, KILO_KEY_OUTCOME_REPLACED));
    CHECK(recs.last("B2", KILO_KEY_OUTCOME_DONE) && recs.played("kick") == 1);
    for (const char* other : {"hi", "table", "handshake", "scratch"}) CHECKF(recs.played(other) == 0, "%s", other);
  }
  {  // the same key again while it is on its way: the first goes on, one hi
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x30);
    r.run_ms(8);
    r.press(0x30);
    CHECK(r.until(wish_over, 15000));
    r.run_ms(500);
    CHECK(r.recs().key("A3", KILO_KEY_OUTCOME_REFUSED) == 0 && r.recs().done("A3") && r.recs().played("hi") == 1);
  }
  {  // a trick playing: another trick's key ends it the safe way, then plays; recorded as replaced, not FAILED
    KeyRig r(rig());
    CHECK(stand_up(r));
    r.press(0x18);  // B3 table
    CHECK(r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.kilo().now.owner.asked_trick(); }, 10000));
    r.run_ms(500);
    r.press(0x30);  // A3 hi
    CHECK(r.until([](KeyRig& k) { return k.mind.player().playing() && k.mind.player().trick() != nullptr &&
                                         std::strcmp(k.mind.player().trick()->name, "table") != 0; }, 15000));
    const tricks::PlayResult& was = r.mind.player().previous();
    CHECKF(was.state == tricks::PlayState::Done && was.reason == tricks::kStopped &&
               was.stop_cause == KILO_STOP_CAUSE_REPLACED && !was.off_balance,
           "state %d reason %d cause %d", (int)was.state, (int)was.reason, (int)was.stop_cause);
    CHECK(r.recs().done("A3") && std::strcmp(r.mind.player().trick()->name, "hi") == 0);
  }
  {  // resting: a walk key stands first (the planned stand), then walks
    KeyRig r(rig());
    r.press(0xA2);  // A7
    CHECK(r.until([](KeyRig& k) { return k.posture_goal() == KILO_POSTURE_REST && !k.mind.intent().active(); }, 8000));
    r.press(0xB0);  // C4
    CHECK(r.until([](KeyRig& k) { return k.mind.walker().active() && !k.mind.remote().busy(); }, 20000));
    CHECK(r.recs().wished("C4", KILO_WANT_STEP_STANDING_UP) && r.recs().done("C4"));
    CHECK(std::strcmp(r.mind.walker().goal().gait->name, "walk") == 0 &&
          r.mind.walker().goal().direction == engine::Direction::Forward);
  }
  {  // on his side: the get-up first, then the trick; a key pressed meanwhile replaces it, the get-up goes on
    KeyRig r(rig());
    CHECK(on_his_side(r));
    r.press(0x30);  // A3 hi: the get-up first
    CHECK(r.until([](KeyRig& k) { return k.mind.kilo().now.owner.getting_up(); }, 8000));
    CHECK(r.mind.kilo().now.want.step() == KILO_WANT_STEP_GETTING_UP);
    r.press(0x38);  // B2 kick, while he gets up
    CHECK(r.mind.kilo().now.owner.getting_up());
    CHECK(r.until(wish_over, 40000));
    CHECK(r.recs().last("A3", KILO_KEY_OUTCOME_REPLACED) && r.recs().last("B2", KILO_KEY_OUTCOME_DONE));
    CHECK(r.signals(signals::Signal::Refused) + r.signals(signals::Signal::RefusedBattery) == 0 &&
          r.signals(signals::Signal::Done) == 0);
  }
}

// ---- the battery of a named move: one rule, whoever asks ------------------------------------

uint16_t key_code(const char* grid) {
  for (int k = 0; k < remote::kKeys; k++)
    if (std::strcmp(remote::kKeyTable[k].grid, grid) == 0) return remote::kKeyTable[k].command;
  return 0;
}

// The last PACK_REFUSAL is of `move`, at `mv` at rest, for what the table the mind judges by says it needs.
bool pack_refused(MindRig& r, const char* move, uint16_t mv) {
  uint16_t plays = 0;
  const uint16_t need = r.mind.requests().move_min_mv(move, &plays);
  const auto all_of = all<kilo_rec_pack_refusal_t>(r.records(), KILO_WALK_RECORD_PACK_REFUSAL);
  if (all_of.empty()) return false;
  const auto& last = all_of.back();
  return last.text[0] == move && last.v.mv == mv && last.v.at_rest == 1 && last.v.need_mv == need && last.v.plays == plays;
}

std::string last_run(MindRig& r) {
  const record::Run* x = r.mind.recorder().find(r.mind.recorder().runs_total());
  return x != nullptr ? std::string(x->text, x->text_len) : std::string("-");
}

// Every named move is judged by the one rule (Requests::battery_allows), whoever asks: a key (A3's hi, A1's
// rear-up, a walk, a posture), the laptop (its TRICK, through the remote: judged once), the behaviour tree (Body::play), the
// idle layer (the maker's Asker::Idle), the get-up (test_intent.cpp). Under the move's limit at rest each
// is refused with the same reason and numbers (PACK_REFUSAL) and a REFUSED trick run; the keys' and the
// laptop's refusal flashes the battery's signal, the behaviour's and the idle layer's none. At the limit each
// starts. On USB power the battery passes every move (a key is refused for USB power by the remote itself).
void test_battery_judges_every_asker() {
  MindConfig cfg = MindRig::remote_cfg();
  static const power::MoveLimit kStands = {"be_standing", 5000, 1, tricks::move_design("be_standing")};
  cfg.battery_moves = power::MoveTable{&kStands, 1, 7400};  // (he has to stand for the rest)
  MindRig r(cfg);
  uint16_t hi_need = r.mind.requests().move_min_mv("hi"), rear_need = r.mind.requests().move_min_mv("rear_up");
  uint16_t wash_need = r.mind.requests().move_min_mv("wash_face");
  uint16_t low = hi_need < rear_need ? hi_need : rear_need;
  if (wash_need < low) low = wash_need;
  low = (uint16_t)(low - 100);
  r.body.batt_mv = low;  // from the start: the battery at rest is this
  r.start();
  r.key(0x02, 3000);  // B6: stand
  CHECKF(r.posture_goal() == KILO_POSTURE_STAND, "posture %d", r.posture_goal());
  auto signals = [&]() { return r.signals(signals::Signal::RefusedBattery); };

  // a walk, by its gait (B4's crawl), and the way to sitting; lying down is never refused
  {
    const uint32_t before = signals();
    r.key(0x98, 1000);
    const Records recs = r.recs();
    CHECK(signals() == before + 1 && r.signals(signals::Signal::Refused) == 0);  // (the orange one, as a trick key's)
    CHECK(!r.mind.walker().active() && recs.last("B4", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BATTERY) &&
          recs.asked(KILO_REQUEST_WHAT_WALK, false, KILO_KEY_REASON_BATTERY) == 1);
    const auto pack = all<kilo_rec_pack_refusal_t>(r.records(), KILO_WALK_RECORD_PACK_REFUSAL);  // what it needed, what there was
    CHECK(!pack.empty() && pack.back().v.mv < pack.back().v.need_mv && pack.back().v.need_mv == r.mind.requests().move_min_mv("crawl"));
    const request::Answer sit = r.mind.requests().posture(request::Asker::Laptop, "sit", -1, "test");
    CHECK(!sit.accepted && sit.reason == KILO_KEY_REASON_BATTERY);
    CHECK(r.mind.requests().posture(request::Asker::Laptop, "rest", -1, "test").accepted);
    r.run_ms(5000);
    r.key(0x02, 5000);
  }
  // a key: A3's hi and A1's rear-up
  uint32_t sig0 = signals();
  uint32_t runs0 = r.mind.recorder().runs_total();
  size_t poses = r.body.count(KILO_MSG_POSE);
  r.key(key_code("A3"), 200);
  CHECK(r.recs().last("A3", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BATTERY) && pack_refused(r, "hi", low));
  CHECKF(r.mind.recorder().runs_total() == runs0 + 1 && last_run(r) == "trick=hi end=REFUSED", "%s",
         last_run(r).c_str());
  r.run_ms(500);
  CHECK(signals() == sig0 + 1 && r.body.count(KILO_MSG_POSE) == poses);
  r.key(key_code("A1"), 200);
  CHECK(r.recs().last("A1", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_BATTERY) && pack_refused(r, "rear_up", low));
  CHECK(r.mind.recorder().runs_total() == runs0 + 2 && last_run(r) == "trick=rear_up end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 2);

  // the laptop's TRICK: through the remote, judged once (one REFUSED run)
  CHECK(r.mind.laptop_trick("hi") == nullptr);
  r.run_ms(200);
  CHECK(r.recs().refused(KILO_REQUEST_ASKER_LAPTOP, KILO_KEY_REASON_BATTERY, "hi") == 1 && pack_refused(r, "hi", low));
  CHECK(r.mind.recorder().runs_total() == runs0 + 3 && last_run(r) == "trick=hi end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 3);

  // the behaviour tree: its play fails (the status it has), for the same reason, no signal
  behaviour::BodyIface& b = r.mind.behaviour_body();
  CHECK(b.play("hi") == 0);
  CHECK(r.recs().refused(KILO_REQUEST_ASKER_BEHAVIOUR, KILO_KEY_REASON_BATTERY, "hi") == 1);
  CHECK(r.mind.recorder().runs_total() == runs0 + 4 && last_run(r) == "trick=hi end=REFUSED");
  // the idle layer's ask (behaviour/alive.cpp play_trick; test_random_mode_on_a_low_battery: the layer's own)
  engine::MakeAsk a;
  a.name = "wash_face";
  a.from = KILO_POSTURE_STAND;
  a.count = 2;
  uint32_t t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) == engine::PlanState::Failed && r.mind.maker().reason(t) == KILO_KEY_REASON_BATTERY);
  CHECK(pack_refused(r, "wash_face", low));
  r.mind.maker().release(t);
  CHECK(r.mind.recorder().runs_total() == runs0 + 5 && last_run(r) == "trick=wash_face end=REFUSED");
  r.run_ms(500);
  CHECK(signals() == sig0 + 3);  // neither the behaviour's nor the idle layer's flashes

  // at the limit: each starts
  uint16_t at = hi_need > rear_need ? hi_need : rear_need;
  r.body.batt_mv = wash_need > at ? wash_need : at;
  r.run_ms(200);
  t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed);
  r.mind.maker().release(t);
  uint32_t h = b.play("hi");
  behaviour::Status st = h != 0 ? behaviour::Status::Running : behaviour::Status::Failure;
  for (int i = 0; i < 20000 && st == behaviour::Status::Running; i++) {
    r.pass();
    st = b.play_status(h);
  }
  CHECKF(h != 0 && st == behaviour::Status::Success, "the behaviour's hi: %d", (int)st);
  auto playing = [&](const char* name) {
    return r.mind.player().playing() && std::strcmp(r.mind.player().trick()->name, name) == 0;
  };
  r.run_ms(1000);
  r.key(key_code("A3"), 40);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECK(r.recs().last("A3", KILO_KEY_OUTCOME_DONE) && playing("hi"));
  r.key(0x02, 3000);  // B6 stops it
  while (r.mind.player().busy()) r.pass();
  CHECK(r.mind.laptop_trick("hi") == nullptr);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECK(r.recs().wished("laptop", KILO_WANT_STEP_STARTED) && playing("hi"));
  r.key(0x02, 3000);
  while (r.mind.player().busy()) r.pass();
  r.key(key_code("A1"), 40);
  for (int i = 0; i < 2000 && !r.mind.player().playing(); i++) r.pass();
  CHECK(r.recs().last("A1", KILO_KEY_OUTCOME_DONE) && playing("rear_up"));
  r.key(0x02, 6000);
  while (r.mind.player().busy()) r.pass();
  CHECK(signals() == sig0 + 3);

  // USB power: the battery passes every move (the behaviour's and the idle layer's play; a key is refused by
  // the remote for USB power, not for the battery)
  r.body.batt_mv = 0;
  r.body.flags |= KILO_TELEMETRY_FLAGS_NO_BATTERY;
  r.run_ms(200);
  t = r.mind.requests().ask(request::Request::making(request::Asker::Idle, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed);
  r.mind.maker().release(t);
  a.name = "hi";
  a.count = 0;
  t = r.mind.requests().ask(request::Request::making(request::Asker::Key, a)).id;
  CHECK(r.mind.maker().state(t) != engine::PlanState::Failed);
  r.mind.maker().release(t);
  h = b.play("hi");
  CHECK(h != 0);
  r.run_ms(500);
  b.play_cancel(h);
  r.run_ms(3000);
  r.key(key_code("A3"), 200);
  CHECK(r.recs().last("A3", KILO_KEY_OUTCOME_REFUSED, KILO_KEY_REASON_USB_POWER));
  CHECK(signals() == sig0 + 3);
  // each of them asked the one request path (request/request.h), the refusals answered there with the battery's
  // reason: the keys, the laptop, the behaviour, the idle layer, and the intents B6 asked for
  const request::Requests& q = r.mind.requests();
  for (request::Asker who : {request::Asker::Key, request::Asker::Laptop, request::Asker::Behaviour,
                             request::Asker::Idle, request::Asker::Intent})
    CHECKF(q.asked(who) > 0, "%s asked nothing", kilo_request_asker_name((uint8_t)who));
  for (request::Asker who : {request::Asker::Key, request::Asker::Laptop, request::Asker::Behaviour, request::Asker::Idle})
    CHECKF(q.refused(who) > 0, "%s: no refusal answered", kilo_request_asker_name((uint8_t)who));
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
  r.attach_recorder();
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
        ss[0].payload[1] == kSpec.loops.feed.joints_div && ss[0].payload[2] == kSpec.loops.feed.imu_raw_div);
  CHECK(r.body.count(KILO_MSG_CAL_GET) == 1);
  CHECKF(r.body.count(KILO_MSG_PARAM_GET) == KILO_PARAM_COUNT + KILO_CMD_MAX_RETRIES, "%zu PARAM_GET",
         r.body.count(KILO_MSG_PARAM_GET));  // id 5 tried 1 + retries times, the rest once
  int16_t v = 0;
  const BodyReading& got = r.mind.body_reading();
  CHECK(got.has_cal() && got.cal()[3] == 2 * 16 && got.cal()[4] == 0);
  CHECK(got.param(KILO_PARAM_LEG_W_MM, &v) && v == 72 && got.param(KILO_PARAM_WD_LIMP_S, &v) && v == 20);
  CHECK(!got.param(KILO_PARAM_SLEW_MAX_A16, &v));
  CHECK(r.mind.body_reading().params_off_default() == 2 && r.mind.body_reading().has_cal());
  auto asks = all<kilo_rec_board_ask_t>(r.records(), KILO_WALK_RECORD_BOARD_ASK);
  CHECK(asks.size() == 1 && asks[0].v.msg == KILO_MSG_PARAM_GET && asks[0].v.answered == 0 && asks[0].v.param == 5);
  // the body restarts (an unsolicited HELLO): read again; its streams refused: recorded, and the rest read
  r.body.answer = [](const Sent& s) -> uint8_t { return s.type == KILO_MSG_SET_STREAM ? KILO_ACK_STATUS_BAD_ARG : KILO_ACK_STATUS_OK; };
  r.body.cal[3] = 0;
  r.body.hello();
  r.run_ms(1500);
  CHECK(r.mind.body_reading().readings() == 2 && r.body.count(KILO_MSG_SET_STREAM) == 2);
  CHECK(r.body.count(KILO_MSG_CAL_GET) == 2 && r.mind.body_reading().cal()[3] == 0);
  for (uint32_t id = 0; id < KILO_PARAM_COUNT; id++) CHECKF(got.param(id, &v), "param %u", (unsigned)id);
  CHECK(got.params_off_default() == 2);
  asks = all<kilo_rec_board_ask_t>(r.records(), KILO_WALK_RECORD_BOARD_ASK);
  CHECK(asks.size() == 2 && asks[1].v.msg == KILO_MSG_SET_STREAM && asks[1].v.answered == 1 && asks[1].v.status == KILO_ACK_STATUS_BAD_ARG);
}

// Where the commands have him (state/pose.h Sent::at): the head by whatever drives it on the board, and ahead by the
// planted feet of a walk alone.
void test_his_way_by_the_commands() {
  constexpr double kFree = 1e9;
  state::Sent s;
  auto reading = [](uint16_t tick, uint8_t epoch = 0, uint8_t mode = KILO_MODE_IDLE) {
    state::Reading r;
    r.count = 1;
    r.t.tick = tick, r.t.epoch = epoch, r.t.mode = mode;
    return r;
  };
  auto pose = [&](uint16_t tick, uint16_t now, double pan, int x_mm, uint8_t support) {
    kilo_pose_t p = {};
    p.tick = tick, p.support = support;
    p.head[0] = pan == kFree ? (int16_t)KILO_HEAD_NOT_HELD : (int16_t)(pan * 16), p.head[1] = p.head[2] = (int16_t)KILO_HEAD_NOT_HELD;
    for (int leg = 0; leg < 4; leg++) p.leg[2 * leg] = (int16_t)(x_mm * 4), p.leg[2 * leg + 1] = 300;
    s.on_sent(0, KILO_MSG_POSE, (const uint8_t*)&p, sizeof p, reading(now));
  };
  auto hold = [&](uint16_t now, double pan, uint16_t dps) {
    kilo_set_head_t h = {};
    h.mode = KILO_HEAD_MODE_HOLD;
    h.pan = (int16_t)(pan * 16), h.tilt = h.tail = (int16_t)KILO_HEAD_NOT_HELD, h.max_speed_dps = dps;
    s.on_sent(0, KILO_MSG_SET_HEAD, (const uint8_t*)&h, sizeof h, reading(now));
  };
  auto posture = [&](uint16_t now, uint8_t p) {
    const kilo_set_posture_t m = {0, p, 0, 0};
    s.on_sent(0, KILO_MSG_SET_POSTURE, (const uint8_t*)&m, sizeof m, reading(now));
  };
  CHECK(s.at(65520).given == 0);
  pose(65530, 65520, 0, 0, 0xF);
  pose(4, 65525, 10, -20, 0xF);  // ten ticks on, past the tick's wrap: the feet go back 20 mm
  CHECK(s.at(65535).pan() == 5 && s.at(65535).ahead_mm == 10 && s.at(4).ahead_mm == 20);
  // the board holds the last key a while; then its feet are down, the stream is over and STANCE has the head
  CHECK(s.at(4 + KILO_POSE_HOLD_TICKS - 1).pan() == 10 && s.at(500).pan() == 0);
  pose(14, 5, 10, 20, 0x0);  // in the air: that pushes nothing
  CHECK(s.at(14).ahead_mm == 20);
  pose(114, 100, 30, 0, 0xF);  // long after: from where he is by then
  CHECK(s.at(99).pan() == 0 && std::fabs(s.at(107).pan() - 15) < 0.1);
  hold(120, -30, 60);
  CHECK(s.at(114 + KILO_POSE_HOLD_TICKS - 1).pan() == 30);  // the stream's keys drive it: its hold waits
  // ... and keys that leave it go on under it: the hold begins at once, not when the last of them is reached
  pose(200, 190, 30, 0, 0xF);
  for (uint16_t t = 210; t <= 240; t = (uint16_t)(t + 10)) pose(t, 200, kFree, 0, 0xF);
  hold(200, -30, 60);  // 60 deg: a second
  CHECKF(std::fabs(s.at(225).pan()) < 1.3 && s.at(251).pan() == -30 && (s.at(251).given & 1), "%f %f", s.at(225).pan(), s.at(251).pan());
  // nobody refreshes it: the board lets it go after 2 s, to its posture (a stream of feet: STANCE's)
  CHECK(s.at(299).pan() == -30 && s.at(312).pan() == 0);
  // another epoch ends it at once
  hold(300, 40, 0);
  s.on_reading(reading(320));
  CHECK(s.at(320).pan() == 40);
  s.on_reading(reading(321, 1));
  CHECK(s.at(340).pan() == 0);
  // a posture has the head its own way: over its time
  posture(400, KILO_POSTURE_REST);
  CHECK(s.at(400).tilt() == 0 && s.at(440).tilt() == -80 && s.at(440).pan() == -30);
  // the board's balance leans it, but not a held one
  state::Reading r = reading(500, 1);
  posture(440, KILO_POSTURE_SIT);
  r.t.corr_pitch = 57, r.t.support = 0xF;
  s.on_reading(r);
  CHECKF(std::fabs(s.at(500).tilt() - (-20 - 57 * 60 / 57.3 / 16)) < 0.1, "%f", s.at(500).tilt());
  // limp: nothing drives it
  posture(510, KILO_POSTURE_LIMP);
  CHECK(s.at(520).given == 0);
}

// Kilo::now.reading: the last TELEMETRY as the link has it; Kilo::now.sent: the last POSE sent, whoever sent it
// (here A7's planned move from standing to rest), byte for byte; a reading pushed past the model shows in it at once.
void test_pose_from_the_stream() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  r.run_ms(200);
  const state::Reading& m = r.mind.kilo().now.reading;
  const state::Sent& sent = r.mind.kilo().now.sent;
  const BodyState& b = r.mind.link().state();
  CHECK(m.count != 0 && m.count == b.telemetry_count && !sent.has);
  r.body.pitch = 5 * 16;
  r.body.roll = -3 * 16;
  r.run_ms(100);
  CHECKF(std::memcmp(&m.t, &b.telemetry, sizeof m.t) == 0 && m.heard_us == b.telemetry_at_us && m.at_us <= m.heard_us && m.settled,
         "reading %d %d, link %d %d", m.t.pitch, m.t.roll, b.telemetry.pitch, b.telemetry.roll);
  r.body.pitch = r.body.roll = 0;
  r.body.event(KILO_EVENT_IR_KEY, 0x02);  // B6: stand
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);  // A7: from standing the model's move to rest, POSE keys
  CHECK(r.until_posture(KILO_POSTURE_REST));
  std::vector<Sent> poses = r.body.of(KILO_MSG_POSE);
  CHECK(!poses.empty() && sent.has);
  if (!poses.empty())
    CHECK(poses.back().payload.size() == sizeof(kilo_pose_t) &&
          std::memcmp(poses.back().payload.data(), &sent.key, sizeof(kilo_pose_t)) == 0);
  const state::Sent::Own end = sent.at(sent.key.tick);
  // (a posture move's keys leave the pan and the tilt to whoever holds the head: request/request.h, one owner of the head)
  CHECK(sent.key.head[0] == (int16_t)KILO_HEAD_NOT_HELD && sent.key.head[1] == (int16_t)KILO_HEAD_NOT_HELD && end.ahead_mm == 0);
  double d = 0;
  CHECK(sent.joint_deg(3, &d) && d == (double)sent.key.leg[0] / 16);
  CHECK(sent.joint_deg(10, &d) && d == (double)sent.key.leg[7] / 16 && !sent.joint_deg(2, &d));
}

}  // namespace

// One owner of the head (request/request.h). A posture move's keys do not drive the pan and the tilt: with no look in
// force the head is asked to where the posture has it, by SET_HEAD at the rate of his looks, as the move begins; with a
// look in force it stays where the look has it; and when the look's asker lets go it goes back the same way. (Boot 58:
// every stand and sit swung the head with the legs, 80 degrees in half a second.)
void test_the_head_has_one_owner() {
  MindConfig cfg;
  cfg.remote = true;
  Rig r(cfg);
  struct Head {
    int16_t pan, tilt;
    uint16_t dps;
  };
  const auto goal = [&](Head* h) {
    const Goal* g = r.mind.link().goal(KILO_MSG_SET_HEAD);
    if (g == nullptr) return false;
    kilo_set_head_t m;
    memcpy(&m, g->payload, sizeof m);
    *h = {m.pan, m.tilt, m.max_speed_dps};
    return m.mode == KILO_HEAD_MODE_HOLD;
  };
  // the keys of every POSE sent from `from` on leave the pan and the tilt to whoever holds the head
  const auto head_left = [&](size_t from, size_t* n) {
    const auto poses = r.body.of(KILO_MSG_POSE);
    bool left = true;
    for (size_t i = from; i < poses.size(); i++) {
      kilo_pose_t k;
      memcpy(&k, poses[i].payload.data(), sizeof k);
      left = left && k.head[0] == (int16_t)KILO_HEAD_NOT_HELD && k.head[1] == (int16_t)KILO_HEAD_NOT_HELD;
    }
    *n = poses.size() - from;
    return left;
  };
  const double rate = r.mind.look_dps();
  // B6: no look in force, so the head is asked straight ahead at the rate of his looks
  size_t before = r.body.count(KILO_MSG_POSE), n = 0;
  r.body.event(KILO_EVENT_IR_KEY, 0x02);
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  Head h = {};
  CHECKF(goal(&h) && h.pan == 0 && h.tilt == 0 && h.dps == (uint16_t)std::lround(rate), "no look in force: the head asked to %d, %d at %u deg/s (his looks: %.0f)", h.pan / 16, h.tilt / 16, h.dps, rate);
  CHECK(!r.mind.requests().head_asked());
  // a look in force: A7 lays him down, and the head stays where the look has it
  CHECK(r.mind.requests().ask(request::Request::head(request::Asker::Laptop, 30, -20)).accepted && r.mind.requests().head_asked());
  r.run_ms(500);
  before = r.body.count(KILO_MSG_POSE);
  r.body.event(KILO_EVENT_IR_KEY, 0xA2);
  CHECK(r.until_posture(KILO_POSTURE_REST));
  CHECKF(head_left(before, &n) && n > 0, "the way down: %zu keys, the head left to its holder", n);
  CHECKF(goal(&h) && h.pan == 30 * 16 && h.tilt == -20 * 16, "a look in force: the head held at %d, %d", h.pan / 16, h.tilt / 16);
  // its asker lets go: the head to where the posture he lies in has it, at the rate of his looks
  r.mind.requests().head_release(request::Asker::Guard);
  CHECKF(r.mind.requests().head_asked(), "another's look is not let go by whoever asks");
  r.mind.requests().head_release(request::Asker::Laptop);
  const int row = engine::posture_row(KILO_POSTURE_REST);
  CHECKF(!r.mind.requests().head_asked() && goal(&h) && h.pan == engine::kPostureRows[row].ang[engine::kPan] * 16 && h.tilt == engine::kPostureRows[row].ang[engine::kTilt] * 16 &&
             h.dps == (uint16_t)std::lround(rate),
         "let go: the head asked to %d, %d at %u deg/s", h.pan / 16, h.tilt / 16, h.dps);
  // B6 from lying: the stand-up's keys leave the head, which is asked straight ahead again
  before = r.body.count(KILO_MSG_POSE);
  r.body.event(KILO_EVENT_IR_KEY, 0x02);
  CHECK(r.until_posture(KILO_POSTURE_STAND));
  CHECKF(head_left(before, &n) && n > 0, "the stand-up: %zu keys, the head left to its holder", n);
  CHECKF(goal(&h) && h.pan == 0 && h.tilt == 0 && h.dps == (uint16_t)std::lround(rate), "standing: the head asked to %d, %d at %u deg/s", h.pan / 16, h.tilt / 16, h.dps);
}

int main() {
  std::printf("sizeof(Mind) %zu B\n", sizeof(Mind));
  g_keys = shared_by_cases<KeyTally>();
  std::vector<Case> cases = {
      CASE(test_body_reading_after_each_boot),
      CASE(test_the_head_has_one_owner),
      CASE(test_remote_through_the_mind),
      CASE(test_behaviour_through_the_mind),
      CASE(test_behaviour_from_the_remote),
      CASE(test_percepts_and_snapshot),
      CASE(test_pass_watch),
      CASE(test_every_owner_has_a_mode),
      CASE(test_the_way_out_is_checked),
      CASE(test_the_laptops_posture_after_its_take),
      CASE(test_a_laptop_stops_a_keys_walk),
      CASE(test_the_lean_back_waits),
      CASE(test_a7_in_maintenance),
      CASE(test_lying_with_no_board),
      CASE(test_limp_with_the_line_closed),
      CASE(test_a7_as_he_is_laid_down),
      CASE(test_lying_is_one_answer),
      CASE(test_he_stays_lying_after_a_start),
      CASE(test_he_stays_lying_after_maintenance),
      CASE(test_he_stays_as_a_hand_turns_him),
      CASE(test_the_tricks_that_begin_standing),
      CASE(test_the_newest_key_wins),
      CASE(test_battery_judges_every_asker),
      CASE(test_pose_from_the_stream),
      CASE(test_his_way_by_the_commands),
  };
  for (const Mode& m : kModes) cases.push_back({std::string("maintenance from ") + m.name, [&m] { test_maintenance_from(m); }});
  for (const Mode& m : kModes) cases.push_back({std::string("laid down from ") + m.name, [&m] { test_laid_down_from(m); }});
  for (const Mode& m : kModes)
    for (int k = 0; k < remote::kKeys; k++)
      cases.push_back({std::string(m.name) + ", " + remote::kKeyTable[k].grid,
                       [&m, k] { test_every_key_in_every_mode(m, k); }});
  for (const Case& c : kRushes) cases.push_back(c);
  int failed = run_cases("mind", cases);
  std::printf("keys: %d presses (%zu modes x %d keys): %d acted, %d refused with the signal, none silent\n",
              g_keys->cells, sizeof kModes / sizeof kModes[0], remote::kKeys, g_keys->acted, g_keys->refused);
  return failed;
}
