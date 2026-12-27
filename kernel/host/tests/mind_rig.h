// The whole Mind against the scripted body (body_rig.h), 4 ms a pass: what
// the Mind tests (mind, record, power, guard) share. A test's rig derives
// from it and adds its own fakes and probes; pass() is virtual, so a rig
// that shapes the body's readings each pass overrides it.
#ifndef KILO_HOST_TESTS_MIND_RIG_H
#define KILO_HOST_TESTS_MIND_RIG_H
#include <cstdint>
#include <vector>
#include <cstdio>
#include "engine/work.h"
#include "mind.h"
#include "remote/keys.h"
#include "tricks/model.h"
#include "tests/blocks.h"
#include "tests/body_rig.h"
#include "tests/check.h"
#include "tests/fake_card.h"
#include "tests/fake_net.h"
#include "util/logring.h"

namespace kilo {

struct MindRig {
  FakeBody body;
  CaptureLog log;
  FakeListener listener;  // the host channel's, when the rig is made with_listener
  Mind mind;
  std::vector<uint8_t> mem;       // the flight recorder's RAM (attach_recorder)
  std::vector<LogEntry> history;  // the RAM log's history (attach_history)

  explicit MindRig(const MindConfig& cfg, bool with_listener = false)
      : mind(body.serial, body.clock, log, with_listener ? &listener : nullptr, cfg) {}
  virtual ~MindRig() = default;

  // A pack with no recorded play (MindConfig::battery_moves) whose untried moves these tests judge at
  // 7400 mV (the spec's own untried limit is empty, 6600, where the tree winds down). Every key's move needs
  // that too, so he is tired (power/battery.h tired) under 7400 mV plus the margin. A test that judges the
  // battery gives the Mind this table, or one of its own, never the spec's, which is written from the
  // recordings after every run.
  static constexpr power::MoveTable kFreshPack = {nullptr, 0, 7400};
  // kFreshPack with every move a key asks for (remote/keys.h key_move) played down to empty: he is tired only
  // near empty, so the random mode's own moves (on no key) are refused at 7400 mV while the tree stays awake.
  static power::MoveTable keys_played_pack() {
    static power::MoveLimit t[remote::kKeys];
    uint32_t n = 0;
    for (const remote::Key& k : remote::kKeyTable) {
      const char* move = remote::key_move(k);
      if (move != nullptr) t[n++] = power::MoveLimit{move, 5000, 1, tricks::move_design(move)};
    }
    return power::MoveTable{t, n, 7400};
  }
  // The remote on (kilo-mind-host --remote): the tests' usual start.
  static MindConfig remote_cfg() {
    MindConfig c;
    c.remote = true;
    return c;
  }
  void attach_history() {
    history.resize(LogRing::kLines);
    mind.attach_log(history.data(), (uint32_t)history.size());
  }
  void attach_recorder(uint32_t bytes = 4u << 20) {
    mem.resize(bytes);
    mind.attach_recorder(mem.data(), (uint32_t)mem.size());
  }
  // What the flight recorder holds (attach_recorder), and questions of it a test asks often.
  std::vector<Rec> records() { return ram_records(mind.recorder().flight()); }
  // Moves asked of the request path by `asker` (enum request_asker) of a kind (enum request_what), accepted or
  // refused; name: this one ("" for any).
  int requests(uint8_t asker, uint8_t what, bool accepted, const std::string& name = "") {
    return count_typed<kilo_rec_request_t>(
        records(), KILO_WALK_RECORD_REQUEST, [&](const kilo_rec_request_t& q, const std::vector<std::string>& s) {
          return q.asker == asker && q.what == what && (q.accepted != 0) == accepted && (name.empty() || s[0] == name);
        });
  }
  // A remote key's outcomes (enum key_outcome; reason: enum key_reason).
  int keys(uint16_t arg, uint8_t outcome, int reason = -1) {
    return count_typed<kilo_rec_key_t>(records(), KILO_WALK_RECORD_KEY,
                                       [&](const kilo_rec_key_t& k, const std::vector<std::string>&) {
                                         return k.arg == arg && k.outcome == outcome && (reason < 0 || k.reason == reason);
                                       });
  }
  // How often the state estimate went from one state to another.
  int went(intent::State from, intent::State to) {
    return count_typed<kilo_now_posture_t>(
        records(), KILO_WALK_RECORD_POSTURE, [&](const kilo_now_posture_t& p, const std::vector<std::string>&) {
          return p.before == (uint8_t)from && p.state == (uint8_t)to;
        });
  }
  // Passes until the eyes show this colour, at most ms.
  bool eyes_show(const signals::Look& look, uint32_t ms = 3000) {
    for (uint32_t t = 0; t < ms && !signals::same(mind.eye_driver().sent(), look); t += 4) pass();
    return signals::same(mind.eye_driver().sent(), look);
  }
  void start(uint32_t settle_ms = 100) {
    mind.start();
    run_ms(settle_ms);
  }
  virtual void pass() {
    body.step();
    engine::WorkCount before = engine::work();
    uint32_t card_before = fake_card_calls();
    bool quiet_before = mind.card_safe();
    mind.poll();
    pass_work(before);
    pass_card(fake_card_calls() - card_before, quiet_before || mind.card_safe());
    if (card_core != nullptr) card_core->step();  // the card's own core, beside the loop
    body.react();
  }
  // The card saver's second core (fake_card.h), when the test gives the Mind a saver.
  SimCardCore* card_core = nullptr;
  // Every pass of every Mind test is held to the engine's budget, counted, not timed (engine/work.h): the
  // planners' slice and the walk's solves. A pass over it starves the loop: a posture move worked out in one go
  // holds it for hundreds of ms on the Pi, past the board's link watchdog.
  static constexpr uint32_t kRestStepsMax = engine::kPassRestSteps + engine::kRestCallSteps;
  static constexpr uint32_t kSolverTicksMax = 4;  // a walk fills its 3-tick look-ahead at the start (88 us a tick on the Pi)
  void pass_work(const engine::WorkCount& before) {
    WorkMax& w = work_max();
    uint32_t rest = engine::work().rest_steps - before.rest_steps;
    uint32_t solver = engine::work().solver_ticks - before.solver_ticks;
    __atomic_fetch_add(&w.passes, 1, __ATOMIC_RELAXED);
    raise(&w.rest, rest);
    raise(&w.solver, solver);
    if ((rest > kRestStepsMax || solver > kSolverTicksMax) && !w.over_said) {
      w.over_said = true;  // (once a run: the first is the one to look at)
      CHECKF(false, "a pass of the mind did %u rest steps and %u solver ticks (at most %u and %u)", (unsigned)rest,
             (unsigned)solver, (unsigned)kRestStepsMax, (unsigned)kSolverTicksMax);
    }
  }
  // The card saver's share, counted too: an SD card call busy-waits in the Pi's driver (29-34 ms after a run
  // save, 96 ms the slowest), so the loop makes one itself only in a quiet pass (Mind::card_moment: nothing
  // streams or moves, util/pass_watch.h), and few a pass; a save's calls are the card core's (not counted
  // here: they do not stop the loop). quiet: this pass's or the one before's (the laptop's read-back runs
  // first in a pass, on the last pass's word).
  static constexpr uint32_t kCardCallsMax = 2;  // a read-back: close one file, open the next
  void pass_card(uint32_t calls, bool quiet) {
    WorkMax& w = work_max();
    raise(&w.card, calls);
    if (calls != 0) __atomic_fetch_add(&w.card_passes, 1, __ATOMIC_RELAXED);
    if ((calls > kCardCallsMax || (calls != 0 && !quiet)) && !w.card_said) {
      w.card_said = true;
      CHECKF(false, "a pass of the mind made %u card calls%s (at most %u, and only in a quiet pass)",
             (unsigned)calls, quiet ? "" : " in a pass that was not quiet", (unsigned)kCardCallsMax);
    }
  }
  static void raise(uint32_t* most, uint32_t v) {
    uint32_t was = __atomic_load_n(most, __ATOMIC_RELAXED);
    while (v > was && !__atomic_compare_exchange_n(most, &was, v, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
    }
  }
  // Over the whole test program, whichever of its processes made the pass (check.h run_cases).
  struct WorkMax {
    uint32_t passes = 0, rest = 0, solver = 0, card = 0, card_passes = 0;
    bool over_said = false, card_said = false;
    void print() const {
      if (passes > 0)
        std::printf("engine work per pass of the mind (%u passes): at most %u rest steps (the budget %u), %u solver "
                    "ticks (%u)\n",
                    (unsigned)passes, (unsigned)rest, (unsigned)kRestStepsMax, (unsigned)solver,
                    (unsigned)kSolverTicksMax);
      if (card_passes > 0)
        std::printf("card calls per pass of the mind (%u passes made any): at most %u (%u), %s\n",
                    (unsigned)card_passes, (unsigned)card, (unsigned)kCardCallsMax,
                    card_said ? "NOT all in quiet passes" : "all in quiet passes");
    }
  };
  struct WorkMaxAtExit {
    WorkMax* w;
    WorkMaxAtExit() : w(shared_by_cases<WorkMax>()) {}
    ~WorkMaxAtExit() { w->print(); }
  };
  static WorkMax& work_max();
  void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 4) pass();
  }
  // A remote key (EVENT IR_KEY), then ms of passes.
  void key(uint16_t cmd, uint32_t ms = 40) {
    body.event(KILO_EVENT_IR_KEY, (int16_t)cmd);
    run_ms(ms);
  }
  int posture_goal() {
    const Goal* g = mind.link().goal(KILO_MSG_SET_POSTURE);
    return g == nullptr ? -1 : g->payload[1];
  }
  // Passes until the SET_POSTURE goal is `code` (stand, sit and rest are the engine's moves: the posture is
  // latched once he is there), at most ms; true if it got there.
  bool until_posture(int code, uint32_t ms = 6000) {
    for (uint32_t t = 0; t < ms && posture_goal() != code; t += 4) pass();
    return posture_goal() == code;
  }
  // Passes until the trick player is free (a move ends, a stop's way back), at most ms.
  bool until_player_free(uint32_t ms = 6000) {
    for (uint32_t t = 0; t < ms && mind.player().busy(); t += 4) pass();
    return !mind.player().busy();
  }
};

static MindRig::WorkMaxAtExit g_work_max;  // made before run_cases() starts its processes
inline MindRig::WorkMax& MindRig::work_max() { return *g_work_max.w; }

}  // namespace kilo

#endif
