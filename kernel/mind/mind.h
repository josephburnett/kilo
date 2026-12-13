// mind: the whole mind core in one object, so a platform's main loop is a
// dozen lines.
//
//   LogRing      the RAM log (every line also goes to the platform's Log)
//   SerialLink   the body link (link/)
//   Walker       the walk's POSE stream (planner/)
//   TrickPlayer  every move the engine makes, as POSE keys with its prediction (tricks/)
//   Maker        makes the tricks for everyone who asks: the keys, the laptop, the behaviour, the idle
//                moves (engine/maker.h)
//   Percepts     fed by every TELEMETRY (perception/)
//   Runner       the behaviour layer at 10 Hz, when enabled (behaviour/)
//   RemoteControl  EVENT IR_KEY -> actions, when enabled (remote/)
//   HostServer   the laptop interface, when the platform has a Listener (net/)
//   Recorder     the flight recorder: every frame, log line, walk and trick,
//                with storage from attach_recorder() (record/)
//   Saver        the recorder onto the SD card, its calls on the card core (attach_saver())
//   Metrics      the session's counters (METRICS, kilo metrics --host)
//   Measure      the self-measurement routine (measure/), the remote's B1
//   SoundPlayer  what Kilo says and when (sound/): B2, waking, the
//                behaviour's purrs, the guard's hiss; the output from the
//                platform (MindConfig.sound_output), the sounds the build packed
//   Signals      the eye signals (signal/): one call,
//                signal(), shows it on the eyes and plays its sound; the eyes'
//                SET_EYES (the guard's colour, busy, asleep, the one-shots)
//   Estimator    the state estimate (intent/estimate.h): STANDING, SITTING,
//                RESTING, on a side, ... from every TELEMETRY; it always runs
//                and only reads (a log line, a MARK and a counter per change)
//   BodyReading  after each body boot: its calibration and params into the log and the
//                recording, JOINTS and IMU_RAW once a second (link/body_reading.h)
//   Intent       "be standing / sitting / resting" (intent/intent.h): the
//                only way to stand, sit or rest: the remote's B6 and A7, the
//                behaviour's postures, the guard's sit, the laptop's POSTURE;
//                each step the engine's move from the model
//
//   static Mind mind(serial, clock, platform_log, &listener, cfg);  // ~150 KB: static
//   mind.attach_log(new LogEntry[LogRing::kLines], LogRing::kLines);  // the log's history, once
//   mind.attach_recorder(storage, record::kStoreBytes);  // the flight recorder's 64 MB, once
//   mind.attach_saver(*new record::Saver(...));          // with an SD card
//   mind.start();                // the port is open: HELLO_REQ
//   for (;;) mind.poll();        // a few ms apart; never blocks
//
// One pass of poll(): stamp the mind's liveness, serve the laptop, then
// (unless the flasher or an update has the UART) poll the link, collect the command
// slot's answer for its owner (the trick player, the STATS poll) before
// anyone may send another, and run the walker, the trick player, the
// remote and the behaviour runner.
//
// Liveness: poll()
// stamps link.mark_alive() once per pass. One cooperative loop runs every
// part, so a pass that returns is the proof that nothing is stuck: a hung
// component never returns and the stamp stops, which is what the body's
// watchdog needs. The one thing a pass cannot prove is that the behaviour
// runner keeps ticking (its 10 Hz grid could stall with the loop alive), so
// with a runner the stamp also needs a tick within kRunnerStallUs (10 s of
// grace before the first).
//
// Who drives the body: the laptop's controller (CONTROL take=1) owns it;
// the remote's keys are refused (the refused signal) and the behaviour
// runner paused meanwhile. The runner runs from the start with
// MindConfig.behaviour, and the remote's A5 starts it at run time; while it
// runs a trick key plays its trick (the runner paused meanwhile) and every
// other key but A5 stops it and does its own action (remote/remote.h).
#ifndef KILO_MIND_MIND_H
#define KILO_MIND_MIND_H
#include <stdint.h>
#include "behaviour/alive.h"
#include "behaviour/runner.h"
#include "guard/guard.h"
#include "engine/maker.h"
#include "intent/intent.h"
#include "link/body_reading.h"
#include "util/str.h"
#include "link/serial_link.h"
#include "measure/measure.h"
#include "net/host_server.h"
#include "perception/percepts.h"
#include "engine/walker.h"
#include "platform.h"
#include "platform_net.h"
#include "power/battery.h"
#include "power/sleep.h"
#include "record/metrics.h"
#include "record/recorder.h"
#include "record/saver.h"
#include "remote/remote.h"
#include "signal/signal.h"
#include "sound/player.h"
#include "tricks/player.h"
#include "util/logring.h"
#include "util/pass_watch.h"

namespace kilo {

struct MindConfig {
  uint32_t mind_build = 0;      // STATUS.mind_build (the git hash's first 8 hex digits)
  bool remote = false;          // the IR remote's keys act (the kernel turns it on)
  bool behaviour = false;       // the behaviour runner from the start (the remote's A5 starts it too)
  uint8_t rear_up_key = 0;      // 1: the remote's A1 plays the rear-up (KILO_REAR_UP; remote/keys.h), 0 off
  double balance_kp = -1;       // >= 0: SET_BALANCE on with this Kp from the start
  uint64_t seed = 0;            // the behaviour RNG's seed (logged)
  const behaviour::Personality* personality = nullptr;  // null: behaviour::kPersonality
  uint32_t stats_period_ms = 0;  // > 0: STATS_REQ this often, the answer logged ("body STATS: ...")
  bool record_save = false;     // the card saver on from the start (KILO_RECORD_SAVE; the card's SAVE_ON also turns it on)
  bool light_sleep = false;     // A7: LIMP once still, light sleep after 30 s of nothing (power/sleep.h; KILO_LIGHT_SLEEP)
  bool guard = guard::kDefaultOn;  // the distance guard (guard/guard.h; kilo guard on|off --host at run time)
  // The battery each named move needs (Mind::move_battery): the spec's table, learned from the recordings on
  // this pack; a host test gives one of its own.
  power::MoveTable battery_moves = power::spec_moves();
  // Kilo's sounds (sound/player.h): the table the build packed (sound::kSounds) and the
  // platform's output; without either every play request is a counted no-op.
  const sound::Sound* sounds = nullptr;
  uint32_t sound_count = 0;
  sound::SoundOutput* sound_output = nullptr;
  bool sound = sound::kDefaultOn;              // kilo sound on|off --host at run time
  uint8_t sound_volume = sound::kDefaultVolume;
  // The laptop interface's keys (net/host_server.h set_keys(); they outlive
  // the Mind) and the source of its ephemeral keys. Without a Random every
  // connection is refused.
  const AuthorizedKey* authorized_keys = nullptr;
  uint32_t authorized_key_count = 0;
  Random* random = nullptr;
};

class Mind final : public LinkListener,
                   public remote::TrickNotes,
                   public record::MetricsSource,
                   public guard::GuardHost,
                   public sound::SoundHost,
                   public measure::MeasureObserver,
                   public intent::IntentHost,
                   public ChangeGate,
                   public TrickHook {
 public:
  static constexpr uint64_t kRunnerStallUs = 1000000;       // the runner's last tick at most this old
  static constexpr uint64_t kRunnerStartGraceUs = 10000000;  // the grace before its first tick

  // listener: the laptop interface's socket, or null for none.
  Mind(Serial& serial, Clock& clock, Log& platform_log, Listener* listener, const MindConfig& cfg = MindConfig());

  // The port is open: latch the start goals, connect the link.
  void start();
  // One pass. Never blocks.
  void poll();

  // A second LinkListener for the platform (statistics windows); the Mind
  // keeps the link's own.
  void set_tap(LinkListener* tap) { tap_ = tap; }
  // The flight recorder's block (record::kStoreBytes, allocated once by
  // the platform; it outlives the Mind), served to the laptop as WALK_LIST,
  // WALK_FETCH, REC_FETCH. Before start(). Without it nothing is recorded.
  void attach_recorder(uint8_t* storage, uint32_t bytes);
  // The log's history (LogRing::kLines entries, once). Before start().
  void attach_log(LogEntry* lines, uint32_t n) { log_.attach(lines, n); }
  // The card saver (it outlives the Mind; made on recorder() and log()).
  void attach_saver(record::Saver& saver);
  record::Saver* saver() { return saver_; }
  record::Metrics& metrics() { return metrics_; }
  // Nothing moves and nothing needs the loop: the card may be written.
  bool card_safe() const { return card_safe_; }

  LogRing& log() { return log_; }
  SerialLink& link() { return link_; }
  engine::Walker& walker() { return walker_; }
  tricks::TrickPlayer& player() { return player_; }
  engine::Maker& maker() { return maker_; }
  perception::Percepts& percepts() { return percepts_; }
  remote::RemoteControl& remote() { return remote_; }
  HostServer& host() { return host_; }
  record::Recorder& recorder() { return recorder_; }
  const BodyReading& body_reading() const { return reading_; }
  behaviour::Runner& runner() { return runner_; }
  power::Sleep& sleep() { return sleep_; }
  bool behaviour_active() const { return behaviour_on_ && !runner_.stopped(); }
  bool poweroff_requested() const { return runner_.poweroff_requested(); }
  // A laptop's controller sent REBOOT (and has its OK): restart the platform.
  bool reboot_requested() const { return host_.reboot_requested(); }
  // A laptop client holds control (or a flash or update has the link).
  bool host_controls() const { return listener_ != nullptr && (host_.controller() >= 0 || host_.link_paused()); }
  // Whether the last pass stamped the link's liveness.
  bool stamping() const { return stamping_; }

  // LinkListener
  void on_connection(bool connected, bool alive) override;
  void on_hello(const kilo_hello_t& hello, bool solicited) override;
  void on_telemetry(const kilo_telemetry_t& t) override;
  void on_event(const kilo_event_t& e) override;
  void on_reboot(const kilo_hello_t* hello, const char* why) override;
  void on_goals_cleared(const char* reason, uint32_t count) override;
  void on_refused(uint8_t goal_type, uint8_t reason) override;
  // remote::TrickNotes
  void refused(const char* trick, const char* why) override { recorder_.trick_refused(trick, why); }
  // The battery at rest (power/battery.h RestedBattery), false if none or on USB power: what the
  // self-measurement's refusal judges.
  bool rested_mv(uint16_t* mv);
  // Whether the named move `move` may start on the battery now: the one rule for every named move, whoever
  // asks (spec [battery] move_*). The maker judges every ask by it (engine/maker.h BatteryJudge), the
  // intent's get-up each try (battery_allows). On USB power (NO_BATTERY) every move may: there is no pack
  // to judge. Else the pack at rest (power/battery.h RestedBattery; without that, the last reading; without
  // TELEMETRY, none: refused) at or above the move's limit (move_min_mv). Refused: why
  // (power::battery_refusal) for the asker's log line, and a REFUSED trick run in the recording (counted in
  // the metrics' refusals). The eye signal is the asker's: a key's and the get-up's, never the behaviour's
  // or the idle layer's.
  bool move_battery(const char* move, char* why, uint32_t n);
  // The battery at rest `move` needs by the table this Mind judges by (MindConfig::battery_moves) for the
  // move's current design, and the plays it rests on (power/battery.h move_min_mv).
  uint16_t move_min_mv(const char* move, uint16_t* plays = nullptr) const;
  // record::MetricsSource
  uint32_t metric_lines() override;
  void metric_line(uint32_t i, char* out, uint32_t n) override;
  // guard::GuardHost
  void sit_and_behave() override;
  const char* not_now() override;
  guard::Still still() override;
  void notice() override;
  bool flinch() override;
  // ChangeGate: no calibration or param change over the host channel while a walk or trick runs.
  const char* change_refusal() override;
  // TrickHook: the laptop's TRICK (the original firmware's tricks, engine/skill.h) goes to the remote as a key would
  const char* laptop_trick(const char* name) override;
  void mark(const char* line) override { recorder_.note(line); }  // guard::GuardHost, sound::SoundHost
  // measure::MeasureObserver: the run into the flight recorder
  void measure_begin(const char* fields) override { recorder_.measure_begin(fields); }
  void measure_line(const char* line) override { recorder_.note(line); }
  void measure_end(const char* line, const char* reason, bool ok) override;
  measure::Measure& measure() { return measure_; }
  // intent::IntentHost
  void intent_moves() override;
  void intent_gave_up_down() override;
  bool battery_allows(const char* move, char* why, uint32_t n) override;
  void intent_mark(const char* line) override { recorder_.note(line); }
  intent::Estimator& estimator() { return estimator_; }
  intent::Intent& intent() { return intent_; }
  // What the mind last asked the body for, as the state estimate's prior (kilo.intent.replay rebuilds it
  // the same way): the SET_POSTURE goal latched; else, after a trick that ended DONE or STOPPED, its end
  // posture; after EVENT LYING (the fall reflex laid him down) rest; nothing while a walk, a trick or the
  // self-measurement runs or after a fall.
  intent::Cmd intent_cmd() const;
  // A posture by name, as the remote's keys, the behaviour layer, the guard and the laptop ask for it:
  // "stand", "sit", "rest" (and "balance") are intents (be(STANDING) ...: the engine's moves); the board's
  // own states (calib, limp, stance) the body's posture change (client_posture). who: for the log ("laptop":
  // the laptop's, which its hold does not cancel). tempo: the engine's moves at this many times their own
  // pace (engine::kPostureTempoMin..Max).
  bool posture(const char* name, int8_t balance, const char* who, double tempo = 1.0);

  guard::DistanceGuard& guard() { return guard_; }
  sound::SoundPlayer& sound() { return sound_; }
  // Ask for a sound (the events' hooks): not while a trick plays (but the alive layer's small sitting moves) or a
  // laptop holds the body, unless always. why: for the log ("wake", "guard red").
  uint8_t say(const char* name, const char* why, bool always = false);
  // A signal (signal/signal.h): the eyes' pattern and the signal's sound, if it has
  // one (played as say(..., always)), from this one call. why: for the log and the sound's why.
  void signal(signals::Signal s, const char* why);
  signals::EyeLanguage& eyes() { return eyes_; }
  const signals::EyeDriver& eye_driver() const { return eye_driver_; }
  // Ready (signal/signal.h Signal::Ready: the eyes dark until then, steady green after): said once,
  // on the first pass with the body alive (its HELLO, our protocol, TELEMETRY coming) and not held.
  // The boot-time card flash check holds it from its begin() until it is done (kernel.cpp
  // BootFlash, kilo-mind-host --card), so ready comes after any flash, from the body it left.
  void hold_ready(bool hold) { ready_held_ = hold; }
  bool ready() const { return ready_said_; }
  behaviour::Alive& alive() { return alive_; }
  // The behaviour layer's body (behaviour/body.h): what the tree calls (the tests call it too).
  behaviour::BodyIface& behaviour_body() { return body_; }
  // The behaviour runner's sitting variant (the guard started it): every stand the tree asks for is a sit.
  bool sitting_variant() const { return sitting_variant_; }

 private:
  // the behaviour layer's body (behaviour/body.h BodyIface) and percepts (behaviour/runner.h PerceptSource)
  class Body final : public behaviour::BodyIface, public behaviour::PerceptSource {
   public:
    explicit Body(Mind& m) : m_(m) {}
    void snapshot(behaviour::Snapshot& out) override;
    bool posture(const char* name, int8_t balance) override;
    bool set_balance(bool enable) override;
    bool look(double pan, double tilt) override;
    uint32_t play(const char* trick) override;
    behaviour::Status play_status(uint32_t handle) override;
    void play_cancel(uint32_t handle) override;
    void beep(const uint16_t (*notes)[2], int n) override;
    void provide(behaviour::BehaviourPercepts& p, double* startle) override;
    uint32_t unsupported_beeps = 0;
    // A trick the tree asks for (the greet's "hi", one of the original firmware's), made by the maker
    // (engine/maker.h) a slice a pass, then played; its handle stands for the play until then.
    void poll();

   private:
    static constexpr uint32_t kMadeHandle = 0x80000000u;  // handles of tricks being made (the player's are small)
    uint32_t real(uint32_t handle) const { return handle != 0 && handle == made_for_ ? play_ : handle; }
    Mind& m_;
    uint32_t seq_ = 0, making_ = 0, failed_ = 0, made_for_ = 0, play_ = 0;
    uint32_t ticket_ = 0;  // the maker's, for the trick being made
  };
  // the remote's A5 / B6 / A7 / C7 (remote.h)
  class RunnerHook final : public remote::BehaviourHook {
   public:
    explicit RunnerHook(Mind& m) : m_(m) {}
    bool active() override { return m_.behaviour_active(); }
    bool start(const char** what) override;
    void stop() override;
    bool trick(const char** what) override;
    const char* trick_refused(bool* battery) override;

   private:
    Mind& m_;
    char what_[48] = {};
  };
  // the remote's posture keys (remote.h PostureHook): through posture() above
  class PostureHookImpl final : public remote::PostureHook {
   public:
    explicit PostureHookImpl(Mind& m) : m_(m) {}
    bool posture(const char* name, const char* who) override { return m_.posture(name, -1, who); }
    bool on_its_way(const char* name) override {
      intent::State g = str_eq(name, "stand") ? intent::State::Standing : str_eq(name, "rest") ? intent::State::Resting
                        : str_eq(name, "sit") ? intent::State::Sitting : intent::State::Unknown;
      return g != intent::State::Unknown && m_.intent_.active() && m_.intent_.goal() == g;
    }
    uint8_t where() override {
      intent::State s = m_.estimator_.state();
      return s == intent::State::Standing ? (uint8_t)KILO_POSTURE_STAND : s == intent::State::Sitting ? (uint8_t)KILO_POSTURE_SIT
             : s == intent::State::Resting ? (uint8_t)KILO_POSTURE_REST : (uint8_t)0;
    }
    const char* down() override {
      intent::State s = m_.estimator_.state();
      return s == intent::State::OnBack ? "he is on his back" : s == intent::State::OnLeftSide ? "he lies on his left side"
             : s == intent::State::OnRightSide ? "he lies on his right side" : nullptr;
    }

   private:
    Mind& m_;
  };
  // the laptop's POSTURE and the end of its hold (net/host_server.h PostureHook): through posture() above
  class HostPostureHookImpl final : public HostPostureHook {
   public:
    explicit HostPostureHookImpl(Mind& m) : m_(m) {}
    bool posture(const char* name, int8_t balance) override { return m_.posture(name, balance, "laptop"); }

   private:
    Mind& m_;
  };
  // the remote's B1 (remote.h MeasureHook)
  class MeasureHookImpl final : public remote::MeasureHook {
   public:
    explicit MeasureHookImpl(Mind& m) : m_(m) {}
    bool active() override { return m_.measure_.active(); }
    const char* start() override;
    bool refused_battery() override { return m_.measure_.refused_battery(); }
    void stop(const char* why) override { m_.measure_.stop(why); }

   private:
    Mind& m_;
  };
  // the maker's battery judge (engine/maker.h BatteryJudge): move_battery
  class MakerBattery final : public engine::BatteryJudge {
   public:
    explicit MakerBattery(Mind& m) : m_(m) {}
    bool battery_allows(const char* move, char* why, uint32_t n) override { return m_.move_battery(move, why, n); }

   private:
    Mind& m_;
  };
  // the remote's B1 (remote.h RightingHook): the get-up asked by hand
  class RightingHookImpl final : public remote::RightingHook {
   public:
    explicit RightingHookImpl(Mind& m) : m_(m) {}
    const char* start() override;

   private:
    Mind& m_;
    char why_[96] = {};
  };
  class NoListener final : public Listener {
   public:
    int32_t accept() override { return -1; }
    Conn* conn(uint32_t) override { return nullptr; }
    uint32_t slots() const override { return 0; }
  };

  // The tree is paused while a laptop client holds the body, while an asked trick has him up from a nap
  // (alive_wake), and while a trick a key asked for is under way (the random mode goes on after it).
  static bool paused(void* arg) {
    const Mind* m = static_cast<Mind*>(arg);
    return m->host_controls() || m->trick_wake_ || m->remote_.trick_under_way();
  }
  static double seconds(void* arg) { return (double)static_cast<Mind*>(arg)->clock_.now_us() / 1e6; }
  bool liveness(uint64_t now);
  void ir_key(const kilo_event_t& e);
  bool forward_key(const remote::Key& key) const;
  bool lying(const kilo_telemetry_t& t) const;
  bool lying_rest();
  double head_held(int field) const;  // the SET_HEAD goal's pan (2) or tilt (4) in degrees, 0 when not held
  double head_tilt_now() const;      // where the head's tilt is now: a trick's, the hold's, the posture's
  void stats(uint64_t now);
  void lap(const char* what);  // the part of the pass called `what` ends now (watch_)
  void pass_end();
  record::Saver::Moment card_moment(uint64_t now);
  bool body_limp() const;

  Clock& clock_;
  MindConfig cfg_;
  LogRing log_;
  SerialLink link_;
  NoListener no_listener_;
  Listener* listener_;
  HostServer host_;
  engine::Walker walker_;
  tricks::TrickPlayer player_;
  engine::Maker maker_;  // every trick made (engine/maker.h), for the keys, the laptop, the behaviour and the idle moves
  MakerBattery maker_battery_;
  perception::Percepts percepts_;
  Body body_;
  behaviour::Runner runner_;
  RunnerHook runner_hook_;
  remote::RemoteControl remote_;
  measure::Measure measure_;
  MeasureHookImpl measure_hook_;
  intent::Estimator estimator_;
  intent::Intent intent_;
  PostureHookImpl posture_hook_;
  HostPostureHookImpl host_posture_hook_;
  bool host_intent_ = false;  // the intent under way is the laptop's (its hold does not cancel it)
  // a posture asked while a trick played (posture()): asked once the player is free
  struct Deferred {
    bool on;
    intent::State goal;
    int8_t balance;
    double tempo;
  } deferred_ = {false, intent::State::Unknown, -1, 1.0};
  char deferred_who_[24] = {};
  RightingHookImpl righting_hook_;

  intent::Cmd prior_ = intent::Cmd::None;  // intent_cmd() when no SET_POSTURE goal is latched
  uint32_t prior_play_ = 0;                // the trick play whose end set prior_
  uint32_t state_entered_[intent::kStates] = {};  // how often the estimate entered each state (METRICS "state:")
  void estimate_step(const kilo_telemetry_t& t);
  power::Sleep sleep_;  // light sleep after A7 or lying idle (power/sleep.h)
  guard::DistanceGuard guard_;
  behaviour::Alive alive_;
  bool sitting_variant_ = false;  // the runner's sitting variant (the guard's)
  sound::SoundPlayer sound_;
  sound::Chatter chatter_;        // the behaviour's own sounds (A5)
  bool was_asleep_ = false;       // light sleep, the last pass
  bool floor_seen_ = false;       // lying_rest(): the ultrasonic read the floor under his nose
  uint64_t floor_seen_us_ = 0;    // ... last at
  bool ready_said_ = false;       // Ready signalled (ready_step())
  bool ready_held_ = false;       // ... not yet: the card flash check runs (hold_ready())
  void ready_step();
  uint32_t hisses_said_ = 0;      // the guard's RED reactions hissed at
  signals::EyeLanguage eyes_;     // what the eyes show (signal/)
  signals::EyeDriver eye_driver_;  // ... sent as SET_EYES
  uint32_t key_failures_seen_ = 0;  // the remote's refused or failed keys signalled
  uint32_t key_battery_seen_ = 0;  // the remote's battery refusals signalled (Signal::RefusedBattery)
  bool righting_on_ = false;        // a righting intent runs (B1's or the automatic one; its end: done or failed)
  uint32_t righting_cancels_ = 0;   // ... the intents' cancelled count when it started
  bool gave_up_said_ = false;       // ... it gave up on the floor (GaveUp already signalled)
  bool righting_battery_ = false;   // ... the battery refused it (RefusedBattery already signalled)
  void signal_events();             // the remote's refusals, the righting's end, the saves: once a pass
  // The get-up from a side or his back: who asks ("remote B1", "automatic"); null when it
  // starts, else why not.
  const char* right_him(const char* who);
  char right_why_[96] = {};
  // Automatic righting: lying still on a side or his back, he rights himself (righting_step, once a pass).
  static constexpr uint64_t kAutoRightBootUs = 10000000;  // not in the first 10 s after the start
  static constexpr uint64_t kAutoRightStillUs = 2000000;  // lying this long, still as on a floor ...
  static constexpr int16_t kAutoRightRateA16 = 4 * 16;    // ... every rate under 4 deg/s (a16/s) ...
  static constexpr int16_t kAutoRightDriftA16 = 2 * 16;   // ... and the attitude within 2 deg of where it began
  static constexpr uint8_t kAutoRightConfidence = 80;     // the state estimate this sure of where he lies
  void righting_step();
  uint64_t lie_still_since_ = 0;    // the strict stillness began (0: not lying still)
  // the alive layer's Standing mode (idle_standing()): nothing asked of him since (0: not yet looked), and
  // the keys pressed then
  uint64_t idle_since_us_ = 0;
  uint32_t idle_keys_ = 0;
  int16_t lie_pitch_ = 0, lie_roll_ = 0;  // ... the attitude then
  uint32_t lie_tel_ = 0;            // the TELEMETRY count it last looked at
  bool lie_spent_ = false;          // this lying spell's automatic get-up is used (tried, refused or stopped)
  const char* lie_held_ = nullptr;  // why it waits (logged once a spell, on a change)
  uint32_t auto_rightings_ = 0;     // automatic get-ups started
  void eyes_step();
  bool head_centred_ = false;     // the head held straight ahead for a walk (head_for_walk)
  bool flinch_pending_ = false;   // the guard's lean back, once the sitting move it stopped has ended
  void head_for_walk();
  bool alive_wake(bool calm);
  uint16_t posture_seen_ = 0xFFFFu;  // the SET_POSTURE goal last seen (code, flags): a change moves the body
  void posture_moves();
  void sound_events();
  // Low battery, judged at rest (power/battery.h RestedBattery): the eyes' orange.
  bool tired_ = false;
  void battery_step();
  // Signs of a failing supply (docs/how-it-works.md, the battery), each a warning with the pack's voltage and
  // what played: the Pi's own under-voltage flag (asked once a second), the board restarting while the Pi
  // ran (on_reboot), and the board up much longer than this mind at the first STATS (the Pi restarted while
  // the board kept its power).
  static constexpr uint64_t kThrottledEveryUs = 1000000;
  static constexpr uint32_t kBodyAheadS = 60;  // the board up this much longer than the mind: it kept power
  void supply_step(uint64_t now);
  void what_plays(char* out, uint32_t n);
  void pack_now(char* out, uint32_t n);
  uint16_t last_batt_mv_ = 0;     // the last TELEMETRY's batt_mv (0: none), kept across a board restart
  uint64_t throttled_next_us_ = 0;
  uint32_t throttled_ = 0;
  bool throttled_known_ = false;
  bool body_ahead_checked_ = false;
 public:
  bool tired() const { return tired_; }
  // The battery at rest in percent (what the behaviour runner and the eyes judge by); false if none.
  bool rested_pct(double* pct) const;
 private:
  bool trick_playing() const;     // a trick other than the alive layer's small moves
  bool idle_standing();           // the alive layer's Standing mode may run (behaviour/alive.h)
  record::Recorder recorder_;
  record::Metrics metrics_;
  record::Saver* saver_ = nullptr;
  uint64_t unsafe_at_us_ = 0;  // the last pass that was not safe for the card
  bool card_safe_ = false;
  LinkListener* tap_ = nullptr;

  // the snapshot's last EVENTs (BodyState.events)
  behaviour::Snapshot::Event events_[behaviour::Snapshot::kEvents] = {};
  int n_events_ = 0;
  uint32_t event_count_ = 0;

  uint64_t started_us_ = 0;
  bool behaviour_on_ = false;     // the runner was started (by the config or by A5)
  uint64_t runner_started_us_ = 0;  // ...at this time: the first tick's grace runs from here
  bool stamping_ = true;
  bool paused_ = false;  // the last pass found the UART taken (flasher or update)
  PassWatch watch_;      // each pass: how long, and its longest part
  bool trick_wake_ = false;  // an asked trick (A5) has him up: the tree paused until the asked tricks are done
  BodyReading reading_;  // the body's calibration and params, after each of its boots
  bool stats_asked_ = false;
  uint8_t stats_seq_ = 0;
  uint64_t next_stats_us_ = 0;
};

}  // namespace kilo

#endif
