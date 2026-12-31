// mind: the whole mind core in one object, so a platform's main loop is a
// dozen lines.
//
//   LogRing      the RAM log (every line also goes to the platform's Log)
//   SerialLink   the body link (link/)
//   Walker       the walk's POSE stream (planner/)
//   TrickPlayer  every move the engine makes, as POSE keys with its prediction (tricks/)
//   Requests     the one path every move is asked through (request/): who asks, what, the answer,
//                recorded; it alone starts the trick player and the walker, asks the maker (engine/maker.h,
//                which it owns) and sends a posture goal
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
//   Kilo         what he is and is now (state/kilo.h): the body, the battery, the pose (the last
//                TELEMETRY and the last POSE sent), the posture (what
//                was asked, and what he is: the state estimate, intent/estimate.h,
//                from every TELEMETRY), who has the body (state/owner.h, written by
//                Requests alone); each a typed record when it changes
//   BodyReading  after each body boot: its calibration and params into the log and the
//                recording, JOINTS once a second, IMU_RAW every tick (link/body_reading.h)
//   Intent       "be standing / sitting / resting" (intent/intent.h): the
//                only way to stand, sit or rest: the remote's B6 and A7, the
//                behaviour's postures, the guard's sit, the laptop's POSTURE;
//                each step the engine's move from the model
//
//   static Mind mind(serial, clock, platform_log, &listener, cfg);  // ~150 KB: static
//   mind.attach_log(new LogEntry[LogRing::kLines], LogRing::kLines);  // the log's history, once
//   mind.attach_recorder(storage, record::kStoreBytes);  // the flight recorder's RAM, once
//   mind.attach_saver(*new record::Saver(...));          // with an SD card
//   mind.start();                // the port is open: HELLO_REQ
//   for (;;) mind.poll();        // a few ms apart; never blocks
//
// One pass of poll(): stamp the mind's liveness, serve the laptop, then
// (unless the flasher or an update has the UART) poll the link, collect the command
// slot's answer for its owner (the trick player, the STATS poll) before
// anyone may send another, and run the walker, the trick player, the
// remote and the behaviour runner. Who may move him does not hang on that
// order: each asks the request path, which judges by rank (request/request.h).
//
// Liveness: poll()
// stamps link.mark_alive() once per pass. One cooperative loop runs every
// part, so a pass that returns is the proof that nothing is stuck: a hung
// component never returns and the stamp stops, which is what the body's
// watchdog needs. The one thing a pass cannot prove is that the behaviour
// runner keeps ticking (its 10 Hz grid could stall with the loop alive), so
// with a runner the stamp also needs a tick within [loops.mind] runner_stall_ms (10 s of
// grace before the first).
//
// Who has the body is the request path's to say (request/request.h). While the
// laptop's controller holds it (CONTROL take=1) the remote's keys are refused (the
// refused signal) and the behaviour runner is paused. The remote's A5 starts the runner; while it
// runs a trick key plays its trick (the runner paused meanwhile) and every
// other key but A5 stops it and does its own action (remote/remote.h).
#ifndef KILO_MIND_MIND_H
#define KILO_MIND_MIND_H
#include <stdint.h>
#include "behaviour/alive.h"
#include "behaviour/runner.h"
#include "guard/guard.h"
#include "intent/intent.h"
#include "link/body_reading.h"
#include "util/str.h"
#include "cross/landing.h"
#include "cross/settle.h"
#include "link/serial_link.h"
#include "measure/head_sweep.h"
#include "measure/measure.h"
#include "net/host_server.h"
#include "perception/percepts.h"
#include "engine/walker.h"
#include "platform.h"
#include "platform_net.h"
#include "power/battery.h"
#include "power/sleep.h"
#include "record/metrics.h"
#include "map/worker.h"
#include "vision/worker.h"
#include "record/recorder.h"
#include "record/saver.h"
#include "remote/remote.h"
#include "request/request.h"
#include "signal/signal.h"
#include "sound/player.h"
#include "state/kilo.h"
#include "stream/ledger.h"
#include "stream/stage.h"
#include "tricks/player.h"
#include "util/logring.h"
#include "util/pass_watch.h"

namespace kilo {

struct MindConfig {
  uint32_t mind_build = 0;      // STATUS.mind_build (the git hash's first 8 hex digits)
  bool remote = false;          // the IR remote's keys act (the kernel turns it on)
  bool balance = false;         // SET_BALANCE on from the start, with the model's gains
  uint64_t seed = 0;            // the behaviour RNG's seed (logged)
  const behaviour::Personality* personality = nullptr;  // null: behaviour::kPersonality
  uint32_t stats_period_ms = 0;  // > 0: STATS_REQ this often, the answer logged ("body STATS: ...")
  bool light_sleep = false;     // A7: LIMP once still, light sleep after 30 s of nothing (power/sleep.h; KILO_LIGHT_SLEEP)
  bool guard = guard::kDefaultOn;  // the distance guard (guard/guard.h; kilo guard on|off --host at run time)
  // The battery each named move needs (request/request.h battery_allows): the spec's table, learned from the recordings on
  // this pack; a host test gives one of its own.
  power::MoveTable battery_moves = power::spec_moves();
  // What he has been shown to do (limits/limits.h), likewise.
  limits::Evidence limits = limits::spec_evidence();
  // Kilo's sounds (sound/player.h): the table the build packed (sound::kSounds) and the
  // platform's output; without either every play request is a counted no-op.
  const sound::Sound* sounds = nullptr;
  uint32_t sound_count = 0;
  sound::SoundOutput* sound_output = nullptr;
  bool sound = sound::kDefaultOn;              // kilo sound on|off --host at run time
  // The model's numbers other than the source's (a study on the host); they outlive the Mind. Null: the source's.
  const ModelNumbers* numbers = nullptr;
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
                   public measure::SweepHost,
                   public intent::IntentHost,
                   public ChangeGate,
                   public TrickHook,
                   public FrameTap {
 public:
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
  // The camera (it outlives the Mind; already started, or found missing). Before start(). Nothing here looks at
  // its pictures: the Mind watches whether they arrive and serves them to the laptop.
  void attach_camera(camera::Camera& c);
  // The worker that looks at the camera's frames (vision/worker.h), made on that camera and on kilo().body; it
  // outlives the Mind. own_core: someone else runs its step(); else the loop does, a frame a pass. Before start().
  void attach_vision(vision::Worker& v, bool own_core);
  // Who says how long the sensor gathers light for a picture (attach_vision gives sight's worker): what a look's rate goes by.
  void attach_exposed(const camera::Exposed& e) { exposed_ = &e; }
  // How fast a look turns the head now, deg/s: the head's own rate, and while sight follows points no faster than a share
  // ([loops.explore] look_blur_share) of the rate at which a picture still shows its tracks (vision/follow.h follow_dps).
  double look_dps() const;
  // The worker that works out where he is (map/worker.h), as that one. What it has around him is kilo().around.
  void attach_map(map::Worker& m, bool own_core);
  record::Saver* saver() { return saver_; }
  record::Metrics& metrics() { return metrics_; }
  // Nothing moves and nothing needs the loop: the card may be written.
  bool card_safe() const { return card_safe_; }

  LogRing& log() { return log_; }
  SerialLink& link() { return link_; }
  // (asked for a move, or stopped, through the request path alone)
  const engine::Walker& walker() const { return walker_; }
  const tricks::TrickPlayer& player() const { return player_; }
  const watch::Watch& move_watch() const { return move_watch_; }
  request::Requests& requests() { return req_; }
  const request::Requests& requests() const { return req_; }
  engine::Maker& maker() { return req_.maker(); }
  perception::Percepts& percepts() { return percepts_; }
  remote::RemoteControl& remote() { return remote_; }
  HostServer& host() { return host_; }
  record::Recorder& recorder() { return recorder_; }
  const BodyReading& body_reading() const { return reading_; }
  behaviour::Runner& runner() { return runner_; }
  power::Sleep& sleep() { return sleep_; }
  bool behaviour_active() const { return behaviour_on_ && !runner_.stopped(); }
  // The behaviour runs in the exploring mode's setting (C7), not the random mode's (A5).
  bool exploring() const { return behaviour_active() && runner_.context().exploring; }
  bool poweroff_requested() const { return runner_.poweroff_requested(); }
  // A laptop's controller sent REBOOT (and has its OK): restart the platform.
  bool reboot_requested() const { return host_.reboot_requested(); }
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
  // FrameTap: every frame both ways; a POSE sent is Kilo::now.sent's, and all go to the flight recorder
  void on_frame(bool tx, uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len, uint64_t now) override;
  // remote::TrickNotes
  void refused(const char* trick, const char* why) override { recorder_.trick_refused(trick, why); }
  // What Kilo is and what he is now (state/kilo.h): every part of the mind reads the battery here.
  const state::Kilo& kilo() const { return kilo_; }
  // record::MetricsSource
  uint32_t metric_lines() override;
  void metric_line(uint32_t i, char* out, uint32_t n) override;
  // guard::GuardHost
  void sit_and_behave() override;
  bool looked_at() override;
  const char* not_now() override;
  intent::State still() override;
  void notice() override;
  bool flinch() override;
  bool may_back(double mm) override;
  bool known_thing() override;
  // ChangeGate: no board flash or kernel update while a walk or trick runs.
  const char* change_refusal() override;
  // How he lies now (state/lying.h).
  state::Lying lying() override;
  // TrickHook: the laptop's TRICK (the original firmware's tricks, engine/skill.h) goes to the remote as a key would
  const char* laptop_trick(const char* name) override;
  void guard_did(const kilo_rec_guard_t& g, const char* why, const char* gait) override {
    recorder_.typed(KILO_WALK_RECORD_GUARD, &g, sizeof g, why, gait);
  }
  // sound::SoundHost
  void sound_began(const kilo_rec_sound_t& s, const char* name, const char* asked, const char* why) override {
    recorder_.typed(KILO_WALK_RECORD_SOUND, &s, sizeof s, name, asked, why);
  }
  // measure::MeasureObserver: the run into the flight recorder
  void measure_begin(const kilo_rec_measure_begin_t& b) override { recorder_.measure_begin(b); }
  void measure_step(const kilo_rec_measure_step_t& s, const char* experiment, const char* phase) override {
    recorder_.measure_step(s, experiment, phase);
  }
  void measure_base(const kilo_rec_measure_base_t& b, const char* experiment) override {
    recorder_.measure_base(b, experiment);
  }
  void measure_tip(const kilo_rec_measure_tip_t& t, const char* experiment, const char* phase, const char* how) override {
    recorder_.measure_tip(t, experiment, phase, how);
  }
  void measure_end(const kilo_rec_measure_end_t& e, const char* why) override;
  measure::Measure& measure() { return measure_; }
  bool sweeping() const { return sweep_.on(); }
  bool sweep_look(const measure::SweepLook& look) override;
  bool sweep_sight(bool on) override;
  // intent::IntentHost
  void intent_moves() override;
  void say_settled();
  void sensor_failed();
  void blind_step();
  void own_move(double seconds_long, uint8_t what = KILO_OWN_MOVE_BODY);
  const ModelNumbers::Loops::Mind& waits() const { return kilo_.body.numbers.loops.mind; }
  const ModelNumbers::Loops::Percepts& touches() const { return kilo_.body.numbers.loops.percepts; }
  void feel();
  void intent_gave_up_down() override;
  bool battery_allows(const char* move, char* why, uint32_t n) override;
  void intent_did(const kilo_rec_intent_t& i, const char* why) override {
    recorder_.typed(KILO_WALK_RECORD_INTENT, &i, sizeof i, why);
  }
  void intent_step(const kilo_rec_intent_step_t& s, const char* move) override {
    recorder_.typed(KILO_WALK_RECORD_INTENT_STEP, &s, sizeof s, move);
  }
  void get_up_tried(const kilo_rec_get_up_t& g, const char* still, const char* caught) override {
    recorder_.typed(KILO_WALK_RECORD_GET_UP, &g, sizeof g, still, caught);
  }
  void ways_tip(const kilo_rec_way_tips_t& w, const char* point) override {
    recorder_.typed(KILO_WALK_RECORD_WAY_TIPS, &w, sizeof w, point);
  }
  void travel_cut(const kilo_rec_travel_t& t, const char* move) override {
    recorder_.typed(KILO_WALK_RECORD_TRAVEL, &t, sizeof t, move);
  }
  const intent::Estimator& estimator() const { return kilo_.now.sensed.estimator; }
  intent::Intent& intent() { return intent_; }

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

  // The laptop's MAINTENANCE (net/host_server.h).
  const char* maintenance(uint8_t mode, kilo_host_maintenance_status_t* st);
  uint8_t maintenance_held();
  // The laptop's SIGHT_SESSION: every working picture recorded for a while, or no more (vision/worker.h).
  kilo_host_sight_session_status_t sight_session(uint8_t mode);
  // A mode that looks about puts sight to use, or ends that (state/kilo.h Sight), through the request path: why not, or null.
  const char* sight_wanted(bool on) {
    const request::Answer a = req_.ask(request::Request::seeing(request::Asker::Behaviour, on));
    return a.accepted ? nullptr : a.detail;
  }
  // The laptop's MAP: what the map holds; forgotten, or saved now (map/worker.h, record/saver.h MapStore).
  kilo_host_map_status_t map_asked(uint8_t mode);
  // The laptop's LIE_DOWN: before the mind leaves the board alone.
  kilo_host_lying_t lie_down(bool down);

 private:
  // the behaviour layer's body (behaviour/body.h BodyIface) and percepts (behaviour/runner.h PerceptSource)
  class Body final : public behaviour::BodyIface, public behaviour::PerceptSource {
   public:
    explicit Body(Mind& m) : m_(m) {}
    void snapshot(behaviour::Snapshot& out) override;
    bool posture(const char* name, int8_t balance) override;
    bool look(double pan, double tilt) override;
    bool head(double* pan, double* tilt, double* dps) override;
    const state::Around* around() override { return m_.kilo_.around->here.any ? m_.kilo_.around : nullptr; }
    uint8_t walk(bool turn, bool left, double mm_s) override;
    void walk_stop() override;
    bool walking() override { return m_.kilo_.now.owner.walking(); }
    bool standing() override;
    bool free() override;
    bool sat() override;
    void acted(const kilo_rec_act_t& a) override { m_.recorder_.typed(KILO_WALK_RECORD_ACT, &a, sizeof a); }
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
    bool start(request::Asker who, bool exploring, const char** what) override;
    void stop() override;
    bool exploring() override { return m_.exploring(); }
    bool look_about(const char** what) override;
    bool trick(const char** what) override;
    const char* trick_refused(uint8_t* reason) override;

   private:
    Mind& m_;
    char what_[48] = {};
  };
  // the remote's posture keys (remote.h PostureHook): through the request path's named postures
  class PostureHookImpl final : public remote::PostureHook {
   public:
    explicit PostureHookImpl(Mind& m) : m_(m) {}
    request::Answer posture(request::Asker who, const char* name, int8_t balance, const char* words) override {
      return m_.req_.posture(who, name, balance, words);
    }
    uint8_t where() override { return m_.kilo_.now.sensed.where(); }
    uint8_t at() override { return state::posture_at(m_.kilo_.now); }
    const char* down() override { return m_.kilo_.now.sensed.down_words(); }

   private:
    Mind& m_;
  };
  // the laptop's POSTURE, the REST before a restart (net/host_server.h PostureHook):
  // through the request path as the laptop's; stand, sit, rest and calib set the wish as B6, A7 and C5 do (the get-up
  // first while he is down), the board's own states go straight to the request path
  class HostPostureHookImpl final : public HostPostureHook {
   public:
    explicit HostPostureHookImpl(Mind& m) : m_(m) {}
    bool posture(const char* name, int8_t balance) override {
      if (str_eq(name, "stand") || str_eq(name, "sit") || str_eq(name, "rest") || str_eq(name, "balance") ||
          str_eq(name, "calib"))
        return m_.remote_.laptop_posture(name, balance);
      return m_.req_.posture(request::Asker::Laptop, name, balance, "laptop").accepted;
    }
    const char* refused() override { return m_.req_.last().detail; }
    bool rest_before_restart() override {
      return m_.req_.ask(request::Request::goal(request::Asker::Laptop, KILO_POSTURE_REST, request::Check::Unchecked))
          .accepted;
    }
    const char* maintenance(uint8_t mode, kilo_host_maintenance_status_t* st) override { return m_.maintenance(mode, st); }
    kilo_host_sight_session_status_t sight_session(uint8_t mode) override { return m_.sight_session(mode); }
    kilo_host_map_status_t map(uint8_t mode) override { return m_.map_asked(mode); }
    kilo_host_lying_t lie_down(bool down) override { return m_.lie_down(down); }
    void holds(bool control, bool flash, bool update) override {
      m_.req_.mode(KILO_ACTIVITY_FLASH, flash);
      m_.req_.mode(KILO_ACTIVITY_UPDATE, update);
      m_.req_.mode(KILO_ACTIVITY_LAPTOP, control);
    }

   private:
    Mind& m_;
  };
  // the remote's B1 (remote.h MeasureHook)
  class MeasureHookImpl final : public remote::MeasureHook {
   public:
    explicit MeasureHookImpl(Mind& m) : m_(m) {}
    request::Answer start() override { return m_.measure_.start(m_.kilo_.now.battery); }
    void stop(const char* why) override { m_.measure_.stop(why); }

   private:
    Mind& m_;
  };
  // the get-up for a wish (remote.h RightingHook): B1, any move key or the laptop's stand while he is down
  class RightingHookImpl final : public remote::RightingHook {
   public:
    explicit RightingHookImpl(Mind& m) : m_(m) {}
    request::Answer start(request::Asker who, bool then, bool* wait) override;
    request::Answer ran() override;

   private:
    Mind& m_;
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
    return m->kilo_.now.owner.laptop() || m->trick_wake_ || m->kilo_.now.owner.asked_trick();
  }
  static double seconds(void* arg) { return (double)static_cast<Mind*>(arg)->clock_.now_us() / 1e6; }
  bool liveness(uint64_t now);
  void ir_key(const kilo_event_t& e);
  bool forward_key(const remote::Key& key) const;
  double head_held(int field) const;  // the SET_HEAD goal's pan (2) or tilt (4) in degrees, 0 when not held
  void startle();
  // The behaviour's setting: the exploring mode's, or the random mode's. why: what ended the exploring mode besides a key
  // (enum key_reason: a core of sight's failed).
  void explore(bool on, uint8_t why = KILO_KEY_REASON_NONE);
  void behaviour_mode(uint8_t asker = state::kNobody);  // the behaviour runner began (who asked) or stopped: told to the request path
  void stats(uint64_t now);
  void lap(const char* what);  // the part of the pass called `what` ends now (watch_)
  void pass_end();
  // Before each frame to the board: how long it heard nothing, recorded when that is past its watchdog (SILENCE).
  void silence(uint64_t now);
  record::Saver::Moment card_moment(uint64_t now);

  Clock& clock_;
  MindConfig cfg_;
  state::Kilo kilo_;  // what he is and is now (kilo()); before the parts that hold a reference into it
  LogRing log_;
  SerialLink link_;
  NoListener no_listener_;
  Listener* listener_;
  HostServer host_;
  // the control loop's stages (protocol/streams.toml): what runs each where its inputs come, and what records
  // their times
  stream::Notes loop_notes_;
  stream::Runner loop_;
  stream::Ledger loop_ledger_;
  // His sources held against each other (cross/checks.h): what came of the motion sensor, and each check's own.
  void check_reading(const state::Reading& r);
  void check_frame(uint8_t type, const uint8_t* payload, uint8_t len);
  cross::BoardProto board_proto_;
  cross::BoardClock board_clock_;
  cross::Settle settle_;
  cross::Landing landing_;
  cross::Samples samples_;
  cross::Tilt tilt_;
  cross::JointsOff joints_off_;
  watch::Watch move_watch_;  // what he does against the model: the walker's, the player's
  engine::Walker walker_;
  tricks::TrickPlayer player_;
  request::Requests req_;  // every move asked (request/request.h): the maker's, the player's, the walker's, the postures
  kilo_rec_board_down_t down_said_ = {};  // as recorded last
  perception::OwnMove own_move_;
  perception::TouchExpected touch_expected_;
  kilo_rec_touch_expected_t touch_said_ = {};  // as recorded last
  perception::TouchResidual touch_residual_;
  perception::Percepts percepts_;
  Body body_;
  behaviour::Runner runner_;
  RunnerHook runner_hook_;
  remote::RemoteControl remote_;
  measure::Measure measure_;
  measure::HeadSweep sweep_;  // the head's slow sweep (kilo measure head): looks asked of the request path
  MeasureHookImpl measure_hook_;
  intent::Intent intent_;
  PostureHookImpl posture_hook_;
  HostPostureHookImpl host_posture_hook_;
  RightingHookImpl righting_hook_;

  uint32_t state_entered_[intent::kStates] = {};  // how often the estimate entered each state (METRICS "state:")
  state::Prior prior_ = {};             // what the state estimate is told besides the reading, as last recorded
  kilo_rec_still_t still_said_ = {};    // ... and what it made of it (STILL, RANGE), as last recorded
  kilo_rec_range_t range_said_ = {};
  kilo_rec_posture_error_t error_said_ = {};  // ... (POSTURE_ERROR)
  power::BoardSaid board_said_;
  uint64_t battery_at_us_ = 0;          // battery_now ran last
  uint64_t draw_said_us_ = 0;           // PACK_EXPECTED recorded last (0: none), and what drew then
  uint8_t draw_load_ = 0;
  uint32_t stretches_said_ = 0;         // the battery trend's, recorded (PACK_STRETCH)
  bool battery_said_once_ = false;
  kilo_rec_pack_state_t battery_said_ = {};  // Kilo's battery and posture as last recorded
  kilo_now_posture_t posture_said_ = {};
  bool posture_said_once_ = false;
  void sense(const kilo_telemetry_t& t);  // Kilo::now.reading and .sensed, every TELEMETRY
  void ask_posture();  // Kilo::now.asked: before every estimate, and before the alive layer reads it
  void record_posture();
  power::Sleep sleep_;  // light sleep after A7 or lying idle (power/sleep.h)
  guard::DistanceGuard guard_;
  behaviour::Alive alive_;
  bool sitting_variant_ = false;  // the runner's sitting variant (the guard's)
  sound::SoundPlayer sound_;
  sound::Chatter chatter_;        // the behaviour's own sounds (A5)
  bool was_asleep_ = false;       // light sleep, the last pass
  uint32_t gave_up_seen_ = 0;     // postures given up and he left as he was, as signal_events() saw them last
  uint8_t blind_held_ = KILO_KEY_REASON_NONE;  // up without a motion sensor: what refused his way down, as recorded last
  bool ready_said_ = false;       // Ready signalled (ready_step())
  bool ready_held_ = false;       // ... not yet: the card flash check runs (hold_ready())
  void ready_step();
  uint32_t hisses_said_ = 0;      // the guard's RED reactions hissed at
  signals::EyeLanguage eyes_;     // what the eyes show (signal/)
  signals::EyeDriver eye_driver_;  // ... sent as SET_EYES
  uint32_t key_failures_seen_ = 0;  // the remote's refused or failed keys signalled
  uint32_t key_battery_seen_ = 0;  // the remote's battery refusals signalled (Signal::RefusedBattery)
  bool righting_on_ = false;        // the get-up runs (whoever asked; its end: done or failed)
  uint32_t righting_cancels_ = 0;   // ... the intents' cancelled count when it started
  bool gave_up_said_ = false;       // ... it gave up on the floor (GaveUp already signalled)
  bool righting_battery_ = false;   // ... the battery refused it (RefusedBattery already signalled)
  bool righting_quiet_ = false;     // ... a wish asked it before its move: the wish's outcome is the signal
  void signal_events();             // the remote's refusals, the righting's end, the saves: once a pass
  void righting_began();            // a get-up started (whoever asked): the eyes busy, this spell's used
  // Automatic righting: lying still on a side or his back, he rights himself (righting_step, once a pass).
  // (spec [loops.righting]; how still is as on a floor: perception/stillness.h Floor)
  const Numbers<planner::real>::Loops::Righting& righting() const { return kilo_.body.righting; }
  void righting_step();
  const char* get_up_held(bool* wait);  // the guards every get-up keeps (lying still, sure; not on his end)
  uint64_t lie_from_us_ = 0;        // he is down on a side or his back since (0: he is not)
  uint64_t lying_still_us() const;
  // the alive layer's Standing mode (idle_standing()): nothing asked of him since (0: not yet looked), and
  // the keys pressed then
  uint64_t idle_since_us_ = 0;
  uint32_t idle_keys_ = 0;
  bool lie_spent_ = false;          // this lying spell's automatic get-up is used (tried, refused or stopped, or no fall: maintenance)
  bool lie_asked_ = false;          // a person has let him up by himself in this lying spell (A5), whether or not he fell
  const char* lie_held_ = nullptr;  // why it waits (logged once a spell, on a change)
  uint32_t auto_rightings_ = 0;     // automatic get-ups started
  void eyes_step();
  bool head_centred_ = false;     // the head held straight ahead for a walk (head_for_walk)
  uint64_t maintenance_since_us_ = 0;
  void head_for_walk();
  bool alive_wake(bool calm);
  uint16_t posture_seen_ = 0xFFFFu;  // the SET_POSTURE goal last seen (code, flags): a change moves the body
  void posture_moves();
  void sound_events();
  // The battery (Kilo::now.battery): the stage battery_now on every TELEMETRY, on what the board says of its
  // supply besides, and every battery_every_ms without either; a change is the log's line for tired and a record.
  void judge_battery(uint32_t seq);
  // The pack against the model (Kilo::now.pack_expected, pack_residual): the stages on every TELEMETRY, their records
  // [loops.battery] expect_every_ms apart and when what draws changes.
  void judge_draw();
  // The camera (Kilo::now.camera), camera_every_ms apart: a change in the log and as the CAMERA record, and what
  // its receiver counted as CAMERA_COUNTERS: with the first frame, once a minute, and when a frame was spoiled.
  void camera_step(uint64_t now);
  void sight_step();
  void sight_rules();
  void off_feet_now();
  bool sat_ = false;  // he sits, or is on his way up from it, by a posture of his own (off_feet_now)
  // The floor about his feet as he knows it from where he stands, when it is of now (map/footing.h around_fresh); else null.
  const state::Footing* footing() const;
  uint32_t sight_asked_as_ = 0;  // what he was (sight_state()) when the exploring mode last asked for sight; 0: not asked
  uint32_t sight_state() const;
  bool sight_rests_ = false;
  // The map's file between the estimator's worker and the card (record/saver.h MapStore).
  class MapKeeper final : public record::MapStore {
   public:
    explicit MapKeeper(Mind& m) : m_(m) {}
    uint8_t* map_room(uint32_t* most) override;
    void map_read(uint32_t n, bool unread = false) override;
    bool map_wait() override;
    const uint8_t* map_to_save(uint32_t* n) override;
    void map_saved(bool ok) override;
    File map_file() override { return file_; }
    void map_filed() override { file_ = File::Keep; }
    // He begins with none: there is no card.
    void no_card();
    // Once a pass: what the worker made of the file is known, and one he does not load is set aside; so is one its core
    // stopped over.
    void look();
    // Forget it: the worker's, and the card's.
    void forget();
    File file_ = File::Keep;
    bool asked_ = false;        // the worker has been told how he begins ...
    bool late_ = false, late_read_ = false;  // a card came after he began without one: its map is being read; has been
    uint32_t read_ = 0;         // ... with this much of the card's file
    bool file_failed_ = false;  // its core stopped with that file in its hands
    bool judged_ = false;       // ... and has said what came of it: nothing goes onto the card before
    bool forgotten_ = false;    // what is on its way to the card is of a map he has forgotten since
    uint32_t saved_bytes_ = 0;  // the file last put on the card
    uint16_t failed_ = 0;

   private:
    Mind& m_;
  } map_keeper_{*this};
  bool was_down_ = false;  // limp or in maintenance at the pass before: the map is saved as he goes
  void sight_use(uint8_t by, uint8_t why);
  void sight_failed(stream::Worker& w, uint8_t part);
  camera::Camera* camera_ = nullptr;
  vision::Worker* vision_ = nullptr;
  const camera::Exposed* exposed_ = nullptr;
  map::Worker* map_ = nullptr;
  bool vision_own_core_ = false, map_own_core_ = false;
  // Both of sight's cores are told what is heard from the body and said to it.
  void sight_heard(const cross::Sample& s, const state::Reading* r = nullptr);
  uint64_t camera_next_us_ = 0, camera_counted_us_ = 0;
  uint32_t camera_spoiled_ = 0;  // frames dropped, short or with errors, as recorded last
  // Signs of a failing supply (docs/how-it-works.md, the battery), each a warning with the pack's voltage and
  // what played: the Pi's own under-voltage flag (asked once a second), the board restarting while the Pi
  // ran (on_reboot), and the board up much longer than this mind at the first STATS (the Pi restarted while
  // the board kept its power).
  void supply_step(uint64_t now);
  void pack_now(char* out, uint32_t n);
  uint64_t throttled_next_us_ = 0;
  uint32_t throttled_ = 0;
  bool throttled_known_ = false;
  bool body_ahead_checked_ = false;
 public:
  bool tired() const { return kilo_.now.battery.tired(); }
 private:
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
  bool behaviour_on_ = false;     // the runner was started (by a key: A5, C7)
  uint64_t runner_started_us_ = 0;  // ...at this time: the first tick's grace runs from here
  bool stamping_ = true;
  bool paused_ = false;  // the last pass found the UART taken (flasher or update)
  PassWatch watch_;      // each pass: how long, and its longest part
  uint64_t said_to_board_us_ = 0;                 // the last frame to the board (0: none yet), and since then:
  uint8_t silent_why_ = KILO_SILENCE_WHY_PASS;
  uint64_t held_us_ = 0;                          // the longest part of a pass that has ended, and its name
  const char* held_ = "";
  bool trick_wake_ = false;  // an asked trick (A5) has him up: the tree paused until the asked tricks are done
  BodyReading reading_;  // the body's calibration and params, after each of its boots
  bool stats_asked_ = false;
  uint8_t stats_seq_ = 0;
  uint64_t next_stats_us_ = 0;
};

}  // namespace kilo

#endif
