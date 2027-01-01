// recorder: the flight recorder. From boot, everything the mind sees and
// does goes into one RAM stream (record/flight.h), whether or not Kilo is
// walking: every body link frame both ways (HEARTBEAT only counted), every
// log line (the LogRing's tap), and during a walk or a trick what the
// mind knew. A run (a walk, a trick) is a span of the stream, opened and
// closed by RUN records and listed in the run index (WALK_LIST); the laptop
// fetches a run's span or any time range (kilo runs --host --fetch, kilo
// record fetch) and analyses it afterwards (kilo log walk|trick FILE).
//
// What the mind decided goes in as typed records (protocol/wire.toml "The typed records": their structs, and
// protocol/streams.toml: who reads each); `kilo log --host` shows them to a person as they are made, in the laptop's words (tools/kilo/logs/said.py). All of a
// run's carry its id:
//   a walk       RUN BEGIN, WALK_BEGIN (the pack, the builds, the servos' lag in the model), WALK_GOAL (asked,
//                changed, queued), WALK_TIMING (what the planner chose, at the stream's start and at each change),
//                WALK_ASK (the same as the solver takes it), SWAY and PLAN on each tick planned, PLANNER when its
//                counters move, on each reading the watch's streams, LEAN and HEADING, WALK_STOP; at its end WALK_HEADING, WALK_ODOMETRY, WALK_END, RUN END
//   a trick      (the player, polled) RUN BEGIN, PLAY_BEGIN, PLAY_FRAME for each keyframe, PLAY_START at its start on
//                the body: the keyframes' times count from there; the watch's streams on each reading; PLAY_STOP: from
//                there its keys are the landing's or the way back's; VERDICT, PLAY_END, RUN END. The alive layer's
//                small moves are plays without a run: the same records, run 0.
//   the self-    a run of kind TRICK (the host protocol has walks and tricks; its label tells it apart), label
//   measurement  "measure=self end=REASON": MEASURE_BEGIN, MEASURE_STEP, MEASURE_BASE, MEASURE_TIP, MEASURE_END
// Anywhere: START first of all, GYRO_OFFSET, REQUEST, KEY, INTENT, CHOICE, TRICK_CHOICE, GUARD, SIGNAL, SOUND, LOOP once a second,
// BOOT, FLASH, RESTART, PI_POWER, and the beliefs on each change (kNow).
// The frames themselves (TELEMETRY: the measured pitch and roll at every
// tick; the POSE keys and the end posture's SET_POSTURE) are in the stream anyway.
// A run stays RECORDING for KILO_HOST_WALK_POSTROLL_MS after its end, so
// its fetch (from KILO_HOST_WALK_PREROLL_MS before its start) has both rolls.
//
// Cost: an append is a header and a copy of at most 255 bytes (no allocation).
#ifndef KILO_MIND_RECORD_RECORDER_H
#define KILO_MIND_RECORD_RECORDER_H
#include <stdint.h>
#include "link/serial_link.h"
#include "engine/walker.h"
#include "platform.h"
#include "record/flight.h"
#include "record/events.h"
#include "record/metrics.h"
#include "proto/kilo_streams.h"
#include "tricks/player.h"

namespace kilo {
namespace record {

// The storage the platforms allocate, of the Pi's 1 GB: about a quarter of an hour with the camera's pictures (247 KB/s
// of them), most of a day without (4 KB/s idle, 7 KB/s walking).
constexpr uint32_t kStoreBytes = 256u << 20;

struct Run {
  uint32_t id;          // 1.. in this boot; an earlier boot's: boot << 20 | id
  uint8_t kind;         // KILO_RUN_KIND_*
  uint8_t flags;        // KILO_WALK_FLAGS_*
  uint8_t text_len;
  uint8_t reserved;
  uint32_t feet;        // POSE frames sent (walks)
  uint64_t start_us;    // the mind's clock at its start (a walk's setup, a trick's start)
  uint64_t end_us;      // ... at its end; 0 until then
  char text[KILO_HOST_WALK_TEXT_MAX];  // WALK_INFO.text
};

class Recorder final : public FrameTap, public engine::WalkObserver, public Log, public EventLog {
 public:
  static constexpr uint32_t kMaxRuns = 256;
  static constexpr uint64_t kPreRollUs = KILO_HOST_WALK_PREROLL_MS * 1000ull;
  static constexpr uint64_t kPostRollUs = KILO_HOST_WALK_POSTROLL_MS * 1000ull;

  Recorder(Clock& clock, const SerialLink& link);

  // storage: the platform's block (kStoreBytes). Without it nothing is recorded.
  // start_us: the clock at the mind's start (0 of its log's times).
  void attach(uint8_t* storage, uint32_t bytes, uint32_t mind_build, uint64_t start_us);
  bool attached() const { return flight_.ready(); }
  FlightStore& flight() { return flight_; }
  const FlightStore& flight() const { return flight_; }
  void set_metrics(Metrics* m) { metrics_ = m; }

  // Every pass: the trick player's state (a play began, was acknowledged,
  // ended), and the end of runs' post-rolls.
  void poll(const tricks::TrickPlayer& player);
  // The remote refused to start a trick (battery, USB power, the player busy).
  void trick_refused(const char* trick, const char* why);
  // A remote key arrived and goes to its action (KEY ACCEPTED; a trick started within 5 s of it is
  // by REMOTE), or the laptop asked for a trick (by LAPTOP).
  void key_arrived(uint16_t arg, const char* grid, const char* label);
  void laptop_asked();
  // EventLog: a key's outcome, a move refused for the battery, the behaviour's choice.
  void foreseen(const char* name, const kilo_rec_foresee_t& asked, const kilo_rec_foreseen_t& says, const kilo_rec_check_t& check) override;
  void make(const kilo_rec_make_t& asked, const char* name) override { typed_at(clock_.now_us(), KILO_WALK_RECORD_MAKE, &asked, sizeof asked, name); }
  void made(const kilo_rec_made_t& m, const char* name, const char* why) override {
    typed_at(clock_.now_us(), KILO_WALK_RECORD_MADE, &m, sizeof m, name, why, "");
  }
  void move_refused(const char* move, const char* why) override { trick_refused(move, why); }
  void key_outcome(uint16_t arg, const char* grid, const char* label, uint8_t outcome, uint8_t reason,
                   const char* detail) override;
  void request(uint8_t asker, uint8_t what, bool accepted, uint8_t reason, uint8_t check, uint8_t posture, uint32_t id,
               const char* name, const char* detail) override;
  void choice(const char* chosen, const char* reason, uint8_t energy, uint8_t curiosity, uint8_t sociability,
              uint8_t arousal) override;
  void trick_choice(uint8_t event, bool asked, const char* trick, const char* why) override {
    const kilo_rec_trick_choice_t c = {event, (uint8_t)(asked ? 1 : 0)};
    typed(KILO_WALK_RECORD_TRICK_CHOICE, &c, sizeof c, trick, why);
  }
  void board_ask(const kilo_rec_board_ask_t& a) override { typed(KILO_WALK_RECORD_BOARD_ASK, &a, sizeof a); }
  // Kilo's posture as the mind holds it, whenever it changed (state/sensed.h: what was asked, what he is).
  void posture(const kilo_now_posture_t& p) { typed(KILO_WALK_RECORD_POSTURE, &p, sizeof p); }
  // What the arbiter was told (state/owner.h).
  void turn(const kilo_rec_turn_t& t, const char* name) override { typed(KILO_WALK_RECORD_TURN, &t, sizeof t, name); }
  // Who has the body, whenever it changed (state/owner.h); name: the move under way.
  void activity(const kilo_now_activity_t& a, const char* name) override {
    typed(KILO_WALK_RECORD_ACTIVITY, &a, sizeof a, name != nullptr ? name : "");
  }
  // The wish, on every change (state/want.h).
  void want(const kilo_now_want_t& w, const char* grid, const char* name, const char* detail) override {
    typed(KILO_WALK_RECORD_WANT, &w, sizeof w, grid != nullptr ? grid : "", name != nullptr ? name : "",
          detail != nullptr ? detail : "");
  }
  // The Pi's supply (enum pi_power_event): its get_throttled bits; for RESTARTED both uptimes.
  void pi_power(uint8_t event, uint32_t throttled, uint32_t board_up_s = 0, uint32_t mind_up_s = 0);
  // The battery as the mind judges it now (Kilo::now.battery), whenever it changed.
  void camera(const kilo_now_camera_t& c);
  void battery(const kilo_rec_pack_state_t& b);
  void pack_refused(const kilo_rec_pack_refusal_t& r, const char* move) override { typed(KILO_WALK_RECORD_PACK_REFUSAL, &r, sizeof r, move); }
  // The boot flash check could not write its result to the card (flash/cardflash.h).
  void result_lost() {
    kilo_rec_card_t c = {};
    c.event = KILO_CARD_EVENT_RESULT_LOST;
    typed(KILO_WALK_RECORD_CARD, &c, sizeof c, "");
  }
  // The platform's records: the loop's second, the build at boot.
  void loop(const kilo_rec_loop_t& l) { typed(KILO_WALK_RECORD_LOOP, &l, sizeof l); }
  void boot(const kilo_rec_boot_t& b, const char* marker) { typed(KILO_WALK_RECORD_BOOT, &b, sizeof b, marker); }
  // One typed record: the struct, then up to three texts (each ended by a 0, the last by the record's end).
  void typed(uint8_t kind, const void* s, uint32_t n, const char* a = nullptr, const char* b = nullptr,
             const char* c = nullptr) {
    typed_at(clock_.now_us(), kind, s, n, a, b, c);
  }
  // ---- sight (vision/worker.h) ----
  // Is there room for item `seq` of this kind, a picture or its blocks (one the table lets give way, streams::gives_way)? Not when too
  // much waits for the card (unsaved_seq: the first block not on it), nor when the card's room is nearly all
  // taken by boots nobody has fetched (card_pct); the limits: [loops.sight] shed_*. One turned away is counted and said (SHED), and so is
  // the end of it. What the body, the mind and he himself did is never asked: it always goes in.
  bool admit(const ModelNumbers& n, uint8_t kind, uint32_t seq, uint32_t unsaved_seq, uint32_t card_pct);
  // In a sight session what gives way but the whole frames (gives_way 1) may wait as far as [loops.sight] session_kb, and after it
  // until no more waits than the whole frames may.
  void session(bool on) { session_ = on, roomy_ = roomy_ || on; }
  // One part of a picture: h, then n bytes.
  void picture(uint8_t kind, const kilo_rec_picture_t& h, const uint8_t* data, uint32_t n) {
    flight_.append(kind, clock_.now_us(), &h, sizeof h, data, n);
  }
  void blocks(const kilo_rec_blocks_t& b) { flight_.append(KILO_WALK_RECORD_BLOCKS, clock_.now_us(), &b, sizeof b); }
  void tracks(const kilo_rec_tracks_t& t) { flight_.append(KILO_WALK_RECORD_TRACKS, clock_.now_us(), &t, sizeof t); }
  // Items of the kind not recorded since boot (always 0 for a kind that never gives way).
  uint32_t shed(uint8_t kind) const { return streams::giver(kind) < streams::kGivers ? shed_[streams::giver(kind)].count : 0; }

  // The self-measurement's run: opened with its script and model, closed with its end (each: its run and builds are
  // filled in here).
  void measure_begin(kilo_rec_measure_begin_t m);
  void measure_step(kilo_rec_measure_step_t s, const char* experiment, const char* phase);
  void measure_base(kilo_rec_measure_base_t b, const char* experiment);
  void measure_tip(kilo_rec_measure_tip_t t, const char* experiment, const char* phase, const char* how);
  void measure_end(kilo_rec_measure_end_t e, const char* why);

  // A run is open or in its post-roll.
  bool recording() const { return walk_ != 0 || trick_ != 0 || measure_ != 0 || tail_end_us_ != 0; }
  // Moving now: a walk, a trick or a measurement run open (the card saver waits).
  bool in_run() const { return walk_ != 0 || trick_ != 0 || measure_ != 0; }
  uint64_t last_run_end_us() const { return last_end_us_; }
  uint32_t runs_total() const { return next_id_ - 1; }
  // The oldest run with an id above after (0: the oldest kept), or null.
  const Run* run_after(uint32_t after) const;
  const Run* find(uint32_t id) const;
  uint32_t runs_kept() const { return n_runs_; }
  // Runs whose index entries changed since the saver last took them.
  uint32_t runs_changed() const { return runs_changed_; }
  // The blocks a run's fetch covers, from its pre-roll to its post-roll
  // (false: not in RAM, or still recording).
  bool span(const Run& r, uint32_t* first_seq, uint32_t* last_seq) const;

  // Log: every line (LogRing::set_tap)
  void write(LogLevel level, const char* line) override;
  // FrameTap
  void on_frame(bool tx, uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len, uint64_t now) override;
  // Nothing happens: he is in maintenance or asleep (the mind's word, state/owner.h). While it lasts, and nothing changes,
  // the board's streams are kept once in [loops.record] quiet_every_s (on_frame). False: every frame is kept.
  void quiet(bool on, uint64_t now) {
    if (on && !quiet_) stirred_us_ = now;  // (its beginning is a change: the seconds after it in full)
    quiet_ = on;
  }
  // engine::WalkObserver
  void on_walk_mark(const engine::Walker& w, engine::WalkMark mark) override;
  void on_walk_tick(const engine::Walker& w, const engine::TickPlan& tp, bool sent) override;
  void on_walk_stream(uint8_t kind, const void* data, uint32_t n) override { typed(kind, data, n); }

 private:
  // ---- nothing happens (quiet()) ----
  bool keeps(bool tx, uint8_t type, const uint8_t* payload, uint8_t len, uint64_t now);
  bool quiet_ = false;
  uint64_t stirred_us_ = 0;  // when something last changed: every frame is kept for quiet_after_s after it
  static constexpr uint32_t kRxKinds = 32, kSentKinds = 32;  // (a message's id folded into them: two that share a place are kept the oftener)
  uint64_t kept_us_[kRxKinds] = {};  // when a frame of each streaming message was last kept
  struct Sent {  // the last frame of each kind sent to the board
    uint8_t type = 0, len = 0;
    uint8_t payload[16] = {};
  } sent_[kSentKinds];
  struct Was {  // what of the last TELEMETRY says that something changed
    bool any = false;
    uint8_t mode = 0, owners = 0;
    uint16_t flags = 0;
    uint8_t limited = 0, support = 0, epoch = 0;
  } was_;
  void typed_at(uint64_t now, uint8_t kind, const void* s, uint32_t n, const char* a = nullptr,
                const char* b = nullptr, const char* c = nullptr);
  Run* begin_run(uint8_t kind, uint64_t now);
  void end_run(uint32_t id, uint64_t now);
  Run* run(uint32_t id);
  void run_mark(uint32_t id, uint8_t kind, uint8_t event, uint64_t now);
  void set_text(Run* r, const char* text);
  void walk_text(const engine::Walker& w, const char* end);
  void goal(uint8_t step, const engine::WalkGoal& g, uint64_t now);  // enum walk_goal_step
  void timing(bool begins, const engine::Walker& w, uint64_t now);
  void odometry(const engine::Walker& w, uint64_t now);
  void begin_trick(const tricks::TrickPlayer& p, uint64_t now);
  void end_trick(uint8_t reason, const char* why, uint32_t elapsed_ms, uint32_t expected, uint64_t now);
  void trick_header(const tricks::Trick& t, uint32_t id, uint32_t play, uint8_t speed, bool mirror, uint64_t now);
  void play_begin(const char* trick, uint32_t run, uint32_t play, uint64_t now, const tricks::Trick* t,
                  uint8_t speed, bool mirror);
  void verdict(const tricks::PlayResult& r, uint64_t now);
  void stop_record(const tricks::TrickPlayer& p, uint64_t now);
  void trick_text(Run* r);

  Clock& clock_;
  const SerialLink& link_;
  FlightStore flight_;
  Metrics* metrics_ = nullptr;
  uint32_t mind_build_ = 0;

  Run runs_[kMaxRuns] = {};
  uint32_t head_ = 0, n_runs_ = 0;  // the oldest entry, entries kept
  uint32_t next_id_ = 1;
  uint32_t runs_changed_ = 0;

  uint32_t walk_ = 0;      // the open walk run's id, 0 none
  uint32_t trick_ = 0;     // the open trick run's id
  uint32_t measure_ = 0;   // the open self-measurement run's id
  uint64_t tail_end_us_ = 0;  // the latest post-roll's end (0: none running)
  uint64_t last_end_us_ = 0;
  uint64_t last_key_us_ = 0;
  bool have_key_ = false;
  uint8_t last_by_ = KILO_PLAY_BY_OTHER;  // who asked last (a key, the laptop)

  uint32_t trick_play_ = 0;   // the player's play the trick run is for
  bool alive_ = false;        // following an alive layer's small move (a play without a run: run 0)
  bool following() const { return trick_ != 0 || alive_; }
  uint32_t judged_play_ = 0;  // the last play whose watch (off balance, refused) was counted
  void judge(const tricks::TrickPlayer& p, uint64_t now);
  const char* trick_name_ = "";
  bool play_marked_ = false;
  uint32_t checked_ = 0, stops_ = 0;  // the player's play whose CHECK, whose STOP_WAYS, is recorded
  void foreseen(const tricks::TrickPlayer& p, const tricks::PlayResult& r, uint64_t now);
  bool stop_marked_ = false;
  engine::SolverStats last_ = {};

  struct Shed {
    uint8_t why = KILO_SHED_WHY_RECORDED_AGAIN;
    uint32_t count = 0;
    uint64_t said_us = 0;
  };
  Shed shed_[streams::kGivers];  // by streams::giver
  bool session_ = false, roomy_ = false;  // session()
};

}  // namespace record
}  // namespace kilo

#endif
