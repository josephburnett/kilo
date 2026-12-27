// recorder: the flight recorder. From boot, everything the mind sees and
// does goes into one RAM stream (record/flight.h), whether or not Kilo is
// walking: every body link frame both ways (HEARTBEAT only counted), every
// log line (the LogRing's tap), and during a walk or a trick what the
// mind knew. A run (a walk, a trick) is a span of the stream, opened and
// closed by RUN records and listed in the run index (WALK_LIST); the laptop
// fetches a run's span or any time range (kilo runs --host --fetch, kilo
// record fetch) and analyses it afterwards (kilo log walk|trick FILE).
// A walk's frames also download as a .kilolog (kilo/logs/kilolog.py, the
// raw frame format kilo log reads).
//
// A walk's records (protocol/wire.toml "The flight recorder", host.walk_format):
//   RUN BEGIN, MARK "walk id=N format=2 t0_us_hi=.. t0_us_lo=.. setup_us=0 mind_build=.. body_build=.."
//   MARK "setup ..."        the goal asked: pattern, direction, speed, balance
//   MARK "stream ..."       the stream began: the timing the planner chose
//   MARK "config ...", "model ...", "masses ..."   the planner's config, the body model
//   PLAN                    each tick planned (walk_plan)
//   PLANNER                 the hold, catch and wait counters, when they move
//   MARK "change ..." / "timing ..." / "stop ..." / "queued ..."
//   MARK "result ..." "error ..." "end ok=.. reason=..", RUN END
// A trick's (the trick player, polled), typed records (protocol/wire.toml "The typed records"):
//   RUN BEGIN, PLAY_BEGIN (the trick, its id, crc, design, speed, mirror, who asked, battery, mode, builds)
//   MARK "frames dur=a,b,.. hold=x,y,.. loop=start,end,repeats"   each keyframe's ticks at 1x
//   MARK "path names=a,b,.."  MARK "path predicted=p,q,.. band=B"   a move the model predicts the path of
//                           (the rear-up, engine/rear.h): each frame's name, the TELEMETRY nose up it
//                           predicts at the frame's end (tenths of a degree), the band the player holds
//   MARK "play speed=.. tick=.."  at the trick's start on the body: the keyframes' times count from here
//                           (tick: the body tick they count from, its low 16 bits)
//   MARK "model pitch=.." "model roll=.." "model wide=.. band=.." "model knot=.."   the model's path
//   WATCH                   each reading the watch judged: what it expected, the projection, the room
//   PLAY_STOP               the play stopped (the watch, or a stop asked; the landing): from here its keys
//                           are the landing's or the way back's, not the frames at their times from the play
//   PLAY_VERDICT            what the watch saw at worst, the servo load, how far it got
//   PLAY_END (DONE|STOPPED|PREEMPTED|FELL|FAILED|REFUSED, elapsed, expected ticks, battery, mode, why), RUN END
// The alive layer's small moves (alive_sit, alive_stand) are plays without a run: the same records, run 0.
// Anywhere in the stream: REQUEST (every move asked of the request path, its asker and its answer: request/
// request.h), KEY (a remote key: ACCEPTED when it goes to its action, then its outcome), STATE
// (the state estimate changed), CHOICE (the behaviour's), LOOP (the loop and link once a second), BOOT,
// PI_POWER. The log lines say the same for a person; the tools read these.
// The self-measurement (C5 twice, measure/measure.h): a run of kind TRICK (the
// host protocol has walks and tricks; its label tells it apart), label "measure=self end=REASON":
//   RUN BEGIN, MARK "measure id=N format=1 mind_build=.. body_build=.. script=1 tick0=.. ..."
//   MARK "model ...", "step i=.. exp=.. phase=.. t=.. tick=..", "tip exp=.. seen=.. x=..", "key ..."
//   MARK "end reason=DONE|STOPPED|FELL|ABORTED ticks=.. sent=.. ... why=..", RUN END
// The POSE it sent (each tick's feet and the model's attitude) and the TELEMETRY are in the stream.
// The run's label (WALK_INFO.text): "trick=NAME [stage=S of=N [reached=R]] end=REASON", S the
// highest stage allowed in the run, reached=R only when the play did not get to S's top.
// The frames themselves (TELEMETRY: the measured pitch and roll at every
// tick; the POSE keys and the end posture's SET_POSTURE) are in the stream anyway.
// A run stays RECORDING for KILO_HOST_WALK_POSTROLL_MS after its end, so
// its fetch (from KILO_HOST_WALK_PREROLL_MS before its start) has both rolls.
//
// Cost: an append is a header and a copy of at most 255 bytes (no
// allocation); a MARK line is formatted a handful of times per run.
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

// The storage the platforms allocate, of the Pi's 1 GB: about half an hour with the camera's pictures (157 KB/s
// of them), a day without (3 KB/s of link idle, 6 KB/s walking).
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
  void attach(uint8_t* storage, uint32_t bytes, uint32_t mind_build);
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
  void move_refused(const char* move, const char* why) override { trick_refused(move, why); }
  void key_outcome(uint16_t arg, const char* grid, const char* label, uint8_t outcome, uint8_t reason,
                   const char* detail) override;
  void request(uint8_t asker, uint8_t what, bool accepted, uint8_t reason, uint8_t check, uint8_t posture, uint32_t id,
               const char* name, const char* detail) override;
  void choice(const char* chosen, const char* reason, uint8_t energy, uint8_t curiosity, uint8_t sociability,
              uint8_t arousal) override;
  // Kilo's posture as the mind holds it, whenever it changed (state/sensed.h: what was asked, what he is).
  void posture(const kilo_now_posture_t& p) { typed(KILO_WALK_RECORD_POSTURE, &p, sizeof p); }
  // Who has the body, whenever it changed (state/activity.h); name: the move under way.
  void activity(const kilo_now_activity_t& a, const char* name) {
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
  void battery(const kilo_now_battery_t& b);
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
  // One part of a picture: h, then n bytes.
  void picture(uint8_t kind, const kilo_rec_picture_t& h, const uint8_t* data, uint32_t n) {
    flight_.append(kind, clock_.now_us(), &h, sizeof h, data, n);
  }
  void blocks(const kilo_rec_blocks_t& b) { flight_.append(KILO_WALK_RECORD_BLOCKS, clock_.now_us(), &b, sizeof b); }
  // Items of the kind not recorded since boot (always 0 for a kind that never gives way).
  uint32_t shed(uint8_t kind) const { return streams::giver(kind) < streams::kGivers ? shed_[streams::giver(kind)].count : 0; }

  // A MARK line into the stream, run or not (the distance guard's zone changes and actions).
  void note(const char* line) { mark_line(line, clock_.now_us()); }
  // The self-measurement's run (above): opened with its header's fields, closed with its end line.
  void measure_begin(const char* fields);
  void measure_end(const char* line, const char* reason, bool ok);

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
  // engine::WalkObserver
  void on_walk_mark(const engine::Walker& w, engine::WalkMark mark) override;
  void on_walk_tick(const engine::Walker& w, const engine::TickPlan& tp, bool sent) override;

 private:
  void typed_at(uint64_t now, uint8_t kind, const void* s, uint32_t n, const char* a = nullptr,
                const char* b = nullptr, const char* c = nullptr);
  Run* begin_run(uint8_t kind, uint64_t now);
  void end_run(uint32_t id, uint64_t now);
  Run* run(uint32_t id);
  void mark_line(const char* line, uint64_t now);
  void run_mark(uint32_t id, uint8_t kind, uint8_t event, uint64_t now);
  void set_text(Run* r, const char* text);
  void walk_text(const engine::Walker& w, const char* end);
  void goal_line(const char* word, const engine::WalkGoal& g, uint64_t now);
  void timing_line(const char* word, const engine::Walker& w, uint64_t now);
  void odometry_line(const engine::Walker& w, uint64_t now);
  void begin_trick(const tricks::TrickPlayer& p, uint64_t now);
  void end_trick(uint8_t reason, const char* why, uint32_t elapsed_ms, uint32_t expected, uint64_t now);
  void trick_header(const tricks::Trick& t, uint32_t id, uint32_t play, uint8_t speed, bool mirror, uint64_t now);
  void play_begin(const char* trick, uint32_t run, uint32_t play, uint64_t now, const tricks::Trick* t,
                  uint8_t speed, bool mirror);
  void verdict(const tricks::PlayResult& r, uint64_t now);
  void stop_record(const tricks::TrickPlayer& p, uint64_t now);
  void watch_sample(const tricks::TrickPlayer& p, uint64_t now);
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
  uint32_t watch_seen_ = 0;               // the player's watch samples already recorded

  uint32_t trick_play_ = 0;   // the player's play the trick run is for
  bool alive_ = false;        // following an alive layer's small move (a play without a run: run 0)
  bool following() const { return trick_ != 0 || alive_; }
  uint32_t judged_play_ = 0;  // the last play whose watch (off balance, refused) was counted
  void judge(const tricks::TrickPlayer& p, uint64_t now);
  void model_marks(const tricks::TrickPlayer& p, uint64_t now);
  const char* trick_name_ = "";
  bool play_marked_ = false;
  bool stop_marked_ = false;
  engine::SolverStats last_ = {};

  struct Shed {
    uint8_t why = KILO_SHED_WHY_RECORDED_AGAIN;
    uint32_t count = 0;
    uint64_t said_us = 0;
  };
  Shed shed_[streams::kGivers];  // by streams::giver
};

}  // namespace record
}  // namespace kilo

#endif
