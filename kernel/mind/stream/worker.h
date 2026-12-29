// worker: what every worker of sight is (vision/worker.h on core 2: the pictures; map/worker.h on core 3: where he is), so
// that a core of its own is one thing and not two. Each has two sides, which share nothing but channels neither waits at:
//
//   the worker's  step(): what the loop heard from the body and said to it comes in, in time order, then the worker's own work
//                 (work()): its stages, run by its Runner (stream/stage.h), each held to its budget and its time recorded
//   the loop's    heard(), said(): the body link's streams, handed over; take(): the small records into the flight
//                 recorder; close(), idle(): for a restart and maintenance
//
// A worker that fails, fails alone. A fault on its core ends that core's work for the rest of the boot (fault(), called by the
// platform's handler on the core itself, src/cores.h), and so does a turn of its work that does not end (look(), the loop's
// watch): step() does nothing any more, what it is handed is let go, and what it had made whole is still taken. CORE_FAULT
// says which core, the stage that was running and where; Kilo::now.sight.failed holds it.
//
// On the Pi step() has a core of its own (src/cores.h), so nothing of it is the control loop's; in the host program and the
// tests the loop calls it itself, once a pass, so a run is the same every time.
#ifndef KILO_MIND_STREAM_WORKER_H
#define KILO_MIND_STREAM_WORKER_H
#include <stdint.h>
#include "cross/samples.h"
#include "record/recorder.h"
#include "state/pose.h"
#include "state/reading.h"
#include "stream/ledger.h"
#include "stream/stage.h"

namespace kilo {
namespace stream {

class Worker {
 public:
  // ---- the worker's side ----
  // One turn of its work; false when there was nothing to do.
  bool step();
  // The work on its core is over: what ended it (enum core_fault_kind), at which instruction, asking for which address,
  // called from where. On the core that failed, in the state the fault left it: it only writes down. The first is kept.
  void fault(uint8_t kind, uint32_t pc = 0, uint32_t at = 0, uint32_t lr = 0);

  // ---- the loop's side ----
  // Once a pass: whether its work has failed, and whether a turn of it has lasted too long ([loops.sight] hang_ms).
  // True the first time it has: said (fallen()) is what CORE_FAULT records.
  bool look(uint64_t now_us);
  bool failed() const { return __atomic_load_n(&fault_state_, __ATOMIC_ACQUIRE) != kWorks; }
  const kilo_rec_core_fault_t& fallen() const { return fault_; }
  // A sample of the motion sensor (r: the reading, when it is one's); a frame sent that says where the joints are to be
  // (state::Sent), with the last reading then. One that finds no room is counted (SHED).
  void heard(const cross::Sample& s, const state::Reading* r = nullptr);
  void said(uint64_t at_us, uint8_t type, const uint8_t* payload, uint8_t len, const state::Reading& now);
  // Whether something his steps do not explain moves him (state/reading.h OffFeet), as it changes: in its place among what the
  // body said, so a picture's stages have it as it was at the picture.
  void told(const state::OffFeet& off_feet);
  // Nothing more to be done by the worker (a restart comes; maintenance: until it is over): idle() once what is under
  // way is done. What it had made is still recorded.
  void close(bool on = true) { __atomic_store_n(&closed_, on ? 1u : 0u, __ATOMIC_SEQ_CST); }
  bool idle() const { return __atomic_load_n(&busy_, __ATOMIC_SEQ_CST) == 0 || failed(); }
  // What the stages' records said so far.
  const Ledger& ledger() const { return ledger_; }
  // Over a recording (stream/stage.h Recorded): its stages' runs go as the recording says they went, and whoever runs the
  // worker takes its small records one by one in place of take(): the oldest waiting (null: none), and done with it.
  void as_recorded(Recorded* r) { runner_.as_recorded(r); }
  const Note* made() const { return notes_.front(); }
  void made_taken() { notes_.pop(); }

  // Called whenever something was handed to the worker, from whichever core did: its own may sleep.
  using Wake = void (*)(void* ctx);
  void set_wake(Wake wake, void* ctx) { wake_ = wake, wake_ctx_ = ctx; }

 protected:
  // why: SHED's word for what this worker had no room for. core: the one it has on the Pi.
  Worker(Clock& clock, const state::Body& body, uint8_t why, uint8_t core);
  ~Worker() = default;

  // The worker's own: false when there was nothing to do. closed: it takes nothing new.
  virtual bool work(bool /*closed*/) { return false; }

  // What came from the body, up to and with the first sample taken at until_us or later: samples_, sent_ and reading_ are then
  // as they were at that moment, whenever the worker got to it. False: that sample has not come yet, or nothing after it
  // that says its tick is whole.
  bool take_body(uint64_t until_us);
  void take_body() { take_body(UINT64_MAX); }
  void wake() {
    if (wake_ != nullptr) wake_(wake_ctx_);
  }
  // Every small record waiting, and what found no room, into the recorder.
  void take(record::Recorder& rec, uint64_t now_us);

  Clock& clock_;
  const ModelNumbers& numbers_;
  Notes notes_;
  Runner runner_;
  cross::Samples samples_;  // the worker's own, of what came through it
  state::Sent sent_;
  state::Reading reading_;  // the last
  state::OffFeet off_feet_;

 private:
  static constexpr uint8_t kOffFeet = 0xFF;  // (no frame's type)
  // One thing from the body link.
  struct FromBody {
    uint8_t type = 0;  // of a frame sent; 0: a sample, of a reading when `now` is one; kOffFeet: `off_feet`
    state::OffFeet off_feet;
    uint64_t at_us = 0;
    uint8_t len = 0;
    uint8_t payload[sizeof(kilo_pose_t)] = {};
    state::Reading now;
    cross::Sample sample;
  };
  FromBody* claim(bool sent);

  Channel<FromBody, 256> body_;  // 1.5 s of all there is; what finds no room: lost_
  uint32_t busy_ = 0, closed_ = 0;
  uint32_t turns_ = 0;  // begun so far
  enum : uint32_t { kWorks = 0, kFails = 1, kSaid = 2 };  // (kFails: fault_ is being written)
  uint32_t fault_state_ = kWorks;
  kilo_rec_core_fault_t fault_ = {};
  Wake wake_ = nullptr;
  void* wake_ctx_ = nullptr;

  Ledger ledger_;  // the loop's from here on
  const uint8_t why_;
  // What found no room in body_, samples and frames sent, since the boot; and as recorded last.
  uint32_t lost_[2] = {}, lost_said_[2] = {};
  uint32_t turn_seen_ = 0;    // look(): the turn under way at the pass before, and since when
  uint64_t turn_from_us_ = 0;
  bool told_ = false;
};

}  // namespace stream
}  // namespace kilo

#endif
