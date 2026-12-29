// stage: the mechanism that runs the stages of the one model (docs/how-it-works.md, "Streams, stages and
// loops"). A stage is a plain function: the body, its inputs, its one output. Which inputs, which output and
// what it may cost are its row in protocol/streams.toml ([stages], [streams]); the generated proto/kilo_streams.h
// has a type for each (streams::Reduce ...), so a call is direct, and one given another stream does not compile.
// A stage knows no clock, no hardware and no other stage: the same function runs over a recording.
//
// Runner is one worker's: run<streams::X>() times the stage and says what came of it (TIMING). A stage that
// could not end before the deadline by its budget, or went over its budget the last time, is not run this
// time (once: the next time it is tried again), so a slow one costs itself and not the ones after it. A stage of
// the control loop (kLoop: what he is, his battery) is never left out: everything after it reads what it makes.
//
// Over a recording the clock says nothing of what a stage could afford on Kilo: there the recording's own TIMING says
// which runs he left out, and the same are left out again (Runner::as_recorded), so that what is kept from one run to the
// next is what he kept.
//
// Notes is the worker's way to the recorder for its small records, whole and in order; the loop takes them
// (stream/ledger.h). One that finds no room is counted, by its kind, in lost().
#ifndef KILO_MIND_STREAM_STAGE_H
#define KILO_MIND_STREAM_STAGE_H
#include <stdint.h>
#include "platform.h"
#include "proto/kilo_protocol.h"
#include "proto/kilo_streams.h"
#include "stream/channel.h"
#include "util/mem.h"

namespace kilo {
namespace stream {

// One small record on its way from a worker to the recorder.
struct Note {
  uint8_t kind;  // enum walk_record
  uint8_t len;
  uint8_t data[40];  // the longest there is (put() refuses a longer one when it is compiled)
};

class Notes {
 public:
  static constexpr uint32_t kKinds = streams::kRecordKinds;
  template <typename S>
  void put(uint8_t kind, const S& s) {
    static_assert(sizeof s <= sizeof(Note::data), "a note is small");
    Note* n = ring_.claim();
    if (n == nullptr) {
      __atomic_store_n(&lost_[kind], lost_[kind] + 1, __ATOMIC_RELAXED);
      return;
    }
    n->kind = kind;
    n->len = (uint8_t)sizeof s;
    mem_copy(n->data, &s, sizeof s);
    ring_.publish();
  }
  // The reader's side.
  const Note* front() const { return ring_.front(); }
  void pop() { ring_.pop(); }
  uint32_t lost(uint8_t kind) const { return __atomic_load_n(&lost_[kind], __ATOMIC_RELAXED); }

 private:
  Channel<Note, 256> ring_;  // more than a second of sight's core, which makes some 200 a second; what finds no room is counted
  uint32_t lost_[kKinds] = {};
};

// What a recording says came of a stage's run on one item (enum stage_result): RAN when it says nothing of it.
struct Recorded {
  virtual uint8_t result(uint8_t stage, uint32_t seq) = 0;

 protected:
  ~Recorded() = default;
};

class Runner {
 public:
  Runner(Clock& clock, const state::Body& body, Notes& notes) : clock_(clock), body_(body), notes_(notes) {}
  const state::Body& body() const { return body_; }
  // Over a recording: each run goes as the recording says it went on Kilo, whatever the clock here says.
  void as_recorded(Recorded* r) { recorded_ = r; }
  // The stage running now (its id; any core may ask).
  static constexpr uint8_t kNoStage = 0xFF;
  uint8_t running() const { return __atomic_load_n(&running_, __ATOMIC_RELAXED); }

  // Run stage S on the item `seq` of its inputs. deadline_us: when the next one comes. out: null when its last
  // outputs are all still waiting. True: out is written.
  // (in: its inputs, then the memory it works in, when the table gives it any.)
  template <typename S, typename... In>
  bool run(uint32_t seq, uint64_t deadline_us, typename S::Out* out, In&&... in) {
    uint64_t start = clock_.now_us();
    uint8_t skip = out == nullptr                       ? KILO_STAGE_RESULT_SKIPPED_FULL
                   : S::kLoop                           ? KILO_STAGE_RESULT_RAN
                   : over_[S::kId]                      ? KILO_STAGE_RESULT_SKIPPED_OVER
                   : start + S::kBudgetUs > deadline_us ? KILO_STAGE_RESULT_SKIPPED_LATE
                                                        : KILO_STAGE_RESULT_RAN;
    if (recorded_ != nullptr && out != nullptr && !S::kLoop) {
      skip = recorded_->result(S::kId, seq);
      if (skip == KILO_STAGE_RESULT_OVERRAN) skip = KILO_STAGE_RESULT_RAN;
    }
    if (skip != KILO_STAGE_RESULT_RAN) {
      if (skip == KILO_STAGE_RESULT_SKIPPED_OVER) over_[S::kId] = false;
      note(S::kId, skip, seq, start, 0);
      return false;
    }
    __atomic_store_n(&running_, S::kId, __ATOMIC_RELAXED);
    S::run(body_, in..., out);
    uint32_t took = (uint32_t)(clock_.now_us() - start);
    __atomic_store_n(&running_, kNoStage, __ATOMIC_RELAXED);
    over_[S::kId] = took > S::kBudgetUs;
    note(S::kId, over_[S::kId] ? KILO_STAGE_RESULT_OVERRAN : KILO_STAGE_RESULT_RAN, seq, start, took);
    return true;
  }

 private:
  void note(uint8_t stage, uint8_t result, uint32_t seq, uint64_t start, uint32_t took) {
    kilo_rec_timing_t t;
    t.stage = stage;
    t.result = result;
    t.seq = seq;
    t.start_us = (uint32_t)start;
    t.took_us = took;
    notes_.put(KILO_WALK_RECORD_TIMING, t);
  }

  Clock& clock_;
  const state::Body& body_;
  Notes& notes_;
  Recorded* recorded_ = nullptr;
  bool over_[streams::kStages] = {};
  uint8_t running_ = kNoStage;
};

// The sink filter EVERY (enum sink_filter): one item in a period.
class Every {
 public:
  explicit constexpr Every(uint64_t period_us) : period_us_(period_us) {}
  bool due(uint64_t t_us) const { return !any_ || t_us - last_us_ >= period_us_; }
  void took(uint64_t t_us) {
    any_ = true;
    last_us_ = t_us;
  }

 private:
  uint64_t period_us_, last_us_ = 0;
  bool any_ = false;
};

}  // namespace stream
}  // namespace kilo

#endif
