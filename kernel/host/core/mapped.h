// mapped: the estimator of where he is and the map, the grid of the floor and what he would best do next (kernel/mind/map/) run over a recording, by the worker that runs it on
// Kilo (map/worker.h), from the recording's TRACKS and the body's streams alone. Replay (replay.h) tells the worker
// what the recording heard of the body and said to it (Replay::tells(worker())); feed() takes every record after it.
//
// A picture is run where the recording says the estimator ran it: at its WHERE, or at the TIMING that says where_now
// was left out. A stage's run goes as its TIMING says it went on Kilo (stream/stage.h Recorded), so what he left out for
// want of time is left out again and what is kept from one picture to the next is what he kept. Tracks the recording
// has and the estimator never got to (no room on its core: SHED MAP) have neither, and are passed over when a later
// picture's turn comes. He takes no picture before he knows what map he has, and says so first of all (MAP_FILE, map/worker.h
// hand()): the pictures a recording has from before that word he never took, and they are not run here either. A
// recording with TRACKS and no word of the estimator at all (made before it ran) is run picture by picture when it is
// over (finish()); one with the word and nothing after it (its records left out), as the TRACKS come.
//
// A boot that began with a map from the card (MAP_FILE LOADED) gives the same again only when it is begun with the
// same map (begin_with(): the file as it was backed up before that boot).
#ifndef KILO_HOST_CORE_MAPPED_H
#define KILO_HOST_CORE_MAPPED_H
#include <string.h>
#include <deque>
#include <map>
#include <memory>
#include <utility>
#include <vector>
#include "map/worker.h"
#include "proto/kilo_streams.h"
#include "vision/follow.h"

namespace kilo {

class Mapped final : stream::Recorded {
 public:
  explicit Mapped(const state::Body& body) : body_(body), worker_(std::make_unique<map::Worker>(clock_, body)) {
    worker_->as_recorded(this);
  }
  stream::Worker* worker() { return worker_.get(); }
  const map::Worker& estimator() const { return *worker_; }
  // The map he began the boot with, as the card's file had it (map/store.h). False: it is none he would load.
  bool begin_with(const uint8_t* file, uint32_t n) {
    begun_ = true;
    worker_->begin(file, n);
    return map::stored(file, n).event == KILO_MAP_FILE_EVENT_LOADED;
  }

  // One record, after Replay::feed() of the same. made(): the records the estimator's stages made of it.
  void feed(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    made_.clear();
    clock_.t = t_us;
    if (kind == KILO_WALK_RECORD_MAP_FILE && !word_) {  // his first word: he begins here, with no picture from before it
      word_ = true;
      waiting_.clear();
      if (!begun_) begin_with(nullptr, 0);
    }
    if (worker_->began() == 0xFF) step();  // (before his first word too: what the body said meanwhile is taken in, as his core does)
    if (kind == KILO_WALK_RECORD_FRAME && n >= sizeof(kilo_rec_frame_t)) {
      kilo_rec_frame_t f;
      memcpy(&f, data, sizeof f);
      frames_[f.seq % kFrames] = {f.seq, (uint64_t)f.t_us_hi << 32 | f.t_us_lo};
    } else if (kind == KILO_WALK_RECORD_TRACKS && n >= sizeof(kilo_rec_tracks_t)) {
      auto r = std::make_unique<kilo_rec_tracks_t>();
      memcpy(r.get(), data, sizeof *r);
      waiting_.emplace_back();
      vision::tracks_of(*r, &waiting_.back());
      if (word_ && !recorded_ && waiting_.size() > kUnrecorded) unrecorded_ = true;
    } else if (kind == KILO_WALK_RECORD_TIMING && n >= sizeof(kilo_rec_timing_t)) {
      kilo_rec_timing_t t;
      memcpy(&t, data, sizeof t);
      if (t.stage == KILO_STAGE_WHERE_NOW || t.stage == KILO_STAGE_MAP_ADJUST || t.stage == KILO_STAGE_GRID_NOW || t.stage == KILO_STAGE_ACT_CHOOSE) {
        recorded_ = true, unrecorded_ = false;
        said_[{(uint32_t)t.seq, (uint8_t)t.stage}] = t.result;
        if (t.stage == KILO_STAGE_WHERE_NOW && t.result != KILO_STAGE_RESULT_RAN && t.result != KILO_STAGE_RESULT_OVERRAN) picture(t.seq);
      }
    } else if (kind == KILO_WALK_RECORD_WHERE && n >= sizeof(kilo_rec_where_t)) {
      kilo_rec_where_t w;
      memcpy(&w, data, sizeof w);
      recorded_ = true, unrecorded_ = false;
      picture(w.frame);
    } else if (kind == KILO_WALK_RECORD_MAP_FILE && n >= sizeof(kilo_rec_map_file_t)) {
      kilo_rec_map_file_t f;
      memcpy(&f, data, sizeof f);
      if (f.event == KILO_MAP_FILE_EVENT_CLEARED) worker_->clear();
    }
    while (unrecorded_ && !waiting_.empty()) picture(waiting_.front().frame);
    if (waiting_.empty() || !begun_) step();  // (nothing waits for its turn: what the body said is taken in as it comes)
  }
  void finish() {
    made_.clear();
    if (!word_) {  // (no word of the estimator in all of it: every picture, now)
      if (!begun_) begin_with(nullptr, 0);
      step();
      unrecorded_ = true;
    }
    while (unrecorded_ && !waiting_.empty()) picture(waiting_.front().frame);
  }
  const std::vector<stream::Note>& made() const { return made_; }

 private:
  struct Set final : Clock {
    uint64_t t = 0;
    uint64_t now_us() override { return t; }
  };
  struct Frame {
    uint32_t seq = 0;
    uint64_t t_us = 0;
  };
  static constexpr uint32_t kFrames = 256;
  static constexpr size_t kUnrecorded = 16;  // more pictures than his core ever holds: nothing of the estimator is recorded

  uint8_t result(uint8_t stage, uint32_t seq) override {
    const auto at = said_.find({seq, stage});
    if (at != said_.end()) return at->second;
    // (a recording of the estimator from before it kept a grid says nothing of these two: he did not run them)
    const bool later = stage == KILO_STAGE_GRID_NOW || stage == KILO_STAGE_ACT_CHOOSE;
    return later && recorded_ ? (uint8_t)KILO_STAGE_RESULT_SKIPPED_LATE : (uint8_t)KILO_STAGE_RESULT_RAN;
  }
  void step() {
    while (worker_->step()) {}
    for (const stream::Note* n = worker_->made(); n != nullptr; n = worker_->made()) {
      made_.push_back(*n);
      worker_->made_taken();
    }
  }
  // The estimator's turn at the picture `seq`.
  void picture(uint32_t seq) {
    if (!begun_) return;  // (before his first word he takes none)
    while (!waiting_.empty() && waiting_.front().frame < seq) waiting_.pop_front();
    if (waiting_.empty() || waiting_.front().frame != seq) return;
    const Frame& f = frames_[seq % kFrames];
    const uint64_t t_us = f.seq == seq ? f.t_us : 0;
    // (he ran it then, whether the body had said enough or not: the clock is past his wait for it)
    const uint64_t now = clock_.t, past = t_us + (uint64_t)body_.numbers.loops.sight.body_wait_ms * 1000u;
    if (clock_.t < past) clock_.t = past;
    worker_->hand(waiting_.front(), t_us, 0);
    waiting_.pop_front();
    step();
    clock_.t = now;
    said_.erase(said_.begin(), said_.lower_bound({seq + 1, 0}));
  }

  const state::Body& body_;
  Set clock_;
  std::unique_ptr<map::Worker> worker_;
  Frame frames_[kFrames] = {};
  std::deque<vision::Tracks> waiting_;
  std::map<std::pair<uint32_t, uint8_t>, uint8_t> said_;  // (picture, stage): what came of its run
  bool recorded_ = false, unrecorded_ = false, begun_ = false;
  bool word_ = false;  // the recording has said how he began (its first MAP_FILE)
  std::vector<stream::Note> made_;
};

}  // namespace kilo

#endif
