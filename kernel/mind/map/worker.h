// map: the worker that works out where he is (stream/worker.h, on core 3): the back half of sight (docs/how-it-works.md, "Sight, the
// map and where he is"). Sight's core hands it each picture's tracks (vision/tracks.h), the loop what it hears of the body
// and says to it; it runs the estimator's stages on them (picture(): where_now, the grid of the floor, map_adjust when a keyframe was
// taken or he is lost, and last what he would best do next, which so gives way first), and what they make goes two ways: their records by its notes, as every worker's, which record() puts into the
// recorder; and what is around him to the loop (around()), which everything above reads.
//
// The order is the same on Kilo and over a recording. A picture's stages run once the body's streams have come as far as the
// moment the picture came, and have been given no more than that: samples_, sent_ and reading_ are then what they were at
// that moment, however late the core got to it. (A stage that works at an earlier moment, the picture's light, finds it in
// their history.) A body that says nothing is not waited for longer than [loops.sight] body_wait_ms, or than the next picture.
//
// The map outlives a boot as a file on the card (map/store.h). The worker takes no picture until it has been told how he
// begins (begin(): with the card's file, or with none), and MAP_FILE says when that was; it packs the map for the card when a keyframe was taken, no
// more often than [loops.map] save_every_s, and when asked (he goes limp, or into maintenance); and forgets it when
// asked (clear()). MAP_FILE says each. Reading and writing the card is the loop's side and the saver's
// (record/saver.h): here are only the bytes.
#ifndef KILO_MIND_MAP_WORKER_H
#define KILO_MIND_MAP_WORKER_H
#include <stdint.h>
#include "map/stages.h"
#include "map/store.h"
#include "state/around.h"
#include "stream/worker.h"
#include "vision/tracks.h"

namespace kilo {
namespace map {

// Large (the map, what the slow side works in, what is around him three times): the platform allocates it once, before the
// start.
class Worker : public stream::Worker {
 public:
  Worker(Clock& clock, const state::Body& body);

  // ---- sight's side (its core) ----
  // One picture's tracks, each picture's once and in their order; t_us: when it came (Frame::t_us), period_us: from one to
  // the next. One that finds no room is counted (SHED MAP, kind FRAME).
  void hand(const vision::Tracks& tracks, uint64_t t_us, uint32_t period_us);

  // ---- the loop's side ----
  // How he begins, once, before the first picture is taken: with the map of this file (file_room(), n bytes of it filled:
  // the card's), or with none (n 0; none: why, enum map_file_event). What came of it (over a recording, where the caller is
  // the worker's own core, at once): began().
  uint8_t* file_room() { return file_; }
  void begin(const uint8_t* file, uint32_t n, uint8_t none = KILO_MAP_FILE_EVENT_NONE);
  uint8_t began() const { return __atomic_load_n(&began_, __ATOMIC_ACQUIRE); }  // 0xFF: not yet
  // A card that came after he began without one: its file is read into file_room() after all. hold_file(): nothing more is
  // packed into those bytes; true once the worker has let go of them (asked each pass until then). begin_late(): n bytes of the
  // file are there (0: the card has none): he begins anew with that map, as at a start, and the piece he made meanwhile is
  // let go. began() is 0xFF until the worker has taken it, and then what came of it.
  bool hold_file();
  void begin_late(uint32_t n, uint8_t none = KILO_MAP_FILE_EVENT_NONE);
  // The map packed for the card, when there is one to save (null: none): it stays as it is until saved() says the card
  // has it, or has not.
  const uint8_t* to_save(uint32_t* n) const {
    *n = __atomic_load_n(&packed_, __ATOMIC_ACQUIRE);
    return *n != 0 ? file_ : nullptr;
  }
  void saved() { __atomic_store_n(&packed_, 0u, __ATOMIC_RELEASE); }
  // Pack it now (he goes limp, or into maintenance; a laptop asks), whether a keyframe was taken or not.
  void save_now() { __atomic_store_n(&save_asked_, 1u, __ATOMIC_RELEASE); }
  // Forget the map: he begins anew where he stands.
  void clear() { __atomic_store_n(&clear_asked_, 1u, __ATOMIC_RELEASE); }
  // The map as the last picture left it, in numbers (they may be a picture old).
  struct Holds {
    uint16_t keys = 0, landmarks = 0;
    uint16_t known = 0, walkable = 0;  // cells of the grid: free, blocked or an end of the floor; floor he may walk on
    bool begun = false, lost = false, adrift = false;
  };
  Holds holds() const;
  void record(record::Recorder& rec, uint64_t now_us);
  // The newest there is, for Kilo::around: it stays as it is until this is asked again.
  const state::Around& around();

 protected:
  struct Seen {
    uint64_t t_us = 0;
    uint64_t next_us = 0;  // when this picture's work is to be over: the next one comes
    vision::Tracks tracks;
  };
  // The estimator's stages on one picture.
  virtual void picture(const Seen& seen);
  stream::Channel<state::Around, 3> around_;  // (one the loop reads, one waiting, one being written)
  Estimate estimate_;
  Adjusted adjusted_;

 public:
  // The estimate as the last picture left it: for the tests and the laptop, which run this worker by themselves.
  const Estimate& estimate() const { return estimate_; }
  const Gridded& gridded() const { return gridded_; }
  const Chosen& chosen() const { return chosen_; }

 private:
  bool work(bool closed) override;
  void tell(const Estimate::Told& told);
  void count();
  bool pack(uint64_t now_us);
  bool take_file();
  AdjustWork adjust_work_;
  Gridded gridded_;
  Chosen chosen_;
  ChooseWork choose_work_;
  stream::Channel<Seen, 8> seen_;  // half a second of pictures
  uint32_t lost_ = 0, lost_said_ = 0;
  // the map's file: read into before the start, packed into after it
  uint8_t file_[kFileMost];
  uint32_t begin_n_ = 0, begin_asked_ = 0, packed_ = 0, save_asked_ = 0, clear_asked_ = 0;
  uint32_t late_ = 0;  // a late card's file: 0 none, 1 the bytes asked for, 2 let go of, 3 the file is in them
  uint8_t began_ = 0xFF, none_ = KILO_MAP_FILE_EVENT_NONE;
  bool begun_ = false, changed_ = false;  // the worker's own: begin() was taken in; the map is not as it was packed last
  uint64_t packed_us_ = 0;
  uint64_t gridded_us_ = 0;  // the moment of the picture the grid and the floor about his feet were last worked out at
  uint32_t holds_ = 0, cells_ = 0;  // Holds, in two words
};

}  // namespace map
}  // namespace kilo

#endif
