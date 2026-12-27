// vision: the worker that sees. Its side (step()) takes each frame the camera has, says so (FRAME), runs the
// stages of sight on it (stream/stage.h) and leaves what they make for the recorder; the loop's side
// (record()) puts that into the flight recorder, a piece of a picture a pass. On the Pi step() has a core of
// its own (src/cores.h), so nothing of it is the control loop's; in the host program and the tests the loop
// calls it itself, a frame a pass, so a run is the same every time.
//
//   FRAME      every frame the worker got to (a gap in seq is one it did not): seq and when, nothing else
//   REDUCED    every frame, small and grey; the last few stay in memory for the stages to come (reduced())
//   RAW        one whole frame in KILO_HOST_CAMERA_RAW_EVERY_S, as the sensor sent it
//   TIMING     each stage's every run, or why it did not run
//
// A picture is larger than a record may be: it goes in parts of KILO_HOST_RECORD_PICTURE_PART (rec_picture's
// offset), the reduced ones first. Whether there is room is asked once a picture, at its first part
// (Recorder::admit).
#ifndef KILO_MIND_CAMERA_VISION_H
#define KILO_MIND_CAMERA_VISION_H
#include <stdint.h>
#include "camera/camera.h"
#include "camera/stages.h"
#include "record/recorder.h"
#include "stream/stage.h"

namespace kilo {
namespace camera {

// Large (one packed frame): the platform allocates it once, before the start.
class Vision {
 public:
  Vision(Clock& clock, Camera& camera, const state::Body& body) : camera_(camera), runner_(clock, body, notes_) {}

  // ---- the worker's side ----
  // One frame, if there is a new one; false when there is nothing to do.
  bool step();
  // The reduced picture k frames back (0: the newest), for the stages after it; null if there was none.
  const Reduced* reduced(uint32_t k) const { return reduced_.back(k); }

  // ---- the loop's side ----
  // Every small record waiting, and at most one part of a picture. unsaved_seq, card_pct: Recorder::admit's.
  void record(record::Recorder& rec, uint32_t unsaved_seq, uint32_t card_pct);
  // Nothing more to be done by the worker (a restart comes): idle() once the frame under way is done.
  void close() { __atomic_store_n(&closed_, 1u, __ATOMIC_SEQ_CST); }
  bool idle() const { return __atomic_load_n(&busy_, __ATOMIC_SEQ_CST) == 0; }

  // What the records said so far, per stage, for the metrics.
  struct Stage {
    uint32_t runs = 0, over = 0, skipped = 0, max_us = 0;
  };
  const Stage& stage(uint8_t id) const { return stage_[id]; }
  uint32_t frames() const { return frames_; }

 private:
  // at: how much of the picture under way is in the recorder already.
  template <typename C>
  bool send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
            uint32_t card_pct);

  Camera& camera_;
  stream::Notes notes_;
  stream::Runner runner_;
  stream::Channel<Reduced, 4> reduced_;  // a loop held up for three frames loses none
  stream::Channel<Packed, 1> raw_;
  stream::Every raw_every_{KILO_HOST_CAMERA_RAW_EVERY_S * 1000000ull};
  uint32_t last_seq_ = 0;  // the worker's
  uint32_t busy_ = 0, closed_ = 0;

  uint32_t reduced_at_ = 0, raw_at_ = 0;  // the loop's from here on
  uint32_t lost_said_ = 0, frames_ = 0;
  Stage stage_[streams::kStages];
};

}  // namespace camera
}  // namespace kilo

#endif
