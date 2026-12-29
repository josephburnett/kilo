// vision: the worker that sees. Its side (step()) takes each frame the camera has, says so (FRAME), runs the
// stages of sight on it (stream/stage.h) and leaves what they make for the recorder; the loop's side
// (record()) puts that into the flight recorder, a piece of a picture a pass. On the Pi step() has a core of
// its own (src/cores.h), so nothing of it is the control loop's; in the host program and the tests the loop
// calls it itself, a frame a pass, so a run is the same every time.
//
//   FRAME      every frame the worker got to (a gap in seq is one it did not): seq and when, nothing else
//   REDUCED    every frame, small and grey; the last few stay in memory for the stages after it (reduced())
//   MOTION     how each picture moved since the one before it; BLOCKS what every block of it did, for one pair in
//              [loops.sight] blocks_every_s
//   SIGHT_*    what the motion before should have been by the gyro and the head (cross/checks.h sight_check), and what is
//              left: the loop hands over what it hears and says to the body (heard(), said()); a picture late, so that all
//              of it has come
//   POINTS     what each working picture gave of corners, or why none; TRACKS the points he follows in it (follow.h), what
//              the back half of sight reads; TRACKS_RESIDUAL what they did together less MOTION and less the camera's turn
//   RAW        one whole frame in [loops.sight] raw_every_s, as the sensor sent it
//   EXPOSURE   how the sensor exposes, when that changed: asked once a frame after everything else, and not when the
//              next frame is too near ([loops.sight] exposure_us)
//   TIMING     each stage's every run, or why it did not run
//
// A picture is larger than a record may be: it goes in parts of KILO_HOST_RECORD_PICTURE_PART (rec_picture's
// offset), the reduced ones first. Whether there is room is asked once a picture, at its first part
// (Recorder::admit).
#ifndef KILO_MIND_VISION_WORKER_H
#define KILO_MIND_VISION_WORKER_H
#include <stdint.h>
#include "camera/camera.h"
#include "cross/checks.h"
#include "record/recorder.h"
#include "stream/ledger.h"
#include "stream/stage.h"
#include "vision/follow.h"
#include "vision/self_motion.h"

namespace kilo {
namespace vision {

// Large (one packed frame, what self_motion works in): the platform allocates it once, before the start.
class Worker {
 public:
  Worker(Clock& clock, camera::Camera& camera, const state::Body& body);

  // ---- the worker's side ----
  // One frame, if there is a new one; false when there is nothing to do.
  bool step();
  // The reduced picture k frames back (0: the newest), for the stages after it; null if there was none.
  const Reduced* reduced(uint32_t k) const { return reduced_.back(k); }

  // ---- the loop's side ----
  // A sample of the motion sensor (r: the reading, when it is one's); a frame sent that says where the joints are to be
  // (state::Sent), with the last reading then: what the pictures are held to. One that finds no room is counted (SHED).
  void heard(const cross::Sample& s, const state::Reading* r = nullptr);
  void said(uint64_t at_us, uint8_t type, const uint8_t* payload, uint8_t len, const state::Reading& now);
  // Every small record waiting, and at most one part of a picture. unsaved_seq, card_pct: Recorder::admit's.
  void record(record::Recorder& rec, uint64_t now_us, uint32_t unsaved_seq, uint32_t card_pct);
  // Nothing more to be done by the worker (a restart comes; maintenance: until it is over): idle() once the frame
  // under way is done. What it had made is still recorded.
  void close(bool on = true) { __atomic_store_n(&closed_, on ? 1u : 0u, __ATOMIC_SEQ_CST); }
  bool idle() const { return __atomic_load_n(&busy_, __ATOMIC_SEQ_CST) == 0; }

  // What the stages' records said so far.
  const stream::Ledger& ledger() const { return ledger_; }

 private:
  // at: how much of the picture under way is in the recorder already.
  template <typename C>
  bool send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
            uint32_t card_pct);

  void ask_exposure(uint32_t seq, uint64_t next_us);
  void track(const Working& w, uint32_t seq, uint64_t next_us);

  // One thing from the body link, for sight's core.
  struct FromBody {
    uint8_t type = 0;  // of a frame sent; 0: a sample, of a reading when `now` is one
    uint64_t at_us = 0;
    uint8_t len = 0;
    uint8_t payload[sizeof(kilo_pose_t)] = {};
    state::Reading now;
    cross::Sample sample;
  };
  void take_body();

  Clock& clock_;
  camera::Camera& camera_;
  const ModelNumbers& numbers_;
  stream::Notes notes_;
  stream::Runner runner_;
  stream::Channel<Reduced, 4> reduced_;  // a loop held up for three frames loses none
  stream::Channel<SelfMotionResult, 4> motion_;
  stream::Channel<Packed, 1> raw_;
  Working working_;                      // the worker's own
  stream::Channel<kilo_rec_tracks_t, 4> tracks_;  // TRACKS as it is recorded: a loop held up for three frames loses none
  Points points_;
  Followed followed_;                    // the tracks, and what follow keeps of them from one picture to the next
  TracksOff tracks_off_;
  PointsWork points_work_;
  FollowWork follow_work_;
  const SelfMotionResult no_motion_ = {};
  stream::Channel<FromBody, 256> body_;  // 1.5 s of all there is; what finds no room: lost_
  cross::Samples samples_;               // the worker's own, of what came through it
  state::Sent sent_;
  cross::Sight sight_;
  SelfMotionWork work_;
  stream::Every raw_every_{numbers_.loops.sight.raw_every_s * 1000000ull};
  uint32_t last_seq_ = 0;  // the worker's
  camera::Exposure exposed_;  // as recorded last
  bool asked_ = false;
  uint32_t busy_ = 0, closed_ = 0;

  uint32_t reduced_at_ = 0, raw_at_ = 0;  // the loop's from here on
  stream::Every blocks_every_{numbers_.loops.sight.blocks_every_s * 1000000ull};
  stream::Ledger ledger_;
  // What found no room in body_, samples and frames sent, since the boot; and as recorded last.
  uint32_t lost_[2] = {}, lost_said_[2] = {};
  FromBody* claim_body(bool sent);
};

}  // namespace vision
}  // namespace kilo

#endif
