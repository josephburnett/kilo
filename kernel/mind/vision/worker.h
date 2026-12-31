// vision: the worker that sees (stream/worker.h, on core 2). It takes each frame the camera has, says so (FRAME), runs the
// stages of sight on it (stream/stage.h) and leaves what they make for the recorder; the loop's side (record()) puts that
// into the flight recorder, a piece of a picture a pass.
//
//   FRAME      every frame the worker got to (a gap in seq is one it did not): seq and when, nothing else
//   REDUCED    every frame, small and grey; the last few stay in memory for the stages after it (reduced())
//   HALF       every frame, the working picture, half the frame's width; the last few stay in memory (half()). Recorded only
//              while sight is in use (use(): state/kilo.h Sight): one in [loops.sight] half_every_s; in a sight session every
//              one (session())
//   MOTION     how each picture moved since the one before it; BLOCKS what every block of it did, for one pair in
//              [loops.sight] blocks_every_s
//   SIGHT_*    what the motion before should have been by the gyro and the head (cross/checks.h sight_check), and what is
//              left: by what the loop hands over of the body; a picture late, so that all of it has come
//   POINTS     what each working picture gave of corners, or why none; TRACKS the points he follows in it (follow.h), what
//              the back half of sight reads; TRACKS_RESIDUAL what they did together less MOTION and less the camera's turn
//   RAW        one whole frame in [loops.sight] raw_every_s, as the sensor sent it, while sight is in use: else none is packed
//   SIGHT_LIGHT  each working picture's light and how the sensor was set for it; LIGHT_EXPECTED, LIGHT_RESIDUAL what it
//              should have been and what is left; EXPOSE what the sensor is asked next (light.h, the loop [loops.light])
//   EXPOSURE_SET  what came of writing that to the sensor: once a frame after everything else, and not when the next frame
//              is too near ([loops.sight] exposure_us); between frames when the frame is long and he begins to move. Each
//              write is read back. Refused or read back otherwise [loops.light] tries times in a row, or pictures that do
//              not answer what was set (LIGHT_RESIDUAL deaf): the sensor's own automatics are switched on again and stay
//              (GAVE_UP). Until the first write is read back as asked they were never off
//   EXPOSURE   the exposure and the gain as the sensor's registers say, when that changed: read after each write, and
//              once a frame while its automatics set them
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
#include "stream/worker.h"
#include "map/worker.h"
#include "vision/follow.h"
#include "vision/self_motion.h"

namespace kilo {
namespace vision {

// Large (one packed frame, the working pictures, what self_motion works in): the platform allocates it once, before the start.
class Worker final : public stream::Worker, public camera::Exposed {
 public:
  // How long the sensor must gather light for a picture while the camera turns, in the light there is (Light::needs_us;
  // until a picture has said: as long as it gathers now). While sight is not in use nobody follows points: 0.
  uint32_t gathered_us() const override { return __atomic_load_n(&in_use_, __ATOMIC_ACQUIRE) != 0 ? __atomic_load_n(&gathered_us_, __ATOMIC_RELAXED) : 0; }
  // Who sets the sensor (enum expose_result: SET the mind, OWN_LEFT and GAVE_UP its own automatics), for the tests.
  uint8_t control() const { return control_; }
  Worker(Clock& clock, camera::Camera& camera, const state::Body& body);

  // ---- the worker's side: a frame a step ----
  // The reduced picture, the working picture, k frames back (0: the newest), for the stages after it; null if there was none.
  const Reduced* reduced(uint32_t k) const { return reduced_.back(k); }
  const Working* half(uint32_t k) const { return half_.back(k); }

  // ---- the loop's side ----
  // Every small record waiting, and at most one part of a picture. unsaved_seq, card_pct: Recorder::admit's.
  void record(record::Recorder& rec, uint64_t now_us, uint32_t unsaved_seq, uint32_t card_pct);
  // A sight session: every working picture recorded from now on, for [loops.sight] session_s; asked again, its whole time again. It
  // ends when that is over, when it is ended here, and with close(). SIGHT_SESSION says each.
  void session(record::Recorder& rec, bool on, uint64_t now_us, uint8_t why = KILO_SIGHT_SESSION_EVENT_ASKED);
  uint32_t session_left_s(uint64_t now_us) const { return in_session_ ? (uint32_t)((session_ends_us_ - now_us + 999999) / 1000000) : 0; }
  bool in_session() const { return in_session_; }
  // Whether sight is in use (state/kilo.h Sight): only then are the working picture and the whole frame recorded.
  void use(bool on) { __atomic_store_n(&in_use_, on ? 1u : 0u, __ATOMIC_RELEASE); }
  // Where each picture's tracks go besides the recording: the worker that works out where he is (null: nowhere).
  void hands_to(map::Worker* m) { map_ = m; }
  uint32_t session_pictures() const { return session_pictures_; }

 private:
  bool work(bool closed) override;
  // at: how much of the picture under way is in the recorder already.
  template <typename C>
  bool send(record::Recorder& rec, C& from, uint32_t* at, uint8_t kind, uint8_t format, uint32_t unsaved_seq,
            uint32_t card_pct);
  bool send_half(record::Recorder& rec, uint32_t unsaved_seq, uint32_t card_pct);
  void set_camera(uint32_t seq, uint32_t left_us);
  bool moves();
  void track(const Working& w, uint32_t seq, uint64_t next_us);

  camera::Camera& camera_;
  stream::Channel<Reduced, 4> reduced_;  // a loop held up for three frames loses none
  stream::Channel<Working, 4> half_;        // (as many: the newest two are there for the stages after it whatever the loop does)
  stream::Channel<SelfMotionResult, 4> motion_;
  stream::Channel<Packed, 1> raw_;
  stream::Channel<kilo_rec_tracks_t, 4> tracks_;  // TRACKS as it is recorded: a loop held up for three frames loses none
  Points points_;
  Followed followed_;                    // the tracks, and what follow keeps of them from one picture to the next
  TracksOff tracks_off_;
  PointsWork points_work_;
  FollowWork follow_work_;
  const SelfMotionResult no_motion_ = {};
  map::Worker* map_ = nullptr;
  cross::Sight sight_;
  SelfMotionWork work_;
  stream::Every raw_every_{numbers_.loops.sight.raw_every_s * 1000000ull};
  uint32_t last_seq_ = 0;
  Light light_;               // the loop [loops.light]: each picture's light, and what the sensor is asked
  const Working no_picture_ = {};
  camera::Exposure registers_;  // the sensor's, as read last (lines 0: it did not answer)
  camera::Exposure exposed_;  // ... as recorded last (EXPOSURE)
  uint32_t gathered_us_ = 0;  // as the loop reads it (gathered_us())
  bool asked_ = false;
  uint8_t control_ = KILO_EXPOSE_RESULT_SET;  // SET: the mind's while its writes are taken; OWN_LEFT; GAVE_UP
  bool giving_up_ = false, said_own_ = false;
  uint16_t fails_ = 0, fails_in_row_ = 0;

  uint32_t reduced_at_ = 0, half_at_ = 0, raw_at_ = 0;  // the loop's from here on
  stream::Every blocks_every_{numbers_.loops.sight.blocks_every_s * 1000000ull};
  stream::Every half_every_{numbers_.loops.sight.half_every_s * 1000000ull};
  bool in_session_ = false;
  uint32_t in_use_ = 0;
  uint64_t session_from_us_ = 0, session_ends_us_ = 0;
  uint32_t session_pictures_ = 0;
};

}  // namespace vision
}  // namespace kilo

#endif
