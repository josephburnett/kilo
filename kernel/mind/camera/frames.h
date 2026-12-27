// frames: which of the camera's buffers does what. The receiver writes the sensor's frames into memory by
// itself, one after the other, and takes the address of the next one only when that frame starts. So at any
// moment one buffer is being written (cur), one is promised to the receiver for the frame after it (next), one
// holds the newest whole frame (latest), and each reader may hold one more. With kHolds readers that is 3 +
// kHolds buffers, and then there is always one to give the receiver.
//
// A frame never tears: a buffer is promised to the receiver only while it is none of the others, and a held
// one stays held until its reader releases it, however many frames pass meanwhile.
//
// This is only the bookkeeping: no hardware, no pixels, no locking. frame_start() and frame_end() are called
// from the receiver's interrupt (kernel/src/camera.cpp), hold() and release() from whoever reads, on its own
// core, one at a time (that file's lock). kernel/host/tests/test_camera.cpp runs it against a receiver made of code.
#ifndef KILO_MIND_CAMERA_FRAMES_H
#define KILO_MIND_CAMERA_FRAMES_H
#include <stdint.h>

namespace kilo {
namespace camera {

class FrameKeeper {
 public:
  static constexpr int kHolds = 2;  // the laptop's fetch, and the stages of sight (vision/worker.h)
  static constexpr int kBuffers = 3 + kHolds;
  static constexpr int kNone = -1;

  // A frame has started (its address is taken): the buffer to promise the receiver for the one after it, or
  // kNone when none is free (that frame has nowhere to go). Call it once a frame.
  int frame_start();
  // The frame being written ended. whole: all of it arrived; t_us: when.
  void frame_end(bool whole, uint64_t t_us);
  // The buffer being written, kNone when the running frame has none.
  int current() const { return cur_; }
  // The buffer promised for the next frame.
  int promised() const { return next_; }

  // Hold the newest whole frame if its seq is above after (0: any): its buffer, or kNone.
  int hold(uint32_t after);
  void release(int buffer);
  uint32_t seq(int buffer) const { return seq_[buffer]; }
  uint64_t t_us(int buffer) const { return t_us_[buffer]; }

  uint32_t latest_seq() const { return latest_ == kNone ? 0 : seq_[latest_]; }
  uint64_t latest_us() const { return latest_ == kNone ? 0 : t_us_[latest_]; }
  uint64_t first_us() const { return first_us_; }
  uint32_t frames() const { return frames_; }    // whole ones
  uint32_t dropped() const { return dropped_; }  // no buffer was free (the receiver's very first frame is not counted)
  uint32_t broken() const { return broken_; }    // ended before all of it arrived

 private:
  int cur_ = kNone, next_ = kNone, latest_ = kNone;
  uint8_t holds_[kBuffers] = {};
  uint32_t seq_[kBuffers] = {};
  uint64_t t_us_[kBuffers] = {};
  int held_ = 0;
  uint32_t count_ = 0;  // frames the sensor sent: the seq
  uint64_t first_us_ = 0;
  uint32_t frames_ = 0, dropped_ = 0, broken_ = 0;
};

}  // namespace camera
}  // namespace kilo

#endif
