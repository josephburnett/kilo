// camera: Kilo's camera as the mind sees it. Whoever wants a picture holds the newest frame, reads it where it
// lies in memory and releases it; nothing is copied and nobody else touches the hardware. The Circle kernel's
// is src/camera.h (the ribbon camera); kilo-mind-host's is a generated test pattern (host/made_pictures.h).
//
//   camera::Frame f;
//   if (cam.hold(last_seq, &f)) { ... f.pixels[y * f.stride + x] ...; last_seq = f.seq; cam.release(f); }
#ifndef KILO_MIND_CAMERA_CAMERA_H
#define KILO_MIND_CAMERA_CAMERA_H
#include <stdint.h>
#include "proto/kilo_protocol.h"

namespace kilo {
namespace camera {

// The picture the camera is asked for: the driver's smallest, the whole field of view.
constexpr uint32_t kWidth = 640, kHeight = 480;

// A whole frame in memory: raw Bayer, a pixel in the low 10 bits of each word, even rows G B G B .., odd rows
// R G R G ..
struct Frame {
  const uint16_t* pixels = nullptr;
  uint32_t stride = 0;  // words from one row to the next
  uint16_t width = 0, height = 0;
  uint32_t seq = 0;   // 1.., counting every frame the sensor sent
  uint64_t t_us = 0;  // the mind's clock when its last pixel had arrived
  int buffer = -1;    // the camera's own
};

// How the sensor exposes, as its registers say (camera/sensor.h reads them). The mind sets it ([loops.light], vision/light.h);
// until its first setting has been read back the sensor sets both by itself, picture by picture.
struct Exposure {
  uint32_t lines_q4 = 0;     // how long a line gathers light, in 1/16 of a line's time; 0: it did not answer
  uint16_t gain_q4 = 0;      // the analogue gain, in 1/16
  uint16_t line_ns = 0;      // a line's time: the model's ([model.camera] line_us), which the sensor does not say
  uint16_t frame_lines = 0;  // the lines of a frame, most of them blank: with a line's time, how often a picture comes; 0: not read
  uint8_t by_hand = 0;       // who sets them: sensor.h kExposureByHand, kGainByHand; 0: the sensor's own automatics
};
// What the sensor is asked for.
struct Setting {
  uint32_t lines_q4 = 0;
  uint16_t gain_q4 = 0;
  uint16_t frame_lines = 0;
};

// How long the sensor gathers light for a picture (us; 0: it has not said).
inline uint32_t gathered_us(const Exposure& e) { return (uint32_t)((uint64_t)e.lines_q4 * e.line_ns / 16000u); }
// From one picture to the next (us; 0: not known).
inline uint32_t period_us(const Exposure& e) { return (uint32_t)((uint64_t)e.frame_lines * e.line_ns / 1000u); }
// Exposed: for whoever turns the camera while points are followed in its pictures: how long the sensor must gather light
// for a picture in the light there is, while it turns (us; 0: nobody follows any). vision/follow.h follow_dps makes the
// rate of it at which a look still shows its tracks.
class Exposed {
 public:
  virtual uint32_t gathered_us() const = 0;

 protected:
  ~Exposed() = default;
};

struct Counters {
  uint64_t started_us = 0;  // the sensor was started
  uint64_t first_us = 0;    // the first whole frame's end; 0: none yet
  uint64_t t_us = 0;        // the newest one's
  uint32_t seq = 0;         // ... and its seq
  uint32_t frames = 0, dropped = 0, short_frames = 0;
  uint32_t short_at = 0;  // the last short frame: the bytes of it that had been written, as the receiver counts them
  uint32_t rx_errors = 0, rx_status = 0, interrupts = 0, isr_max_us = 0, hold_max_us = 0;
};

class Camera {
 public:
  // What the start found: ABSENT or FAILED with the error, or STARTING with the format. It does not change.
  virtual const kilo_now_camera_t& found() const = 0;
  virtual void counters(Counters* out) = 0;
  // The newest whole frame with a seq above after (0: any); false if there is none, or too many are held.
  virtual bool hold(uint32_t after, Frame* out) = 0;
  virtual void release(const Frame& f) = 0;
  // The sensor's control bus, for camera/sensor.h and nobody else: one register read, one written. *left_us: the time
  // there is for it, and what it took comes off; false: no answer in that time (a line held low must not hold the core).
  // Never from the control loop.
  virtual bool reg_read(uint16_t reg, uint8_t* value, uint32_t* left_us) = 0;
  virtual bool reg_write(uint16_t reg, uint8_t value, uint32_t* left_us) = 0;

 protected:
  ~Camera() = default;
};

// The camera now (Kilo::now.camera): what the start found, moved on by whether frames arrive. Recorded on
// every change (now_camera, the CAMERA record).
class State {
 public:
  const kilo_now_camera_t& now() const { return now_; }
  // Judge it; true when it changed (the first look counts as a change). quiet_ms: [loops.sight].
  bool step(const kilo_now_camera_t& found, const Counters& c, uint64_t now_us, uint32_t quiet_ms);

 private:
  kilo_now_camera_t now_ = {};
  bool looked_ = false;
};

// n bytes (a multiple of 5) of the frame as GBRG10P, from byte offset (a multiple of 5) on. The frame's width
// is a multiple of 4. The caller stays within packed_bytes().
void pack(const Frame& f, uint32_t offset, uint8_t* out, uint32_t n);
// Its inverse, for whoever reads a packed picture: n bytes back into one 10-bit value a pixel, n / 5 * 4 of them.
inline void unpack(const uint8_t* in, uint32_t n, uint16_t* px) {
  for (; n >= 5; n -= 5, in += 5)
    for (int k = 0; k < 4; k++) *px++ = (uint16_t)(in[k] << 2 | (in[4] >> (2 * k) & 3));
}
inline uint32_t packed_bytes(const Frame& f) { return (uint32_t)f.width * f.height / 4u * 5u; }

}  // namespace camera
}  // namespace kilo

#endif
