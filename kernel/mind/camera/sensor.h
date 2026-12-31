// sensor: the camera's sensor as the mind sets it and reads it: the one place that knows its registers. The sensor is
// an OV5647 (the Camera Module 1 and its copies; kernel/src/camera.cpp finds it by its chip id). Everything goes over
// the camera's control bus a register at a time (Camera::reg_read, reg_write), so the same code runs against the ribbon
// camera and against the made one (kernel/host/made_pictures.h), which keeps the same registers.
//
// What is known of the registers, and from where:
//   0x300A/B    the chip id, 0x5647                                    read on Kilo at every start
//   0x3500..02  how long a line gathers light, 20 bits, 1/16 line      read on Kilo since boot 51 (EXPOSURE); written by
//                                                                      the third-party driver the same way (cameramodule1.cpp)
//   0x350A/B    the analogue gain, 10 bits, 1/16                       read on Kilo since boot 51; written by the driver so
//   0x3503      who sets them: bit 0 the exposure, bit 1 the gain      the driver's (its automatics' switches): 1 is by hand
//   0x380E/F    the lines of a frame, most of them blank (16 bits)     written by the driver at the start, never read on Kilo
// An exposure may be at most kFrameSpare lines short of the frame (the driver's rule); a frame at most kFrameMost lines.
// Not known but from memory, and so not relied on: how many frames after a write a picture is the first exposed so (the
// model's [loops.light] lag_pictures, which the recordings measure), and how much of the gain above 8 is analogue.
// Nothing here groups writes (the sensor's group hold is not used): each register lands when it is written.
//
// Every write is read back by whoever made it (set() then read()), and both are recorded (EXPOSURE_SET, EXPOSURE): a
// register that is not what this file takes it for shows in the first recording.
#ifndef KILO_MIND_CAMERA_SENSOR_H
#define KILO_MIND_CAMERA_SENSOR_H
#include <stdint.h>
#include "camera/camera.h"

namespace kilo {
namespace camera {
namespace sensor {

constexpr uint8_t kAddress = 0x36;  // on the control bus
constexpr uint16_t kChipId = 0x300A, kOv5647 = 0x5647;
constexpr uint16_t kExposure = 0x3500, kOwn = 0x3503, kGain = 0x350A, kFrameLines = 0x380E;
constexpr uint8_t kExposureByHand = 1, kGainByHand = 2;  // kOwn's bits
constexpr uint32_t kFrameSpare = 4, kFrameMost = 32767;
constexpr uint32_t kGainLeast = 16, kGainMost = 1023;  // 1/16

// How it exposes now: the exposure, the gain, the frame's lines and who sets them. A line's time is not the sensor's to
// say: the caller's (line_ns, the model's). False: it did not answer within *left_us (out is all 0).
bool read(Camera& bus, uint16_t line_ns, uint32_t* left_us, Exposure* out);

// Set it by hand: what of `ask` the registers (now, as last read) do not hold already, the frame's lines before a longer
// exposure and after a shorter one, and the two switches last. The exposure is cut to what the frame allows. An enum
// expose_result but SET: REFUSED when a write was not taken or the time ran out; the caller reads back (read()) and
// judges (same()).
uint8_t set(Camera& bus, const Setting& ask, const Exposure& now, uint32_t* left_us);
// The sensor's own automatics on again.
bool own(Camera& bus, uint32_t frame_lines, uint32_t* left_us);  // (and its frame frame_lines long again)
// What a setting comes to in the registers: whole lines, within the frame, the gain within what it has.
Setting taken(const Setting& ask);
inline bool same(const Setting& ask, const Exposure& read) {
  const Setting t = taken(ask);
  return read.lines_q4 == t.lines_q4 && read.gain_q4 == t.gain_q4 && read.frame_lines == t.frame_lines &&
         read.by_hand == (kExposureByHand | kGainByHand);
}

}  // namespace sensor
}  // namespace camera
}  // namespace kilo

#endif
