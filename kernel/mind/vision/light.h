// light: the loop that sets the camera ([loops.light]). The sensor gathers light for a time (the exposure), amplifies it
// (the gain) and sends a picture every so many lines (the frame's length); the mind sets all three, a picture at a time,
// by what he is doing. Like any loop: predict, observe, residual, act.
//
//   observe   the working picture's light, on every fourth pixel of every fourth row of the part his face does not
//             hide: its mean, the level a hundredth of it is darker than, the level `clip_pct` of it are brighter
//             than, how much of it is clipped; and its noise, how a pixel differs from the picture before when nothing
//             moved between them and the sensor was set the same (SIGHT_LIGHT). How that noise stands to the model's
//             is kept (noise_by, a slow mean within bounds): points holds a corner against the model's noise times it,
//             so a sensor noisier than the model has it does not give corners of noise
//   predict   how bright it should be: the picture before's, above the sensor's black, times how the exposure and the
//             gain in force changed; and the noise the model has for that gain and level (LIGHT_EXPECTED)
//   residual  the picture less that (LIGHT_RESIDUAL). A setting whose step never shows in the pictures counts
//             (`deaf`); so many in a row and the mind gives the sensor back to its automatics (worker.h)
//   act       what the sensor is asked next (EXPOSE):
//             1. how fast the picture moves now, by the gyro and the head's keys (cross/checks.h picture_turned), the
//                fastest stretch of `rate_ms` since the picture before, and of those the fastest of the last `still_ms`;
//             2. the longest exposure that turn allows, and no longer than the frame: one that smears no further than
//                points takes new corners from ([model.points] blur_px) while there is light enough for it; with less
//                light, as much longer as a picture of `level_turn` needs at the highest gain, up to what follow still
//                follows through ([model.follow] blur_px; follow.h follow_us);
//             3. the light wanted: what brings the mean to `level_target`, but the bright level no higher than
//                `bright_most`; a step of at most `step_most`, none within `dead_pct`;
//             4. that light from the exposure first, as long as 2 allows, then from the gain, up to
//                [model.camera] gain_most;
//             5. a longer frame (twice, four times: half, a quarter of the pictures) only once neither he nor his
//                head has turned for `slow_after_ms` (longer than a look rests) and the light wanted is `slow_from`
//                times what the frame gives; the frame's own length again as soon as anything moves (light_moves(),
//                which the worker asks between pictures too).
//
// The sensor is late: a setting written after picture n is first in force for picture n + 1 + `lag_pictures`. The loop
// keeps the registers as they were read after each picture and holds each picture against the ones in force for it
// (Light::exposed, which points and follow hold its smear against); it asks for a new brightness only when what
// it asked last is in force by that lag, and after a large step only once the pictures show it (half of it, or
// `settle_pictures` later), so a wrong lag makes it slow and not wild. What the lag is, it measures so: the first picture
// that shows half of a step (LIGHT_RESIDUAL lag).
//
// What the eye can do now is said for whoever turns the camera: how long the sensor must gather light at its highest
// gain for a picture of `level_turn` (needs_us, never under `turn_least_ms`), and the rate that allows (follow_dps of
// it): a look is slow in the dark and as fast as ever in the light.
//
// Everything kept from one picture to the next lies in the output, as follow's does. No clock, no hardware: the same
// over a recording.
#ifndef KILO_MIND_VISION_LIGHT_H
#define KILO_MIND_VISION_LIGHT_H
#include <stdint.h>

#include "camera/camera.h"
#include "cross/samples.h"
#include "proto/kilo_protocol.h"
#include "state/pose.h"
#include "vision/working.h"

namespace kilo {
namespace state {
struct Body;
}
namespace vision {

struct Light {
  // ---- of this picture ----
  bool any = false;          // it was measured
  uint32_t seq = 0;
  uint64_t t_us = 0;
  uint8_t level = 0, dark = 0, bright = 0, clipped = 0;  // SIGHT_LIGHT's
  uint16_t noise_q4 = 0xFFFF;                             // measured; 0xFFFF: not
  uint16_t noise_model_q4 = 0;                            // the model's at this gain and level, 1/16 grey level
  uint16_t noise_held_q4 = 0;                             // ... times noise_by: what points holds a corner against
  camera::Exposure exposed;  // the sensor's setting in force for it, by the lag; lines 0: not known
  bool turn_known = false;
  double px_s = 0;           // how fast the picture moves, the fastest since the picture before, held
  bool still = false;
  uint8_t flags = 0;         // light_flags
  bool expected = false;     // the prediction and the residual are said
  uint8_t expected_level = 0;
  int16_t off_q4 = 0;
  uint8_t lag = 0xFF;        // LIGHT_RESIDUAL's
  uint8_t deaf = 0;
  // ---- the act ----
  camera::Setting ask;       // what the sensor is to be set to; lines 0: nothing is asked
  uint8_t why = KILO_LIGHT_WHY_LIGHT;
  bool asked = false;        // ask is another than the one before: EXPOSE says it
  double turn_us = 0;        // how long the sensor must gather light at its highest gain for a picture of level_turn, in this light
  uint32_t needs_us = 0;     // ... no less than turn_least_ms, no more than the frame: what a look's rate is made of; 0: not known yet
  uint16_t may_dps = 0;      // ... and that rate (follow.h follow_dps), deg/s
  // ---- kept ----
  static constexpr int kKept = 8;
  struct Read {
    uint32_t after = 0;      // the picture after which the registers read so
    camera::Exposure registers;
  } read[kKept];             // the newest first
  int reads = 0;
  uint64_t moved_us = 0;     // when the picture last moved faster than still
  bool moved = false;
  static constexpr int kRates = 16;
  struct Rate {
    uint64_t t_us = 0;
    double px_s = 0;
  } rate[kRates];            // how fast the picture moved at each of the last pictures (a ring): the fastest of still_ms is held
  int rates = 0;
  double noise_by = 1;       // the noise measured over the model's, as the still pictures so far have it ([loops.light] noise_take, noise_most)
  uint64_t body_us = 0;      // up to where the body's samples were looked at
  bool was = false;          // the picture before was measured: its seq, level and setting
  uint32_t was_seq = 0;
  uint8_t was_level = 0, was_clipped = 0;
  camera::Exposure was_exposed;
  // A step of the setting that has not shown yet: asked after picture `after`, by `step` (the light's ratio), from `from`.
  // Until it shows, or `settle_pictures` are over, no other brightness is asked for. clean: nothing but the setting has
  // changed the light since (he is still, nothing clipped): it says what the lag is, and whether the sensor answers.
  struct Step {
    bool any = false, clean = false;
    uint32_t after = 0;
    double step = 1, from = 0;
  } step;
};

// before: the working picture before this one (width 0: none). registers: as read after the picture before.
void light(const state::Body& body, const Working& picture, const Working& before, const cross::Samples& imu_raw, const state::Sent& sent,
           const camera::Exposure& registers, Light* io);
// Between pictures: the frame is longer than its own and something moves now. True: io->ask is the frame's own length
// again, the exposure within it (EXPOSE, why MOVES), to be written at once.
bool light_moves(const state::Body& body, const cross::Samples& imu_raw, const state::Sent& sent, const camera::Exposure& registers,
                 uint64_t now_us, Light* io);

// When the light of a picture was gathered (its middle row's): from, to, by the mind's clock. t_us: the frame's stamp, its
// last row read; the rows are read over [model.camera] rows_ms, each after it gathered light for as long as `exposed` says.
void gathered_over(const state::Body& body, uint64_t t_us, const camera::Exposure& exposed, double* from_us, double* to_us);
// The sensor's noise by the model: a pixel of the working picture, grey levels rms, at a gain and a level.
double noise_at(const state::Body& body, double gain, double level);
// From one picture to the next with the frame as the registers have it; the frame's own length when they do not say.
uint32_t picture_us(const state::Body& body, const camera::Exposure& registers);
// A line's time, as EXPOSURE has it.
uint16_t line_ns(const state::Body& body);

// The records of a picture's light.
void record_of(const Light& l, kilo_rec_sight_light_t* out);
void record_of(const Light& l, kilo_rec_light_expected_t* expected, kilo_rec_light_residual_t* residual);
void record_of(const Light& l, kilo_rec_expose_t* out);

}  // namespace vision
}  // namespace kilo

#endif
