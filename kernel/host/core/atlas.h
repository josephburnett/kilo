// atlas: the map he made of a recording and how the camera stood at each picture, for whoever draws them (kilo.logs.export,
// kilo.logs.rerun): the estimator (kernel/mind/map/) run again over it, mapped.h, and what it then holds, in numbers.
// Everything here is in real mm and in the world's frame (state/view.h has the frames); a place in a picture is in
// pixels of the working picture, a pixel's middle at a half. The laptop's Python reads the structs from this header (core.h says how).
//
// While he is adrift in a map from the card (map/estimate.h) the card's map and the piece he makes lie in two worlds.
// Then only the piece is here, the one WHERE speaks of.
#ifndef KILO_HOST_CORE_ATLAS_H
#define KILO_HOST_CORE_ATLAS_H
#include <stdint.h>

struct kl_atlas_says {
  int32_t views, keys, marks, sights;    // how many of each there are
  int32_t said, same;                    // WHERE records in the recording, and those the run made again to the byte
  int32_t loaded, adrift;                // he began with a map from the card; and at the end had not found himself in it
  // the lens (state/view.h seen_at): x = centre + focal * a * (1 + bend[0] r^2 + bend[1] r^4), a: across over along the axis
  int32_t width, height;
  double focal, centre[2], bend[2];      // px, px, of r as a share of the length along the axis
};

// Where a thing stands: its axes in the world (R's columns, R[3 * row + column]) and its origin.
struct kl_stands {
  double R[9], at[3];
};

// A picture he said where he was at.
struct kl_view {
  uint32_t frame;
  int32_t lost, level;                   // level 0: how he stood was not known: camera and sensor are not to be used
  int64_t t_us;                          // the picture's (FRAME)
  double mm;                             // how long one of the map's own mm is, as he had it then
  kl_stands camera, sensor;              // the camera: x right, y down, z ahead; the sensor: x along its beam
  int32_t fresh, echo;                   // the distance sensor had a new reading, and it was an echo
  double range_mm;
};

struct kl_key {                          // a keyframe
  int32_t id;
  uint32_t frame;                        // the picture it was taken at; 0: in an earlier boot
  kl_stands camera;
  int32_t from, n;                       // what was seen from it: n of kl_sight from this one on
};

struct kl_mark {                         // a placed landmark
  int32_t id, floor, seen;               // on the floor; the keyframes it was seen from
  double at[3];
  double far_mm, sd_mm;                  // its distance from the keyframe it was first seen from, and one deviation of that
  double off_px;                         // how far from where it was seen it lands, the mean over those keyframes
};

struct kl_sight {                        // a landmark seen from a keyframe
  int32_t key, mark;                     // places in the lists; mark -1: it has no known place
  double x, y;                           // px
};

extern "C" {
// file, n: the map he began the boot with, as the card's file had it (n 0: none). Null: it is none he would load.
void* kl_atlas_of(const void* recording, const uint8_t* file, int n);
void kl_atlas_say(const void* atlas, kl_atlas_says* o);
const void* kl_atlas_views(const void* atlas);
const void* kl_atlas_keys(const void* atlas);
const void* kl_atlas_marks(const void* atlas);
const void* kl_atlas_sights(const void* atlas);
void kl_atlas_close(void* atlas);
// Where a camera that stands so has a point of the world, by the mind's lens; with the model's numbers, but the n named
// at values (core.h kc_replay_new). 0: it does not see it, or a number cannot be set (why).
int kl_seen_at(const char* const* names, const double* values, int n, char why[160], const kl_stands* camera, const double at[3], double* x, double* y);
}

#endif
