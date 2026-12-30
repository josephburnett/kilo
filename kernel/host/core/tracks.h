// tracks: the points he followed over a recording (TRACKS, kernel/mind/vision/tracks.h), counted, and for a made recording
// (made_recording.h) held against the room they are of; as a call and a struct the laptop's Python reads from this header (core.h
// says how). A recording is recording.h's. NAN is "not known".
#ifndef KILO_HOST_CORE_TRACKS_H
#define KILO_HOST_CORE_TRACKS_H
#include <stdint.h>

struct kl_tracks {
  int32_t pictures;            // TRACKS records; of them those without points, by why:
  int32_t blurred, dark, no_picture;
  double tracks, begun, dropped;  // a picture that has points: how many it has, new ones, and those lost since the one before
  int32_t fewest;
  int32_t used;                // pictures that could be used (said OK): what `tracks` is the mean over
  double tracks_all;           // ... and over every picture, the dark and the smeared ones counted with none
  int32_t lives;               // how many points were followed at all, and over how many pictures each:
  double life, life_long;      // the middle one, and what one in ten passes
  int32_t longest;
  // against the room: a point is what its first picture shows there; in each later picture it has a place, or is out of sight
  char made[24];               // the made run's name; empty: a recording of his, and there is no truth
  int32_t held;                // places compared
  double off_px, off_most_px;  // of the working picture: how far off the middle one is, and what one in twenty passes
  int32_t strayed;             // points once further off than strayed_px
  double strayed_px;
  int32_t unseen;              // places said of a point that was hidden or outside the picture then
};

// Where he said he was (WHERE) against where a made run had him, at each picture he did not say he was lost in.
struct kl_where_truth {
  char made[24];               // the made run's name; empty: a recording of his, and there is no truth
  int32_t held;                // pictures compared
  double place_mm, place_most_mm;      // how far off: root mean square, and the furthest
  double heading_deg, heading_most_deg;
  double place_covered, heading_covered;  // the share of them in which he is no further off than three of his own deviations
};

// One WHERE: where he said he was, and where a made run had him then (NAN: there is no truth).
struct kl_stood {
  uint32_t frame;
  int32_t lost;
  int64_t t_us;                // the picture's (FRAME), or the record's where the recording does not say that
  double x, y, heading;        // mm, degrees
  double true_x, true_y, true_heading;
};

extern "C" {
int kl_tracks_of(const void* r, kl_tracks* o);  // 0: the recording has no TRACKS
int kl_where_truth_of(const void* r, kl_where_truth* o);  // 0: no WHERE, or no truth
int kl_path_of(const void* r, kl_stood* o, int cap);  // how many WHERE there are; those that fit are in o
}

#endif
