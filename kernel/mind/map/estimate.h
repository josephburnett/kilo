// estimate: where he is and the map (docs/how-it-works.md, "Sight, the map and where he is"): the back half of sight.
// It reads one thing of sight, a picture's tracks (vision/tracks.h), and of the body the gyro's turn, his feet's push,
// his attitude, the head's joints and the distance sensor. It moves nothing. What it and the stages after it make is
// what is around him (state/around.h); the exploring mode reads that and asks through the request path (behaviour/explore.h).
//
// The estimator, and why this one. Three parts, each with a bounded cost:
//
//   The filter: where he is, four numbers (x, y, heading, the gyro's drift about up) with their covariance (and a
//     fifth beside them, how far a push carries him, learned a stretch at a time), an extended Kalman filter. Between pictures his feet's push and the gyro's turn carry it on (the prediction); a
//     picture's tracks correct it, all at once, in information form, a few rounds, each track weighed by how well its
//     landmark's distance is known, a track too far off for any place of his to explain left out (the gate), one
//     further off than usual counting for less (Huber). The cost is one 2 x 4 row a track and one 4 x 4 solve a
//     picture, whatever the map's size.
//   The landmarks: each a direction from the keyframe it was first seen in and an inverse distance along it with a
//     variance, a filter of one number each. A direction and an inverse distance say "somewhere along this ray,
//     perhaps very far" from the first view on, so a new landmark tells his heading at once and his place as its
//     distance comes to be known; a stand and pan never gives it one (no parallax, no gain).
//   The adjustment (map/adjust.h), the slow side: the last few keyframes' places and their landmarks' distances
//     solved together so that every landmark lands where each of them saw it; and himself found again by a keyframe's looks.
//
//   Why not every landmark in the one filter: a hundred landmarks of three numbers with his four are 304; a picture
//   of a hundred tracks then costs a hundred updates of a 304 x 304 covariance, some 2 x 10^7 multiply-adds, 0.2 to
//   0.4 s on the Pi's core at 16 pictures a second (one every 61.7 ms; fewer while the frame is long). The split above costs under a thousandth of that
//   (kernel/host/tests/test_map.cpp times it) and gives up what a full filter keeps: how a landmark's error goes with his own.
//   What that would hide is put back by hand, in three places, each tested against truth:
//     - what all tracks of a picture share (the lens, the attitude) is not averaged away: at most
//       [loops.map] seen_like tracks count as independent;
//     - a keyframe is as unsure in the world as he was when he took it. The filter's covariance is how well he is
//       known against the map; what he says of the world (WHERE) adds the covariance of the keyframe his landmarks
//       hang on. Far from the start that grows; back in sight of an old keyframe it falls to that one's;
//     - the map's size. One camera cannot tell a small near room from a large far one, and steps alone cannot either:
//       he goes some share of what his feet push, and a map made from steps is too large by exactly that share
//       everywhere, which no picture shows. So the filter and the map are kept in "map millimetres" (his steps at the
//       model's share), in which that share is no error at all, and one more number, the scale, says how long a map
//       millimetre is. Only what knows a real length sets it: the camera's height over landmarks on the floor, and the
//       distance sensor along its beam. Everything said in real millimetres carries its uncertainty.
//
// So the state the design names is here as: x, y, heading and the gyro's drift in the filter; the share of his feet's
// push he goes as the scale times the model's share; his speed not estimated but said (the push since the last
// picture by that share): nothing but his steps and sight tells his speed, and both are in the filter already.
//
// Numbers: [loops.map]. Float for a landmark and a pixel; double for where he is and the covariances, which add up
// small steps over a whole boot.
#ifndef KILO_MIND_MAP_ESTIMATE_H
#define KILO_MIND_MAP_ESTIMATE_H
#include <stdint.h>
#include "map/view.h"
#include "proto/kilo_model.h"
#include "state/kilo.h"
#include "proto/kilo_protocol.h"
#include "util/dmath.h"
#include "vision/tracks.h"

namespace kilo {
namespace map {

constexpr int kLandmarks = 2048;               // the map's most: what goes when it is full is forget_*'s rule
constexpr int kMapKeys = 64;                   // keyframes a map holds ...
constexpr int kPieceKeys = 16;                 // ... and the piece he makes while he looks for himself in one (adrift), beside it
constexpr int kKeys = kMapKeys + kPieceKeys;
constexpr int kSeen = vision::Tracks::kMost;   // tracks in a picture
using vision::kNoTrack;
constexpr int kNone = -1;

// What a landmark looked like where it was first seen, as the front half describes a track: 256 bits, alike when few differ.
struct Look {
  uint8_t b[32] = {};
};
int unlike(const Look& a, const Look& b);  // the bits that differ

struct Landmark {
  enum : uint8_t { kUsed = 0x01, kPlaced = 0x02, kFloor = 0x04, kLook = 0x08, kTell = 0x10, kTold = 0x20, kMoved = 0x40 };
  uint8_t flags = 0;
  uint8_t key = 0;             // its keyframe's slot
  uint8_t stray = 0;           // pictures in a row it missed its place
  uint8_t gone = 0;            // keyframes in a row from which it should have been seen and was not
  uint16_t id = 0;             // 1..: no two landmarks of the map have one number (it comes round after 65535)
  uint16_t track = kNoTrack;   // the track it is followed as now: its number, while that is the track's (vision/tracks.h)
  uint16_t first_track = 0;    // the number of the track it was begun from, as TRACKS had it at its keyframe's picture
  uint32_t seen_frame = 0;     // the last picture it was in
  float m[3] = {};             // which way it lay from the keyframe's camera, in that camera's axes
  float rho = 0, var = 0;      // one over its distance along that (1 / map mm), and how unsure
  float floor_rho = 0;         // one over the distance at which that ray meets the floor (1 / mm); 0: it looks level or up
  float u = 0, v = 0;          // where it was in the keyframe's picture, px
  double since_s = 0;          // since when its distance says where he is: as its keyframe's since_s, or later, when it was told only then
  Look look;
  bool used() const { return flags & kUsed; }
  bool placed() const { return flags & kPlaced; }
};

struct Key {
  struct Obs {
    uint16_t slot, id;  // the landmark
    float u, v;         // where it was in this keyframe's picture, px
  };
  bool used = false;
  bool adrift = false;  // taken while he was adrift (Estimate::adrift): where it is in the map is not known yet
  bool tell = false;    // it came with the card's map: the recording is still to be told of it
  uint16_t id = 0;
  uint32_t frame = 0;
  double time_s = 0;
  double since_s = 0;           // since when sight had held him as it was taken (Estimate::held_since_s), or time_s
  // While it was the newest, he standing, landmarks from before it had him elsewhere by themselves, and none has borne him
  // out since: a hand may have moved him, and it would bend what he knew to where he was not (map/adjust.cpp).
  bool doubted = false;
  double x = 0, y = 0, th = 0;  // where he was: map mm, rad
  View view;
  double C[3][3] = {};          // how well that is known in the world (x, y, heading)
  // How his feet's push and the gyro's turn alone have him come here from the keyframe before, in that one's own
  // axes (map mm, rad), and how unsure: what holds the adjustment's keyframes to each other besides sight.
  struct Came {
    bool any = false;
    uint8_t from = 0;      // that keyframe's slot
    uint16_t from_id = 0;
    double x = 0, y = 0, th = 0;
    double var_place = 0, var_th = 0;
  } came;
  uint8_t n = 0;
  Obs obs[kSeen];
};

// What the body's streams and the picture say at one picture, as the stage (map/stages.h) hands it over.
struct Seen {
  uint32_t frame = 0;
  double dt_s = 0;               // since the picture before
  bool body = false;             // the gyro's samples and the feet's keys reach from the picture before to this one
  double push_mm = 0;            // how far his feet pushed him ahead since
  double turned_rad = 0;         // how far the gyro has him turned about up since (+ left), the model's offset taken off
  double rate_dps = 0;           // the fastest he turned about any axis since
  bool stepping = true;          // his legs were on their way since, or came to rest no longer before than they swing out
  bool level = false;            // his attitude is to be believed, and the view with it
  float tilt_deg = 0;            // how far off level he is
  View view;                     // in real mm
  // Something his steps do not explain moves him, as the mind holds it (state/reading.h OffFeet), or has since the picture before.
  bool thrown = false;
  bool range = false;            // a fresh reading of the distance sensor
  float range_mm = 0;
  const vision::Tracks* tracks = nullptr;
  const Look* looks = nullptr;   // one for each track of the picture, or none
  const bool* looked = nullptr;  // which of those are there (none: all of them)
  bool looks_of(int i) const { return looks != nullptr && (looked == nullptr || looked[i]); }
  // A track's number is its own for this many frames after it was last seen ([model.follow] lost_pictures: follow may
  // still bring it back); past that the number is free (vision/tracks.h).
  uint32_t number_holds = 0;
};

// What the slow side worked out (map/adjust.h), for the estimator to take in at its next picture.
struct Adjusted {
  static constexpr int kKeysMost = 8;
  uint32_t serial = 0;  // counts on with each: one is taken in once
  uint8_t keys = 0;
  struct KeyTo {
    uint8_t slot;
    uint16_t id;
    double x, y, th;
  } key[kKeysMost];
  uint16_t landmarks = 0;
  struct LandmarkTo {
    uint16_t slot, id;
    float rho, var;
    bool placed;  // its distance is known well enough now
  } landmark[kLandmarks];
  bool adjusted = false;
  kilo_rec_map_adjusted_t record = {};
  // found again: where he is by a keyframe's looks, and which track is which landmark. `again`: he is where he
  // held himself to be, and only follows those landmarks again
  bool found = false, again = false;
  uint32_t found_frame = 0;
  double x = 0, y = 0, th = 0, P[3][3] = {};
  uint8_t key_slot = 0, alike = 0, held = 0;
  uint8_t binds = 0;
  struct Bind {
    uint16_t track, slot, id;
  } bind[kSeen];
};

// A camera in the map: its axes in the world's, and where it is (map mm).
struct Camera {
  float R[3][3] = {};
  float t[3] = {};
  float o[2] = {};  // the floor under him
};

struct Estimate {
  // ---- where he is: map mm, rad, rad/s ----
  static constexpr int kStates = 5;
  double x = 0, y = 0, th = 0, drift = 0;
  double gain = 0;                  // map mm he goes for each mm his feet push
  double P[kStates][kStates] = {};  // of those five, in that order
  double scale = 1, scale_var = 0;  // how many mm a map mm is
  double time_s = 0;                // since the first picture
  double pushed = 0;                // mm his feet have pushed him so far, either way
  double view_var = 0;              // rad^2: how well the attitude tells which way the camera looks
  // The share of his feet's push he goes, in real mm, and how sure.
  double share() const { return gain * scale; }
  double share_sd() const { return d_sqrt(scale * scale * P[4][4] + gain * gain * scale_var); }
  bool began = false;
  bool lost = false;
  // He has a map (the card's: map/store.h; or his own, since something threw him) and has not found himself in it yet: where
  // he says he is, is where his steps and the piece of map he has made since have him from where he began it, not a place in that map.
  // What he takes meanwhile (Key::adrift) is no part of that map, and is let go when a picture's looks find him in it.
  bool adrift = false;
  // He does not know where he is in the map: the one meaning of it, for everything that goes by his place (state/around.h
  // Here::lost): the grid is not written, no walk or turn is chosen or carried on, and he looks until he knows again.
  // With no landmark placed there is no map to be lost in: he is where his steps have him from where he began, and what he
  // needs is for the camera to move (a step), so that the points he follows get a distance (map/choose.h offers it).
  // Adrift, he first looks round for the map he had; when he has for [loops.map] adrift_seek_s of pictures and is not found
  // in it, he goes by the piece he makes, as at a start with no map.
  bool astray() const { return lost || (adrift && !sought); }
  // He is not, or not yet, in the map he had: every picture is looked through for it (map/adjust.h).
  bool seeking() const { return lost || adrift; }
  // Whether the slow side has anything to do after this picture (map/adjust.h).
  bool adjust_due() const { return key_new || seeking() || apart() || held_lately; }
  // Of the map he goes by now, in whose frame he says where he is: adrift, the piece he makes, and not the map he had.
  bool by_now(const Key& k) const { return k.used && k.adrift == adrift; }
  bool by_now(const Landmark& l) const { return by_now(key[l.key]); }
  // Something his steps do not explain has moved him (Seen::thrown): counted, and whether it still does. From its first
  // picture he is adrift in the map he had, as at a start with a map from the card, until a picture's looks find him in it.
  uint32_t thrown = 0;
  bool thrown_now = false;
  // Adrift for this long of pictures that could be held against the map; and how often he has let go of a map he could
  // not find himself in ([loops.map] adrift_most_s): the piece he made meanwhile is then his map.
  double adrift_s = 0;
  // ... and for how long he has looked for himself, by pictures he could have been found by: adrift, or with nothing holding
  // of what he knew before sight lost him (apart). Not adrift and for adrift_seek_s of it, he is not where that map is: from
  // then on he is adrift in it, as if thrown, and what he sees is a piece of its own.
  double sought_s = 0;
  bool sought = false;
  uint8_t let_go = 0;
  // How far his steps have carried and turned him so far, by themselves (real mm ahead as he then headed, at the model's
  // share of his feet's push: nothing of sight is in it; rad + left), and how often nothing said how he went: for what is
  // kept as it lies from his own body (map/footing.h).
  struct Stepped {
    double ahead = 0, turned = 0;
    uint32_t breaks = 0;
  } stepped;
  struct Loaded {
    bool any = false;
    uint16_t keys = 0, landmarks = 0;
    double scale = 1, scale_var = 0, gain = 0, gain_var = 0, pushed = 0;
  } loaded;
  // Pictures that showed what only a hand does, or a fall: he was tipped further than he is on his feet ([loops.footing]
  // level_deg) in no posture of his own, or the gyro turned him (still_deg a picture) while his legs were held still.
  // in_hand: from such a picture on a hand may have him, until what he had placed before fixes his place again. Nothing he
  // sees meanwhile is a part of the map; and lost in it, he was moved by what his steps do not explain, as if thrown.
  uint32_t handled = 0;
  bool in_hand = false;
  uint8_t finds = 0;
  uint32_t frame = 0;
  uint32_t pictures = 0;      // taken in so far
  uint32_t unheld = 0;        // pictures in a row with too few landmarks held
  uint32_t scale_from = 0;    // landmarks on the floor and readings of the range the scale rests on now
  int ref = kNone;            // the keyframe his landmarks hang on
  int newest = kNone;         // the last keyframe taken
  uint32_t taken = 0;         // the Adjusted taken in last

  // ---- the map ----
  Landmark landmark[kLandmarks];
  Key key[kKeys];
  uint16_t next_landmark = 1, next_key = 1;
  bool numbers_round = false;  // the landmarks' numbers have come round (or came with the card's map): one in use is passed over

  // ---- what the stage last heard of the body (map/stages.h) ----
  struct Heard {
    bool any = false;
    double t_us = 0;       // the last picture's moment
    double ahead_mm = 0;   // how far his feet had pushed him by then
    uint32_t off_feet = 0; // OffFeet::count as the last picture had it
    uint32_t lifted = 0;   // counts on each time a hand came to have him, or his servos went off (enum off_feet HAND, LIMP): he may stand on another floor since
    uint32_t mode_began = 0;  // OffFeet::began as the last picture had it: the floor he knew before a mode that goes by it began is let go
    bool in_hand = false;  // ... as the last picture had it
    bool posed = false;    // he sits or is on his way between standing and sitting by a posture of his own (enum off_feet POSED): tipped, and where he was
    // The distance sensor at the last picture, for the grid (map/grid.h): a reading new at it (fresh), whether it is an
    // echo, and how far; and how he held his head, for the looks that can be chosen (map/choose.h).
    bool range_fresh = false, range_echo = false;
    float range_mm = 0;
    state::Where how;      // his height, pitch and roll (x, y and heading are not read)
    bool tipped = false;   // further from level than he is on his feet, and not by a posture of his own (posed)
    bool level = false;    // ... as the board's attitude has them at this picture (it is to be believed), whatever the picture shows
    state::Head head;
    // What each track looks like, as far as the front half has said: by its number, while that is the track's ...
    struct Kept {
      bool any = false, looked = false;
      uint16_t track = 0;
      uint32_t frame = 0;  // the last picture it was in
      Look look;
    } kept[kSeen];
    // ... and for the tracks of the picture at hand, in their order
    int16_t at[kSeen] = {};
    bool looked[kSeen] = {};
    Look look[kSeen];
  } heard;

  // ---- the stretch since the last keyframe ----
  struct Stretch {
    uint32_t pictures = 0;
    double push = 0, gyro = 0, s = 0;
    double ox = 0, oy = 0, oth = 0;   // by push and gyro alone, in the last keyframe's own axes
    double var_place = 0, var_th = 0, drifted = 0;
    uint8_t flags = 0;
    bool turned = false;  // he turned in it
  } stretch;

  // ---- the last picture, for the slow side ----
  struct Last {
    uint16_t track;
    int16_t slot;  // its landmark, or kNone
    float u, v;
  } last[kSeen];
  Look last_look[kSeen];
  bool last_looked[kSeen] = {};
  uint8_t last_n = 0;
  bool last_looks = false;
  bool last_level = false;
  View last_view;
  bool key_new = false;  // a keyframe was taken at the last picture: the slow side has work
  uint8_t last_placed = 0;  // placed landmarks that held in the last picture
  // What the landmarks he follows say of where he is by themselves, and since when they can say it: each of these is the
  // place that those of them give that go back at least so far (time_s; Key::since_s, Landmark::since_s), and how unsure it
  // is for a place as far from him as his hind feet are. In where he holds himself to be there is also that his steps took
  // him nowhere, and a hand that slides him moves what lies far off too little to speak against that. The oldest few first,
  // then twice as many each time, so the later ones are surer and go back less far (map/footing.h asks them).
  struct Says {
    double since_s = 0, x = 0, y = 0, th = 0;  // map mm, rad
    double sd_mm = 0;                          // real mm
  };
  static constexpr int kSays = 4;
  Says says[kSays];
  int says_n = 0;
  // The oldest of them that is sure to within [loops.footing] same_mm, and since when: kNotHeld with none.
  static constexpr double kNotHeld = 1e300;
  double held_since_s = kNotHeld;
  // ... as it was at each of the last pictures (the newest first), kNotHeld where he did not hold himself to be there, and
  // the latest of those: since when they have borne him out picture after picture, not by chance at one.
  static constexpr int kBorne = 8;
  double borne[kBorne] = {kNotHeld, kNotHeld, kNotHeld, kNotHeld, kNotHeld, kNotHeld, kNotHeld, kNotHeld};
  double borne_since_s = kNotHeld;
  double held_s = 0;  // the moment (time_s) of the last picture that held
  Says held;
  uint32_t elsewhere = 0;   // pictures in a row in which it was further from where he holds himself to be than either is unsure
  bool mapped = false;      // the map he goes by has a landmark with a place at all
  // Once sight has lost him, the last moment before it (held_s), while nothing he took by then holds again: what he has taken
  // since (young) is a part of the map that hangs on the rest by his steps and the gyro alone, and its pictures are looked
  // through for what he knew before (map/adjust.h). Else kNotHeld.
  double broke_s = kNotHeld;
  bool apart() const { return broke_s < kNotHeld; }
  bool young(const Key& k) const { return k.since_s > broke_s; }
  bool young(const Landmark& l) const { return young(key[l.key]); }
  // What he follows says where he was since a short while ago only, or not at all: what he knew before may be in view, not followed.
  bool held_lately = false;
  // How far back a placed landmark can say where he was, and whether one says more of that than another.
  double back_to(const Landmark& l) const { return l.since_s > key[l.key].since_s ? l.since_s : key[l.key].since_s; }
  bool older(const Landmark& a, const Landmark& b) const { return !b.placed() || back_to(a) < back_to(b); }
  Camera last_camera;       // where the camera was at it, as he then held

  // ---- what the last picture made, as its records ----
  struct Told {
    static constexpr int kKeysMost = 12, kLandmarksMost = 32;
    static constexpr int kMovingMost = 16;
    uint8_t movings = 0;
    kilo_rec_moving_t moving[kMovingMost];
    bool where = false, seen = false, step = false, heading = false, range = false, found = false, adjusted = false;
    kilo_rec_where_t w = {};
    kilo_rec_seen_residual_t s = {};
    kilo_rec_step_residual_t st = {};
    kilo_rec_heading_residual_t h = {};
    kilo_rec_range_map_residual_t r = {};
    kilo_rec_found_t f = {};
    kilo_rec_map_adjusted_t a = {};
    uint8_t keys = 0, landmarks = 0;
    kilo_rec_keyframe_t key[kKeysMost];
    kilo_rec_landmark_t landmark[kLandmarksMost];
  } told;
  // The tracks set aside as moving: no landmark is begun from one again. The last kAside of them, each while its
  // number is still its own (aside_frame: the last frame it was seen in).
  static constexpr int kAside = 64;
  uint16_t aside[kAside] = {};
  uint32_t aside_frame[kAside] = {};
  uint8_t asides = 0, aside_at = 0;
  bool is_aside(uint16_t track) const {
    for (int i = 0; i < asides; i++)
      if (aside[i] == track) return true;
    return false;
  }
  uint16_t tell_from = 0;  // where the search for landmarks to tell goes on

  // Where he is in real mm, and how sure (x, y, heading): the filter's, the keyframe's it hangs on, the scale's.
  void world(double* x_mm, double* y_mm, double cov[3][3]) const;
  // Where a landmark is in the world, real mm. False: its distance is not known at all.
  bool place(const Landmark& l, float out[3]) const;
};

// The share of his feet's push he goes when nothing says which gait pushes: the middle of the model's.
double model_share(const ModelNumbers& n);
// Whether his feet can push him so: a share of their push no further off the model's than [loops.map] gate_sd deviations
// of it. A map whose size says otherwise (Estimate::share) is not that long, whoever said so: no source may set it
// there, and a file that has it is not loaded.
bool share_holds(const ModelNumbers& n, double share);

// One picture. The numbers are the body's ([loops.map]; the lens, [model.camera]).
void step(const state::Body& body, const Seen& seen, const Adjusted& adjusted, Estimate* e);

// ---- shared with the slow side ----
Camera camera_at(double x, double y, double th, const View& v, double scale);
// Where a landmark of the keyframe's camera `a` lands in the camera `c`. False: behind it. Jc: d(u, v) by where `c`'s
// owner is (x, y, heading); Ja: by where the keyframe is; Jr: by the inverse distance. Any may be null.
bool landing(const state::Body& body, const Camera& a, const Camera& c, const float m[3], float rho, float* u, float* v,
             float Jc[2][3], float Ja[2][3], float Jr[2]);

// A track of the last picture (Estimate::last) that is taken to be a landmark.
struct Sighted {
  uint8_t at;
  int16_t slot;
};
// The one place of his that puts landmarks where the last picture has them, worked out from them alone: nothing he held
// before is in it. Looked for from `at` over some rounds, and put there, with how well they fix it (P, x, y and heading);
// `keys`: the map's cameras. How many of them then land where they should; 0: they fix no place.
int place_by(const state::Body& body, const Estimate& e, const Camera* keys, const Sighted* of, int n, int rounds, double at[3], double P[9]);

}  // namespace map
}  // namespace kilo

#endif
