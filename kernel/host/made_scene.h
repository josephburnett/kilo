// A room made of numbers and what Kilo's camera and distance sensor get of it in a made run (made_run.h): the ground truth sight is
// tested against. The room is flat faces with a pattern of random patches on each, so there are corners in it, each at a
// known place. A ray for every pixel of the sensor goes from where the lens is (state/view.h camera_in_world, by the run's
// truth and [model.camera]) to the first face it meets; the pixel is the pattern's mean over the patch of the face
// it sees, so an edge lies in the picture where it should to a small fraction of a pixel. The frame is as the sensor
// sends it (camera/camera.h Frame), so the real stages run on it unchanged.
//
//   made::Room room = made::Room::furnished(3);
//   made::Scene scene(room, run);
//   camera::Frame f = scene.frame(seq);             // its light at scene.light_us(seq), its last pixel there at scene.t_us(seq)
//   made::Hit h = scene.hit(seq, u, v);             // the point of the world that place in the picture shows
//   made::Seen s = scene.sees(seq, h.at, &u, &v);   // where another picture has that point
//
// The room has light: as made, each frame is exposed as Seeing says, every one alike. With shot_by() each frame is exposed as
// a sensor says (made_pictures.h MadeCamera::made, which the mind sets): a frame's brightness is the room's times how long the
// light was gathered and the gain, over Seeing's own exposure at gain 1; its noise is the model's for that gain and level
// ([model.camera] noise_read, noise_shot); its smear is the camera's turn over the time the light was gathered; and it comes
// when the sensor's frame ends, so a longer frame is a later picture.
//
// A place in a picture is as state/view.h has it: shares of its width and height.
#ifndef KILO_HOST_MADE_SCENE_H
#define KILO_HOST_MADE_SCENE_H
#include <stdint.h>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "camera/camera.h"
#include "made_run.h"

namespace made {

// Patches of a random grey, `cell_mm` a side, and on them finer ones, a fifth as large.
struct Pattern {
  uint32_t seed = 1;
  double cell_mm = 60, grey = 120, spread = 80;  // 0 to 255: the middle one, and how far from it the patches go
};
// A flat rectangle: a corner, and from it `w` mm along u and `h` along v (both of length 1, square to each other).
struct Face {
  P3 at, u, v;
  double w = 0, h = 0;
  Pattern on;
  int thing = 0;  // which of the room's things it belongs to
  // The flattest angle at which it still throws the distance sensor's sound back, degrees between the beam and the face;
  // 0: the model's (state/view.h sensor_hears). A smooth floor answers only a steep beam; 90 and more: never.
  double steep = 0;
  bool round = false;  // only the ellipse that just fits in it is there (a round table's top)
  bool has(double a, double b) const {  // a place of its plane, along u and v from its corner, is on it
    if (a < 0 || a > w || b < 0 || b > h) return false;
    const double x = 2 * a / w - 1, y = 2 * b / h - 1;
    return !round || x * x + y * y <= 1;
  }
};

struct Room {
  std::vector<Face> faces;
  int things = 0;
  // Each gives the thing's number. Heights are above the floor he stands on, 0.
  int floor(double x0, double y0, double x1, double y1, const Pattern& p, double z = 0);
  int wall(double x0, double y0, double x1, double y1, double height, const Pattern& p, double z = 0);
  int box(double x, double y, double heading, double deep, double wide, double high, const Pattern& p, double z = 0);
  // Four walls 1.5 to 3 m off, the floor, and boxes ahead of him and to both sides, one behind another.
  static Room furnished(uint32_t seed);
  // On a table: its top ends 350 mm ahead of him; the floor is 700 mm below.
  static Room table(uint32_t seed);
};

struct Seeing {
  double exposure_ms = 0;   // the light is gathered over this long before a row is read: what turns meanwhile is blurred
  int exposure_steps = 8;   // ... as the mean of so many moments
  double rows_ms = 0;       // from the first row's reading to the last's ([model.camera] rows_ms: his own camera's); 0: all at once
  double noise = 0;         // each pixel's own, rms, in the sensor's counts (of 1023)
  double light = 1;         // the room's brightness, times: 1 is a lit room at exposure_ms and no gain; his dim one (b58) is kDim
  bool face = true;         // his own face is in the picture's corner ([model.camera] hidden_*)
  double fps = 15;
  uint32_t seed = 1;        // of the noise
  // His dim room: 8 grey levels of 255 above black at 14.76 ms and a gain of 15.5 (b58), where the made rooms' middle grey is 120.
  static constexpr double kDim = 8.0 / 15.5 / 120;
  // About as his own camera is: its rows' time the model's, its exposure as it was in bright rooms (EXPOSURE, b51: 8 to 16 ms),
  // the noise a guess: nobody has measured it.
  static Seeing his(const kilo::state::Body& body) {
    Seeing s;
    s.exposure_ms = 10, s.exposure_steps = 4, s.rows_ms = kilo::state::row_after_ms(body, 1), s.noise = 6;
    return s;
  }
};

struct Hit {
  bool any = false;
  P3 at;                    // in the world, mm
  double far = 0;           // mm from the lens (or the sensor), along the ray
  double deep = 0;          // ... along the lens's axis
  int face = -1, thing = -1;
};
enum class Seen { YES, HIDDEN, OUTSIDE };  // behind something, or his face; past the picture's edge, or behind him

// The first face of a room a ray meets, from a point along a way (of any length).
Hit cast(const Room& room, const P3& from, const P3& way);
// What the distance sensor hears in a room from where he is, his head as it is, mm; 0: nothing. Of what stands: the nearest
// of it in its cone that throws the sound back; a face it meets at a flatter angle than the floor's when it first hears that
// ([model.sensor] ultrasonic_floor_tilt_deg), or than the face's own (Face::steep), throws it away. Of a floor (a face that
// lies flat): what the one rule of the floor's echo says (state/view.h floor_echo, [model.sensor] floor_*): it answers where
// the cone's near rim meets it (the place the rule takes an echo to be of) and reads what the rule says of a floor that far
// below the sensor; a floor answers a beam that looks at it no flatter than Face::steep less the cone's half width (the
// model's: any beam that looks at the floor at all).
// of_floor: it was a floor's. (Scene::echo_mm is this along a run; a room he moves through by himself,
// kernel/host/tests/explore_rig.h, asks here.)
double echo_mm(const Room& room, const kilo::state::Body& body, const Where& where, const Head& head, bool* of_floor = nullptr);
// How much later a floor's echo reads when it is timed some waves late (Off::floor_late_share): `even` is the draw, 0 to 1.
constexpr double kWaveMm = 4.3;  // half a wave of the sensor's sound: the echo goes there and back
double late_waves(double share, double most_mm, bool of_floor, double even);

// How one frame is taken: when its last pixel is there, how long the light was gathered, the gain.
struct Shot {
  uint64_t t_us = 0;
  double exposure_ms = 0, gain = 1;
};

class Scene {
 public:
  Scene(const Room& room, const Run& run, const Seeing& seeing = Seeing());
  // Each frame as a sensor says it is taken (null: as Seeing says, every one alike).
  void shot_by(std::function<Shot(uint32_t seq)> by) { by_ = std::move(by), painted_ = 0; }
  Shot shot(uint32_t seq) const;
  const Room& room() const { return room_; }
  const Run& run() const { return run_; }
  const Seeing& seeing() const { return see_; }

  // The frames: 1 .. frames(), as the camera of made_pictures.h times them when it starts as the run does.
  uint32_t frames() const;
  uint64_t t_us(uint32_t seq) const;         // the frame's stamp: its last pixel is there
  // The moment a row's light is of, the exposure's middle; v: the row, as a share of the height.
  int64_t light_us(uint32_t seq, double v = 0.5) const;
  double lag_ms() const;                     // how much later the stamp is than the picture's light ([sources.camera] lag_ms)
  const uint16_t* pixels(uint32_t seq);      // kWidth x kHeight, the last one asked for
  kilo::camera::Frame frame(uint32_t seq);

  // The truth.
  kilo::state::Frame3 camera(uint32_t seq, double v = 0.5) const;  // the lens in the world at that row's light
  Hit hit(uint32_t seq, double u, double v) const;                 // (as if his face were not there)
  Seen sees(uint32_t seq, const P3& at, double* u, double* v) const;

  // What the distance sensor hears at a moment (echo_mm() above, where the run has him then).
  double echo_mm(int64_t t_us, bool* of_floor = nullptr) const;
  // ... into the run's TELEMETRYs, a new one every fourth tick, as the board has it.
  void echoes(Run* run) const;

 private:
  Hit ray(const P3& from, const P3& way) const { return cast(room_, from, way); }
  void paint(uint32_t seq);
  const Room room_;
  const Run& run_;
  const Seeing see_;
  std::vector<float> ray_x_, ray_y_;         // of each pixel, in the camera's frame, 1 along its axis
  std::vector<uint8_t> hidden_;
  struct Span {                              // of the rays of a row (up and down), of a column (across)
    float lo = 1e9f, hi = -1e9f;
    void add(float v) { lo = v < lo ? v : lo, hi = v > hi ? v : hi; }
  };
  std::vector<Span> row_, column_;
  std::vector<uint16_t> px_;
  uint32_t painted_ = 0;
  std::function<Shot(uint32_t seq)> by_;
};

// The made runs that have a name, for the tests and for recordings of them (made_recording.h).
struct Made {
  std::unique_ptr<Run> run;
  std::unique_ptr<Scene> scene;
};
constexpr const char* kNames[] = {"pan", "walk", "turn", "sway", "table", "sweep", "nod"};
//   pan     he stands and looks about: left, right, up and down
//   walk    straight past boxes, 8 s
//   turn    in place, to the left and back
//   sway    a slow walk with the head held to the side: he rocks and what he sees goes by
//   table   he stands by the edge of a table and looks down over it
//   sweep   he stands and his head makes its slow sweep (measure/head_sweep.h): what his neck is learned from
// off, seeing: null: exact. false: no such name.
bool named(const std::string& name, uint32_t seed, const kilo::state::Body& body, Made* out, const Off* off = nullptr,
           const Seeing* seeing = nullptr);

}  // namespace made

#endif
