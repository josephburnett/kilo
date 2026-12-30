#include "made_scene.h"
#include "vision/light.h"
#include "measure/head_sweep.h"
#include <math.h>
#include <string.h>
#include <algorithm>
#include "state/reading.h"

namespace made {

using namespace kilo;
using state::dot;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kW = (int)camera::kWidth, kH = (int)camera::kHeight;
constexpr double kNear = 1;   // mm: nothing nearer is seen
constexpr double kFiner = 5;  // the finer patches
constexpr double kNothing = 100, kFace = 14;  // grey: past every face; his own

P3 along(double deg) { return {cos(deg * kPi / 180), sin(deg * kPi / 180), 0}; }
P3 crossed(const P3& a, const P3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// A patch's grey, -1 to 1.
double patch(int32_t i, int32_t j, uint32_t seed) {
  uint32_t h = (uint32_t)i * 0x9E3779B1u ^ (uint32_t)j * 0x85EBCA77u ^ seed * 0xC2B2AE3Du;
  h = (h ^ h >> 15) * 0x2C1B3C6Du;
  h = (h ^ h >> 12) * 0x297A2D39u;
  return ((h ^ h >> 15) & 0xFFFF) / 32767.5 - 1;
}

// Along one way: which two patches a stretch `wide` patches long about x lies in, and its share of the second.
struct Over {
  int32_t a, b;
  double share;   // of b
  double shown;   // how much of the patches is left to see: 1 while the stretch is no longer than one
};
Over over(double x, double wide) {
  Over o;
  o.shown = wide <= 1 ? 1 : wide >= 2 ? 0 : 2 - wide;
  const double w = std::min(wide, 1.0), edge = floor(x + 0.5), d = x - edge;
  o.a = (int32_t)edge - 1, o.b = (int32_t)edge;
  o.share = w > 0 ? std::max(0.0, std::min(1.0, d / w + 0.5)) : d >= 0;
  return o;
}
double patches(double x, double y, double wide_x, double wide_y, uint32_t seed) {
  const Over i = over(x, wide_x), j = over(y, wide_y);
  if (i.shown == 0 || j.shown == 0) return 0;
  double s = 0;
  for (int p = 0; p < 2; p++)
    for (int q = 0; q < 2; q++) {
      const double k = (p ? i.share : 1 - i.share) * (q ? j.share : 1 - j.share);
      if (k > 0) s += k * patch(p ? i.b : i.a, q ? j.b : j.a, seed);
    }
  return s * i.shown * j.shown;
}
double grey(const Pattern& p, double x, double y, double wide_x, double wide_y) {
  const double c = p.cell_mm, f = c / kFiner;
  return p.grey + p.spread * (0.65 * patches(x / c, y / c, wide_x / c, wide_y / c, p.seed) +
                              0.35 * patches(x / f, y / f, wide_x / f, wide_y / f, p.seed + 7919));
}

}  // namespace

// ---- the room -----------------------------------------------------------------------------------

int Room::floor(double x0, double y0, double x1, double y1, const Pattern& p, double z) {
  faces.push_back({{x0, y0, z}, {1, 0, 0}, {0, 1, 0}, x1 - x0, y1 - y0, p, things});
  return things++;
}

int Room::wall(double x0, double y0, double x1, double y1, double height, const Pattern& p, double z) {
  const double w = hypot(x1 - x0, y1 - y0);
  faces.push_back({{x0, y0, z}, {(x1 - x0) / w, (y1 - y0) / w, 0}, {0, 0, 1}, w, height, p, things});
  return things++;
}

int Room::box(double x, double y, double heading, double deep, double wide, double high, const Pattern& p, double z) {
  const P3 a = along(heading), l = along(heading + 90), up = {0, 0, 1};
  const P3 c = P3{x, y, z} - a * (deep / 2) - l * (wide / 2);  // its near right corner
  const auto side = [&](const P3& at, const P3& u, const P3& v, double w, double h) {
    Pattern own = p;
    own.seed = p.seed + 101 * (uint32_t)faces.size();
    faces.push_back({at, u, v, w, h, own, things});
  };
  side(c, l, up, wide, high);
  side(c + a * deep, l, up, wide, high);
  side(c, a, up, deep, high);
  side(c + l * wide, a, up, deep, high);
  side(c + up * high, a, l, deep, wide);
  return things++;
}

Room Room::furnished(uint32_t seed) {
  Room r;
  Dice d(seed);
  const auto pattern = [&](double cell, double from, double to) {
    return Pattern{d.next() | 1u, cell, d.between(from, to), 80};
  };
  const double ahead = d.between(2300, 3000), back = -d.between(1500, 2000), left = d.between(1500, 2000), right = -d.between(1500, 2000);
  r.floor(back, right, ahead, left, pattern(70, 100, 130));
  r.wall(ahead, right, ahead, left, 2400, pattern(180, 120, 150));
  r.wall(back, left, ahead, left, 2400, pattern(160, 110, 140));
  r.wall(back, right, ahead, right, 2400, pattern(150, 110, 140));
  r.wall(back, right, back, left, 2400, pattern(170, 120, 150));
  // boxes in two rows he can walk between, and some further off
  for (int i = 0; i < 3; i++)
    for (const int side : {-1, 1})
      r.box(450 + 450 * i + d.between(-80, 80), side * d.between(330, 480), d.between(-25, 25), d.between(90, 180), d.between(90, 180),
            d.between(90, 260), pattern(d.between(28, 45), 90, 160));
  r.box(ahead - 350, d.between(-250, 250), d.between(-20, 20), 200, 420, 500, pattern(60, 100, 150));
  return r;
}

Room Room::table(uint32_t seed) {
  Room r = furnished(seed);
  // everything 700 mm lower: he stands on a table
  for (Face& f : r.faces) f.at.z -= 700;
  Dice d(seed + 1);
  r.box(350 - 500, 0, 0, 1000, 900, 30, Pattern{d.next() | 1u, 55, 150, 80}, -30);
  return r;
}

// ---- the pictures -------------------------------------------------------------------------------

Scene::Scene(const Room& room, const Run& run, const Seeing& seeing)
    : room_(room), run_(run), see_(seeing), ray_x_((size_t)kW * kH), ray_y_((size_t)kW * kH), hidden_((size_t)kW * kH), row_((size_t)kH), column_((size_t)kW),
      px_((size_t)kW * kH) {
  for (int y = 0; y < kH; y++)
    for (int x = 0; x < kW; x++) {
      const double u = (x + 0.5) / kW, v = (y + 0.5) / kH;
      const P3 r = state::looks_along(run_.body(), u, v);
      const size_t i = (size_t)y * kW + x;
      ray_x_[i] = (float)r.x, ray_y_[i] = (float)r.y;
      column_[(size_t)x].add(ray_x_[i]), row_[(size_t)y].add(ray_y_[i]);
      hidden_[i] = see_.face && state::his_face(run_.body(), u, v);
    }
}

uint32_t Scene::frames() const { return (uint32_t)((double)(run_.to_us() - run_.from_us()) * see_.fps / 1e6); }
Shot Scene::shot(uint32_t seq) const {
  if (by_) return by_(seq);
  return {(uint64_t)run_.from_us() + (uint64_t)ceil(seq * 1e6 / see_.fps - 1e-6), see_.exposure_ms, 1};
}
uint64_t Scene::t_us(uint32_t seq) const { return shot(seq).t_us; }
int64_t Scene::light_us(uint32_t seq, double v) const {
  const Shot s = shot(seq);
  return (int64_t)s.t_us - (int64_t)llround(1000 * (see_.rows_ms * (1 - v) + s.exposure_ms / 2));
}
double Scene::lag_ms() const { return (see_.rows_ms + see_.exposure_ms) / 2; }

state::Frame3 Scene::camera(uint32_t seq, double v) const {
  const int64_t t = light_us(seq, v);
  return state::camera_in_world(run_.body(), run_.where(t), run_.head(t));
}

const uint16_t* Scene::pixels(uint32_t seq) {
  if (painted_ != seq) paint(seq);
  painted_ = seq;
  return px_.data();
}

camera::Frame Scene::frame(uint32_t seq) {
  camera::Frame f;
  f.pixels = pixels(seq);
  f.stride = f.width = (uint16_t)kW;
  f.height = (uint16_t)kH;
  f.seq = seq;
  f.t_us = t_us(seq);
  return f;
}

namespace {
// A face as a camera has it: the plane, and where on it a ray (x, y, 1) meets it.
struct Facing {
  float nx, ny, nz, off;       // how far along the ray: off / (n . ray)
  float ux, uy, uz, u0, w;     // ... and there along u: u0 + far * (u . ray)
  float vx, vy, vz, v0, h;
  float x0, x1, y0, y1;        // no ray outside these meets it
};
Facing facing(const Face& f, const state::Frame3& cam) {
  const P3 n = cam.turned_back(crossed(f.u, f.v)), u = cam.turned_back(f.u), v = cam.turned_back(f.v), to = f.at - cam.at;
  Facing o = {(float)n.x, (float)n.y, (float)n.z, (float)dot(crossed(f.u, f.v), to),
              (float)u.x, (float)u.y, (float)u.z, (float)-dot(f.u, to), (float)f.w,
              (float)v.x, (float)v.y, (float)v.z, (float)-dot(f.v, to), (float)f.h, 1e9f, -1e9f, 1e9f, -1e9f};
  int behind = 0;
  for (int k = 0; k < 4; k++) {
    const P3 c = cam.in(f.at + f.u * (k & 1 ? f.w : 0) + f.v * (k & 2 ? f.h : 0));
    if (c.z <= kNear) {
      behind++;
      continue;
    }
    o.x0 = std::min(o.x0, (float)(c.x / c.z) - 1e-4f), o.x1 = std::max(o.x1, (float)(c.x / c.z) + 1e-4f);
    o.y0 = std::min(o.y0, (float)(c.y / c.z) - 1e-4f), o.y1 = std::max(o.y1, (float)(c.y / c.z) + 1e-4f);
  }
  if (behind != 0) o.x0 = o.y0 = -1e9f, o.x1 = o.y1 = 1e9f;  // (it goes on past the picture's plane)
  if (behind == 4) o.y1 = -2e9f;                             // all of it is behind him
  return o;
}

// A row's rays against one face: where it is nearer than what they met so far, it is what they see.
void meet(const Facing& f, int32_t id, int from, int to, const float* __restrict x, const float* __restrict y, float* __restrict far,
          int32_t* __restrict which) {
  for (int i = from; i < to; i++) {
    const float t = f.off / (f.nx * x[i] + f.ny * y[i] + f.nz);
    const float a = f.u0 + t * (f.ux * x[i] + f.uy * y[i] + f.uz), b = f.v0 + t * (f.vx * x[i] + f.vy * y[i] + f.vz);
    const bool in = (t > (float)kNear) & (t < far[i]) & (a >= 0) & (a <= f.w) & (b >= 0) & (b <= f.h);
    far[i] = in ? t : far[i];
    which[i] = in ? id : which[i];
  }
}
}  // namespace

void Scene::paint(uint32_t seq) {
  const Shot shot = this->shot(seq);
  const int steps = shot.exposure_ms > 0 ? std::max(1, see_.exposure_steps) : 1;
  // (as a sensor says: the room's light by how long it was gathered and the gain, the model's black and noise)
  const auto& model = run_.body().numbers.model.camera;
  const double lit = by_ && see_.exposure_ms > 0 ? shot.exposure_ms * shot.gain / see_.exposure_ms : 1, black = by_ ? 4 * model.black_level : 0;
  const size_t n = room_.faces.size();
  const double px = 1 / (run_.body().numbers.model.camera.focal * kW);  // a pixel's width, as a ray has it
  std::vector<double> light((size_t)kW);
  std::vector<float> far((size_t)kW);
  std::vector<int32_t> which((size_t)kW);
  std::vector<std::vector<Facing>> faces((size_t)steps, std::vector<Facing>(n));
  for (int y = 0; y < kH; y++) {
    const float *rx = &ray_x_[(size_t)y * kW], *ry = &ray_y_[(size_t)y * kW];
    std::fill(light.begin(), light.end(), 0);
    for (int s = 0; s < steps; s++) {
      if (y == 0 || see_.rows_ms > 0) {
        const int64_t t = light_us(seq, (y + 0.5) / kH) + (int64_t)llround(1000 * shot.exposure_ms * ((s + 0.5) / steps - 0.5));
        const state::Frame3 cam = state::camera_in_world(run_.body(), run_.where(t), run_.head(t));
        for (size_t f = 0; f < n; f++) faces[s][f] = facing(room_.faces[f], cam);
      }
      std::fill(far.begin(), far.end(), 1e9f);
      std::fill(which.begin(), which.end(), -1);
      for (size_t f = 0; f < n; f++) {
        const Facing& k = faces[s][f];
        if (k.y1 < row_[(size_t)y].lo || k.y0 > row_[(size_t)y].hi) continue;
        int from = 0, to = kW;
        while (from < to && column_[(size_t)from].hi < k.x0) from++;
        while (to > from && column_[(size_t)to - 1].lo > k.x1) to--;
        meet(k, (int32_t)f, from, to, rx, ry, far.data(), which.data());
      }
      for (int x = 0; x < kW; x++) {
        if (which[x] < 0) {
          light[x] += kNothing;
          continue;
        }
        const Facing& f = faces[s][(size_t)which[x]];
        const double d = (double)f.nx * rx[x] + (double)f.ny * ry[x] + f.nz, t = f.off / d;
        const double a = (double)f.ux * rx[x] + (double)f.uy * ry[x] + f.uz, b = (double)f.vx * rx[x] + (double)f.vy * ry[x] + f.vz;
        // how much of the face the pixel covers, along u and v: how far the place moves with the ray
        const auto wide = [&](double ux, double uy, double c) { return fabs(t / d * px) * (fabs(ux * d - c * f.nx) + fabs(uy * d - c * f.ny)); };
        light[x] += grey(room_.faces[(size_t)which[x]].on, f.u0 + t * a, f.v0 + t * b, wide(f.ux, f.uy, a), wide(f.vx, f.vy, b));
      }
    }
    uint16_t* out = &px_[(size_t)y * kW];
    Dice dice((uint64_t)see_.seed << 40 ^ (uint64_t)seq << 12 ^ (uint64_t)y);
    for (int x = 0; x < kW; x++) {
      double v = black + 4 * see_.light * lit * (hidden_[(size_t)y * kW + x] ? kFace : light[x] / steps);
      // (a raw pixel's noise: twice the working picture's, which is the mean of four, and four counts to its grey level)
      if (by_) v += 8 * kilo::vision::noise_at(run_.body(), shot.gain, std::min(v / 4, 255.0)) * dice.bell();
      else if (see_.noise > 0) v += see_.noise * dice.bell();
      out[x] = (uint16_t)std::max(0L, std::min(1023L, lround(v)));
    }
  }
}

// ---- the truth ----------------------------------------------------------------------------------

Hit cast(const Room& room, const P3& from, const P3& way) {
  Hit h;
  double best = 1e12;
  for (size_t i = 0; i < room.faces.size(); i++) {
    const Face& f = room.faces[i];
    const P3 n = crossed(f.u, f.v);
    const double d = dot(n, way);
    if (d == 0) continue;
    const double t = dot(n, f.at - from) / d;
    if (!(t > kNear) || t >= best) continue;
    const P3 at = from + way * t, in = at - f.at;
    const double a = dot(f.u, in), b = dot(f.v, in);
    if (!f.has(a, b)) continue;
    best = t;
    h.any = true, h.at = at, h.face = (int)i, h.thing = f.thing;
  }
  h.deep = h.any ? best : 0;
  h.far = h.deep * sqrt(dot(way, way));
  return h;
}

Hit Scene::hit(uint32_t seq, double u, double v) const {
  const state::Frame3 cam = camera(seq, v);
  return ray(cam.at, cam.turned(state::looks_along(run_.body(), u, v)));
}

Seen Scene::sees(uint32_t seq, const P3& at, double* u, double* v) const {
  *v = 0.5;
  P3 in;
  // (the row it is in says when it is seen, and when it is seen says the row)
  for (int i = 0; i < (see_.rows_ms > 0 ? 8 : 1); i++) {
    in = camera(seq, std::max(0.0, std::min(1.0, *v))).in(at);
    if (!state::seen_at(run_.body(), in, u, v)) return Seen::OUTSIDE;
  }
  if (*u < 0 || *u > 1 || *v < 0 || *v > 1) return Seen::OUTSIDE;
  if (see_.face && state::his_face(run_.body(), *u, *v)) return Seen::HIDDEN;
  const Hit h = hit(seq, *u, *v);
  return h.any && h.deep < in.z - 1e-3 * in.z - 0.1 ? Seen::HIDDEN : Seen::YES;
}

// ---- the distance sensor --------------------------------------------------------------------------

double late_waves(double share, double most_mm, bool of_floor, double even) {
  if (!of_floor || !(share > 0) || !(even < share)) return 0;
  const int most = std::max(1, (int)(most_mm / kWaveMm));
  return kWaveMm * (1 + std::min(most - 1, (int)(even / share * most)));
}

namespace {
// A floor: a face that lies flat or nearly (a top that slants a little is a floor to the sensor as to his feet).
bool lies_flat(const Face& f) { return fabs(crossed(f.u, f.v).z) > 0.95; }
}  // namespace

double echo_mm(const Room& room, const state::Body& body, const Where& where, const Head& head, bool* of_floor) {
  const state::Hears hears = state::sensor_hears(body);
  const auto& sensor = body.numbers.model.sensor;
  const state::Frame3 at = state::sensor_in_world(body, where, head);
  const double least = sin(hears.steep * kPi / 180);
  double best = 0;
  if (of_floor != nullptr) *of_floor = false;
  // what stands: the nearest of it in the cone
  for (int ring = 0; ring <= (int)ceil(hears.cone); ring++) {
    const double off = std::min((double)ring, hears.cone) * kPi / 180;
    const int round = ring == 0 ? 1 : 6 * ring;  // a degree apart
    for (int k = 0; k < round; k++) {
      const double a = 2 * kPi * k / round;
      const P3 way = at.turned({cos(off), sin(off) * cos(a), sin(off) * sin(a)});
      const Hit h = cast(room, at.at, way);
      if (!h.any || (best != 0 && h.far >= best)) continue;
      const Face& f = room.faces[(size_t)h.face];
      if (lies_flat(f)) continue;
      if (fabs(dot(crossed(f.u, f.v), way)) >= (f.steep > 0 ? sin(std::min(f.steep, 90.0) * kPi / 180) + (f.steep >= 90 ? 1 : 0) : least)) best = h.far;
    }
  }
  // A floor, as the one rule of its echo has it (state/view.h floor_echo, [model.sensor] floor_*): it answers where the
  // rule takes its echo to come from, the place the cone's near rim meets it, and reads what the rule says of a floor
  // that far below the sensor. It answers a beam that looks at it no flatter than its own angle less the cone's half
  // width (Face::steep; the model's: any beam that looks at the floor at all).
  const P3 axis = at.turned({1, 0, 0});
  const double flat = sqrt(axis.x * axis.x + axis.y * axis.y), down = atan2(-axis.z, flat) * 180 / kPi;
  if (flat > 1e-6 && down > sensor.ultrasonic_floor_tilt_deg) {
    const double rim = std::min(down + hears.cone, 90.0) * kPi / 180;
    const P3 way = {axis.x / flat * cos(rim), axis.y / flat * cos(rim), -sin(rim)};
    const Hit h = cast(room, at.at, way);
    if (h.any && lies_flat(room.faces[(size_t)h.face])) {
      const Face& f = room.faces[(size_t)h.face];
      const bool answers = f.steep > 0 ? f.steep < 90 && down >= f.steep - hears.cone : true;
      const double reads = state::floor_reads(body, down, at.at.z - h.at.z, sensor.floor_answer_deg, sensor.floor_late_mm);
      if (answers && (best == 0 || reads < best)) {
        best = reads;
        if (of_floor != nullptr) *of_floor = true;
      }
    }
  }
  return best;
}

double Scene::echo_mm(int64_t t, bool* of_floor) const { return made::echo_mm(room_, run_.body(), run_.where(t), run_.head(t), of_floor); }

void Scene::echoes(Run* run) const {
  constexpr int kEvery = 4;  // ticks: the board starts the sensor every 80 ms (us_period_ticks)
  Dice dice(run->off().seed + 77);
  int64_t said = -1;
  uint16_t mm = 0;
  for (Record& r : run->records()) {
    if (r.kind != KILO_WALK_RECORD_RX || (uint8_t)r.payload[0] != KILO_MSG_TELEMETRY) continue;
    kilo_telemetry_t t;
    memcpy(&t, r.payload.data() + 2, sizeof t);
    const int64_t tick = (uint16_t)(t.tick - Run::kTick0), pulse = tick / kEvery;
    if (pulse != said) {
      said = pulse;
      bool of_floor = false;
      double d = echo_mm(Run::kBegins + pulse * kEvery * Run::kTickUs, &of_floor);
      if (d > run->body().numbers.loops.range.max_mm) d = 0;
      if (d > 0 && run->off().range_noise_mm > 0) d += run->off().range_noise_mm * dice.bell();
      d += late_waves(run->off().floor_late_share, run->off().floor_late_most_mm, of_floor, dice.even());
      mm = (uint16_t)lround(std::max(0.0, d));
      t.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH;
    }
    t.dist_mm = mm;
    memcpy(&r.payload[2], &t, sizeof t);
  }
}

// ---- the named ones -------------------------------------------------------------------------------

bool named(const std::string& name, uint32_t seed, const state::Body& body, Made* out, const Off* off, const Seeing* seeing) {
  Plan p;
  Room room = Room::furnished(seed);
  if (name == "pan") p.stand(1).look(30, 0, 40).stand(2).look(-30, 0, 40).stand(3).look(0, 15, 40).stand(2).look(0, -15, 40).stand(2).look(0, 0, 40).stand(1);
  else if (name == "walk") p.stand(1).walk(8, 60).stand(1);
  else if (name == "turn") p.stand(1).turn(4, true).stand(0.5).turn(4, false).stand(1);
  else if (name == "sway") p.look(35, 0, 60).stand(2).walk(8, 40).stand(1);
  else if (name == "table") p.stand(1).look(0, -25, 30).stand(2).look(30, -25, 30).stand(2).look(-30, -25, 30).stand(3), room = Room::table(seed);
  else if (name == "sweep") {
    measure::SweepLook looks[measure::kSweepLooks];
    measure::head_sweep(body.numbers, looks);
    p.stand(1);
    for (const measure::SweepLook& l : looks) p.look(l.pan, l.tilt, l.dps).stand(l.for_s);
  } else if (name == "nod") {
    measure::SweepLook looks[measure::kNodLooks];
    measure::head_nod(body.numbers, looks);
    p.stand(1);
    // (a look is said again while it stands, as the mind says it: the board lets go of a head nobody asks for)
    for (const measure::SweepLook& l : looks)
      for (double left = l.for_s; left > 0; left -= 1) p.look(l.pan, l.tilt, l.dps).stand(std::min(left, 1.0));
    room = Room();
    room.floor(-2000, -2000, 2000, 2000, {});  // (a floor and nothing near)
  } else return false;
  out->run = std::make_unique<Run>(body, p, off != nullptr ? *off : Off());
  out->scene = std::make_unique<Scene>(room, *out->run, seeing != nullptr ? *seeing : Seeing());
  out->scene->echoes(out->run.get());
  return true;
}

}  // namespace made
