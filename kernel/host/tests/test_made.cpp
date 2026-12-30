// Where the camera is and what it sees (state/view.h), against geometry worked out another way; and the made runs and rooms
// the tests of sight stand on (made_run.h, made_scene.h): their truth against itself, against the mind's own checks
// of his sources, and against what the real stages make of their pictures.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>
#include "core/replay.h"
#include "engine/posture.h"
#include "made_scene.h"
#include "tests/check.h"
#include "tests/mind_rig.h"
#include "vision/self_motion.h"

using namespace kilo;
using made::P3;

namespace {

constexpr double kPi = 3.14159265358979323846;

state::Body* body_with(const ModelNumbers& n) {
  static std::vector<std::unique_ptr<state::Body>> kept;
  kept.push_back(std::make_unique<state::Body>(MindRig::kFreshPack, n));
  return kept.back().get();
}
const state::Body& a_body() {
  static const state::Body& b = *body_with(ModelNumbers());
  return b;
}

double apart(const P3& a, const P3& b) { return std::sqrt(state::dot(a - b, a - b)); }

// ---- the geometry ------------------------------------------------------------------------------------
// p turned about one axis (0 ahead, 1 left, 2 up), right handed, one turn after another: the plain way.
P3 about(int axis, double deg, const P3& p) {
  const double c = std::cos(deg * kPi / 180), s = std::sin(deg * kPi / 180);
  if (axis == 0) return {p.x, c * p.y - s * p.z, s * p.y + c * p.z};
  if (axis == 1) return {c * p.x + s * p.z, p.y, -s * p.x + c * p.z};
  return {c * p.x - s * p.y, s * p.x + c * p.y, p.z};
}

void test_frames() {
  ModelNumbers n;
  const double turned[3] = {4, -3, 2};
  std::copy(turned, turned + 3, n.model.camera.turned_deg);
  const double tip = 47, lean = -4, pan = 0.9, tilt = 0.8;  // a neck that is not upright, and servos that turn less than told
  n.model.head.pan_tip_deg = tip, n.model.head.pan_lean_deg = lean, n.model.head.pan_scale = pan, n.model.head.tilt_scale = tilt;
  const state::Body& b = *body_with(n);
  state::Where w;
  w.x = 320, w.y = -150, w.heading = 70, w.height = 82, w.pitch = 6, w.roll = -9;
  const state::Head h = {35, -12};
  const state::Frame3 cam = state::camera_in_world(b, w, h);
  // a point 100 right, 50 below and 900 ahead of the lens, turned out by hand: the camera in the head, the head on the
  // neck, the body on the floor
  const auto& c = n.model.camera;
  P3 p = {900, -100, -50};
  p = about(2, turned[0], about(1, -turned[1], about(0, -turned[2], p))) + P3{c.place_mm[0], c.place_mm[1], c.place_mm[2]};
  // (the tilt first, which rides on the pan; the pan about the neck's axis: into the axis's own frame, about its up, and out)
  p = about(1, -tilt * h.tilt, p);
  p = about(1, tip, about(0, -lean, about(2, pan * h.pan, about(0, lean, about(1, -tip, p)))));
  p = p + P3{(double)b.head.neck_x_mm, 0, (double)b.head.neck_z_mm};
  p = about(2, w.heading, about(1, w.pitch, about(0, -w.roll, p))) + P3{w.x, w.y, w.height};
  const P3 got = cam.out({100, 50, 900});
  CHECKF(apart(got, p) < 1e-6, "%.3f %.3f %.3f, by hand %.3f %.3f %.3f", got.x, got.y, got.z, p.x, p.y, p.z);
  CHECKF(apart(cam.in(got), {100, 50, 900}) < 1e-6, "and back");
}

void test_lens() {
  for (const double k1 : {0.0, 0.12, -0.18}) {
    ModelNumbers n;
    n.model.camera.distortion[0] = k1, n.model.camera.distortion[1] = -k1 / 4;
    n.model.camera.centre[0] = 0.52, n.model.camera.centre[1] = 0.47;
    const state::Body& b = *body_with(n);
    double worst = 0;
    for (double u = 0; u <= 1; u += 0.05)
      for (double v = 0; v <= 1; v += 0.05) {
        double u2 = 0, v2 = 0;
        CHECK(state::seen_at(b, state::looks_along(b, u, v) * 731, &u2, &v2));
        worst = std::max({worst, std::fabs(u2 - u), std::fabs(v2 - v)});
      }
    CHECKF(worst < 1e-9, "k1 %.2f: a place and back, %.2g off", k1, worst);
    double u, v;
    CHECK(state::seen_at(b, {0, 0, 5}, &u, &v) && u == 0.52 && v == 0.47);
    CHECKF(!state::seen_at(b, {0.1, 0, -1}, &u, &v), "behind the lens");
  }
  // 45 degrees to the right is the focal length right of the middle; as many pixels down as right for as large an angle
  const state::Body& b = a_body();
  const double f = b.numbers.model.camera.focal;
  double u, v, w;
  CHECK(state::seen_at(b, {1, 0, 1}, &u, &v) && std::fabs(u - 0.5 - f) < 1e-12);
  CHECK(state::seen_at(b, {0, 1, 1}, &w, &v) && std::fabs((v - 0.5) * camera::kHeight - (u - 0.5) * camera::kWidth) < 1e-9);
  CHECK(state::his_face(b, 0.01, 0.99) && !state::his_face(b, 0.3, 0.8) && !state::his_face(b, 0.01, 0.5) && !state::his_face(b, 0.9, 0.99));
}

void test_standing() {
  const state::Body& b = a_body();
  for (const uint8_t posture : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST}) {
    state::Moment m;
    CHECK(engine::posture_moment(posture, &m));
    state::Where w;
    state::body_attitude(b, m.at[state::kPitch] / 16.0, m.at[state::kRoll] / 16.0, &w);
    w.height = state::height_of(b, m, w.pitch, w.roll);
    const P3 lens = state::camera_in_world(b, w, {m.joint[0] / 16.0, m.joint[1] / 16.0}).at, ear = state::sensor_in_world(b, w, {}).at;
    std::printf("  posture %u: the body %.1f mm up, pitch %.1f; the lens %.1f, the distance sensor %.1f\n", posture, w.height, w.pitch, lens.z, ear.z);
    if (posture == KILO_POSTURE_STAND)
      CHECKF(std::fabs(ear.z - b.numbers.model.sensor.ultrasonic_height_mm) < 10, "the sensor's two heights are about one: %.1f", ear.z);
    CHECK(lens.z > w.height);
  }
}

// ---- a made run ----------------------------------------------------------------------------------------

struct Fed {
  double turned[3] = {};           // the samples' rates summed, deg
  double tilt_off = 0;             // the attitude against its own samples and gravity, the worst, deg
  double head_off = 0;             // the head against cross::head_turned over what was sent, deg
  double ahead_mm = 0;
  int readings = 0;
};
Fed feed(const made::Run& run) {
  Fed f;
  auto replay = std::make_unique<Replay>(run.body().numbers, MindRig::kFreshPack);
  int64_t last = 0;
  for (const made::Record& r : run.records()) {
    replay->feed(r.kind, (uint64_t)r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
    if (const cross::Tilt* t = replay->checked().tilt) {
      if (t->gyro) f.tilt_off = std::max({f.tilt_off, std::fabs(t->residual.pitch / 256.0), std::fabs(t->residual.roll / 256.0)});
      if (t->gravity) f.tilt_off = std::max({f.tilt_off, std::fabs(t->residual.gravity_pitch / 256.0), std::fabs(t->residual.gravity_roll / 256.0)});
    }
    if (r.kind != KILO_WALK_RECORD_RX || (uint8_t)r.payload[0] != KILO_MSG_IMU_RAW) continue;
    const cross::Samples& s = replay->samples();
    const int64_t now = s.last().at_us;
    if (last != 0)
      cross::over(s, (double)last, (double)now, 100000, [&](double dt, const double* rate) {
        for (int k = 0; k < 3; k++) f.turned[k] += rate[k] * dt;
      });
    last = now;
    if (++f.readings > 40) {
      const double tick = s.tick_at((double)(now - 100000));
      double pan[2], tilt[2];
      cross::head_turned(run.body(), replay->sent(), tick, tick, pan, tilt);
      const state::Head h = run.head(now - 100000);
      f.head_off = std::max({f.head_off, std::fabs(pan[0] - h.pan), std::fabs(tilt[0] - h.tilt)});
    }
    f.ahead_mm = replay->sent().at((uint16_t)s.last().tick).ahead_mm;
  }
  return f;
}

void test_runs() {
  const state::Body& b = a_body();
  struct Case {
    const char* what;
    made::Plan plan;
    double ahead_from, ahead_to, turned_from, turned_to;  // about where he ends: mm along where he looked first, deg
  };
  made::Plan walk, turn, bend, look;
  walk.stand(1).walk(6, 60).stand(1);
  turn.stand(1).turn(4, true).stand(1);
  bend.stand(1).look(20, 0, 60).walk(6, 50, 0.5).stand(1);
  look.stand(1).look(40, 10, 60).stand(2).look(-40, -10, 60).stand(3);
  for (const Case& c : {Case{"walk", walk, 150, 450, -20, 20}, Case{"turn", turn, -60, 60, 15, 200}, Case{"bend", bend, 80, 400, 5, 90},
                        Case{"look", look, -1, 1, -0.1, 0.1}}) {
    const made::Run run(b, c.plan);
    const state::Where from = run.where(run.from_us()), to = run.where(run.to_us());
    const Fed f = feed(run);
    const int gait = engine::gait_index(*engine::find_gait("walk"));
    double sway = 0;
    for (int64_t t = run.from_us(); t < run.to_us(); t += 20000) sway = std::max(sway, std::fabs(run.where(t).roll - from.roll));
    std::printf("  %s: %.1f s, went %.0f mm ahead and %.0f left (his feet say %.0f), turned %.1f deg, rocked %.1f; the gyro %.2f, tilt off %.2f, head off %.2f\n",
                c.what, (double)(run.to_us() - run.from_us()) / 1e6, to.x - from.x, to.y - from.y, f.ahead_mm * (double)b.ground_frac[gait],
                to.heading, sway, f.turned[2], f.tilt_off, f.head_off);
    CHECKF(to.x - from.x > c.ahead_from && to.x - from.x < c.ahead_to && to.heading > c.turned_from && to.heading < c.turned_to, "%s", c.what);
    CHECKF(std::fabs(f.turned[2] - to.heading) < 0.3 + 0.01 * std::fabs(to.heading), "%s: the gyro summed %.2f, he turned %.2f", c.what, f.turned[2], to.heading);
    CHECKF(f.tilt_off < 1.2 && f.head_off < 0.3, "%s: tilt %.2f, head %.2f", c.what, f.tilt_off, f.head_off);
    if (std::strcmp(c.what, "walk") == 0) CHECKF(std::fabs(f.ahead_mm * (double)b.ground_frac[gait] - (to.x - from.x)) < 12, "his feet and his way");
  }
  // the errors asked for are in it, and only they
  made::Off off;
  off.ground = 0.8, off.turn = 1.1, off.gyro_dps[2] = 0.5;
  const made::Run good(b, bend), bad(b, bend, off);
  const double s = (double)(good.to_us() - good.from_us()) / 1e6;
  CHECKF(std::fabs(bad.where(bad.to_us()).heading - 1.1 * good.where(good.to_us()).heading) < 1e-6, "he turns more");
  CHECKF(std::fabs(feed(bad).turned[2] - bad.where(bad.to_us()).heading - 0.5 * s) < 0.4, "and the gyro drifts");
}

// ---- the room ----------------------------------------------------------------------------------------------
void test_echo() {
  const state::Body& b = a_body();
  made::Plan p;
  p.stand(2).look(0, -40, 120).stand(2);
  made::Run run(b, p);
  made::Room room;
  room.floor(-500, -2000, 3000, 2000, {});
  room.wall(900, -800, 900, 800, 600, {});
  const made::Scene scene(room, run);
  const int64_t level = run.from_us() + 1000000, down = run.to_us();
  const P3 ear = state::sensor_in_world(b, run.where(level), run.head(level)).at;
  CHECKF(std::fabs(scene.echo_mm(level) - (900 - ear.x)) < 1.5, "the wall %.1f mm off: %.1f", 900 - ear.x, scene.echo_mm(level));
  // looking down: the floor's nearest place in the cone, its lower edge
  const state::Frame3 at = state::sensor_in_world(b, run.where(down), run.head(down));
  const double tilt = -std::asin(at.turned({1, 0, 0}).z) * 180 / kPi, floor = at.at.z / std::sin((tilt + b.numbers.model.sensor.ultrasonic_cone_deg) * kPi / 180);
  CHECKF(tilt > 30 && std::fabs(scene.echo_mm(down) - floor) < 1, "%.0f deg down: the floor at %.1f, heard %.1f", tilt, floor, scene.echo_mm(down));
  scene.echoes(&run);
  int fresh = 0, readings = 0;
  for (const made::Record& r : run.records()) {
    if (r.kind != KILO_WALK_RECORD_RX || (uint8_t)r.payload[0] != KILO_MSG_TELEMETRY) continue;
    kilo_telemetry_t t;
    std::memcpy(&t, r.payload.data() + 2, sizeof t);
    readings++, fresh += (t.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH) != 0;
    if (r.t_us < level) CHECK(std::abs(t.dist_mm - (900 - ear.x)) < 2);
  }
  CHECK(readings > 90 && std::abs(fresh * 2 - readings) <= 1);
}

// The pictures: the edges of a wall's patches are where the geometry has them.
void test_edges() {
  for (const double k1 : {0.0, 0.1}) {
    ModelNumbers n;
    n.model.camera.distortion[0] = k1;
    const state::Body& b = *body_with(n);
    made::Plan p;
    p.look(12, 4, 0).stand(2);
    const made::Run run(b, p);
    made::Room room;
    made::Pattern on;
    on.cell_mm = 90;
    room.wall(1100, -900, 1100, 900, 700, on);
    made::Scene scene(room, run);
    const uint32_t seq = scene.frames();
    const uint16_t* px = scene.pixels(seq);
    const made::Face& f = room.faces[0];
    int edges = 0;
    double worst = 0;
    for (int i = 1; i < 20; i++)
      for (int j = 0; j < 7; j++) {
        // the middle of the finest patches' sides that lie on a coarse edge
        const P3 at = f.at + f.u * (90.0 * i) + f.v * (90.0 * j + 45);
        double u, v;
        if (scene.sees(seq, at, &u, &v) != made::Seen::YES || u < 0.05 || u > 0.95) continue;
        const int y = (int)(v * camera::kHeight);
        const double x = u * camera::kWidth;
        const uint16_t* row = px + y * (int)camera::kWidth;
        const double left = row[(int)x - 3], right = row[(int)x + 3];
        if (std::fabs(left - right) < 80) continue;
        double cross = 0;
        for (int k = (int)x - 3; k < (int)x + 3; k++)
          if ((row[k] - (left + right) / 2) * (row[k + 1] - (left + right) / 2) <= 0 && row[k] != row[k + 1])
            cross = k + 0.5 + (row[k] - (left + right) / 2) / (row[k] - row[k + 1]);
        // (the edge at that row's middle: where a slanted one is there)
        double u2, v2;
        CHECK(scene.sees(seq, at + f.v, &u2, &v2) != made::Seen::OUTSIDE);
        const double want = x + (u2 - u) / (v2 - v) * camera::kWidth / camera::kHeight * (y + 0.5 - v * camera::kHeight);
        worst = std::max(worst, std::fabs(cross - want));
        edges++;
      }
    CHECKF(edges > 15 && worst < 0.15, "distortion %.1f: %d edges, the worst %.3f px off", k1, edges, worst);
  }
}

// A point seen in one picture is where the truth has it in another: the patch around it looks the same there.
void test_points() {
  made::Made m;
  CHECK(made::named("walk", 3, a_body(), &m));
  made::Scene& s = *m.scene;
  const uint32_t a = 60, b = 66;
  const std::vector<uint16_t> before(s.pixels(a), s.pixels(a) + camera::kWidth * camera::kHeight);
  const uint16_t* after = s.pixels(b);
  made::Dice dice(5);
  int seen = 0, hidden = 0, alike = 0;
  for (int i = 0; i < 400; i++) {
    const double u = dice.between(0.05, 0.95), v = dice.between(0.05, 0.95);
    const made::Hit h = s.hit(a, u, v);
    double u0, v0, u1, v1;
    CHECK(h.any);
    const made::Seen own = s.sees(a, h.at, &u0, &v0);
    CHECK(std::fabs(u0 - u) < 1e-9 && std::fabs(v0 - v) < 1e-9 && (own == made::Seen::YES) == !state::his_face(a_body(), u, v));
    const made::Seen then = s.sees(b, h.at, &u1, &v1);
    hidden += then == made::Seen::HIDDEN;
    if (own != made::Seen::YES || then != made::Seen::YES) continue;
    const auto at = [](const uint16_t* px, double x, double y) { return (double)px[(int)(y * camera::kHeight) * (int)camera::kWidth + (int)(x * camera::kWidth)]; };
    seen++, alike += std::fabs(at(before.data(), u, v) - at(after, u1, v1)) < 60;
  }
  CHECKF(seen > 250 && alike > seen * 0.9, "%d seen in both, %d look alike, %d hidden", seen, alike, hidden);
  // a face is hidden by a nearer one
  const made::Hit h = s.hit(a, 0.5, 0.4);
  const state::Frame3 cam = s.camera(a);
  double u, v;
  CHECK(h.any && s.sees(a, cam.at + (h.at - cam.at) * 1.5, &u, &v) == made::Seen::HIDDEN && std::fabs(u - 0.5) < 1e-9);
  CHECK(s.sees(a, cam.at - (h.at - cam.at), &u, &v) == made::Seen::OUTSIDE);
}

// The real stages on the made pictures, held to the made gyro and head by the mind's own check: they agree, so the lens, the
// frames, the signs and the times of the two are one. The options are in the pictures: blur, noise, the rows' delay.
struct Agreed {
  int used = 0, pairs = 0;
  double worst_roll = 0, off = 0, worst = 0;  // deg; px of 80 x 60 that nine in ten are within, and the worst
};
struct Judge {
  std::unique_ptr<Replay> replay;
  Agreed o;
  std::vector<double> off;
  void feed(uint8_t kind, int64_t t_us, const void* p, size_t n) {
    replay->feed(kind, (uint64_t)t_us, (const uint8_t*)p, (uint32_t)n);
    const cross::Sight* s = replay->checked().sight;
    if (s == nullptr) return;
    o.pairs++;
    if (!s->seen) return;
    o.used++;
    o.worst_roll = std::max(o.worst_roll, std::fabs(s->residual.roll / 256.0));
    off.push_back(std::hypot(s->residual.x / 256.0, s->residual.y / 256.0));
  }
  void end(const char* name, double lag_ms) {
    std::sort(off.begin(), off.end());
    o.off = off.empty() ? 99 : off[off.size() * 9 / 10], o.worst = off.empty() ? 99 : off.back();
    std::printf("  %s, told a delay of %.1f ms: %d of %d motions used, turn off %.2f deg at worst, shift within %.3f px, at worst %.3f\n", name, lag_ms, o.used,
                o.pairs, o.worst_roll, o.off, o.worst);
  }
};
// One made run's pictures through the stages once, and judged once for each delay the model is told.
std::vector<Agreed> agreed(const char* name, const made::Seeing& seeing, const std::vector<double>& lags_ms) {
  const state::Body& b = a_body();
  made::Made m;
  CHECK(made::named(name, 2, b, &m, nullptr, &seeing));
  std::vector<Judge> judges(lags_ms.size());
  for (size_t i = 0; i < lags_ms.size(); i++) {
    ModelNumbers n;
    n.sources.camera.lag_ms = lags_ms[i];
    judges[i].replay = std::make_unique<Replay>(n, MindRig::kFreshPack);
  }
  const auto feed = [&](uint8_t kind, int64_t t_us, const void* p, size_t n) {
    for (Judge& j : judges) j.feed(kind, t_us, p, n);
  };
  static vision::Reduced pictures[2];
  static vision::SelfMotionWork work;
  static vision::SelfMotionResult motion;
  uint32_t seq = 0;
  for (const made::Record& r : m.run->records()) {
    while (seq < m.scene->frames() && (int64_t)m.scene->t_us(seq + 1) <= r.t_us) {
      seq++;
      const kilo_rec_frame_t f = {seq, (uint32_t)m.scene->t_us(seq), 0};
      feed(KILO_WALK_RECORD_FRAME, r.t_us, &f, sizeof f);
      vision::reduce(b, m.scene->frame(seq), &pictures[seq % 2]);
      if (seq == 1) continue;
      vision::self_motion(b, pictures[seq % 2], pictures[(seq + 1) % 2], work, &motion);
      feed(KILO_WALK_RECORD_MOTION, r.t_us, &motion.motion, sizeof motion.motion);
    }
    feed(r.kind, r.t_us, r.payload.data(), r.payload.size());
  }
  std::vector<Agreed> out;
  for (size_t i = 0; i < judges.size(); i++) {
    judges[i].end(name, lags_ms[i]);
    out.push_back(judges[i].o);
  }
  return out;
}

void test_the_stages_agree() {
  // (a turn moves the picture's edges further than its middle, and MOTION is the mean of all of it: 6 % more than the middle's)
  const Agreed pan = agreed("pan", made::Seeing(), {0})[0];
  CHECKF(pan.pairs > 100 && pan.used > pan.pairs * 9 / 10 && pan.off < 0.3 && pan.worst < 0.5 && pan.worst_roll < 0.5, "pan");
  const Agreed turn = agreed("turn", made::Seeing(), {0})[0];
  CHECKF(turn.used > turn.pairs * 9 / 10 && turn.off < 0.6 && turn.worst_roll < 0.5, "turn (the lens goes round him, so near things also move)");
  // as his own camera is: blurred, noisy, a row at a time, so the light is of before the stamp; told how long, they agree again
  made::Seeing real;
  real.exposure_ms = 12, real.exposure_steps = 3, real.rows_ms = 15, real.noise = 6;
  const std::vector<Agreed> late = agreed("pan", real, {0, 13.5});
  CHECKF(late[1].used > late[1].pairs * 8 / 10 && late[1].worst < 0.6 * late[0].worst && late[1].worst < 0.5, "blurred, noisy and late: %.3f px, told of the delay %.3f",
         late[0].worst, late[1].worst);
}

}  // namespace

int main() {
  test_frames();
  test_lens();
  test_standing();
  test_runs();
  test_echo();
  test_edges();
  test_points();
  test_the_stages_agree();
  return report("made");
}
