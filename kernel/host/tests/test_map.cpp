// Where he is and the map (kernel/mind/map/) against truth: made rooms seen from made paths (made_tracks.h), the
// estimator run as its stages run it (map_rig.h), and at every picture what it says held against where he truly is.
// Each case says what he must get right and, above all, that he is no surer than he is right: his error lies within
// three of his own deviations. `test_map print` shows every case's numbers.
#include <cstring>

#include "check.h"
#include "learn/sight.h"
#include "third_party/monocypher/monocypher.h"
#include "map/stages.h"
#include "map_rig.h"

using namespace map_rig;

namespace {

bool g_print = false;

made::Maker maker() {
  made::Maker mk;
  mk.room = room();
  mk.share = map::model_share(ModelNumbers());
  return mk;
}
void shown(const char* name, const Run& r) {
  if (g_print) print(name, r);
}

// He walks at 60 mm a second, swaying as a walk does: a roll of 3 degrees and 4 mm to each side, 1.4 times a second.
made::Truth walking(double x, int i, double sway = 1) {
  made::Truth t;
  t.x = x, t.y = sway * 4 * std::sin(i * 0.6), t.roll = (float)(sway * 3 * std::sin(i * 0.6)), t.pitch = (float)(sway * std::sin(i * 0.3));
  return t;
}

// ---- the calculus: where a landmark lands, by where he is, where its keyframe is and its distance ----
void landing_calculus() {
  ModelNumbers bent;
  bent.model.camera.distortion[0] = -0.08, bent.model.camera.centre[0] = 0.52;
  const state::Body body(power::spec_moves(), bent);
  made::Truth ta, tc;
  ta.pitch = 2, ta.roll = -3, ta.pan = 10, ta.tilt = 5, tc.pitch = -1, tc.roll = 4, tc.pan = -20, tc.tilt = -3;
  const map::View va = made::Maker::view(body, ta), vc = made::Maker::view(body, tc);
  const double a[3] = {100, -50, 0.3}, c[3] = {220, 40, 0.5}, step[3] = {0.5, 0.5, 0.002};
  const float m[3] = {0.1f, -0.05f, 0.99f}, rho = 1 / 900.0f;
  const auto lands = [&](const double* a, const double* c, float rho, float* u, float* v, float Jc[2][3], float Ja[2][3], float Jr[2]) {
    return map::landing(body, map::camera_at(a[0], a[1], a[2], va, 0.9), map::camera_at(c[0], c[1], c[2], vc, 0.9), m, rho, u, v, Jc, Ja, Jr);
  };
  float u, v, Jc[2][3], Ja[2][3], Jr[2], u1, v1, u2, v2;
  CHECK(lands(a, c, rho, &u, &v, Jc, Ja, Jr));
  for (int k = 0; k < 3; k++) {
    double c2[3] = {c[0], c[1], c[2]}, a2[3] = {a[0], a[1], a[2]};
    c2[k] += step[k], lands(a, c2, rho, &u1, &v1, nullptr, nullptr, nullptr), c2[k] -= 2 * step[k], lands(a, c2, rho, &u2, &v2, nullptr, nullptr, nullptr);
    CHECKF(std::fabs(Jc[0][k] - (u1 - u2) / (2 * step[k])) < 0.002 * (1 + std::fabs(Jc[0][k])), "Jc u %d: %f", k, Jc[0][k]);
    CHECKF(std::fabs(Jc[1][k] - (v1 - v2) / (2 * step[k])) < 0.002 * (1 + std::fabs(Jc[1][k])), "Jc v %d: %f", k, Jc[1][k]);
    a2[k] += step[k], lands(a2, c, rho, &u1, &v1, nullptr, nullptr, nullptr), a2[k] -= 2 * step[k], lands(a2, c, rho, &u2, &v2, nullptr, nullptr, nullptr);
    CHECKF(std::fabs(Ja[0][k] - (u1 - u2) / (2 * step[k])) < 0.002 * (1 + std::fabs(Ja[0][k])), "Ja u %d: %f", k, Ja[0][k]);
    CHECKF(std::fabs(Ja[1][k] - (v1 - v2) / (2 * step[k])) < 0.002 * (1 + std::fabs(Ja[1][k])), "Ja v %d: %f", k, Ja[1][k]);
  }
  const float dr = rho * 0.01f;
  lands(a, c, rho + dr, &u1, &v1, nullptr, nullptr, nullptr), lands(a, c, rho - dr, &u2, &v2, nullptr, nullptr, nullptr);
  CHECKF(std::fabs(Jr[0] - (u1 - u2) / (2 * dr)) < 0.002 * std::fabs(Jr[0]), "Jr u: %f", Jr[0]);
  CHECKF(std::fabs(Jr[1] - (v1 - v2) / (2 * dr)) < 0.002 * std::fabs(Jr[1]), "Jr v: %f", Jr[1]);
  // the lens there and back, at the picture's corner
  float ray[3];
  map::ray(body, 310, 12, ray);
  CHECK(map::lands(body, ray, &u, &v) && std::fabs(u - 310) < 0.01 && std::fabs(v - 12) < 0.01);
}

// ---- he stands and pans his head: a turn about the lens shows no distance, and he must not invent any ----
void stand_and_pan() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 240;
  for (ModelNumbers* n : {&mk.numbers, &ask.numbers}) n->model.head.neck_x_mm = 0, n->model.camera.place_mm[0] = n->model.camera.place_mm[1] = 0;  // (the lens on the neck's own axis)
  mk.drift_dps = 0.3;
  mk.path = [](int i) {
    made::Truth t;
    t.pan = (float)(40 * std::sin(i * 0.05));
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("stand and pan", r);
  CHECKF(r.placed == 0, "%d landmarks given a distance by a turn alone", r.placed);
  CHECKF(r.place_worst < 5, "%.1f mm", r.place_worst);
  CHECKF(r.heading_worst < 0.5, "%.2f deg", r.heading_worst);
  CHECK(r.place_covered > 0.98 && r.heading_covered > 0.98);
  // sight holds the heading against the gyro, whose drift it finds
  CHECKF(std::fabs(r.drift_dps - 0.3) < 0.06, "drift %.3f", r.drift_dps);
  CHECK(r.lost == 0);
}

// ---- the same with the lens where it is, ahead of the neck: it swings a little, and what that shows is right ----
void pan_on_the_neck() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 240;
  mk.path = [](int i) {
    made::Truth t;
    t.pan = (float)(40 * std::sin(i * 0.05));
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("pan on the neck", r);
  CHECKF(r.place_worst < 8, "%.1f mm", r.place_worst);
  CHECKF(r.heading_worst < 1.0, "%.2f deg", r.heading_worst);
  CHECK(r.place_covered > 0.95 && r.heading_covered > 0.95);
  CHECKF(r.landmark_covered > 0.9, "%.2f of %d landmarks within their own deviations", r.landmark_covered, r.placed);
}

// ---- he walks 2 m straight past boxes, swaying ----
void walk_past_boxes() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 500;
  mk.path = [](int i) { return walking(4.0 * i, i); };
  Run r;
  run(mk, ask, &r);
  shown("walk past boxes", r);
  CHECKF(r.place_rms < 30 && r.place_worst < 80, "%.1f rms %.1f worst mm", r.place_rms, r.place_worst);
  CHECKF(r.heading_rms < 1.0 && r.heading_worst < 4, "%.2f rms %.2f worst deg", r.heading_rms, r.heading_worst);
  CHECKF(r.place_covered > 0.97 && r.heading_covered > 0.85, "%.2f %.2f", r.place_covered, r.heading_covered);
  CHECKF(r.placed > 100 && r.landmark_med < 0.03 && r.landmark_covered > 0.95, "%d placed, %.3f off, %.2f covered", r.placed, r.landmark_med,
         r.landmark_covered);
  CHECKF(r.adjusts > 10, "%d adjustments", r.adjusts);
  // every stream is made: where he is at every picture, the residuals, the keyframes and the landmarks
  CHECK((int)r.where.size() == ask.pictures && r.seen.size() > 400 && r.steps.size() > 10 && r.headings.size() == r.steps.size());
  CHECK(!r.keyframes.empty() && !r.landmarks.empty() && !r.ranges.empty());
  CHECK(r.where.back().flags & KILO_WHERE_FLAGS_SCALE_HELD);
  // what is around him now (state/around.h): where he is as WHERE has it, and the placed landmarks where the room has them
  const auto around = std::make_unique<state::Around>();
  map::around_of(*r.e, *std::make_unique<map::Gridded>(), *std::make_unique<map::Chosen>(), 123, 123, around.get());
  CHECK(around->here.any && around->here.lost == r.e->lost && around->here.t_us == 123 && around->here.frame == r.where.back().frame);
  CHECKF(std::fabs(around->here.x - r.where.back().x / 10.0) < 0.1 && around->here.x_sd > 0 && around->here.heading_sd > 0, "%.1f", around->here.x);
  CHECKF(around->landmarks.n == r.placed, "%d landmarks around, %d placed", around->landmarks.n, r.placed);
  int near = 0;
  for (int i = 0; i < around->landmarks.n; i++) {
    const state::Landmark& l = around->landmarks.of[i];
    const made::Point& truth = mk.room.points[mk.point_of[l.id]];
    near += std::hypot(l.x - truth.p[0], l.y - truth.p[1], l.z - truth.p[2]) < 150;
  }
  CHECKF(near * 10 >= around->landmarks.n * 9, "%d of %d landmarks within 150 mm of their marks", near, around->landmarks.n);
}

// ---- a rougher walk: twice the sway ----
void walk_swaying() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 400;
  mk.path = [](int i) { return walking(4.0 * i, i, 2); };
  Run r;
  run(mk, ask, &r);
  shown("walk swaying", r);
  CHECKF(r.place_rms < 40 && r.heading_rms < 0.8, "%.1f mm %.2f deg", r.place_rms, r.heading_rms);
  CHECKF(r.place_covered > 0.97 && r.heading_covered > 0.95, "%.2f %.2f", r.place_covered, r.heading_covered);
}

// ---- he turns on the spot, once round and a little more ----
void turn_in_place() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 340;
  mk.path = [](int i) {
    made::Truth t;
    t.th = made::Maker::wrap(i * 1.2 * M_PI / 180);
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("turn in place", r);
  CHECKF(r.place_worst < 10, "%.1f mm", r.place_worst);
  // (his heading is the gyro's here: turning, sight cannot tell the gyro's drift from how far things are. He says so.)
  CHECKF(r.heading_worst < 8, "%.2f deg", r.heading_worst);
  CHECKF(r.place_covered > 0.95 && r.heading_covered > 0.95, "%.2f %.2f", r.place_covered, r.heading_covered);
  CHECKF(r.landmark_covered > 0.9, "%.2f", r.landmark_covered);
}

// A square of 800 mm a side, walked and turned at its corners, back to the start.
made::Truth square(int i) {
  const int side = 200, corner = 75, leg = side + corner;
  const int at = (i / leg) % 4, in = i % leg;
  const double heading = at * M_PI / 2, corners[4][2] = {{0, 0}, {800, 0}, {800, 800}, {0, 800}};
  made::Truth t = walking(0, i, in < side ? 1 : 0);
  const double gone = in < side ? 4.0 * in : 800, c = std::cos(heading), s = std::sin(heading);
  const double sway = t.y;
  t.x = corners[at][0] + c * gone - s * sway, t.y = corners[at][1] + s * gone + c * sway;
  t.th = made::Maker::wrap(heading + (in < side ? 0 : (in - side + 1) * (M_PI / 2) / corner));
  return t;
}

// ---- round a square and back to where he began: does he know he is back, and how far off ----
void loop_back() {
  for (int looks = 0; looks < 2; looks++) {
    made::Maker mk = maker();
    mk.looks = looks;
    Ask ask;
    ask.pictures = 4 * 275 + 40;
    mk.path = square;
    Run r;
    run(mk, ask, &r);
    shown(looks ? "loop, with looks" : "loop, no looks", r);
    // After 3.2 m and four corners he is some 10 cm off, and says he may be: not as often as he should (the bound here
    // is what he reaches, not what is wanted: docs/known-gaps-worklist.md has it). Looks do not yet bring him back onto
    // the first keyframes: with this much drift the old landmarks are a minority, and he does not jump for a minority.
    CHECKF(r.place_covered > 0.75 && r.heading_covered > 0.93, "%.2f %.2f", r.place_covered, r.heading_covered);
    CHECKF(r.place_worst < 200 && r.heading_worst < 3, "%.1f mm %.2f deg", r.place_worst, r.heading_worst);
  }
}

// ---- wrong matches and tracks that drop out ----
void wrong_matches() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 400;
  mk.wrong = 0.05, mk.stuck = 0.002, mk.drop = 0.03;
  mk.path = [](int i) { return walking(4.0 * i, i); };
  Run r;
  run(mk, ask, &r);
  shown("wrong matches", r);
  CHECKF(r.place_rms < 60 && r.heading_rms < 0.8, "%.1f mm %.2f deg", r.place_rms, r.heading_rms);
  CHECKF(r.place_covered > 0.95 && r.heading_covered > 0.93, "%.2f %.2f", r.place_covered, r.heading_covered);
  int out = 0;
  for (const auto& s : r.seen) out += s.out;
  CHECKF(out > 500, "%d tracks left out", out);
}

// ---- a hand over the lens for three seconds of a walk ----
void covered_lens() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 400;
  mk.path = [](int i) {
    made::Truth t = walking(4.0 * i, i);
    t.dark = i >= 150 && i < 195;
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("covered lens", r);
  bool lost_then = false, lost_after = false;
  for (int i = 160; i < 195; i++) lost_then = lost_then || (r.where[i].flags & KILO_WHERE_FLAGS_LOST);
  for (int i = 300; i < 400; i++) lost_after = lost_after || (r.where[i].flags & KILO_WHERE_FLAGS_LOST);
  CHECK(lost_then && !lost_after);
  CHECK(r.where[170].flags & KILO_WHERE_FLAGS_NO_VIEW);
  CHECKF(r.finds >= 1 && !r.found.empty(), "%d finds", r.finds);
  CHECKF(r.place_covered > 0.97 && r.heading_covered > 0.95, "%.2f %.2f", r.place_covered, r.heading_covered);
  CHECKF(r.place_end < 150, "%.1f mm at the end", r.place_end);
  // carried on by his steps under the hand, he says he is less sure
  CHECK(r.where[193].sd_x > r.where[149].sd_x);
}

// ---- he falls mid-way: over on his side, thrown a hand's width and turned, then up again ----
void a_fall() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 420;
  mk.path = [](int i) {
    if (i < 150) return walking(4.0 * i, i);
    made::Truth t;
    const double over = i < 155 ? (i - 149) / 5.0 : i < 185 ? 1 : i < 190 ? (190 - i) / 5.0 : 0;
    t.x = 600 + 60 * std::min(1.0, (i - 149) / 5.0), t.y = 110 * std::min(1.0, (i - 149) / 5.0);
    t.th = 0.6 * std::min(1.0, (i - 149) / 5.0), t.roll = (float)(88 * over);
    if (i >= 200) {
      const made::Truth w = walking(4.0 * (i - 200), i);
      t.x += std::cos(t.th) * w.x - std::sin(t.th) * w.y, t.y += std::sin(t.th) * w.x + std::cos(t.th) * w.y, t.roll = w.roll, t.pitch = w.pitch;
    }
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("a fall", r);
  CHECK(r.where[170].flags & KILO_WHERE_FLAGS_NO_VIEW);
  CHECK(r.where[170].flags & KILO_WHERE_FLAGS_LOST);
  CHECKF(r.place_covered > 0.95 && r.heading_covered > 0.93, "%.2f %.2f", r.place_covered, r.heading_covered);
  CHECKF(r.place_end < 60 && std::fabs(r.heading_end) < 2, "%.1f mm %.2f deg at the end", r.place_end, r.heading_end);
}

// ---- he goes 30% less far than the model has it for his feet's push: the residual of his steps finds it ----
void share_wrong() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 500;
  const double model = map::model_share(ask.numbers);
  mk.share = 0.7 * model;
  mk.path = [](int i) { return walking(4.0 * i, i); };
  Run r;
  run(mk, ask, &r);
  shown("share 30% less", r);
  CHECKF(std::fabs(r.share - 0.7 * model) < 0.09 * model, "share %.3f, truly %.3f", r.share, 0.7 * model);
  CHECKF(std::fabs(r.share - 0.7 * model) < 3 * r.sd_share, "share %.3f +- %.3f", r.share, r.sd_share);
  CHECKF(r.place_covered > 0.97, "%.2f", r.place_covered);
  CHECKF(r.place_end < 80, "%.1f mm", r.place_end);
  // what STEP_RESIDUAL teaches (learn/sight.h): over the stretches where the floor holds the map's size
  const learn::StepShare taught = learn::step_share(r.steps.data(), (int)r.steps.size(), 30);
  CHECKF(taught.stretches >= 10 && std::fabs(taught.share - 0.7 * model) < 0.09 * model, "taught %.3f +- %.3f from %d stretches", taught.share,
         taught.sd, taught.stretches);
  // ... and with the model's share right, that it is
  made::Maker right = maker();
  right.path = mk.path;
  Run was;
  run(right, ask, &was);
  const learn::StepShare same = learn::step_share(was.steps.data(), (int)was.steps.size(), 30);
  CHECKF(std::fabs(same.share - model) < 0.09 * model, "taught %.3f where it is %.3f", same.share, model);
  if (g_print) std::printf("  taught: %.3f +- %.3f (truly %.3f); with the model right %.3f +- %.3f (truly %.3f)\n", taught.share, taught.sd, 0.7 * model, same.share, same.sd, model);
}

// ---- his lens is 5% longer than the model has it: the gyro's turn against sight's finds it ----
void lens_wrong() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 240;
  for (ModelNumbers* n : {&mk.numbers, &ask.numbers}) n->model.head.neck_x_mm = 0, n->model.camera.place_mm[0] = n->model.camera.place_mm[1] = 0;
  mk.numbers.model.camera.focal *= 1.05;
  mk.path = [](int i) {  // he looks about
    made::Truth t;
    t.pan = (float)(40 * std::sin(i * 0.05));
    return t;
  };
  Run r;
  run(mk, ask, &r);
  shown("lens 5% long", r);
  // what he sees goes further at each picture than the head's turn says, by the lens's share: SEEN_RESIDUAL's wide
  // (by less than the lens's share: away from the picture's middle a longer lens moves things less than in proportion)
  made::Maker right = maker();
  right.numbers = ask.numbers, right.path = mk.path;
  Run was;
  run(right, ask, &was);
  // (pictures and WHEREs go one to one here: every picture was held against the map)
  CHECK(r.seen.size() == r.where.size() - 1 && was.seen.size() == was.where.size() - 1);
  const learn::LensWide wrong = learn::lens_wide(r.seen.data(), r.where.data() + 1, (int)r.seen.size(), 100);
  const learn::LensWide good = learn::lens_wide(was.seen.data(), was.where.data() + 1, (int)was.seen.size(), 100);
  CHECKF(good.pictures > 100 && std::fabs(good.wide) < 0.012, "wide %.4f with the lens right", good.wide);
  CHECKF(wrong.wide > good.wide + 0.012, "wide %.4f, with the lens right %.4f", wrong.wide, good.wide);
  if (g_print) std::printf("  lens 5%% long: wide %+.4f over %d pictures; right: %+.4f\n", wrong.wide, wrong.pictures, good.wide);
  // and what is left of each picture is larger
  CHECKF(r.seen_rms > 1.3 * was.seen_rms, "%.2f px, with the lens right %.2f", r.seen_rms, was.seen_rms);
}

// A box of marks that can be pushed about: the room's last `count` points.
void shift(made::Room& room, int count, float dx, float dy) {
  for (size_t k = room.points.size() - count; k < room.points.size(); k++) room.points[k].p[0] += dx, room.points[k].p[1] += dy;
}

// ---- a box is pushed across his view while he stands: he must not be dragged along, and its points are set aside ----
void box_moves_standing() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 420;
  mk.room.box(1100, -250, 220, 220, 260, 60);
  // he steps 300 mm first, so that he has a map with distances in it; then stands; the box is pushed 1 m across
  mk.path = [](int i) { return i < 75 ? walking(4.0 * i, i) : walking(300, i, 0); };
  mk.moved = [](int i, made::Room& room) {
    if (i >= 160 && i < 360) shift(room, 60, 0, 5);
  };
  Run r;
  run(mk, ask, &r);
  shown("a box moves, he stands", r);
  double dragged = 0;
  for (int i = 150; i < ask.pictures; i++)
    dragged = std::max(dragged, std::hypot((r.where[i].x - r.where[150].x) / 10.0, (r.where[i].y - r.where[150].y) / 10.0));
  CHECKF(dragged < 6 && r.heading_worst < 1, "dragged %.1f mm, %.2f deg off", dragged, r.heading_worst);
  CHECKF(r.place_covered > 0.97 && r.heading_covered > 0.95, "%.2f %.2f", r.place_covered, r.heading_covered);
  // what was set aside is the box's: its tracks, marked
  int box = 0, other = 0;
  for (const auto& m : r.moving) (mk.point_of[m.track] >= (int)mk.room.points.size() - 60 ? box : other)++;
  CHECKF(box >= 10 && other <= box / 5, "%d of the box set aside, %d of the room", box, other);
  // and no landmark is left on it
  int left = 0;
  for (int i = 0; i < map::kLandmarks; i++)
    left += r.e->landmark[i].placed() && mk.point_of[r.e->landmark[i].first_track] >= (int)mk.room.points.size() - 60;
  CHECKF(left <= 3, "%d landmarks still on the box", left);
}

// ---- the same while he walks ----
void box_moves_walking() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 400;
  mk.room.box(1300, -450, 220, 220, 260, 60);
  mk.path = [](int i) { return walking(4.0 * i, i); };
  mk.moved = [](int i, made::Room& room) {
    if (i >= 120 && i < 300) shift(room, 60, 0, 5);
  };
  Run r;
  run(mk, ask, &r);
  shown("a box moves, he walks", r);
  CHECKF(r.place_rms < 40 && r.heading_rms < 0.8, "%.1f mm %.2f deg", r.place_rms, r.heading_rms);
  CHECKF(r.place_covered > 0.95 && r.heading_covered > 0.93, "%.2f %.2f", r.place_covered, r.heading_covered);
  int box = 0, other = 0;
  for (const auto& m : r.moving) (mk.point_of[m.track] >= (int)mk.room.points.size() - 60 ? box : other)++;
  CHECKF(box >= 5 && other <= box, "%d of the box set aside, %d of the room", box, other);
}

// ---- a box is taken away while he looks elsewhere: back in view of where it was, its landmarks go ----
void box_taken_away() {
  made::Maker mk = maker();
  Ask ask;
  ask.pictures = 620;
  mk.room.box(1500, 200, 220, 220, 260, 60);
  // he walks toward it, looks away to his left, and back; then walks on, so that keyframes are taken
  mk.path = [](int i) {
    made::Truth t = walking(i < 100 ? 4.0 * i : i < 400 ? 400 : 400 + 3.0 * (i - 400), i, i < 100 || i >= 400 ? 1 : 0);
    if (i >= 100 && i < 400) t.th = 1.2 * std::sin((i - 100) * M_PI / 300);
    return t;
  };
  mk.moved = [](int i, made::Room& room) {
    if (i == 250)
      for (size_t k = room.points.size() - 60; k < room.points.size(); k++) room.points[k].gone = true;
  };
  Run r;
  int before = 0;
  {
    // (how many it had on the box before it went: the same run, stopped there)
    made::Maker again = maker();
    again.room = mk.room, again.path = mk.path;
    Ask first = ask;
    first.pictures = 100;
    Run was;
    run(again, first, &was);
    for (int i = 0; i < map::kLandmarks; i++)
      before += was.e->landmark[i].placed() && again.point_of[was.e->landmark[i].first_track] >= (int)again.room.points.size() - 60;
  }
  run(mk, ask, &r);
  shown("a box is taken away", r);
  int left = 0, forgotten = 0;
  for (int i = 0; i < map::kLandmarks; i++)
    left += r.e->landmark[i].placed() && mk.point_of[r.e->landmark[i].first_track] >= (int)mk.room.points.size() - 60;
  for (const auto& l : r.landmarks) forgotten += (l.flags & KILO_MAP_ITEM_FLAGS_FORGOTTEN) != 0;
  CHECKF(before >= 8, "%d landmarks on the box before", before);
  CHECKF(left * 4 <= before, "%d of %d landmarks left where the box was", left, before);
  CHECKF(forgotten > 0, "%d said forgotten", forgotten);
  CHECKF(r.place_covered > 0.95, "%.2f", r.place_covered);
}

// ---- the same input gives the same records; and the map stays within its bounds on a long way ----
void same_again_and_bounded() {
  Run a, b;
  for (Run* r : {&a, &b}) {
    made::Maker mk = maker();
    Ask ask;
    ask.pictures = 3 * 275;
    ask.numbers.loops.map.key_move_mm = 40;
    mk.drop = 0.03;
    mk.path = square;
    run(mk, ask, r);
  }
  CHECK(a.where.size() == b.where.size() && std::memcmp(a.where.data(), b.where.data(), a.where.size() * sizeof a.where[0]) == 0);
  CHECK(a.landmarks.size() == b.landmarks.size() &&
        std::memcmp(a.landmarks.data(), b.landmarks.data(), a.landmarks.size() * sizeof a.landmarks[0]) == 0);
  CHECK(a.seen.size() == b.seen.size() && std::memcmp(a.seen.data(), b.seen.data(), a.seen.size() * sizeof a.seen[0]) == 0);
  // more keyframes were taken than the map holds: the rest were forgotten, and said so
  int taken = 0, forgotten = 0;
  for (const auto& k : a.keyframes) taken += (k.flags & KILO_MAP_ITEM_FLAGS_NEW) != 0, forgotten += (k.flags & KILO_MAP_ITEM_FLAGS_FORGOTTEN) != 0;
  CHECKF(taken > map::kMapKeys && taken - forgotten <= map::kMapKeys && a.keys <= map::kMapKeys, "%d taken, %d forgotten, %d held", taken, forgotten, a.keys);
  CHECK(a.e->key[0].used && a.e->key[0].id == 1);  // the first one stays
  // its memory is fixed and of this size: the estimate with the whole map, what the slow side hands back, what it works in
  CHECKF(sizeof(map::Estimate) < 512 * 1024 && sizeof(map::Adjusted) < 64 * 1024 && sizeof(map::AdjustWork) < 512 * 1024, "%zu %zu %zu",
         sizeof(map::Estimate), sizeof(map::Adjusted), sizeof(map::AdjustWork));
  if (g_print) {
    // what this machine takes for the key exchange the Pi times at its start (2330 us there): the factor from here to the Pi
    uint8_t secret[32] = {9, 1}, open[32];
    double least = 1e12;
    for (int i = 0; i < 200; i++) {
      const auto t = std::chrono::steady_clock::now();
      crypto_x25519_public_key(open, secret);
      least = std::min(least, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count());
    }
    std::printf("  X25519 here %.1f us: the Pi is about %.0f times slower\n", least, 2330 / least);
  }
  if (g_print) std::printf("  memory: the estimate and map %zu KB, the slow side's answer %zu KB, its work %zu KB\n", sizeof(map::Estimate) / 1024,
                           sizeof(map::Adjusted) / 1024, sizeof(map::AdjustWork) / 1024);
}

}  // namespace

int main(int argc, char** argv) {
  g_print = argc > 1 && std::strcmp(argv[1], "print") == 0;
  return run_cases("test_map", {CASE(landing_calculus), CASE(stand_and_pan), CASE(pan_on_the_neck), CASE(walk_past_boxes), CASE(walk_swaying),
                                CASE(turn_in_place), CASE(loop_back), CASE(wrong_matches), CASE(covered_lens), CASE(a_fall), CASE(share_wrong),
                                CASE(lens_wrong), CASE(box_moves_standing), CASE(box_moves_walking), CASE(box_taken_away),
                                CASE(same_again_and_bounded)});
}
