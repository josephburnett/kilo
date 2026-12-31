// The points he follows (vision/follow.h) on made runs through made rooms (made_scene.h), each track held to the truth:
// the point of the room it began on, and where every later picture has that point. How many are right to half a pixel,
// how long they live, how many go on wrong, as the camera turns, as he walks past boxes and rocks, exact and as his
// own camera sees (smeared, noisy, a row at a time, late); what TRACKS is, picture by picture; what is marked; the
// tracks against the picture's own motion; a point's description. The bounds are what was measured, with room.
// Nothing here is from Kilo's camera.
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>

#include "tests/check.h"
#include "tests/sight_rig.h"

using namespace kilo;
using kilo::vision::Followed;
using kilo::vision::kWorkingH;
using kilo::vision::kWorkingW;
using kilo::vision::Points;
using kilo::vision::Working;
using Say = kilo::vision::TracksSay;

namespace {

state::Body* body_with(const ModelNumbers& n) {
  static std::vector<std::unique_ptr<state::Body>> kept;
  kept.push_back(std::make_unique<state::Body>(MindRig::kFreshPack, n));
  return kept.back().get();
}
const state::Body& body() {
  static const state::Body& b = *body_with(ModelNumbers());
  return b;
}
// As his own camera sees: 16 ms of light, a row at a time over 15 ms, noise; and the model told how late that makes it.
made::Seeing his_camera() {
  made::Seeing s;
  s.exposure_ms = 16, s.exposure_steps = 4, s.rows_ms = 15, s.noise = 6;
  return s;
}
const state::Body& told_late() {
  static const state::Body& b = *[] {
    ModelNumbers n;
    n.sources.camera.lag_ms = 15.5;
    return body_with(n);
  }();
  return b;
}

void say(const char* what, const sight::Told& t) {
  std::vector<double> off = t.off;
  std::sort(off.begin(), off.end());
  std::printf("  %-22s %3ld pictures, %5.1f tracks each: %5.1f %% within 0.5 px, %5.1f %% within 1, nine in ten within %.2f; %ld of %ld more than 2 off (%ld tracks of "
              "%zu), %ld on a point now hidden; seen in %.1f pictures, %2.0f %% in 15 or more\n",
              what, t.pictures, t.per_picture(), t.half_pct(), 100.0 * t.one / std::max(t.held, 1L), off.empty() ? 0 : off[off.size() * 9 / 10], t.wrong, t.held,
              t.wrong_tracks(), t.born.size(), t.hidden, t.life(), t.lived(15));
}

// ---- right, long-lived, few wrong: by the kind of motion -------------------------------------------------------------
struct Bound {
  const char* name;
  bool his_camera;
  uint32_t pictures;
  double half_pct;    // of the tracks in a picture, right to half a pixel: at least
  double wrong_pct;   // ... more than two off: at most
  double life;        // pictures a track is seen in, the mean: at least
};
// pan: the head goes left and right, 40 deg/s. turn: he turns in place, the lens round him. walk: straight past boxes.
// sway: a slow walk, the head to the side: he rocks, and what is near goes by. table: he looks down over an edge.
const Bound kBounds[] = {
    {"pan", false, 110, 96, 0.3, 18},  {"pan", true, 110, 94, 2, 18},   {"turn", false, 110, 92, 2, 20}, {"walk", false, 110, 89, 1.5, 38},
    {"walk", true, 110, 89, 1.5, 38},  {"sway", false, 110, 93, 1, 25}, {"sway", true, 110, 80, 2.5, 24}, {"table", false, 110, 96, 0.5, 17},
};

void test_made(const Bound& b) {
  const made::Seeing seeing = his_camera();
  sight::Front f(b.his_camera ? told_late() : body(), b.name, 3, b.his_camera ? &seeing : nullptr);
  f.run(b.pictures);
  const sight::Told& t = f.told;
  char what[64];
  snprintf(what, sizeof what, "%s%s", b.name, b.his_camera ? ", his camera" : "");
  say(what, t);
  const double wrong_pct = 100.0 * t.wrong / std::max(t.held, 1L);
  CHECKF(t.pictures == b.pictures && t.per_picture() > 80, "%s: %.0f tracks a picture", what, t.per_picture());
  CHECKF(t.half_pct() >= b.half_pct, "%s: %.1f %% within half a pixel, at least %.0f", what, t.half_pct(), b.half_pct);
  CHECKF(wrong_pct <= b.wrong_pct, "%s: %.2f %% more than two pixels off, at most %.1f", what, wrong_pct, b.wrong_pct);
  CHECKF(t.life() >= b.life, "%s: a track is seen in %.1f pictures, at least %.0f", what, t.life(), b.life);
  CHECKF(t.by_gyro == t.pictures - 1 && t.by_motion == 0, "%s: the gyro said the turn of %ld pictures of %ld", what, t.by_gyro, t.pictures);
}

// ---- TRACKS, picture by picture ---------------------------------------------------------------------------------------
void test_form() {
  sight::Front f(body(), "walk", 3);
  std::set<uint16_t> before, ever;
  bool ordered = true, fresh = true, inside = true, counted = true, recorded = true, older = true;
  std::map<uint16_t, uint8_t> age;
  f.each = [&](uint32_t seq, const Working&, const Points&, const Followed& fo) {
    const kilo::vision::Tracks& t = fo.tracks;
    std::set<uint16_t> now;
    int begun = 0, kept = 0;
    for (unsigned i = 0; i < t.n; i++) {
      const kilo::vision::Track& k = t.of[i];
      ordered = ordered && (i == 0 || t.of[i - 1].id < k.id);  // the oldest first, no number twice
      now.insert(k.id);
      if (k.age == 0) {
        begun++;
        fresh = fresh && !ever.count(k.id) && k.match == 255;  // a number is given once
      } else {
        kept += before.count(k.id);
        older = older && ever.count(k.id) && k.age > age[k.id];
      }
      age[k.id] = k.age;
      ever.insert(k.id);
      const double u = k.x / 16.0 / kWorkingW, v = k.y / 16.0 / kWorkingH;
      inside = inside && u > 0 && u < 1 && v > 0 && v < 1 && !state::his_face(body(), u, v);
    }
    counted = counted && t.frame == seq && t.say == Say::OK && t.n <= kilo::vision::Tracks::kMost && t.begun == begun && t.dropped == (int)before.size() - kept;
    kilo_rec_tracks_t r;
    kilo::vision::record_of(fo, &r);
    recorded = recorded && r.seq == seq && r.n == t.n && r.begun == t.begun && r.dropped == t.dropped && r.say == (uint8_t)t.say &&
               memcmp(r.moved, t.moved, sizeof t.moved) == 0;
    for (unsigned i = 0; i < t.n; i++)
      recorded = recorded && r.id[i] == t.of[i].id && r.x[i] == t.of[i].x && r.y[i] == t.of[i].y && r.age[i] == t.of[i].age && r.match[i] == t.of[i].match;
    before = now;
  };
  f.run(60);
  CHECKF(ordered && fresh && older, "numbers: in order %d, given once %d, a track grows older %d", ordered, fresh, older);
  CHECKF(inside && counted && recorded, "in the picture and not on his face %d, begun and dropped as the lists have it %d, recorded as it is %d", inside, counted, recorded);
  CHECK(ever.size() > 150 && f.followed.ids == ever.size());
}

// ---- when the gyro does not say -----------------------------------------------------------------------------------------
void test_no_gyro() {
  sight::Front f(body(), "pan", 3);
  f.gyro = false;
  f.run(80);
  say("pan, the gyro silent", f.told);
  // (the picture's own motion stands in from the second pair on)
  CHECKF(f.told.by_gyro == 0 && f.told.by_motion >= f.told.pictures - 3, "by the picture's own motion: %ld of %ld", f.told.by_motion, f.told.pictures);
  CHECKF(f.told.half_pct() >= 95 && 100.0 * f.told.wrong / std::max(f.told.held, 1L) <= 1 && f.told.life() >= 15, "%.1f %% right, %ld wrong, life %.1f",
         f.told.half_pct(), f.told.wrong, f.told.life());
  for (const auto& r : f.told.residual) CHECK(!(r.flags & KILO_TRACKS_FLAGS_TURN) && r.moved == 0);
}

// ---- when the model of the lens is wrong ----------------------------------------------------------------------------------
void test_wrong_lens() {
  // The stages told a lens a third longer than the one the pictures are of: the gyro's turn puts every track pixels off
  // in a pan of 15 px a picture. They are found where the picture's own motion has them, and the residual says how far off.
  ModelNumbers n;
  n.model.camera.focal *= 1.35f;
  sight::Front f(body(), "pan", 3);
  f.wrong = body_with(n);
  f.run(80);
  say("pan, the lens wrong", f.told);
  double worst = 0;
  for (const auto& r : f.told.residual)
    if (r.flags & KILO_TRACKS_FLAGS_TURN) worst = std::max(worst, std::hypot(r.turn_x / 256.0, r.turn_y / 256.0));
  std::printf("  ... the tracks lie up to %.1f px from where the gyro and that lens have them\n", worst);
  CHECKF(f.told.half_pct() >= 93 && f.told.life() >= 15 && f.told.per_picture() > 80, "%.1f %% right, life %.1f, %.0f tracks a picture", f.told.half_pct(),
         f.told.life(), f.told.per_picture());
  CHECKF(worst > 3 && worst < 12, "the residual shows it: %.1f px", worst);
}

// ---- smeared and dark pictures ------------------------------------------------------------------------------------------
void test_says() {
  // a turn that smears the picture past what follow takes: no track is seen in those pictures, and they are back after
  made::Plan plan;
  plan.stand(1).look(60, 0, 400).stand(2);
  made::Run run(told_late(), plan);
  made::Seeing seeing = his_camera();
  made::Scene scene(made::Room::furnished(3), run, seeing);
  static Working w;
  static Points p;
  static Followed fo;
  static kilo::vision::PointsWork pw;
  static kilo::vision::FollowWork fw;
  static kilo::vision::SelfMotionResult no_motion;
  Replay replay(told_late().numbers, MindRig::kFreshPack);
  uint32_t seq = 0;
  int smeared = 0, back = 0, during = 0;
  std::set<uint16_t> at_first, after;
  for (const made::Record& r : run.records()) {
    while (seq < scene.frames() && (int64_t)scene.t_us(seq + 1) <= r.t_us) {
      seq++;
      sight::working_of(told_late(), scene.frame(seq), &w);
      kilo::vision::points(told_late(), w, fo, replay.samples(), replay.sent(), sight::lit(told_late(), w, seeing.exposure_ms), pw, &p);
      kilo::vision::follow(told_late(), w, p, no_motion, replay.samples(), replay.reading(), replay.sent(), fw, &fo);
      if (fo.tracks.say == Say::BLURRED) smeared++, during += fo.tracks.n;
      if (seq == 14)
        for (unsigned i = 0; i < fo.tracks.n; i++) at_first.insert(fo.tracks.of[i].id);
      if (smeared > 0 && fo.tracks.say == Say::OK) back = std::max(back, (int)fo.tracks.n);
    }
    replay.feed(r.kind, (uint64_t)r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
  }
  std::printf("  a turn of 60 degrees at 400 a second: %d pictures said smeared, %zu tracks before, %d after\n", smeared, at_first.size(), back);
  CHECKF(smeared >= 1 && during == 0 && at_first.size() > 60 && back > 60, "smeared %d (tracks in them %d), before %zu, after %d", smeared, during, at_first.size(), back);
}

// ---- what is marked, and the tracks against the picture's own motion ----------------------------------------------------
void test_marks_and_motion() {
  // the head pans: all of the room turns as one, nearly (the lens goes round the neck): few are marked, and the tracks'
  // shared motion is the picture's own
  sight::Front pan(body(), "pan", 3);
  pan.run(110);
  long marked = 0, used = 0;
  double worst = 0, worst_roll = 0, worst_turn = 0;
  for (const auto& r : pan.told.residual) {
    if (r.flags & KILO_TRACKS_FLAGS_TURN) worst_turn = std::max(worst_turn, std::hypot(r.turn_x / 256.0, r.turn_y / 256.0));
    if (!(r.flags & KILO_TRACKS_FLAGS_MOTION)) continue;
    used++;
    worst = std::max(worst, std::hypot(r.x / 256.0, r.y / 256.0));
    worst_roll = std::max(worst_roll, std::fabs(r.roll / 256.0));
  }
  for (const auto& b : pan.told.born) marked += b.second.marked;
  std::printf("  pan: the tracks' shared motion less MOTION in %ld of %zu pictures: %.2f px of 80 x 60 at worst, %.2f deg; less the gyro's turn %.2f px of 320 x 240; "
              "%ld tracks of %zu marked\n",
              used, pan.told.residual.size(), worst, worst_roll, worst_turn, marked, pan.told.born.size());
  CHECKF(used >= 100 && worst < 0.3 && worst_roll < 0.4, "the tracks and MOTION: %ld pictures, %.2f px, %.2f deg", used, worst, worst_roll);
  CHECKF(worst_turn < 1.2, "the tracks and the gyro's turn: %.2f px", worst_turn);
  CHECKF(marked * 10 < (long)pan.told.born.size(), "marked in a pan: %ld of %zu", marked, pan.told.born.size());

  // he turns in place: the lens goes round him, so what is near goes otherwise than the turn says, and is marked
  sight::Front turn(body(), "turn", 3);
  turn.run(110);
  long near = 0, near_marked = 0, far = 0, far_marked = 0, wrong = 0, wrong_marked = 0;
  for (const auto& b : turn.told.born) {
    if (b.second.last - b.second.seq < 5) continue;
    const bool is_near = b.second.far < 500, is_far = b.second.far > 1500;
    near += is_near, near_marked += is_near && b.second.marked;
    far += is_far, far_marked += is_far && b.second.marked;
    wrong += b.second.wrong, wrong_marked += b.second.wrong && b.second.marked;
  }
  std::printf("  turn: marked %ld of %ld tracks within half a metre, %ld of %ld past a metre and a half, %ld of the %ld that went wrong\n", near_marked, near, far_marked,
              far, wrong_marked, wrong);
  CHECKF(near > 10 && far > 50 && near_marked * far > 3 * far_marked * near, "the near are marked more than the far: %ld of %ld, %ld of %ld", near_marked, near,
         far_marked, far);
}

// ---- a point's description -----------------------------------------------------------------------------------------------
// How far clockwise a picture is turned from upright: where the world's up points in it.
double upright_deg(const made::Scene& scene, uint32_t seq) {
  const state::P3 up = scene.camera(seq).turned_back({0, 0, 1});
  return std::atan2(up.x, -up.y) * 180 / 3.14159265358979323846;
}

void test_describe() {
  // the same points of the room in two pictures a while apart, he rocking between them: few bits differ; other points: half
  sight::Front f(body(), "sway", 3);
  std::map<uint16_t, std::array<uint8_t, kilo::vision::kDescribed>> first;
  std::vector<int> same, other;
  double rolled = 0;
  uint32_t first_seq = 0;
  f.each = [&](uint32_t seq, const Working& w, const Points&, const Followed& fo) {
    if (seq != 40 && seq != 52 && seq != 64) return;
    const double up = upright_deg(*f.m.scene, seq);
    std::array<uint8_t, kilo::vision::kDescribed> d;
    if (first.empty()) {
      first_seq = seq;
      for (unsigned i = 0; i < fo.tracks.n; i++)
        if (kilo::vision::describe(w, fo.tracks.of[i].x, fo.tracks.of[i].y, up, d.data())) first[fo.tracks.of[i].id] = d;
      return;
    }
    rolled = std::max(rolled, std::fabs(up - upright_deg(*f.m.scene, first_seq)));
    for (unsigned i = 0; i < fo.tracks.n; i++) {
      if (!kilo::vision::describe(w, fo.tracks.of[i].x, fo.tracks.of[i].y, up, d.data())) continue;
      const auto was = first.find(fo.tracks.of[i].id);
      if (was != first.end() && !f.told.born[fo.tracks.of[i].id].wrong) same.push_back(kilo::vision::described_apart(d.data(), was->second.data()));
      int k = 0;
      for (const auto& o : first)
        if (o.first != fo.tracks.of[i].id && k++ < 4) other.push_back(kilo::vision::described_apart(d.data(), o.second.data()));
    }
  };
  f.run(64);
  std::sort(same.begin(), same.end());
  std::sort(other.begin(), other.end());
  CHECK(same.size() > 60 && other.size() > 200);
  if (same.empty() || other.empty()) return;
  const int same_most = same[same.size() * 9 / 10], other_least = other[other.size() / 10];
  std::printf("  describe: %zu points seen again: %d of 256 bits differ (the middle one), nine in ten within %d; other points: %d, nine in ten over %d; rolled %.1f deg\n",
              same.size(), same[same.size() / 2], same_most, other[other.size() / 2], other_least, rolled);
  CHECKF(same_most < other_least && same[same.size() / 2] < 40 && other[other.size() / 2] > 100, "the same %d (%d), others %d (%d)", same[same.size() / 2], same_most,
         other[other.size() / 2], other_least);
  // A picture turned a quarter clockwise about its middle pixel, and told so: the same bits, every one.
  static Working w, quarter;
  sight::working_of(body(), f.m.scene->frame(40), &w);
  quarter = w;
  for (int v = -100; v <= 100; v++)
    for (int u = -100; u <= 100; u++) quarter.px[(120 + u) * kWorkingW + 160 - v] = w.px[(120 + v) * kWorkingW + 160 + u];
  uint8_t d[kilo::vision::kDescribed], e[kilo::vision::kDescribed];
  for (int u : {-60, -11, 0, 37, 70})
    for (int v : {-70, 5, 44}) {
      CHECK(kilo::vision::describe(w, (uint16_t)((160 + u) * 16 + 8), (uint16_t)((120 + v) * 16 + 8), 0, d));
      CHECK(kilo::vision::describe(quarter, (uint16_t)((160 - v) * 16 + 8), (uint16_t)((120 + u) * 16 + 8), 90, e));
      CHECKF(kilo::vision::described_apart(d, e) == 0, "turned a quarter: %d bits differ at %d, %d", kilo::vision::described_apart(d, e), u, v);
    }
  // too near the edge: none
  CHECK(!kilo::vision::describe(w, 5 * 16, 100 * 16, 0, d) && kilo::vision::describe(w, 160 * 16, 120 * 16, 30, d));
}

// ---- a look, from another pose of the head on a tipped neck -------------------------------------------------------------
// The neck's axis stands tipped forward, so a pan rolls the picture. What follow says a track looks like is upright by the
// head's true pose, so the same point of the room, described from two poses of the head a pan apart, looks alike: that is
// what finding himself in his map goes by when he looks another way than when the keyframe was taken. Two runs from one
// place of the same room, the head held one way in each; each run's looks as follow itself says them (TRACKS).
struct Looked {
  made::P3 at;
  std::array<uint8_t, kilo::vision::kDescribed> look;
};
std::vector<Looked> looks_from(const state::Body& b, double pan, double tilt, double* upright) {
  made::Plan plan;
  for (int k = 0; k < 5; k++) plan.look(pan, tilt, 120).stand(1);  // (asked again each second: the board lets a look go after a while)
  made::Run run(b, plan);
  made::Scene scene(made::Room::furnished(3), run);
  static Working w;
  static Points p;
  static kilo::vision::PointsWork pw;
  static kilo::vision::FollowWork fw;
  static kilo::vision::SelfMotionResult no_motion;
  const auto fo = std::make_unique<Followed>();
  Replay replay(b.numbers, MindRig::kFreshPack);
  std::vector<Looked> out;
  uint32_t seq = 0;
  for (const made::Record& r : run.records()) {
    while (seq < scene.frames() && (int64_t)scene.t_us(seq + 1) <= r.t_us) {
      seq++;
      // (while the head is there and rests: the looks of the tracks begun from then on)
      const made::Head at = run.head((int64_t)scene.t_us(seq)), was = run.head((int64_t)scene.t_us(seq) - 200000);
      if (seq < 20 || std::fabs(at.pan - pan) > 0.2 || std::fabs(at.tilt - tilt) > 0.2 || std::fabs(was.pan - pan) > 0.2 || std::fabs(was.tilt - tilt) > 0.2) continue;
      sight::working_of(b, scene.frame(seq), &w);
      kilo::vision::points(b, w, *fo, replay.samples(), replay.sent(), sight::lit(b, w, 0), pw, &p);
      kilo::vision::follow(b, w, p, no_motion, replay.samples(), replay.reading(), replay.sent(), fw, fo.get());
      const kilo::vision::Tracks& t = fo->tracks;
      for (unsigned k = 0; k < t.looks; k++) {
        const kilo::vision::Track& of = t.of[t.look_of[k]];
        const made::Hit h = scene.hit(seq, of.x / 16.0 / kWorkingW, of.y / 16.0 / kWorkingH);
        if (!h.any) continue;
        Looked l;
        l.at = h.at;
        std::memcpy(l.look.data(), t.look[k], l.look.size());
        out.push_back(l);
      }
      *upright = upright_deg(scene, seq);
    }
    replay.feed(r.kind, (uint64_t)r.t_us, (const uint8_t*)r.payload.data(), (uint32_t)r.payload.size());
  }
  return out;
}

void test_describe_as_the_head_pans() {
  struct Pose {
    double pan, tilt;
  };
  // level and panned; and both looking down, as he looks at the floor before his feet
  const std::pair<Pose, Pose> kPairs[] = {{{-12, 0}, {12, 0}}, {{0, 0}, {24, 0}}, {{0, -30}, {24, -30}}};
  // the middle bits apart of the same point, by the neck's tip (0: upright, where a pan rolls nothing) and the pair
  int middle[2][3] = {};
  const double kTip[2] = {0, 45};  // (45: as far tipped as his recordings have his neck)
  for (int tip = 0; tip < 2; tip++) {
    ModelNumbers n;
    n.model.head.pan_tip_deg = (float)kTip[tip];
    const state::Body& b = *body_with(n);
    const auto& map = b.numbers.loops.map;
    for (int which = 0; which < 3; which++) {
      const auto& pair = kPairs[which];
      double up[2] = {0, 0};
      const std::vector<Looked> a = looks_from(b, pair.first.pan, pair.first.tilt, &up[0]), c = looks_from(b, pair.second.pan, pair.second.tilt, &up[1]);
      std::vector<int> same, other;
      int found = 0, wrong = 0;
      for (const Looked& x : a) {
        // the same point of the room in the other run (to 6 mm), and what finding himself does with it (map/adjust.cpp
        // find: the most alike of all, within look_bits and clearly more alike than the next)
        int twin = -1, best = -1, least = 257, next = 257;
        for (size_t k = 0; k < c.size(); k++) {
          const made::P3 d = c[k].at - x.at;
          if (twin < 0 && state::dot(d, d) < 6 * 6) twin = (int)k;
          const int bits = kilo::vision::described_apart(x.look.data(), c[k].look.data());
          if (bits < least) next = least, least = bits, best = (int)k;
          else if (bits < next) next = bits;
        }
        if (twin < 0) continue;
        same.push_back(kilo::vision::described_apart(x.look.data(), c[(size_t)twin].look.data()));
        for (size_t k = 0, said = 0; k < c.size() && said < 4; k++)
          if ((int)k != twin) other.push_back(kilo::vision::described_apart(x.look.data(), c[k].look.data())), said++;
        const bool paired = least <= map.look_bits && next - least >= map.look_lead_bits;
        const made::P3 d = c[(size_t)best].at - x.at;
        found += paired && state::dot(d, d) < 6 * 6, wrong += paired && !(state::dot(d, d) < 6 * 6);
      }
      std::sort(same.begin(), same.end());
      std::sort(other.begin(), other.end());
      const double rolled = std::fabs(std::remainder(up[1] - up[0], 360.0));
      std::printf("  a neck tipped %2.0f deg, the head at pan %.0f tilt %.0f and at pan %.0f tilt %.0f (the picture rolled %.1f deg between them): %zu and %zu looks said, %zu of the same "
                  "point of the room: %d of 256 bits differ (the middle one), nine in ten within %d; other points %d; found again as finding himself pairs them %d, paired wrongly %d\n",
                  kTip[tip], pair.first.pan, pair.first.tilt, pair.second.pan, pair.second.tilt, rolled, a.size(), c.size(), same.size(), same.empty() ? -1 : same[same.size() / 2],
                  same.empty() ? -1 : same[same.size() * 9 / 10], other.empty() ? -1 : other[other.size() / 2], found, wrong);
      CHECKF(tip == 0 ? rolled < 1 : rolled > 10, "the picture rolled %.1f deg between the two", rolled);
      CHECKF(same.size() >= 15, "%zu points of the room with a look in both", same.size());
      if (same.empty() || other.empty()) continue;
      middle[tip][which] = same[same.size() / 2];
      CHECKF(same[same.size() / 2] <= map.look_bits * 3 / 4 && other[other.size() / 2] > 100, "the same point %d bits apart, another %d", same[same.size() / 2], other[other.size() / 2]);
      // found again: of the points that have a look in both, more than half, and next to none wrongly
      CHECKF(found * 2 > (int)same.size() && wrong * 10 <= found, "%d of %zu found again, %d paired wrongly", found, same.size(), wrong);
    }
  }
  // the roll the tipped neck gives costs little beside what the other view costs anyway
  for (int which = 0; which < 3; which++)
    CHECKF(middle[1][which] <= middle[0][which] + 12, "pair %d: %d bits apart on the tipped neck, %d on an upright one", which, middle[1][which], middle[0][which]);
}

}  // namespace

int main() {
  std::vector<Case> cases;
  for (const Bound& b : kBounds) cases.push_back({std::string(b.name) + (b.his_camera ? "_his_camera" : ""), [&b] { test_made(b); }});
  for (const Case& c : {CASE(test_form), CASE(test_no_gyro), CASE(test_wrong_lens), CASE(test_says), CASE(test_marks_and_motion), CASE(test_describe), CASE(test_describe_as_the_head_pans)}) cases.push_back(c);
  return run_cases("test_follow", cases);
}
