// A made room he moves through by himself: the whole Mind against the scripted body (mind_rig.h), with the estimator's worker
// behind it (map/worker.h), in a room of flat faces (made_scene.h Room). Nothing is planned for him: what the mind asks of
// its body is what moves him. Where he truly is follows the walk the mind's own walker plays (its odometer's way over the
// ground and its sway's turn, the model's, by the shares of Off: what made_run.h works out from a plan, here as it
// happens); the gyro reads that turn; the distance sensor hears the room from there (made_scene.h echo_mm); and each
// picture's tracks are where the true lens puts points of the room's faces that nothing hides, as made_tracks.h makes
// them: no picture is drawn. The head is where the mind's own belief of the board's rules has it (state/pose.h).
//
// The truth is kept beside it: the floor's cells he could stand on, what stands where, every time he walked into
// something or off the floor.
#ifndef KILO_HOST_TESTS_EXPLORE_RIG_H
#define KILO_HOST_TESTS_EXPLORE_RIG_H
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <vector>

#include "cross/checks.h"
#include "engine/posture.h"
#include "made_scene.h"
#include "map/stages.h"
#include "map/worker.h"
#include "tests/mind_rig.h"
#include "vision/follow.h"

namespace kilo {

// What stands in a room, as numbers: the truth the rig keeps beside the faces.
struct Stands {
  double x, y, heading, deep, wide, high;
  double z = 0;  // its foot, above the floor he stands on (under 0: it stands on the room's floor beside a table)
};
struct Floored {
  double x0, y0, x1, y1;  // the floor he can stand on (a table's top: no walls about it)
  bool walled;
  bool round = false;     // a table's top is the ellipse that just fits in that
  double below = 700;     // a table: the room's floor lies this far below its top (20: a step down)
  // How far inside its end a place is, mm (under 0: past it).
  double inside(double px, double py) const {
    if (!round) return std::min(std::min(px - x0, x1 - px), std::min(py - y0, y1 - py));
    const double a = (x1 - x0) / 2, b = (y1 - y0) / 2, dx = px - (x0 + x1) / 2, dy = py - (y0 + y1) / 2;
    const double far = std::hypot(dx, dy);
    if (far == 0) return std::min(a, b);
    return far * (1 / std::hypot(dx / a, dy / b) - 1);  // (along the line from its middle)
  }
};

// The estimator's worker, with a hand on where he holds himself to be: the proof's way to make his place wrong.
struct RigWorker : map::Worker {
  using map::Worker::Worker;
  // Where he holds himself to be is moved by this much (real mm), the whole map with him, so that sight holds him there;
  // the grid stays where it was. A little a picture is a drift, much at once a jump.
  void shift(double dx, double dy) {
    map::Estimate& e = estimate_;
    const double x = dx / e.scale, y = dy / e.scale;
    e.x += x, e.y += y;
    for (map::Key& k : e.key)
      if (k.used) k.x += x, k.y += y;
    for (int i = 0; i < adjusted_.keys; i++) adjusted_.key[i].x += x, adjusted_.key[i].y += y;
    adjusted_.x += x, adjusted_.y += y;
  }
};

struct ExploreRig : MindRig {
  static constexpr double kHz = 15;
  // The sensor gathers light as long as it did in a dim room on Kilo (boot 57's EXPOSURE: 14.76 ms in every picture): a
  // look then turns the head no faster than the points he follows live through.
  struct Dim final : camera::Exposed {
    uint32_t us = 14760;
    uint32_t gathered_us() const override { return us; }
  } dim;
  made::Room room;
  // The floor he stands on throws the distance sensor's sound back only to a beam that meets it this steeply (degrees; 0: as
  // the model has every face, made_scene.h Face::steep): a smooth floor answers a steep look and not a shallow one; 90: never.
  double floor_steep = 0;
  bool bare_floor = false;      // ... and has no mark on it that the camera could follow
  double drift_mm_s[2] = {0, 0};  // where he holds himself to be is moved this fast, by a hand on the estimator (RigWorker::shift)
  int behind = 0;               // the estimator's core is this many pictures behind: it gets each that much later
  bool rises = false, rising = false;  // a get-up that plays to its end leaves him up, as one that works does
  Floored floor{};
  std::vector<Stands> things;
  made::Off off;                // how far his steps are off the model's
  std::unique_ptr<RigWorker> worker;
  made::Dice dice{11};
  double px = 0.3;              // a track's place is off by this (one deviation)
  bool dark = false;            // a hand over the lens
  bool camera = false;          // pictures come (switched on once he stands: until then the truth here has him standing)

  // ---- the truth ----
  double x = 0, y = 0, heading = 0;  // his body's origin, mm, and degrees + left
  double travelled = 0, last_travel = 0;
  int bumps = 0, drops = 0;          // times he came to stand where something stands; times a foot of his came off the floor
  // A floor whose weak echo is timed some waves late (made_scene.h late_waves): this share of its echoes, by up to this much.
  double late_share = 0, late_most_mm = 0;
  made::Dice late_dice{77};
  int drops_back = 0;                // ... of them, while he walked back
  double least_edge = 1e9;           // mm: the nearest any of his four feet came to the floor's end (under 0: past it)
  bool in_thing = false, off_floor = false;
  double gone_mm = 0, turned_deg = 0;

  // map: the card's map he begins with (map/store.h), or none.
  explicit ExploreRig(const MindConfig& cfg, const std::vector<uint8_t>* map = nullptr) : MindRig(cfg) {
    worker = std::make_unique<RigWorker>(body.clock, mind.kilo().body);
    mind.attach_map(*worker, false);
    mind.attach_exposed(dim);
    if (map != nullptr) worker->begin(map->data(), (uint32_t)map->size()), worker->step();  // (as the card's side hands it over, before the first picture)
    body.support = 0xF;
  }

  // ---- the room ----
  void build(uint32_t seed) {
    made::Dice d(seed);
    room = made::Room();
    points.clear();
    const auto pattern = [&] { return made::Pattern{d.next() | 1u, 60, 120, 80}; };
    room.floor(floor.x0, floor.y0, floor.x1, floor.y1, pattern());
    if (floor.walled) {
      room.wall(floor.x1, floor.y0, floor.x1, floor.y1, 600, pattern());
      room.wall(floor.x0, floor.y1, floor.x1, floor.y1, 600, pattern());
      room.wall(floor.x0, floor.y0, floor.x1, floor.y0, 600, pattern());
      room.wall(floor.x0, floor.y0, floor.x0, floor.y1, 600, pattern());
    } else {  // a table: the room's floor far below it, and walls far off to look at
      room.floor(floor.x0 - 3000, floor.y0 - 3000, floor.x1 + 3000, floor.y1 + 3000, pattern(), -floor.below);
      room.wall(floor.x1 + 1500, floor.y0 - 1500, floor.x1 + 1500, floor.y1 + 1500, 1500, pattern(), -floor.below);
      room.wall(floor.x0 - 1500, floor.y1 + 1500, floor.x1 + 1500, floor.y1 + 1500, 1500, pattern(), -floor.below);
      room.wall(floor.x0 - 1500, floor.y0 - 1500, floor.x1 + 1500, floor.y0 - 1500, 1500, pattern(), -floor.below);
      room.wall(floor.x0 - 1500, floor.y0 - 1500, floor.x0 - 1500, floor.y1 + 1500, 1500, pattern(), -floor.below);
    }
    for (const Stands& s : things) room.box(s.x, s.y, s.heading, s.deep, s.wide, s.high, pattern(), s.z);
    room.faces[0].steep = floor_steep;  // (the floor he stands on is the first face)
    room.faces[0].round = floor.round;
    // points on every face: about one to each 60 mm square of it (the patterns of the drawn rooms give as many corners), at least six
    for (size_t f = 0; f < room.faces.size(); f++) {
      const made::Face& face = room.faces[f];
      if (bare_floor && f == 0) continue;
      const int n = std::max(6, (int)(face.w * face.h / (60.0 * 60.0)));
      for (int k = 0; k < std::min(n, 2500); k++) {
        const double a = d.between(0.03, 0.97) * face.w, b = d.between(0.03, 0.97) * face.h;
        const uint32_t look = d.next();
        if (face.has(a, b)) points.push_back({face.at + face.u * a + face.v * b, (int)f, look});
      }
    }
    followed.clear();
  }
  // Something is moved: the room is made again with it at its new place (the tracks on it are of its points there).
  void move(size_t which, double to_x, double to_y, uint32_t seed) {
    things[which].x = to_x, things[which].y = to_y;
    build(seed);
  }

  bool in(const Stands& s, double px_, double py_, double room_mm) const {
    const double a = s.heading * M_PI / 180, dx = px_ - s.x, dy = py_ - s.y;
    const double along = dx * std::cos(a) + dy * std::sin(a), across = dy * std::cos(a) - dx * std::sin(a);
    return std::fabs(along) <= s.deep / 2 + room_mm && std::fabs(across) <= s.wide / 2 + room_mm;
  }
  // Something stands within room_mm of a place, or (walled) a wall is that near.
  bool blocked(double px_, double py_, double room_mm) const {
    for (const Stands& s : things)
      if (in(s, px_, py_, room_mm)) return true;
    return floor.walled && (px_ < floor.x0 + room_mm || px_ > floor.x1 - room_mm || py_ < floor.y0 + room_mm || py_ > floor.y1 - room_mm);
  }
  bool no_floor(double px_, double py_) const { return floor.inside(px_, py_) < 0; }

  // ---- where he is: now, or (t_us != 0) as he was at an earlier moment of the last half second ----
  // Something before his sensor wherever his head turns, this far from it (a hand that comes at his face); 0: nothing.
  double comes_mm = 0;
  struct Was {
    uint64_t t_us;
    double x, y, heading;
  };
  std::vector<Was> was;  // tick by tick, the newest last
  state::Where where(uint64_t t_us = 0) const {
    const kilo_telemetry_t& t = mind.kilo().now.reading.t;
    state::Where w;
    state::body_attitude(mind.kilo().body, t.pitch / 16.0, t.roll / 16.0, &w);
    // (as high as the estimator itself has him by the keys of his legs: the truth here is the model's)
    w.height = cross::height_at(mind.kilo().body, mind.kilo().now.sent, mind.kilo().now.reading, t.tick, w.pitch, w.roll);
    w.x = x, w.y = y, w.heading = heading;
    for (size_t k = 1; t_us != 0 && k < was.size(); k++) {
      const Was &a = was[k - 1], &b = was[k];
      if (t_us < a.t_us || t_us > b.t_us) continue;
      const double u = (double)(t_us - a.t_us) / (double)(b.t_us - a.t_us);
      w.x = a.x + u * (b.x - a.x), w.y = a.y + u * (b.y - a.y), w.heading = a.heading + u * (b.heading - a.heading);
    }
    return w;
  }
  // Where the board's rules and the servos have the head (state/pose.h, cross/checks.h), as the mind itself holds.
  state::Head head(uint64_t t_us = 0) const {
    double pan[2] = {}, tilt[2] = {};
    const state::Reading& r = mind.kilo().now.reading;
    const double tick = r.t.tick + (t_us != 0 ? ((double)t_us - (double)r.at_us) / (KILO_TICK_MS * 1000.0) : 0);
    if (r.any()) cross::head_turned(mind.kilo().body, mind.kilo().now.sent, tick, tick, pan, tilt);
    return {pan[1], tilt[1]};
  }

  void pass() override {
    const bool tick = body.clock.t + 4000 >= body.next_tel;  // a reading goes out in this pass
    if (tick) truth_tick();
    MindRig::pass();
    planned();
    if (camera && body.clock.t >= next_picture_) picture();
    if (!rises) return;
    if (mind.kilo().now.owner.getting_up() && mind.player().playing()) rising = true;
    else if (rising && !mind.player().playing()) {
      rising = false;
      body.roll = body.pitch = 0;
      body.mode = KILO_MODE_IDLE;
    }
  }

  // He goes over onto his right side (the board's fall reflex has him), and the fall moves him: by this much, and turned.
  void fall(double dx, double dy, double turned_deg) {
    rises = true;
    body.roll = -89 * 16;
    body.mode = KILO_MODE_FALLEN;
    body.event(KILO_EVENT_FELL, -1);
    x += dx, y += dy, heading += turned_deg;
  }
  // A hand takes him from where he is to somewhere else, evenly in so long (truth_tick moves him). felt: his gyro reads the
  // turn, as Kilo's would.
  struct Hand {
    double x = 0, y = 0, heading = 0, left_ms = 0;
    bool felt = true;
  } hand;
  // A hand lifts him, tipped as a hand tips him, and puts him down elsewhere.
  void lift(double to_x, double to_y, double to_heading, bool felt = true) {
    for (int k = 0; k < 24; k++) {  // (rocked in the hand, some degrees each way, for six seconds; on his way for the middle three)
      if (k == 6) hand = {to_x, to_y, to_heading, 3000, felt};
      body.pitch = (int16_t)((k % 2 != 0 ? 22 : 3) * 16), body.roll = (int16_t)((k % 3 - 1) * 10 * 16);
      run_ms(250);
    }
    body.pitch = body.roll = 0;
  }
  // A hand lifts him, or slides him, and sets him down elsewhere, kept level all the while: nothing of his attitude says it.
  void carry_level(double to_x, double to_y, double to_heading, uint32_t ms = 3000, bool felt = true) {
    hand = {to_x, to_y, to_heading, (double)ms, felt};
    while (hand.left_ms > 0) pass();
  }

  // What the walker planned in this pass: how far each new tick of its plan carries and turns him, by its own odometer and sway.
  struct Step {
    uint32_t tick;  // the board's tick it is planned for
    double travel, turned;
  };
  std::vector<Step> steps;
  void planned() {
    const engine::Walker& w = mind.walker();
    if (!w.active() || w.phase() != engine::WalkPhase::Streaming || !w.sway().any) {
      last_travel = 0, last_ticks_ = 0;
      return;
    }
    const uint32_t ticks = w.odometry().ticks();
    if (ticks == last_ticks_) return;
    const double now = (double)w.odometry().travel_mm();
    if (ticks < last_ticks_) last_travel = 0, last_ticks_ = 0;  // (a new walk: its odometer began anew)
    steps.push_back({w.sway().tick, (now - last_travel) * off.ground, (double)w.sway().turn_dps * off.turn * KILO_TICK_MS / 1000 * (ticks - last_ticks_)});
    last_travel = now, last_ticks_ = ticks;
  }

  // One tick of the board: he goes as the walker's own plan has him go, as late as the model has his servos follow their keys
  // (which is what the estimator takes his feet's push by), by the shares he really goes; the sensors read it.
  void truth_tick() {
    const state::Body& b = mind.kilo().body;
    const double behind = (b.servo_lag_ms + b.servo_tau_ms) / KILO_TICK_MS;
    double travel = 0, turned = 0;
    while (!steps.empty() && (int16_t)((uint16_t)steps.front().tick - (uint16_t)(body.tick - (uint16_t)std::lround(behind))) <= 0) {
      travel += steps.front().travel, turned += steps.front().turned;
      steps.erase(steps.begin());
    }
    double turn_dps = turned * 1000 / KILO_TICK_MS;
    const double mid = (heading + turned / 2) * M_PI / 180;
    x += travel * std::cos(mid), y += travel * std::sin(mid), heading += turned;
    gone_mm += std::fabs(travel), turned_deg += std::fabs(turned);
    const bool in_hand = hand.left_ms > 0;
    if (in_hand) {
      const double part = std::min(1.0, KILO_TICK_MS / hand.left_ms), turn = (hand.heading - heading) * part;
      x += (hand.x - x) * part, y += (hand.y - y) * part, heading += turn, hand.left_ms -= KILO_TICK_MS;
      if (hand.felt) turn_dps += turn * 1000 / KILO_TICK_MS;
    }
    was.push_back({body.clock.t + 4000, x, y, heading});  // (the reading of this pass is taken then)
    if (was.size() > 32) was.erase(was.begin());
    body.rate_yaw = (int16_t)std::lround(turn_dps * 16);
    // the distance sensor: a new reading every fourth tick, as the board has it
    if (body.tick % 4 == 0) {
      bool of_floor = false;
      double mm = made::echo_mm(room, mind.kilo().body, where(), head(), &of_floor);
      if (mm > mind.kilo().body.numbers.loops.range.max_mm) mm = 0;
      if (comes_mm > 0 && (mm <= 0 || comes_mm < mm)) mm = comes_mm, of_floor = false;
      mm += made::late_waves(late_share, late_most_mm, of_floor, late_dice.even());
      body.dist_mm = (uint16_t)std::lround(mm);
      body.flags |= KILO_TELEMETRY_FLAGS_DIST_FRESH;
    } else {
      body.flags &= (uint16_t)~KILO_TELEMETRY_FLAGS_DIST_FRESH;
    }
    if (in_hand) return;  // (where a hand has him over is none of his doing)
    // what he came to stand in: his feet's middle, half his feet's width about it
    const auto& p = mind.kilo().body.numbers.params;
    const double a = heading * M_PI / 180, fx = x - std::cos(a) * p.leg_lb_mm / 2, fy = y - std::sin(a) * p.leg_lb_mm / 2;
    const bool hit = blocked(fx, fy, p.leg_w_mm / 2.0) || blocked(x, y, p.leg_w_mm / 2.0);
    if (hit && !in_thing) {  // (said as it happens: what he was doing, and what the guard had)
      const engine::Walker& w = mind.walker();
      const state::Head h = head();
      std::printf("  BUMP at %.1f s: he at %.0f, %.0f heading %.0f; %s; head pan %.0f tilt %.0f; the sensor read %u mm, the guard had the floor from %.0f mm and %s\n",
                  (double)body.clock.t / 1e6, x, y, heading, !w.active() ? "not walking" : w.goal().direction == engine::Direction::Forward ? "walking ahead" : w.goal().direction == engine::Direction::Back ? "walking back" : "turning",
                  h.pan, h.tilt, (unsigned)body.dist_mm, mind.kilo().now.sensed.floor_mm, guard::action_name(mind.guard().action()));
    }
    bumps += hit && !in_thing, in_thing = hit;
    // his four feet, as the model has his legs: each against the floor's end
    bool fell = false;
    for (int k = 0; k < 4; k++) {
      const double ahead = k < 2 ? 0 : -(double)p.leg_lb_mm, left = (k % 2 == 0 ? 0.5 : -0.5) * p.leg_w_mm;
      const double tx = x + std::cos(a) * ahead - std::sin(a) * left, ty = y + std::sin(a) * ahead + std::cos(a) * left;
      least_edge = std::min(least_edge, floor.inside(tx, ty));
      fell = fell || no_floor(tx, ty);
    }
    if (fell && !off_floor) {  // (said as it happens: what he was doing, and the floor he held to know)
      const engine::Walker& w = mind.walker();
      const state::Head h = head();
      const state::Around& ar = *mind.kilo().around;
      const state::Footing& f = ar.footing;
      int kinds[4] = {};
      for (int k = 0; k < f.n; k++) kinds[f.spot[k].kind]++;
      const ModelNumbers& num = mind.kilo().body.numbers;
      std::printf("  FOOT OFF at %.1f s: he at %.0f, %.0f heading %.0f (the floor from %.0f, %.0f to %.0f, %.0f); %s; head pan %.0f tilt %.0f; he held himself at %.0f, %.0f heading %.0f; "
                  "the floor about his feet: %d stood, %d heard, %d seen, %d assumed; it held %.0f mm ahead, %.0f back, a turn of %.0f left, %.0f right; answers %d, shares %.2f %.2f\n",
                  (double)body.clock.t / 1e6, x, y, heading, floor.x0, floor.y0, floor.x1, floor.y1,
                  !w.active() ? "not walking" : w.goal().direction == engine::Direction::Forward ? "walking ahead" : w.goal().direction == engine::Direction::Back ? "walking back" : "turning",
                  h.pan, h.tilt, ar.here.x, ar.here.y, ar.here.heading, kinds[0], kinds[1], kinds[2], kinds[3], map::footing_ahead(num, f, 250), map::footing_ahead(num, f, 250, true),
                  map::footing_turn(num, f, 180), map::footing_turn(num, f, -180), f.answers, f.heard_share[0], f.heard_share[1]);
    }
    drops_back += fell && !off_floor && mind.walker().active() && mind.walker().goal().direction == engine::Direction::Back;
    drops += fell && !off_floor, off_floor = fell;
  }

  // One picture: the points of the room the true lens sees, as tracks, handed to the estimator's worker.
  void picture() {
    next_picture_ = next_picture_ == 0 ? body.clock.t : next_picture_;
    const uint64_t t_us = next_picture_;
    next_picture_ += (uint64_t)(1e6 / kHz);
    frame_++;
    const state::Body& b = mind.kilo().body;
    // its light is as much earlier than its stamp as the model has the camera late
    const uint64_t light = t_us - (uint64_t)std::max(0.0, b.numbers.sources.camera.lag_ms * 1000.0);
    const state::Where at_light = where(light);
    stood[(uint16_t)frame_] = {at_light.x, at_light.y};
    const map::View view = map::view_of(b, at_light, head(light));
    const map::Camera cam = map::camera_at(at_light.x, at_light.y, at_light.heading * M_PI / 180, view, 1);
    const made::P3 lens = {cam.t[0], cam.t[1], cam.t[2]};
    std::vector<std::pair<float, float>> at(points.size(), {-1.f, -1.f});
    std::vector<int> seen;
    for (size_t k = 0; k < points.size() && !dark; k++) {
      const made::P3& p = points[k].at;
      const float rel[3] = {(float)(p.x - lens.x), (float)(p.y - lens.y), (float)(p.z - lens.z)};
      float pc[3], u, v;
      map::mul_t(cam.R, rel, pc);
      if (pc[2] < 60 || !map::lands(b, pc, &u, &v) || u < 4 || v < 4 || u > map::kWide - 4 || v > map::kHigh - 4) continue;
      if (state::his_face(b, u / map::kWide, v / map::kHigh)) continue;
      const made::P3 to = p - lens;
      const double far = std::sqrt(state::dot(to, to));
      const made::Hit h = made::cast(room, lens, to * (1 / far));
      if (!h.any || h.face != points[k].face || std::fabs(h.far - far) > 2) continue;  // (something hides it)
      at[k] = {u, v};
      seen.push_back((int)k);
    }
    std::vector<Followed> keep;
    std::vector<bool> taken(points.size(), false);
    for (const Followed& f : followed) {
      if (at[(size_t)f.point].first < 0) continue;
      Followed g = f;
      g.age = g.age < 255 ? g.age + 1 : 255;
      taken[(size_t)g.point] = true;
      keep.push_back(g);
    }
    const int dropped = (int)followed.size() - (int)keep.size();
    for (size_t i = seen.size(); i > 1; i--) std::swap(seen[i - 1], seen[dice.next() % i]);
    int begun = 0;
    for (int k : seen) {
      if (keep.size() >= vision::Tracks::kMost) break;
      if (taken[(size_t)k]) continue;
      taken[(size_t)k] = true;
      next_id_ = (uint16_t)(next_id_ == 0xFFFE ? 1 : next_id_ + 1);
      keep.push_back({next_id_, k, 0, false});
      begun++;
    }
    followed = keep;
    vision::Tracks& t = tracks_;
    t = {};
    t.frame = frame_;
    t.say = dark ? vision::TracksSay::DARK : vision::TracksSay::OK;
    t.begun = (uint8_t)begun, t.dropped = (uint8_t)std::min(dropped, 255);
    for (Followed& f : followed) {
      const double u = std::min(std::max(at[(size_t)f.point].first + px * dice.bell(), 0.0), (double)map::kWide - 0.1);
      const double v = std::min(std::max(at[(size_t)f.point].second + px * dice.bell(), 0.0), (double)map::kHigh - 0.1);
      vision::Track& k = t.of[t.n];
      k.id = f.id, k.x = (uint16_t)std::lround(u * 16), k.y = (uint16_t)std::lround(v * 16), k.age = (uint8_t)f.age, k.match = 255;
      if (!f.looked && t.looks < vision::Tracks::kLooks) {  // what it looks like: said once, a few a picture
        f.looked = true;
        t.look_of[t.looks] = t.n;
        made::Dice own(points[(size_t)f.point].look);
        for (uint8_t& byte : t.look[t.looks]) byte = (uint8_t)own.next();
        for (int n = 0; n < 10; n++) {
          const uint32_t bit = dice.next() % 256;
          t.look[t.looks][bit / 8] ^= (uint8_t)(1u << (bit % 8));
        }
        t.looks++;
      }
      t.n++;
    }
    // recorded as the front half records it (FRAME, TRACKS): the recording alone gives the estimator's records again
    const kilo_rec_frame_t frame = {frame_, (uint32_t)t_us, (uint32_t)(t_us >> 32)};
    mind.recorder().typed(KILO_WALK_RECORD_FRAME, &frame, sizeof frame);
    const auto followed_now = std::make_unique<vision::Followed>();
    followed_now->tracks = t, followed_now->t_us = t_us, followed_now->seq = frame_;
    const auto rec = std::make_unique<kilo_rec_tracks_t>();
    vision::record_of(*followed_now, rec.get());
    mind.recorder().tracks(*rec);
    // to the estimator: now, or as late as its core is behind
    late_.push_back({t, t_us});
    while ((int)late_.size() > behind) {
      worker->hand(late_.front().first, late_.front().second, (uint32_t)(1e6 / kHz));
      late_.erase(late_.begin());
    }
    if (drift_mm_s[0] != 0 || drift_mm_s[1] != 0) worker->shift(drift_mm_s[0] / kHz, drift_mm_s[1] / kHz);
  }

  // ---- what he has made of it, against the truth ----
  struct Against {
    int reachable = 0;        // cells of the grid's size he could stand on, reached from where he began
    int known = 0, walkable = 0;  // of them: free in his grid; floor he may walk on
    int wrong_floor = 0;      // cells he holds to be floor he may walk on where, as they lie from him, something stands or there is no floor (by more than a cell)
    int placed = 0;
    double place_mm = 0, heading_deg = 0;
    bool lost = false;
  };
  Against against(double start_x, double start_y) const {
    Against a;
    const state::Around& ar = *mind.kilo().around;
    const state::Grid& g = ar.grid;
    a.placed = ar.landmarks.n;
    a.lost = ar.here.lost || !ar.here.any;
    a.place_mm = std::hypot(ar.here.x - x, ar.here.y - y);
    a.heading_deg = std::remainder(ar.here.heading - heading, 360.0);
    const double cell = mind.kilo().body.numbers.loops.grid.cell_mm, room_mm = mind.kilo().body.numbers.params.leg_w_mm;
    // the truth's own cells: about the floor, reached from where he began over those he could stand on
    const int nx = (int)((floor.x1 - floor.x0) / cell) + 1, ny = (int)((floor.y1 - floor.y0) / cell) + 1;
    std::vector<uint8_t> can((size_t)(nx * ny), 0), got((size_t)(nx * ny), 0);
    const auto mid_x = [&](int i) { return floor.x0 + (i + 0.5) * cell; };
    const auto mid_y = [&](int j) { return floor.y0 + (j + 0.5) * cell; };
    for (int i = 0; i < nx; i++)
      for (int j = 0; j < ny; j++)
        can[(size_t)(i * ny + j)] = !blocked(mid_x(i), mid_y(j), room_mm) && !no_floor(mid_x(i) - room_mm, mid_y(j) - room_mm) && !no_floor(mid_x(i) + room_mm, mid_y(j) + room_mm);
    std::vector<int> queue;
    const int si = (int)((start_x - floor.x0) / cell), sj = (int)((start_y - floor.y0) / cell);
    if (si >= 0 && sj >= 0 && si < nx && sj < ny) queue.push_back(si * ny + sj), got[(size_t)(si * ny + sj)] = 1;
    for (size_t q = 0; q < queue.size(); q++) {
      const int i = queue[q] / ny, j = queue[q] % ny;
      const int next[4][2] = {{i + 1, j}, {i - 1, j}, {i, j + 1}, {i, j - 1}};
      for (const auto& n : next)
        if (n[0] >= 0 && n[1] >= 0 && n[0] < nx && n[1] < ny && can[(size_t)(n[0] * ny + n[1])] && !got[(size_t)(n[0] * ny + n[1])])
          got[(size_t)(n[0] * ny + n[1])] = 1, queue.push_back(n[0] * ny + n[1]);
    }
    a.reachable = (int)queue.size();
    // His grid lies in his own frame, and he goes by it from where he holds himself to be. So each place is asked as it
    // lies from him: a place of the truth at the cell that is as far ahead and aside of where he says he is as the place
    // truly is of him, and a cell of his at the place of the truth that lies so from where he truly is.
    const double turn = (ar.here.heading - heading) * M_PI / 180, c = std::cos(turn), s = std::sin(turn);
    const auto his = [&](double tx, double ty, double* hx, double* hy) {
      *hx = ar.here.x + c * (tx - x) - s * (ty - y), *hy = ar.here.y + s * (tx - x) + c * (ty - y);
    };
    const auto truly = [&](double hx, double hy, double* tx, double* ty) {
      *tx = x + c * (hx - ar.here.x) + s * (hy - ar.here.y), *ty = y - s * (hx - ar.here.x) + c * (hy - ar.here.y);
    };
    for (int q : queue) {
      int i, j;
      double hx, hy;
      his(mid_x(q / ny), mid_y(q % ny), &hx, &hy);
      if (!g.cell_of(hx, hy, &i, &j)) continue;
      a.known += g.at[i][j].is() == state::Floor::FREE;
      a.walkable += g.at[i][j].walkable();
    }
    for (int i = 0; i < state::Grid::kSide && g.cell_mm > 0; i++)
      for (int j = 0; j < state::Grid::kSide; j++) {
        if (!g.at[i][j].walkable()) continue;
        double cx, cy;
        truly((g.x0 + (i + 0.5) * g.cell_mm) * g.mm, (g.y0 + (j + 0.5) * g.cell_mm) * g.mm, &cx, &cy);
        // (a cell is his to be off by)
        a.wrong_floor += blocked(cx, cy, -cell) || cx < floor.x0 - cell || cx > floor.x1 + cell || cy < floor.y0 - cell || cy > floor.y1 + cell;
      }
    return a;
  }

  struct Point {
    made::P3 at;
    int face;
    uint32_t look;
  };
  struct Followed {
    uint16_t id;
    int point;
    int age;
    bool looked;
  };
  std::vector<Point> points;
  std::vector<Followed> followed;
  std::map<uint16_t, std::pair<double, double>> stood;  // where he truly was at each picture, by its number

 private:
  uint64_t next_picture_ = 0;
  uint32_t frame_ = 0, last_ticks_ = 0;
  uint16_t next_id_ = 0;
  vision::Tracks tracks_;
  std::vector<std::pair<vision::Tracks, uint64_t>> late_;
};

}  // namespace kilo

#endif
