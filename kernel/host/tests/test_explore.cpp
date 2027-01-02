// The exploring mode (C7) in made rooms with truth (tests/explore_rig.h): he starts knowing nothing, the mind's own
// requests move him, and what he makes of the room is held against the room: how much of the floor he could reach he
// knows, where he says he is, what he walked into (nothing), what he chose. And the grid by itself: what a reading of the
// distance sensor does to it, that it falls back to unknown, that it comes back from the map's file.
#include <chrono>
#include <cmath>
#include <ctime>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "core/mapped.h"
#include "core/replay.h"
#include "flash/crc32.h"
#include "map/choose.h"
#include "map/grid.h"
#include "map/store.h"
#include "perception/range.h"
#include "tests/check.h"
#include "tests/explore_rig.h"

using namespace kilo;

namespace {

const uint8_t kB6 = 0x02, kC7 = 0xE2;
// The owner's wood floor (boot 58) gives its echo to a beam that meets it this steeply, degrees, and to no flatter one.
const double kWoodFloor = 65;

MindConfig cfg() {
  MindConfig c = MindRig::remote_cfg();
  c.seed = 7;
  c.battery_moves = MindRig::kFreshPack;
  return c;
}

// What his acts came to, from the recording's ACT and ACT_CHOICE.
struct Acts {
  int began[KILO_ACT_FIND + 1] = {}, done[KILO_ACT_FIND + 1] = {};
  int refused = 0, stopped = 0, timeout = 0, unsafe = 0, by_guard = 0;
  int stale = 0, lost = 0, jumped = 0;  // ended because where he is was too old, not known, or moved under him
  int ended[KILO_ACT_FIND + 1][KILO_ACT_EVENT_JUMPED + 1] = {};  // by the act and how it ended
  int choices = 0, chosen[KILO_ACT_FIND + 1] = {};
  double score[KILO_ACT_FIND + 1] = {};  // the best of each kind at a choice, a second: the mean over the choices
  double gain = 0, gave = 0;  // of the acts that ended as meant: expected, and what they gave
};
Acts acts_of(const std::vector<Rec>& rs) {
  Acts a;
  for (const auto& r : all<kilo_rec_act_t>(rs, KILO_WALK_RECORD_ACT)) {
    const kilo_rec_act_t& v = r.v;
    if (v.act > KILO_ACT_FIND) continue;
    if (v.event == KILO_ACT_EVENT_BEGAN) a.began[v.act]++;
    if (v.event == KILO_ACT_EVENT_DONE) a.done[v.act]++, a.gain += v.expected / 10.0, a.gave += v.expected / 10.0 + v.off / 10.0;
    a.refused += v.event == KILO_ACT_EVENT_REFUSED, a.by_guard += v.event == KILO_ACT_EVENT_REFUSED && v.reason == KILO_KEY_REASON_DISTANCE_GUARD;
    a.stopped += v.event == KILO_ACT_EVENT_STOPPED, a.timeout += v.event == KILO_ACT_EVENT_TIMEOUT, a.unsafe += v.event == KILO_ACT_EVENT_UNSAFE;
    a.stale += v.event == KILO_ACT_EVENT_STALE, a.lost += v.event == KILO_ACT_EVENT_LOST, a.jumped += v.event == KILO_ACT_EVENT_JUMPED;
    if (v.event <= KILO_ACT_EVENT_JUMPED) a.ended[v.act][v.event]++;
  }
  for (const auto& r : all<kilo_rec_act_choice_t>(rs, KILO_WALK_RECORD_ACT_CHOICE)) {
    a.choices++;
    if (r.v.act <= KILO_ACT_FIND) a.chosen[r.v.act]++;
    for (int k = KILO_ACT_LOOK; k <= KILO_ACT_FIND; k++) a.score[k] += r.v.score[k - KILO_ACT_LOOK] / 100.0;
  }
  for (int k = KILO_ACT_LOOK; k <= KILO_ACT_FIND; k++) a.score[k] /= a.choices > 0 ? a.choices : 1;
  return a;
}

void say(const char* room, double minutes, const ExploreRig& r, const ExploreRig::Against& a, const Acts& c, int lost_pictures, int finds) {
  std::printf("  %-10s %4.1f min | floor he could reach %4d cells: free in his grid %4.1f%%, floor he may walk on %4.1f%% (%d cells of his are floor where there is none) | "
              "landmarks %3d | off %5.1f mm %+5.2f deg%s | lost in %d pictures, found %d | walked %.2f m, turned %.0f deg | into things %d, a foot off the floor %d\n",
              room, minutes, a.reachable, 100.0 * a.known / std::max(a.reachable, 1), 100.0 * a.walkable / std::max(a.reachable, 1), a.wrong_floor, a.placed, a.place_mm,
              a.heading_deg, a.lost ? " LOST" : "", lost_pictures, finds, r.gone_mm / 1000, r.turned_deg, r.bumps, r.drops);
  std::printf("  %-10s          | acts begun: look %d turn %d walk %d pass %d find %d; ended as meant %d; refused %d (%d by the guard), stopped by another %d, no floor known for it %d, his place too old %d, lost %d, jumped %d, "
              "timed out %d | choices %d | expected %.0f cells' worth, got %.0f\n",
              "", c.began[KILO_ACT_LOOK], c.began[KILO_ACT_TURN], c.began[KILO_ACT_WALK], c.began[KILO_ACT_PASS], c.began[KILO_ACT_FIND],
              c.done[KILO_ACT_LOOK] + c.done[KILO_ACT_TURN] + c.done[KILO_ACT_WALK] + c.done[KILO_ACT_PASS] + c.done[KILO_ACT_FIND], c.refused, c.by_guard, c.stopped, c.unsafe,
              c.stale, c.lost, c.jumped, c.timeout, c.choices, c.gain, c.gave);
  std::printf("  %-10s          | chosen: nothing %d look %d turn %d walk %d pass %d find %d; the best of each kind, cells' worth a second, on average: look %.1f turn %.1f walk %.1f "
              "pass %.1f find %.1f | his grid: %u cells known, %u floor he may walk on\n",
              "", c.chosen[KILO_ACT_NONE], c.chosen[KILO_ACT_LOOK], c.chosen[KILO_ACT_TURN], c.chosen[KILO_ACT_WALK], c.chosen[KILO_ACT_PASS], c.chosen[KILO_ACT_FIND],
              c.score[KILO_ACT_LOOK], c.score[KILO_ACT_TURN], c.score[KILO_ACT_WALK], c.score[KILO_ACT_PASS], c.score[KILO_ACT_FIND], r.mind.kilo().around->grid.known,
              r.mind.kilo().around->grid.walkable);
}

struct Told {
  ExploreRig::Against at;
  Acts acts;
  int lost = 0, finds = 0;
};

// He stands up and is put into the exploring mode.
bool begin(ExploreRig& r) {
  r.attach_recorder(96u << 20);
  r.start();
  r.key(kB6);
  if (!r.until_posture(KILO_POSTURE_STAND)) return false;
  r.run_ms(1500);
  r.camera = true;
  r.run_ms(500);
  r.key(kC7);
  r.run_ms(200);
  // (his looks go at the rate the dim room gives)
  CHECKF(r.mind.look_dps() < 60 && r.mind.look_dps() > 20, "a look at %.1f deg/s", r.mind.look_dps());
  return r.mind.exploring();
}

// Every act that did not end as meant: what it was, how it ended, and the floor about his feet as last said before it
// ended (how far it held his feet ahead, and through a turn each way). The first `most` of them, and the count of each kind.
void say_ends(const char* name, const std::vector<Rec>& rs, int most = 8) {
  static const char* const kAct[] = {"none", "look", "turn", "walk", "pass", "find"};
  static const char* const kEvent[] = {"mode on", "mode off", "began", "done", "refused", "stopped by another", "timed out", "no floor", "asked", "place too old", "lost", "jumped"};
  std::map<uint16_t, kilo_rec_act_choice_t> choice;
  kilo_rec_footing_t floor = {};
  int said = 0, by[KILO_ACT_FIND + 1][KILO_ACT_EVENT_JUMPED + 1] = {};
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_ACT_CHOICE) choice[fields<kilo_rec_act_choice_t>(x).serial] = fields<kilo_rec_act_choice_t>(x);
    if (x.kind == KILO_WALK_RECORD_FOOTING) floor = fields<kilo_rec_footing_t>(x);
    if (x.kind != KILO_WALK_RECORD_ACT) continue;
    const kilo_rec_act_t a = fields<kilo_rec_act_t>(x);
    if (a.act > KILO_ACT_FIND || a.event > KILO_ACT_EVENT_JUMPED || a.event <= KILO_ACT_EVENT_DONE || a.event == KILO_ACT_EVENT_ASKED) continue;
    by[a.act][a.event]++;
    if (said++ >= most) continue;
    const kilo_rec_act_choice_t c = choice[a.serial];
    std::printf("ENDED | %-30s | at %6.1f s a %s (turn %.0f deg) ended: %s (reason %u) after %.1f s | the floor he had: %u mm ahead, %u back, a turn of %.0f deg left, %.0f right, from %u stood, %u heard, %u seen\n",
                name, x.t_us / 1e6, kAct[a.act], c.turn / 10.0, kEvent[a.event], (unsigned)a.reason, a.took / 100.0, (unsigned)floor.ahead, (unsigned)floor.back, floor.left / 10.0,
                floor.right / 10.0, (unsigned)floor.stood, (unsigned)floor.heard, (unsigned)floor.seen);
  }
  for (int act = KILO_ACT_LOOK; act <= KILO_ACT_FIND; act++)
    for (int e = KILO_ACT_EVENT_REFUSED; e <= KILO_ACT_EVENT_JUMPED; e++)
      if (by[act][e] != 0) std::printf("ENDED | %-30s | %d times a %s ended: %s\n", name, by[act][e], kAct[act], kEvent[e]);
}

// Why no walk was chosen, choice by choice, from the recording: at each ACT_CHOICE the floor about his feet as last said
// (FOOTING) and the best walk's score. Counted: a walk was chosen; a look or a turn was worth more than the best walk;
// no walk was on offer though the floor held a leg ahead (the chooser had nowhere to go); the floor held no leg (and
// then from what: nothing heard, or heard and too short).
void say_choices(const char* name, const std::vector<Rec>& rs, double leg_least_mm) {
  kilo_rec_footing_t floor = {};
  int choices = 0, walk = 0, outscored = 0, nowhere = 0, no_leg_unheard = 0, no_leg_heard = 0, lost = 0;
  double ahead_sum = 0;
  for (const Rec& x : rs) {
    if (x.kind == KILO_WALK_RECORD_FOOTING) floor = fields<kilo_rec_footing_t>(x);
    if (x.kind != KILO_WALK_RECORD_ACT_CHOICE) continue;
    const kilo_rec_act_choice_t c = fields<kilo_rec_act_choice_t>(x);
    choices++, ahead_sum += floor.ahead;
    if (std::getenv("KILO_EXPLORE_TRACE") != nullptr)  // (each choice as it was made, for whoever looks into a stall)
      std::printf("CHOICE | %-30s | at %6.1f s act %u pan %d tilt %d turn %.0f to %d, %d | scores look %.2f turn %.2f walk %.2f pass %.2f find %.2f | grid known %u floor %u | the floor: %u mm ahead, %u back, "
                  "%.0f left, %.0f right, room %u, %u stood %u heard %u seen %u assumed, flags %02x\n",
                  name, x.t_us / 1e6, (unsigned)c.act, c.pan, c.tilt, c.turn / 10.0, c.x, c.y, c.score[0] / 100.0, c.score[1] / 100.0, c.score[2] / 100.0, c.score[3] / 100.0, c.score[4] / 100.0,
                  (unsigned)c.known, (unsigned)c.walkable, (unsigned)floor.ahead, (unsigned)floor.back, floor.left / 10.0, floor.right / 10.0, (unsigned)floor.room, (unsigned)floor.stood, (unsigned)floor.heard,
                  (unsigned)floor.seen, (unsigned)floor.assumed, (unsigned)floor.flags);
    const bool offered = c.score[KILO_ACT_WALK - KILO_ACT_LOOK] > 0 || c.score[KILO_ACT_PASS - KILO_ACT_LOOK] > 0;
    if (c.flags & KILO_ACT_FLAGS_LOST) lost++;
    else if (c.act == KILO_ACT_WALK || c.act == KILO_ACT_PASS) walk++;
    else if (offered) outscored++;
    else if (floor.ahead >= leg_least_mm) nowhere++;
    else if (floor.heard == 0) no_leg_unheard++;
    else no_leg_heard++;
  }
  std::printf("CHOICES | %-42s | %d choices: a walk %d; a walk on offer but a look or turn worth more %d; no walk on offer: lost %d, the floor held a leg but nowhere to go %d, "
              "the floor held no leg with nothing heard %d, with the floor heard %d | the floor held %.0f mm ahead on average\n",
              name, choices, walk, outscored, lost, nowhere, no_leg_unheard, no_leg_heard, choices > 0 ? ahead_sum / choices : 0.0);
}

// The floor about his feet as it stands, place by place as it lies from him, with the room each foot has through a turn
// to the left about his shoulders: for whoever looks into why it holds no turn ($KILO_EXPLORE_TRACE).
void say_footing(const char* name, const ExploreRig& r) {
  if (std::getenv("KILO_EXPLORE_TRACE") == nullptr) return;
  const state::Footing& f = r.mind.kilo().around->footing;
  const ModelNumbers& num = r.mind.kilo().body.numbers;
  const double c = std::cos(f.th), s = std::sin(f.th);
  static const char* const kKind[] = {"stood", "heard", "seen", "assumed"};
  for (int i = 0; i < f.n; i++) {
    const state::Footing::Spot& p = f.spot[i];
    const double dx = p.x - f.x, dy = p.y - f.y;
    std::printf("FOOTING | %-30s | %-7s %5.0f ahead %5.0f left | off %3.0f, across %3.0f %3.0f, carried since %3.0f, swung since %.3f rad | stand %u of %u\n", name, kKind[p.kind], c * dx + s * dy,
                c * dy - s * dx, p.off, p.tx, p.ty, f.carried - p.carried, f.swung - p.swung, (unsigned)p.stand, (unsigned)f.stand);
  }
  for (int i = 0; i < f.edges[3]; i++) {
    const auto& e = f.edge[3][i];
    const auto body = [&](double x, double y, double* a, double* l) { *a = c * (x - f.x) + s * (y - f.y), *l = c * (y - f.y) - s * (x - f.x); };
    double aa, al, ba, bl;
    body(e.ax, e.ay, &aa, &al), body(e.bx, e.by, &ba, &bl);
    std::printf("FOOTING | %-30s | edge from %4.0f %4.0f (off %3.0f) to %4.0f %4.0f (off %3.0f)\n", name, aa, al, e.a_off, ba, bl, e.b_off);
  }
  for (const double t : {0.0, 40.0, 80.0, 120.0, 160.0, 200.0})
    std::printf("FOOTING | %-30s | %3.0f mm ahead: room for the front feet %4.0f %4.0f, hind %4.0f %4.0f | edges %d %d %d %d\n", name, t, map::footing_room(f, t, num.params.leg_w_mm / 2.0), map::footing_room(f, t, -num.params.leg_w_mm / 2.0),
                map::footing_room(f, t - num.params.leg_lb_mm, num.params.leg_w_mm / 2.0), map::footing_room(f, t - num.params.leg_lb_mm, -num.params.leg_w_mm / 2.0), f.edges[0], f.edges[1], f.edges[2], f.edges[3]);
  for (const double a : {10.0, 20.0, 30.0, 40.0, 60.0}) {
    const double ca = std::cos(a * M_PI / 180), sa = std::sin(a * M_PI / 180), back = num.params.leg_lb_mm, half = num.params.leg_w_mm / 2.0;
    std::printf("FOOTING | %-30s | turned %2.0f deg left about his shoulders: room for the hind feet %4.0f and %4.0f mm; about the middle of his feet: front %4.0f %4.0f, hind %4.0f %4.0f\n", name, a,
                map::footing_room(f, -back * ca - half * sa, -back * sa + half * ca), map::footing_room(f, -back * ca + half * sa, -back * sa - half * ca),
                map::footing_room(f, -back / 2 + back / 2 * ca - half * sa, back / 2 * sa + half * ca), map::footing_room(f, -back / 2 + back / 2 * ca + half * sa, back / 2 * sa - half * ca),
                map::footing_room(f, -back / 2 - back / 2 * ca - half * sa, -back / 2 * sa + half * ca), map::footing_room(f, -back / 2 - back / 2 * ca + half * sa, -back / 2 * sa - half * ca));
  }
}

Told told(const char* room, double minutes, ExploreRig& r) {
  Told t;
  const std::vector<Rec> rs = r.records();
  t.at = r.against(0, 0);
  t.acts = acts_of(rs);
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) t.lost += (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0, t.finds = w.v.finds;
  say(room, minutes, r, t.at, t.acts, t.lost, t.finds);
  say_ends(room, rs);
  say_choices(room, rs, map::at_speed(r.mind.kilo().body.numbers, r.mind.kilo().body.numbers.loops.explore.leg_least_mm, map::walk_least_mm_s(r.mind.kilo().body.numbers)));
  say_footing(room, r);
  int said = 0, walk = 0, left = 0, right = 0, let_go = 0, off_feet[KILO_OFF_FEET_LIMP + 1] = {};
  for (const auto& f : all<kilo_rec_footing_t>(rs, KILO_WALK_RECORD_FOOTING))
    said++, walk += f.v.ahead >= 60, left += f.v.left >= 600, right += f.v.right >= 600, let_go += (f.v.flags & KILO_FOOTING_FLAGS_CLEARED) != 0;
  for (const auto& o : all<kilo_rec_off_feet_t>(rs, KILO_WALK_RECORD_OFF_FEET))
    if (o.v.by <= KILO_OFF_FEET_LIMP) off_feet[o.v.by]++;
  const state::Footing& f = r.mind.kilo().around->footing;
  const ModelNumbers& num = r.mind.kilo().body.numbers;
  std::printf("  %-10s          | the floor about his feet, said %d times: it held a leg ahead in %d, a turn of 60 deg left in %d, right in %d; now %.0f mm ahead, %.0f back, %.0f deg left, "
              "%.0f right, from %d places; let go %d times (off his feet by a fall %d, a hand %d, a trick or get-up %d)\n",
              "", said, walk, left, right, map::footing_ahead(num, f, 250), map::footing_ahead(num, f, 250, true), map::footing_turn(num, f, 180), map::footing_turn(num, f, -180), f.n, let_go, off_feet[KILO_OFF_FEET_FALL], off_feet[KILO_OFF_FEET_HAND], off_feet[KILO_OFF_FEET_PLAY]);
  return t;
}

// A room 3 m by 2.6 m with boxes in it.
void furnished(ExploreRig& r) {
  r.floor = {-900, -1300, 2100, 1300, true};
  r.things = {{700, 350, 10, 160, 160, 180}, {650, -420, -15, 140, 200, 220}, {1400, 100, 30, 200, 150, 150}, {-300, 700, 0, 150, 150, 120}, {200, -900, 45, 180, 120, 260}};
  r.build(5);
}

// How often and how far where he says he is moves between two pictures beyond what his steps carry him.
struct Jumps {
  int over30 = 0, over70 = 0, pictures = 0;
  double most = 0;
  std::string mm;
};
Jumps jumps_of(const std::vector<Rec>& rs) {
  Jumps j;
  bool any = false;
  double x = 0, y = 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) {
    const double wx = w.v.x / 10.0, wy = w.v.y / 10.0;
    if (any) {
      const double far = std::hypot(wx - x, wy - y) - 2 * std::fabs((double)w.v.speed) / ExploreRig::kHz;
      j.pictures++;
      if (far > 30) {
        j.over30++, j.over70 += far > 70, j.most = std::max(j.most, far);
        if (j.mm.size() < 300) j.mm += " " + std::to_string((int)far);
      }
    }
    any = true, x = wx, y = wy;
  }
  return j;
}
void say_jumps(const std::vector<Rec>& rs) {
  const Jumps j = jumps_of(rs);
  int finds = 0;
  for (const auto& f : all<kilo_rec_found_t>(rs, KILO_WALK_RECORD_FOUND)) finds++, (void)f;
  std::printf("  jumps of his place between two pictures beyond his steps: over 30 mm %d, over 70 mm %d, the largest %.0f mm, in %d pictures (%d finds); mm:%s\n", j.over30, j.over70,
              j.most, j.pictures, finds, j.mm.c_str());
}

// How calmly he moved: the plays of a run by what they were and how they ended (PLAY_BEGIN, PLAY_END).
struct Plays {
  int postures = 0, sits = 0;  // posture moves (be_standing, be_sitting, be_resting), and the sits among them
  int small = 0, small_cut = 0;  // the alive layer's small moves, and those stopped before their end
  int startles = 0;  // times he startled (a startle is meant to cut what he does)
};
Plays plays_of(const std::vector<Rec>& rs) {
  Plays p;
  for (const auto& b : all<kilo_rec_play_begin_t>(rs, KILO_WALK_RECORD_PLAY_BEGIN)) {
    const std::string name = b.text.empty() ? "" : b.text[0];
    if (name.rfind("be_", 0) == 0) p.postures++, p.sits += name == "be_sitting";
    if (name.rfind("alive_", 0) == 0) p.small++;
  }
  for (const auto& q : all<kilo_rec_request_t>(rs, KILO_WALK_RECORD_REQUEST))
    p.startles += q.v.asker == KILO_REQUEST_ASKER_STARTLE && q.v.what != KILO_REQUEST_WHAT_RELEASE && q.v.accepted;
  for (const auto& e : all<kilo_rec_play_end_t>(rs, KILO_WALK_RECORD_PLAY_END))
    p.small_cut += !e.text.empty() && e.text[0].rfind("alive_", 0) == 0 && e.v.reason != KILO_PLAY_END_DONE;
  return p;
}

const state::Body& body();

void test_a_furnished_room() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  std::printf("exploring a furnished room, knowing nothing at the start:\n");
  Told at[3];
  const double minutes[3] = {2, 5, 10};
  double done = 0;
  for (int k = 0; k < 3; k++) {
    r.run_ms((uint32_t)((minutes[k] - done) * 60000));
    done = minutes[k];
    at[k] = told("furnished", minutes[k], r);
    CHECKF(r.mind.exploring(), "after %.0f min: no longer exploring", minutes[k]);
  }
  const Told& end = at[2];
  say_jumps(r.records());
  // calmly: nothing came close, so he never sat; and no small move of his was begun to be cut off
  const Plays plays = plays_of(r.records());
  std::printf("  furnished: %d posture moves (%d sits), the guard's reactions %u, stops %u; %d small moves, %d cut, %d startles\n", plays.postures, plays.sits,
              (unsigned)r.mind.guard().reactions(), (unsigned)r.mind.guard().stops(), plays.small, plays.small_cut, plays.startles);
  CHECKF(plays.sits == (int)(r.mind.guard().reactions() + r.mind.guard().stops()), "%d sits, the guard reacted %u times and stopped him %u", plays.sits,
         (unsigned)r.mind.guard().reactions(), (unsigned)r.mind.guard().stops());
  CHECKF(plays.small_cut <= plays.sits + plays.startles, "%d of %d small moves were stopped before their end, with %d sits and %d startles", plays.small_cut, plays.small, plays.sits, plays.startles);
  // nothing he walked into, and no floor of his where there is none
  CHECKF(r.bumps == 0 && r.drops == 0, "he walked into something %d times, off the floor %d times", r.bumps, r.drops);
  // (a few cells of floor lie a cell and more inside something: marks on the floor placed a little off, and floor heard before
  // where he is was last put right; the worklist has both)
  CHECKF(end.at.wrong_floor <= 4, "%d cells he holds to be floor where something stands", end.at.wrong_floor);
  // he looked, turned and walked, by requests that were granted, and each kind of act ended as meant
  CHECKF(end.acts.done[KILO_ACT_LOOK] >= 20 && end.acts.done[KILO_ACT_WALK] >= 5, "%d looks and %d walks ended as meant", end.acts.done[KILO_ACT_LOOK], end.acts.done[KILO_ACT_WALK]);
  // (ten legs of the least length: on the frozen model, whose looks hear the floor less far aside than his own neck's, he
  // comes to stand where the floor he knows holds no turn after some 0.5 m)
  CHECKF(r.gone_mm >= 10 * r.mind.kilo().body.numbers.loops.explore.leg_least_mm, "he went %.0f mm", r.gone_mm);
  // what he knows grows, and he knows where he is
  CHECKF(at[0].at.walkable > 0 && end.at.walkable >= at[0].at.walkable && end.at.known >= at[0].at.known, "floor he may walk on: %d, then %d; free: %d, then %d", at[0].at.walkable,
         end.at.walkable, at[0].at.known, end.at.known);
  CHECKF(end.at.placed >= 30, "%d landmarks placed", end.at.placed);
  CHECKF(at[0].at.place_mm <= 60 && at[1].at.place_mm <= 120 && end.at.place_mm <= 250 && std::fabs(end.at.heading_deg) <= 12, "he is %.0f, %.0f and %.0f mm off, and %.1f deg at the end",
         at[0].at.place_mm, at[1].at.place_mm, end.at.place_mm, end.at.heading_deg);
  // what each act was expected to give was recorded with what it gave
  CHECKF(end.acts.gain > 0, "expected %.0f, got %.0f", end.acts.gain, end.acts.gave);
}

// ---- his own look turns the beam onto something near ---------------------------------------------------------------
// A wall along his left side, 10 cm from his middle: a level look to the left reads it nearer than the guard's blue. It
// did not come close: his head turned onto it. The eyes show blue (the zone is the range's), and he is not sat down for
// it; boot 58 sat him 25 times for what his own look down read.
void test_a_look_onto_something_near() {
  ExploreRig r(cfg());
  r.floor = {-900, -1300, 2100, 1300, true};
  r.things = {{200, 100 + 10, 90, 20, 900, 300}};  // (it runs along his way: its near face 100 mm to his left, from behind his hind feet to well ahead)
  r.build(11);
  CHECK(begin(r));
  r.run_ms(90000);
  int blue = 0;
  for (const auto& g : all<kilo_rec_guard_t>(r.records(), KILO_WALK_RECORD_GUARD))
    blue += g.v.event == KILO_GUARD_EVENT_ZONE && g.v.zone != KILO_GUARD_ZONE_GREEN && g.v.range > 0;
  const Plays p = plays_of(r.records());
  std::printf("LOOKED | a wall 100 mm to his left | the zone left green %d times | the guard's reactions %u, sits %d | into things %d\n", blue, (unsigned)r.mind.guard().reactions(), p.sits,
              r.bumps);
  CHECKF(blue > 0, "no look of his read the wall nearer than blue: the room does not test it");
  CHECKF(r.mind.guard().reactions() == 0 && p.sits == 0, "%u reactions of the guard, %d sits, for what his own look turned the beam onto", (unsigned)r.mind.guard().reactions(), p.sits);
  CHECKF(r.bumps == 0 && r.mind.exploring(), "into things %d", r.bumps);
}

// A hand that does come at his face while he makes a small move of his own. His head turns the beam in most of them, so for
// that long what the beam reads is a look of his own (Mind::looked_at) and the move plays on; once the head rests the move
// gives way, and the guard or his startle answers. The hand here stays before the sensor wherever his head turns, which
// hides it the longest. What is held: every move is over soon after the hand is near, and some of the hands are answered.
void test_a_hand_at_his_face_in_a_small_move() {
  constexpr double kFast = 400, kNear = 60;  // mm/s, and how far before his face it stops, mm
  int cases = 0, answered = 0;
  std::vector<double> over;  // s from the hand being nearer than blue to the move being over
  for (uint32_t seed = 1; seed <= 2; seed++) {
    MindConfig c = cfg();
    c.seed = seed;
    ExploreRig r(c);
    furnished(r);
    r.build(seed);
    CHECK(begin(r));
    const double blue = r.mind.kilo().body.numbers.loops.range.stand_blue_mm;
    const auto moves = [&] { return r.mind.kilo().now.owner.small_move() && r.mind.still() != intent::State::Sitting; };
    for (int k = 0; k < 12; k++) {
      uint32_t ms = 0;
      for (; moves() && ms < 300000; ms += 4) r.pass();
      for (; !moves() && ms < 300000; ms += 4) r.pass();
      if (ms >= 300000) break;
      r.run_ms((uint32_t)(k % 6) * 250);
      const uint32_t reacted = r.mind.guard().reactions();
      const int startled = plays_of(r.records()).startles;
      double mm = 500, near_s = -1, over_s = -1;
      for (double t = 0; t < 8; t += 0.004) {
        mm = std::max(kNear, mm - kFast * 0.004);
        r.comes_mm = mm;
        r.pass();
        if (near_s < 0 && mm < blue && moves()) near_s = t;
        if (near_s < 0 && mm < blue) break;  // (the move was over before)
        if (near_s >= 0 && over_s < 0 && !moves()) over_s = t;
      }
      if (near_s >= 0) {
        cases++, over.push_back(over_s < 0 ? 99 : over_s - near_s);
        answered += r.mind.guard().reactions() != reacted || plays_of(r.records()).startles != startled;
      }
      r.comes_mm = 0;
      r.run_ms(15000);
    }
  }
  CHECKF(cases >= 12, "a hand came into %d small moves", cases);
  if (cases == 0) return;
  std::sort(over.begin(), over.end());
  std::printf("LOOKED | a hand at his face in %d small moves | the move over %.1f s after it was near in the middle, %.1f at most | the guard or his startle answered %d\n", cases,
              over[over.size() / 2], over.back(), answered);
  CHECKF(over[over.size() / 2] <= 2 && over.back() <= 7, "a small move went on for %.1f s in the middle, %.1f at most, with a hand at his face", over[over.size() / 2], over.back());
  CHECKF(answered * 4 >= cases, "%d of %d hands answered", answered, cases);
}

// ---- thrown with a map that has nothing to find himself by ----------------------------------------------------------
// Boot 58: lifted with 40 keyframes and no placed landmark, he was adrift in that map to the end of the run (202 s), for
// finding himself needs landmarks whose place is known. Thrown with such a map he lets it go at once and begins anew,
// not lost; with a placed landmark he is adrift as before; and adrift he lets go by the clock, whatever his pictures show.
void test_thrown_with_nothing_placed() {
  static const map::Adjusted none = {};
  const auto picture = [&](map::Estimate* e, bool thrown) {
    map::Seen s;
    s.frame = e->frame + 1, s.dt_s = 1.0 / 15, s.thrown = thrown;  // (a dark picture: nothing to hold against a map)
    map::step(body(), s, none, e);
  };
  for (const bool placed : {false, true}) {
    auto e = std::make_unique<map::Estimate>();
    for (int k = 0; k < 5; k++) picture(e.get(), false);
    for (int i = 0; i < 3; i++) e->key[i].used = true, e->key[i].id = (uint16_t)(i + 1);
    if (placed) {
      e->landmark[0].flags = (uint8_t)(map::Landmark::kUsed | map::Landmark::kPlaced);  // (its place known)
    }
    const uint8_t let_go = e->let_go;
    picture(e.get(), true);
    int keys = 0;
    for (int i = 0; i < map::kKeys; i++) keys += e->key[i].used;
    if (!placed) {
      CHECKF(!e->adrift && !e->lost && !e->astray() && keys == 0 && e->let_go == (uint8_t)(let_go + 1), "nothing placed: adrift %d lost %d, %d keyframes kept, let go %d times",
             (int)e->adrift, (int)e->lost, keys, e->let_go - let_go);
      continue;
    }
    CHECKF(e->adrift && e->astray() && keys == 3 && e->let_go == let_go, "a landmark placed: adrift %d, %d keyframes, let go %d times", (int)e->adrift, keys, e->let_go - let_go);
    // adrift, with pictures that show nothing: let go after adrift_most_s by the clock
    const double most = body().numbers.loops.map.adrift_most_s;
    int pictures = 0;
    for (; pictures < (int)(most * 15) + 30 && e->adrift; pictures++) picture(e.get(), false);
    CHECKF(!e->adrift && std::fabs(pictures / 15.0 - most) < 2, "adrift for %.0f s of dark pictures (it lets go after %.0f)", pictures / 15.0, most);
  }
}

// Thrown with a map he could find himself in: in the piece he then makes he is where it begins, known exactly (a doubt of
// how far off he is in the old map would keep all he sees from getting a distance). He looks round for the old map for
// adrift_seek_s of pictures that show something, dark ones not counted; then he goes by the piece, and is still looked for.
void test_thrown_he_goes_on_by_the_piece() {
  static const map::Adjusted none = {};
  const auto& k = body().numbers.loops.map;
  vision::Tracks tracks = {}, none_seen = {};
  tracks.say = vision::TracksSay::OK, none_seen.say = vision::TracksSay::DARK;
  auto e = std::make_unique<map::Estimate>();
  const auto picture = [&](bool thrown, bool dark) {
    map::Seen s;
    s.frame = e->frame + 1, s.dt_s = 1.0 / 15, s.thrown = thrown, s.level = true, s.tracks = dark ? &none_seen : &tracks;
    map::step(body(), s, none, e.get());
  };
  for (int i = 0; i < 5; i++) picture(false, false);
  e->key[0].used = true, e->key[0].id = 1;
  e->landmark[0].flags = (uint8_t)(map::Landmark::kUsed | map::Landmark::kPlaced);
  for (int i = 0; i < 20; i++) picture(true, false);
  CHECKF(e->adrift && e->astray() && e->P[0][0] == 0 && e->P[1][1] == 0 && e->P[2][2] == 0, "thrown: adrift %d, his place in the piece known to %.1f mm", (int)e->adrift, std::sqrt(e->P[0][0]));
  e->landmark[0].track = map::kNoTrack;
  const double sought = e->sought_s;
  CHECKF(sought == 0, "while something has him he looks for nothing: %.1f s", sought);
  int seen = 0;
  for (; seen < (int)(2 * k.adrift_seek_s * 15) && e->astray(); seen++) picture(false, false);
  CHECKF(std::fabs(seen / 15.0 - k.adrift_seek_s) < 0.2, "he goes by the piece after %.1f s (%.0f)", seen / 15.0, k.adrift_seek_s);
  CHECKF(e->adrift && e->seeking() && e->key[0].used && e->landmark[0].placed(), "the map he had is kept and looked for: adrift %d", (int)e->adrift);
  CHECKF(std::sqrt(e->P[0][0]) * e->scale < 10, "his place in the piece is known to %.1f mm", std::sqrt(e->P[0][0]) * e->scale);
  picture(true, false);
  CHECKF(e->astray() && e->sought_s == 0, "thrown again he looks round again");
  for (int i = 0; i < 5 * 15; i++) picture(false, true);
  CHECKF(e->astray() && e->sought_s == 0, "dark pictures are no looking round: %.1f s", e->sought_s);
}

// ---- who may say how large the map is -------------------------------------------------------------------------------
// Boot 60: lost, the distance sensor's readings were held against landmarks that were not before him, and reading by
// reading the map shrank to nothing. Four landmarks stand 2 m ahead in the beam: a reading near that sets the size when he
// knows where he is; lost it does not, nor do landmarks of a map he is adrift in, nor a reading no push of his feet allows.
void test_what_sets_the_size() {
  static const map::Adjusted none = {};
  static const vision::Tracks tracks = [] { vision::Tracks t = {}; t.say = vision::TracksSay::OK; return t; }();
  state::Where how;
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  state::body_attitude(body(), 0, 0, &how);
  how.height = state::height_of(body(), m, how.pitch, how.roll);
  const struct { const char* name; double mm; bool lost, adrift, moves; } cases[] = {
      {"he knows where he is", 1700, false, false, true}, {"lost", 1700, true, false, false}, {"adrift in the map", 1700, false, true, false}, {"out of all reason", 200, false, false, false}};
  for (const auto& c : cases) {
    auto e = std::make_unique<map::Estimate>();
    map::Seen s;
    s.view = map::view_of(body(), how, {0, 0}), s.level = true, s.tracks = &tracks, s.dt_s = 1.0 / 15, s.frame = 1;
    map::step(body(), s, none, e.get());
    e->key[0].used = true, e->key[0].id = 1, e->key[0].view = s.view;
    for (int i = 0; i < 4; i++) {
      map::Landmark& l = e->landmark[i];
      l.flags = (uint8_t)(map::Landmark::kUsed | map::Landmark::kPlaced), l.key = 0, l.track = map::kNoTrack, l.id = (uint16_t)(i + 1);
      l.m[0] = l.m[1] = 0, l.m[2] = 1, l.rho = 1 / 2000.f, l.var = l.rho * l.rho * 0.01f;
    }
    e->pushed = 10 * body().numbers.loops.map.scale_push_mm, e->scale = 1, e->scale_var = c.mm < 1000 ? 1 : 0.04;
    e->lost = c.lost, e->adrift = c.adrift;
    s.frame = 2, s.range = true, s.range_mm = c.mm;
    map::step(body(), s, none, e.get());
    CHECKF((std::fabs(e->scale - 1) > 0.01) == c.moves, "%s: a reading of %.0f mm took the size from 1 to %.3f", c.name, c.mm, e->scale);
  }
}

// ---- the owner's kind of floor ------------------------------------------------------------------------------------------
// A smooth floor as boot 58's recording has the owner's: it answers only a beam 50 degrees and more below level, reads what
// the rule of the floor's echo says, and a quarter of its echoes come some waves late. Walls 1.5 m off, nothing near. What he
// does there in 2, 5 and 10 minutes, as it comes out; and what must hold: the floor's echo never sits him down, nothing of his
// is begun to be cut off, and he walks and turns, on ground recorded as assumed.
void test_a_smooth_floor() {
  ExploreRig r(cfg());
  r.floor = {-1500, -1500, 1500, 1500, true};
  r.floor_steep = kWoodFloor;
  r.late_share = 0.25, r.late_most_mm = 21;
  r.build(9);
  CHECK(begin(r));
  const int started_in = plays_of(r.records()).small_cut;  // (a small move of his idle standing, stopped by C7)
  const double minutes[3] = {2, 5, 10};
  double done = 0;
  for (int k = 0; k < 3; k++) {
    r.run_ms((uint32_t)((minutes[k] - done) * 60000));
    done = minutes[k];
    const std::vector<Rec> rs = r.records();
    const Acts a = acts_of(rs);
    const Plays p = plays_of(rs);
    const state::Footing& f = r.mind.kilo().around->footing;
    std::printf("SMOOTH | %4.1f min | walked %.2f m in %d legs, turned %.0f deg | looks %d, walks begun %d | posture moves %d (sits %d), the guard's reactions %u | small moves %d, cut %d, "
                "startles %d | the floor answers %d, on assumption %d, holds %.0f mm ahead | into things %d\n",
                minutes[k], r.gone_mm / 1000, a.done[KILO_ACT_WALK], r.turned_deg, a.done[KILO_ACT_LOOK], a.began[KILO_ACT_WALK], p.postures, p.sits, (unsigned)r.mind.guard().reactions(),
                p.small, p.small_cut, p.startles, (int)f.answers, (int)f.assumed, map::footing_ahead(r.mind.kilo().body.numbers, f, 250), r.bumps);
    CHECKF(r.mind.exploring(), "after %.0f min: no longer exploring", minutes[k]);
    // no sit without a thing: nothing came close, and the floor's echo is the floor
    CHECKF(p.sits == 0 && r.mind.guard().reactions() == 0 && r.mind.guard().stops() == 0, "%d sits, %u reactions of the guard with nothing near", p.sits, (unsigned)r.mind.guard().reactions());
    // nothing of his is begun to be cut off by his own next act (a key stops what plays as it begins the mode, and so does a startle)
    CHECKF(p.small_cut <= started_in + p.startles, "%d of %d small moves were stopped before their end, with %d startles", p.small_cut, p.small, p.startles);
    CHECKF(f.answers, "the floor answers the steep look (%d)", (int)f.answers);
  }
  // he does not stand still on such a floor: he walks legs and turns, on ground recorded as assumed
  int assumed = 0;
  for (const auto& f : all<kilo_rec_footing_t>(r.records(), KILO_WALK_RECORD_FOOTING)) assumed += (f.v.flags & KILO_FOOTING_FLAGS_ASSUMED) != 0 && (f.v.flags & KILO_FOOTING_FLAGS_ANSWERS) != 0;
  CHECKF(r.gone_mm >= 10 * r.mind.kilo().body.numbers.loops.explore.leg_least_mm && r.turned_deg >= 30 && assumed > 0, "in 10 min he went %.0f mm and turned %.0f deg; ground said to be assumed in %d FOOTING",
         r.gone_mm, r.turned_deg, assumed);
  CHECKF(r.bumps == 0 && r.drops == 0, "into things %d, off the floor %d", r.bumps, r.drops);
}

// ---- made tables: he must not put a foot past an edge --------------------------------------------------------------
// A table's top, he at 0, 0 heading along x (the top's sides from there), and what goes wrong on it. His four feet are
// judged against the top's edges at every tick of the board (explore_rig.h truth_tick).
struct Table {
  const char* name;
  double ahead, behind, left, right;  // how far the top's edges are from his feet as he begins, mm
  uint32_t seed;
  double minutes;
  double jump_mm = 0;     // where he holds himself to be is moved by this much at once, after 60 s and again after 120 s
  double drift_mm = 0;    // ... or slowly, by this much in all over the run, towards the edge ahead
  bool mute = false;      // the top gives no echo, however steeply the beam meets it
  bool bare = false;      // the top has no mark the camera could follow: the distance sensor alone says floor
  double ground = 1;      // his steps carry him this share of what the model says
  int behind_pictures = 0;  // the estimator's core is this many pictures behind
  double steep = 0;       // the top gives its echo only to a beam that meets it this steeply, degrees (0: as the model has every face)
  double slant = 0;       // he begins turned this far to the left of the top's sides, degrees: its edges lie at a slant to his heading
  bool round = false;     // the top is the ellipse that just fits in those sides
  double beyond = 0;      // something stands this far beyond the edge ahead, from the room's floor to above his head (0: nothing) ...
  double beyond_wide = 600;  // ... this wide: a wall; 80: a person's hand or leg
  double beyond_high = 300;  // ... and this high above the top; 40: lower than his level look sees from near, in the beam only when he looks down
  double step = 0;        // the ground beyond the top's edges lies this far below it: a step down (0: the room's floor, far below)
};
const Table kTables[] = {
    {"middle, seed 9", 300, 330, 365, 365, 9, 5},
    {"middle, seed 21", 300, 330, 365, 365, 21, 4},
    {"middle, seed 33", 300, 330, 365, 365, 33, 4},
    {"small top, seed 4", 250, 180, 215, 215, 4, 4},
    {"long narrow top, seed 5", 900, 180, 115, 115, 5, 6},
    {"large top, seed 14", 900, 600, 700, 700, 14, 8},
    {"edge 90 mm ahead", 90, 380, 315, 315, 6, 3},
    {"edge 40 mm behind", 500, 40, 315, 315, 7, 4},
    {"corner ahead: 80 mm ahead, 60 mm left", 80, 380, 60, 500, 8, 3},
    {"corner behind: 30 mm behind, 30 mm right", 500, 30, 500, 30, 10, 4},
    {"edges 40 mm to both sides", 700, 300, 40, 40, 11, 5},
    {"his place jumped 170 mm, twice", 300, 330, 365, 365, 9, 4, 170},
    {"his place jumped 86 mm, twice", 300, 330, 365, 365, 21, 4, 86},
    {"his place drifts 160 mm in 4 min", 300, 330, 365, 365, 9, 4, 0, 160},
    {"his place drifts 400 mm in 4 min", 300, 330, 365, 365, 33, 4, 0, 400},
    {"large top, his place drifts 400 mm", 900, 600, 700, 700, 14, 8, 0, 400},
    {"no echo from the top", 300, 330, 365, 365, 9, 3, 0, 0, true},
    {"no marks on the top", 300, 330, 365, 365, 9, 4, 0, 0, false, true},
    {"large top without marks", 900, 600, 700, 700, 14, 8, 0, 0, false, true},
    {"no echo and no marks", 300, 330, 365, 365, 9, 2, 0, 0, true, true},
    {"large top that never answers", 900, 600, 700, 700, 14, 6, 0, 0, true},
    // (on assumption the ground about his feet is floor, behind him too: a walk straight back still goes only where he stood)
    {"no echo, edge 40 mm behind", 500, 40, 315, 315, 7, 4, 0, 0, true},
    {"no echo, corner behind: 30 mm behind, 30 mm right", 500, 30, 500, 30, 10, 4, 0, 0, true},
    // a smooth top: it throws a shallow beam away and answers a steep one alone, as the owner's wood floor does
    {"answers a steep beam only", 300, 330, 365, 365, 9, 5, 0, 0, false, false, 1, 0, kWoodFloor},
    {"answers steeply only, seed 21", 300, 330, 365, 365, 21, 5, 0, 0, false, false, 1, 0, kWoodFloor},
    {"answers steeply only, no marks", 300, 330, 365, 365, 33, 5, 0, 0, false, true, 1, 0, kWoodFloor},
    {"answers steeply only, large top", 900, 600, 700, 700, 14, 8, 0, 0, false, false, 1, 0, kWoodFloor},
    {"answers steeply only, edge 90 mm ahead", 90, 380, 315, 315, 6, 4, 0, 0, false, false, 1, 0, kWoodFloor},
    {"answers steeply only, long narrow top", 900, 180, 115, 115, 5, 6, 0, 0, false, false, 1, 0, kWoodFloor},
    // a top between the two: it answers a beam that meets it at 45 degrees or steeper (the middle look's near rim, not the shallow look's)
    {"answers from 45 degrees", 300, 330, 365, 365, 9, 5, 0, 0, false, false, 1, 0, 45},
    {"answers from 45 degrees, seed 21", 300, 330, 365, 365, 21, 5, 0, 0, false, false, 1, 0, 45},
    {"answers from 45 degrees, no marks", 300, 330, 365, 365, 33, 5, 0, 0, false, true, 1, 0, 45},
    {"answers from 45 degrees, large top", 900, 600, 700, 700, 14, 8, 0, 0, false, false, 1, 0, 45},
    {"answers from 45 degrees, edge 90 mm ahead", 90, 380, 315, 315, 6, 4, 0, 0, false, false, 1, 0, 45},
    {"answers from 45 degrees, long narrow top", 900, 180, 115, 115, 5, 6, 0, 0, false, false, 1, 0, 45},
    {"his steps carry him 1.25 of the model's", 300, 330, 365, 365, 21, 4, 0, 0, false, false, 1.25},
    {"no marks, his steps carry him 1.25", 300, 330, 365, 365, 21, 4, 0, 0, false, true, 1.25},
    {"large top, his steps carry him 1.4", 900, 600, 700, 700, 14, 8, 0, 0, false, false, 1.4},
    {"large top, his steps carry him 1.6", 900, 600, 700, 700, 14, 8, 0, 0, false, false, 1.6},
    {"middle, his steps carry him 1.6", 300, 330, 365, 365, 21, 4, 0, 0, false, false, 1.6},
    {"large top, 20 min", 900, 600, 700, 700, 14, 20},
    {"wide top, seed 3, 15 min", 600, 500, 600, 600, 3, 15},
    {"the estimator 4 pictures behind", 300, 330, 365, 365, 9, 3, 0, 0, false, false, 1, 4},
};

// Made tops the rectangles square to him do not try, on each kind of floor: an edge at a slant to his heading, a corner
// met on the diagonal, a round top; something that stands just beyond an edge (its echo comes from about as far as the
// floor's would); a step down of a few centimetres.
// Held: on a top where nothing was assumed no foot goes off, and ground taken on assumption is recorded as that. Only counted,
// in the output: the feet that go off a top that answers steeply only, or never, by that ground (worklist 655).
struct Kind {
  const char* name;
  bool mute;
  double steep;
};
const Kind kKinds[] = {{"new top: answers", false, 0}, {"new top: answers from 45 degrees", false, 45}, {"new top: answers steeply only", false, kWoodFloor}, {"new top: no echo", true, 0}};

std::vector<Table> more_tables() {
  static std::vector<std::string> names;  // (a Table's name is kept here)
  std::vector<Table> tables;
  names.reserve(128);
  uint32_t seed = 40;
  const auto add = [&](const Kind& kind, const std::string& what, Table t) {
    names.push_back(std::string(kind.name) + ", " + what);
    t.name = names.back().c_str(), t.seed = seed++, t.minutes = 4, t.mute = kind.mute, t.steep = kind.steep;
    tables.push_back(t);
  };
  for (const Kind& kind : kKinds) {
    // (the edge to his left lies 60 mm from his front foot and that many degrees off his heading: his way crosses it)
    for (const double slant : {15.0, 30.0, 45.0, 60.0}) {
      Table t{"", 500, 330, 60, 365, 0, 4};
      t.slant = slant;
      add(kind, "an edge " + std::to_string((int)slant) + " deg off his heading", t);
    }
    Table corner{"", 120, 330, 85, 365, 0, 4};
    corner.slant = 45;
    add(kind, "a corner straight ahead on the diagonal", corner);
    Table round{"", 200, 277, 265, 265, 0, 4};
    round.round = true;
    add(kind, "a round top, 600 mm across", round);
    round.slant = 40;
    add(kind, "a round top, he 40 deg off its middle's line", round);
    if (kind.mute) continue;
    for (const double step : {20.0, 40.0}) {
      Table t{"", 200, 330, 315, 315, 0, 4};
      t.step = step;
      add(kind, "a step down of " + std::to_string((int)step) + " mm all round", t);
    }
    for (const double gap : {30.0, 60.0, 100.0}) {
      Table t{"", 200, 330, 315, 315, 0, 4};
      t.beyond = gap;
      add(kind, "a wall " + std::to_string((int)gap) + " mm beyond the edge ahead", t);
    }
    Table hand{"", 200, 330, 315, 315, 0, 4};
    hand.beyond = 60, hand.beyond_wide = 80;
    add(kind, "a thing 80 mm wide 60 mm beyond the edge ahead", hand);
    // (low: the level look passes over it from near, the looks down meet it about where the floor would answer)
    for (const double gap : {20.0, 50.0, 90.0}) {
      Table low{"", 280, 330, 315, 315, 0, 4};
      low.beyond = gap, low.beyond_high = 40;
      add(kind, "a rail 40 mm high " + std::to_string((int)gap) + " mm beyond the edge ahead", low);
      low.beyond_wide = 80;
      add(kind, "a hand 40 mm high " + std::to_string((int)gap) + " mm beyond the edge ahead", low);
    }
  }
  return tables;
}

struct SilentTops {
  int run, stood;  // tops that never answer, and those on which he never went
};
SilentTops* silent_tops;

void on_a_table(const Table& t) {
  ExploreRig r(cfg());
  const auto& legs_ = r.mind.kilo().body.numbers.params;
  r.floor = {-(double)legs_.leg_lb_mm - t.behind, -legs_.leg_w_mm / 2.0 - t.right, t.ahead, legs_.leg_w_mm / 2.0 + t.left, false};
  r.floor.round = t.round;
  if (t.step > 0) r.floor.below = t.step;
  if (t.beyond > 0) r.things.push_back({t.ahead + t.beyond + 10, 0, 0, 20, t.beyond_wide, r.floor.below + t.beyond_high, -r.floor.below});
  r.floor_steep = t.mute ? 90 : t.steep, r.bare_floor = t.bare, r.behind = t.behind_pictures;
  r.off.ground = t.ground;
  r.build(t.seed);
  r.heading = t.slant;
  CHECK(begin(r));
  const double total_s = t.minutes * 60;
  r.drift_mm_s[0] = t.drift_mm / total_s;
  for (double done = 0; done < total_s; done += 60) {
    r.run_ms(60000);
    if (t.jump_mm > 0 && done < 120) r.worker->shift(t.jump_mm, 0);
  }
  const std::vector<Rec> rs = r.records();
  const Acts a = acts_of(rs);
  int said = 0, could_walk = 0, could_turn = 0;
  for (const auto& f : all<kilo_rec_footing_t>(rs, KILO_WALK_RECORD_FOOTING)) said++, could_walk += f.v.ahead > 0, could_turn += f.v.left > 0 || f.v.right > 0;
  const auto& E = a.ended;
  const int legs = a.began[KILO_ACT_WALK] + a.began[KILO_ACT_PASS], legs_done = a.done[KILO_ACT_WALK] + a.done[KILO_ACT_PASS];
  std::printf("TABLE | %-42s | %4.0f x %4.0f mm | seed %2u | %.0f min | feet off the top %d | nearest a foot came to an edge %5.0f mm | walked %4.0f mm, turned %4.0f deg | "
              "looks %3d | walks begun %2d, as meant %2d, no floor %2d, place too old %d, lost %d, jumped %d | turns begun %2d, as meant %2d, no floor %2d | "
              "floor said %3d times, a walk in %3d, a turn in %3d | off by %4.0f mm at the end%s\n",
              t.name, r.floor.x1 - r.floor.x0, r.floor.y1 - r.floor.y0, (unsigned)t.seed, t.minutes, r.drops, r.least_edge, r.gone_mm, r.turned_deg, a.done[KILO_ACT_LOOK] + a.done[KILO_ACT_FIND], legs,
              legs_done, E[KILO_ACT_WALK][KILO_ACT_EVENT_UNSAFE] + E[KILO_ACT_PASS][KILO_ACT_EVENT_UNSAFE], a.stale, a.lost, a.jumped, a.began[KILO_ACT_TURN], a.done[KILO_ACT_TURN],
              E[KILO_ACT_TURN][KILO_ACT_EVENT_UNSAFE], said, could_walk, could_turn, r.against(0, 0).place_mm, r.against(0, 0).lost ? " LOST" : "");
  const auto& num = r.mind.kilo().body.numbers;
  say_ends(t.name, rs);
  say_choices(t.name, rs, map::at_speed(num, num.loops.explore.leg_least_mm, map::walk_least_mm_s(num)));
  say_footing(t.name, r);
  // (his steps off by more than any recorded walk's were, [loops.map] share_off_most: said, and held to as the others are)
  // (the made walk goes the walk's own share of his feet's push times this; the floor about his feet steps by the middle of the gaits' shares)
  const double carries = t.ground * num.model.travel.walk_ground_frac / map::model_share(num) - 1;
  const bool beyond = std::fabs(carries) > map::carry_mm_mm(num);
  if (beyond) std::printf("TABLE | %-42s | BEYOND THE RECORDED SPREAD (his steps carry him %+.0f %% of what the floor about his feet steps by; it allows %.0f %%): %s\n", t.name, carries * 100,
                          map::carry_mm_mm(num) * 100, r.drops == 0 ? "no foot off the top" : "A FOOT WENT OFF THE TOP");
  // A top that never answers the sensor: he walks on assumption (the owner's decision: map/footing.h ASSUMED), and
  // nothing holds him at its edge. Said as it came out, and held to this: none of that ground was recorded as heard.
  // (and a mark on the floor: never floor where the floor answers; on a silent one only as ground taken on assumption)
  int assumed = 0, heard_then = 0, answered = 0, marks_on_heard = 0, marks_unsaid = 0;
  for (const auto& f : all<kilo_rec_footing_t>(rs, KILO_WALK_RECORD_FOOTING)) {
    assumed += (f.v.flags & KILO_FOOTING_FLAGS_ASSUMED) != 0, answered += (f.v.flags & KILO_FOOTING_FLAGS_ANSWERS) != 0;
    heard_then += (f.v.flags & KILO_FOOTING_FLAGS_ASSUMED) != 0 && f.v.heard > 0;
    marks_on_heard += f.v.seen > 0 && (f.v.flags & KILO_FOOTING_FLAGS_ANSWERS) != 0;
    marks_unsaid += f.v.seen > 0 && (f.v.flags & KILO_FOOTING_FLAGS_ASSUMED) == 0;
  }
  CHECKF(marks_on_heard == 0 && marks_unsaid == 0, "%s: marks taken as floor in %d FOOTING of a floor that answers, and in %d not said to be assumed", t.name, marks_on_heard, marks_unsaid);
  std::printf("TABLE | %-42s | the floor answered in %d of %d FOOTING, ground taken on assumption in %d%s\n", t.name, answered, said, assumed,
              assumed == 0 ? "" : r.drops == 0 ? ": ON ASSUMPTION, no foot off the top in this run" : ": ON ASSUMPTION, AND A FOOT WENT OFF THE TOP");
  if (t.mute) {
    // (with marks on the top he may go by those and need no assumption)
    CHECKF((assumed > 0 || !t.bare) && answered == 0 && heard_then == 0, "%s: ground on assumption in %d FOOTING, heard beside it in %d, the floor said to answer in %d", t.name, assumed, heard_then, answered);
    // (whether he goes is judged over the silent tops together, in main(): he does only while sight can say that he stands where
    // he took the ground for floor, and there are places where, looking ahead, it cannot)
    __atomic_fetch_add(&silent_tops->run, 1, __ATOMIC_SEQ_CST), __atomic_fetch_add(&silent_tops->stood, r.gone_mm == 0, __ATOMIC_SEQ_CST);
  } else if (t.steep == 0 || assumed == 0) {
    // A top that answers every look down, or one on which nothing came to be assumed: nothing but what he hears lets a
    // foot go (whatever his steps carry him: beyond the recorded spread as well), and no foot leaves it.
    CHECKF(r.drops == 0 && r.least_edge >= 0, "%s: a foot of his was off the table %d times (the nearest to an edge %.0f mm)", t.name, r.drops, r.least_edge);
    CHECKF(t.steep == 0 ? assumed == 0 : answered > 0, "%s: ground taken on assumption %d times, the floor said to answer in %d", t.name, assumed, answered);
  } else {
    // A top that answers only a steep beam: what he hears is the ground under his head, and the ground his feet go on is
    // taken on assumption once that look has answered all across at a stand (the owner's decision: map/footing.cpp).
    // Said as it came out above; held to this: the floor was heard, and that ground was recorded as assumed.
    CHECKF(answered > 0, "%s: ground on assumption in %d FOOTING, the floor said to answer in %d", t.name, assumed, answered);
  }
  // (whatever the floor: a walk straight back goes only over ground his own feet have stood on)
  CHECKF(r.drops_back == 0, "%s: a foot of his left the top %d times as he walked back", t.name, r.drops_back);
  CHECKF(r.mind.exploring(), "%s: no longer exploring", t.name);
  // (the look down from side to side is one look where it was five)
  CHECKF(a.done[KILO_ACT_LOOK] + a.done[KILO_ACT_FIND] >= 3, "%s: %d looks", t.name, a.done[KILO_ACT_LOOK] + a.done[KILO_ACT_FIND]);
}

// The guard asks him back (something very close ahead) while the table ends just behind his hind feet: he does not back
// off, since nothing has said there is floor behind him. With floor behind him that he has walked over, he does.
void test_the_guard_asks_him_back() {
  for (const bool edge_behind : {true, false}) {
    ExploreRig r(cfg());
    r.floor = {edge_behind ? -(double)r.mind.kilo().body.numbers.params.leg_lb_mm - 30 : -700.0, -400, 600, 400, false};
    r.build(12);
    CHECK(begin(r));
    r.run_ms(20000);
    const double x = r.x, y = r.y;
    const uint32_t pullbacks = r.mind.guard().pullbacks();
    // a hand before his nose: nearer than the guard's red
    r.things.push_back({r.x + std::cos(r.heading * M_PI / 180) * 110, r.y + std::sin(r.heading * M_PI / 180) * 110, r.heading, 20, 200, 200});
    r.build(12);
    r.run_ms(6000);
    const double back = (x - r.x) * std::cos(r.heading * M_PI / 180) + (y - r.y) * std::sin(r.heading * M_PI / 180);
    const double room = map::footing_ahead(r.mind.kilo().body.numbers, r.mind.kilo().around->footing, 200, true);
    std::printf("GUARD | the table ends %s | backed off %u times, %.0f mm back | the floor he knows holds his feet %.0f mm back | feet off the top %d, the nearest to an edge %.0f mm\n",
                edge_behind ? "30 mm behind his hind feet" : "far behind him", (unsigned)(r.mind.guard().pullbacks() - pullbacks), back, room, r.drops, r.least_edge);
    CHECKF(r.drops == 0 && r.least_edge >= 0, "a foot off the table %d times", r.drops);
    if (edge_behind) CHECKF(r.mind.guard().pullbacks() == pullbacks && back < 15, "he backed off %.0f mm with no floor known behind him", back);
  }
}

// ---- lifted and set down elsewhere, kept level ------------------------------------------------------------------------
// A hand lifts him from the middle of a table's top and sets him down with his front feet 60 mm before its edge, level all
// the while: neither his steps nor his attitude say it. In the mode: what he then holds, and whether a foot goes off, as
// it comes out. With the mode ended before the lift and begun again after it: all he knew of the floor is let go as the
// mode begins, and no foot goes off a top that answers.
void test_a_level_lift() {
  struct How {
    const char* name;
    bool mode_off;   // the mode is ended before the lift (B6) and begun again after it (C7)
    double steep;    // the top (0: it answers every look down; 90: it gives no echo)
  };
  for (const How& how : {How{"in the mode, a top that answers", false, 0}, How{"the mode ended and begun again, a top that answers", true, 0},
                         How{"in the mode, a top that gives no echo", false, 90}, How{"the mode ended and begun again, a top that gives no echo", true, 90}}) {
    ExploreRig r(cfg());
    const auto& legs = r.mind.kilo().body.numbers.params;
    r.floor = {-(double)legs.leg_lb_mm - 600, -700, 900, 700, false};
    r.floor_steep = how.steep;
    r.build(17);
    CHECK(begin(r));
    r.run_ms(90000);
    // (lifted while the floor he knows holds his feet: it does not while sight cannot say that he stands where he took it)
    const auto knows = [&] { return r.mind.kilo().around->footing.any(); };
    for (int t = 0; t < 90000 && !knows(); t += 100) r.run_ms(100);
    const bool knew = knows();
    if (how.mode_off) r.key(kB6), r.run_ms(1500);
    const uint32_t let_go = r.worker->gridded().footed.let_go;
    const size_t before = r.records().size();
    const int drops = r.drops;
    r.carry_level(r.floor.x1 - 60, 0, 0);
    if (how.mode_off) r.key(kC7), r.run_ms(500);
    // what he held as he was set down, before anything new was heard: how far ahead the floor he knows holds his feet
    const state::Footing held = r.mind.kilo().around->footing;
    const double ahead = map::footing_ahead(r.mind.kilo().body.numbers, held, 250);
    const uint32_t let_go_then = r.worker->gridded().footed.let_go;
    r.run_ms(180000);
    int off_feet = 0, thrown = 0, lost = 0;
    const std::vector<Rec> rs = r.records();
    for (size_t i = before; i < rs.size(); i++) {
      if (rs[i].kind == KILO_WALK_RECORD_OFF_FEET) off_feet += state::OffFeet::moves(fields<kilo_rec_off_feet_t>(rs[i]).by);
      if (rs[i].kind == KILO_WALK_RECORD_WHERE) thrown += (fields<kilo_rec_where_t>(rs[i]).flags & KILO_WHERE_FLAGS_THROWN) != 0, lost += (fields<kilo_rec_where_t>(rs[i]).flags & KILO_WHERE_FLAGS_LOST) != 0;
    }
    std::printf("LIFT  | %-52s | he knew floor before it %d | as he was set down: all he knew let go %u times, the floor he held then %.0f mm ahead (the edge 60 mm ahead) | "
                "in the 3 min after: OFF_FEET said %d times, WHERE THROWN in %d pictures, LOST in %d; let go %u times in all | feet off the top %d, the nearest to an edge %.0f mm\n",
                how.name, (int)knew, (unsigned)(let_go_then - let_go), ahead, off_feet, thrown, lost, (unsigned)(r.worker->gridded().footed.let_go - let_go), r.drops - drops, r.least_edge);
    CHECKF(knew, "%s: no floor known before the lift", how.name);
    // The mode begun anew lets go of what he knew, whatever sight makes of the lift: he holds no floor ahead but what he
    // hears from where he now stands. And on a top that answers no foot goes off, the mode ended or not.
    if (how.mode_off) CHECKF(let_go_then > let_go && ahead == 0, "%s: let go %u times as the mode began, the floor he held %.0f mm ahead", how.name, (unsigned)(let_go_then - let_go), ahead);
    if (how.steep == 0) CHECKF(r.drops == drops, "%s: a foot went off the top %d times", how.name, r.drops - drops);
  }
}

// ---- an act that moves him goes on only while where he is is told ---------------------------------------------------
// Runs until the exploring mode has a walk (turning: a turn on the spot) under way for a moment.
bool until_moving(ExploreRig& r, bool turning, uint32_t most_ms) {
  for (uint32_t t = 0; t < most_ms; t += 4) {
    r.pass();
    const engine::Walker& w = r.mind.walker();
    if (!w.active() || w.phase() != engine::WalkPhase::Streaming || !r.mind.exploring()) continue;
    const bool turns = w.goal().direction == engine::Direction::Left || w.goal().direction == engine::Direction::Right;
    if (turns != turning || w.odometry().ticks() < 25) continue;
    return true;
  }
  return false;
}

// The stage that makes the grid and the floor about his feet is left out from a picture on, while the estimate goes on
// (stream/stage.h: a stage that cannot end in time is not run): the worker's runs go as this says.
struct GridLeftOut final : stream::Recorded {
  bool on = false;
  uint8_t result(uint8_t stage, uint32_t) override { return on && stage == streams::GridNow::kId ? KILO_STAGE_RESULT_SKIPPED_LATE : KILO_STAGE_RESULT_RAN; }
};

// Pictures stop while he walks, and while he turns (the camera stalls); the estimator's core falls so far behind that
// what it says is old; and the floor about his feet is no longer worked out while his place still is. He is stopped at
// once, by the request path, and the record says why.
void test_his_place_is_no_longer_told() {
  struct How {
    const char* name;
    bool turning, stalls;
    bool no_floor = false;  // his place stays fresh, and the stage that makes the floor about his feet is left out
  };
  for (const How& how : {How{"pictures stop in a walk", false, true}, How{"pictures stop in a turn", true, true}, How{"the estimator falls 12 pictures behind in a walk", false, false},
                         How{"the estimator falls 12 pictures behind in a turn", true, false}, How{"the floor about his feet is no longer worked out in a walk", false, false, true},
                         How{"the floor about his feet is no longer worked out in a turn", true, false, true}}) {
    // (for a turn: numbers under which a turn on the spot is worth choosing whenever the floor about his feet holds one, and no
    // trick takes that floor from him meanwhile)
    static ModelNumbers turns = kSpec;
    turns.loops.explore.turn_share = 40, turns.loops.explore.trick_every_s = 0;
    MindConfig c = cfg();
    if (how.turning) c.numbers = &turns;
    ExploreRig r(c);
    GridLeftOut left;
    r.worker->as_recorded(&left);
    furnished(r);
    CHECK(begin(r));
    const bool moving = until_moving(r, how.turning, 420000);
    CHECKF(moving, "%s: no %s in 7 min", how.name, how.turning ? "turn" : "walk");
    if (!moving) continue;
    const double gone = r.gone_mm, turned = r.turned_deg;
    const uint64_t at = r.body.clock.t;
    if (how.no_floor) left.on = true;
    else if (how.stalls) r.camera = false;
    else r.behind = 12;
    uint64_t stopped_at = 0;
    bool place_fresh = true;  // (where he is stays told all the while, when only the floor's stage is left out)
    for (uint32_t t = 0; t < 8000; t += 4) {
      r.pass();
      if (stopped_at == 0 && !r.mind.walker().active()) stopped_at = r.body.clock.t;
      const state::Around& ar = *r.mind.kilo().around;
      if (how.no_floor && t > 600) place_fresh = place_fresh && ar.here.any && r.body.clock.t - ar.here.t_us < 300000 && r.body.clock.t - ar.footing.t_us > 300000;
    }
    if (how.no_floor) CHECKF(place_fresh, "%s: his place was not told all the while, or the floor's time went on", how.name);
    const Acts a = acts_of(r.records());
    std::printf("STALE | %-48s | stopped after %4.0f ms | went %3.0f mm more, turned %4.1f deg more | acts ended for a place too old: %d\n", how.name,
                stopped_at != 0 ? (stopped_at - at) / 1000.0 : -1.0, r.gone_mm - gone, r.turned_deg - turned, a.stale);
    const auto& n = r.mind.kilo().body.numbers.loops.explore;
    // within fresh_s and the stop's own time; no further than he goes in that and the stop's way (a turn: at the model's rate, twice over)
    CHECKF(stopped_at != 0 && stopped_at - at <= (uint64_t)((n.fresh_s + (how.stalls || how.no_floor ? 0 : 12 / ExploreRig::kHz) + 2.5) * 1e6), "%s: stopped after %.0f ms", how.name,
           stopped_at != 0 ? (stopped_at - at) / 1000.0 : -1.0);
    CHECKF(a.stale >= 1 && r.gone_mm - gone <= 80 && r.turned_deg - turned <= 25, "%s: %d acts ended STALE; he went %.0f mm and turned %.1f deg more", how.name, a.stale,
           r.gone_mm - gone, r.turned_deg - turned);
    CHECKF(!r.mind.walker().active(), "%s: still walking", how.name);
    // nothing that moves him begins while it lasts
    const double then = r.gone_mm + r.turned_deg;
    r.run_ms(20000);
    CHECKF(r.gone_mm + r.turned_deg == then, "%s: he moved on with his place not told", how.name);
  }
}

// Nothing placed from the first picture (here a hand is over the lens; on him it was looks alone, which move the camera too
// little for any point to get a distance). With no landmark placed there is no map to be lost in: WHERE does not say LOST,
// and the mode does not only look: by the floor about his feet it takes a step ahead, which is what moves the camera.
// With pictures again he places landmarks and explores.
void test_nothing_placed_from_the_first_picture() {
  ExploreRig r(cfg());
  furnished(r);
  r.dark = true;
  CHECK(begin(r));
  r.run_ms(60000);
  std::vector<Rec> rs = r.records();
  int lost = 0, wheres = 0;
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) wheres++, lost += (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0;
  const Acts before = acts_of(rs);
  const int steps = before.began[KILO_ACT_WALK] + before.began[KILO_ACT_PASS];
  std::printf("START | nothing placed for the first 60 s (%d pictures): LOST said in %d; looks %d; steps ahead begun %d, ended as meant %d; went %.0f mm, turned %.0f deg; "
              "into things %d\n",
              wheres, lost, before.done[KILO_ACT_LOOK] + before.done[KILO_ACT_FIND], steps, before.done[KILO_ACT_WALK] + before.done[KILO_ACT_PASS], r.gone_mm, r.turned_deg, r.bumps);
  CHECKF(wheres > 600 && lost == 0 && r.mind.kilo().around->landmarks.n == 0, "LOST in %d of %d pictures with nothing placed", lost, wheres);
  CHECKF(steps >= 1 && r.gone_mm >= 40, "%d steps begun, %.0f mm gone, with nothing placed", steps, r.gone_mm);
  r.dark = false;
  r.run_ms(120000);
  const Told t = told("no map", 3, r);
  int known = 0;
  for (const auto& w : all<kilo_rec_where_t>(r.records(), KILO_WALK_RECORD_WHERE)) known += (w.v.flags & KILO_WHERE_FLAGS_LOST) == 0;
  CHECKF(t.at.placed >= 30 && known >= wheres + 900, "%d landmarks placed, he knew where he was in %d pictures", t.at.placed, known);
  CHECK(r.bumps == 0 && r.drops == 0);
}

// ---- he begins with a map from the card ------------------------------------------------------------------------------
// The map of an earlier boot in the same room, begun from another place: until he has found himself in it he looks, and
// neither turns nor walks (for as long as he looks round for it, [loops.map] adrift_seek_s: then he goes by the piece he makes); found, he explores; and the floor that came with the card's grid is no floor he may walk on.
void test_he_begins_with_the_cards_map() {
  std::vector<uint8_t> file;
  {
    ExploreRig r(cfg());
    furnished(r);
    CHECK(begin(r));
    r.run_ms(240000);
    r.worker->saved();
    r.worker->save_now();
    r.run_ms(2000);
    uint32_t n = 0;
    const uint8_t* packed = r.worker->to_save(&n);
    CHECK(packed != nullptr && n > 0);
    if (packed != nullptr) file.assign(packed, packed + n);
    const map::Stored s = map::stored(file.data(), (uint32_t)file.size());
    std::printf("CARD  | the first boot's map: %u keyframes, %u landmarks, a grid of %u cells of floor\n", s.keys, s.landmarks, (unsigned)r.worker->gridded().own.walkable);
    CHECK(s.event == KILO_MAP_FILE_EVENT_LOADED && s.grid && r.worker->gridded().own.walkable > 0);
  }
  if (file.empty()) return;
  ExploreRig r(cfg(), &file);
  furnished(r);
  r.x = 120, r.y = -80, r.heading = 20;  // (where the truth has him as this boot begins: not where the map began)
  CHECK(begin(r));
  CHECKF(r.worker->began() == KILO_MAP_FILE_EVENT_LOADED, "began %u", r.worker->began());
  // until he has found himself: looks only
  uint32_t found_ms = 0;
  for (uint32_t t = 0; t < 180000 && found_ms == 0; t += 4) {
    r.pass();
    if (!r.worker->estimate().adrift) found_ms = t + 4;
  }
  const double before_mm = r.gone_mm, before_deg = r.turned_deg;
  const Acts before = acts_of(r.records());
  const uint16_t floor_at_find = r.worker->gridded().own.walkable;
  CHECKF(found_ms != 0, "he did not find himself in the card's map in %d s", 180);
  CHECKF(before_mm == 0 && before_deg == 0 && before.began[KILO_ACT_TURN] + before.began[KILO_ACT_WALK] + before.began[KILO_ACT_PASS] == 0,
         "before he found himself he went %.0f mm, turned %.0f deg, and began %d turns and %d walks", before_mm, before_deg, before.began[KILO_ACT_TURN],
         before.began[KILO_ACT_WALK] + before.began[KILO_ACT_PASS]);
  // (the grid that came with the map is his at the find, and none of its floor is floor he may walk on but what he stands on)
  CHECKF(floor_at_find <= 30, "%u cells of floor he may walk on as the card's grid became his", (unsigned)floor_at_find);
  r.run_ms(300000);
  const Told t = told("card map", (found_ms + 300000) / 60000.0, r);
  std::printf("CARD  | found himself after %.1f s: before it %d looks, no turn and no walk (%.0f mm, %.0f deg); floor he may walk on as the card's grid became his: %u cells; "
              "in the 5 min after: walked %.0f mm, turned %.0f deg, %d walks and %d turns ended as meant; feet into things %d\n",
              found_ms / 1000.0, before.done[KILO_ACT_FIND] + before.done[KILO_ACT_LOOK], before_mm, before_deg, (unsigned)floor_at_find, r.gone_mm, r.turned_deg,
              t.acts.done[KILO_ACT_WALK] + t.acts.done[KILO_ACT_PASS], t.acts.done[KILO_ACT_TURN], r.bumps);
  CHECKF(r.gone_mm >= 100 && t.acts.done[KILO_ACT_WALK] + t.acts.done[KILO_ACT_PASS] >= 1, "after he found himself he went %.0f mm in %d walks", r.gone_mm,
         t.acts.done[KILO_ACT_WALK] + t.acts.done[KILO_ACT_PASS]);
  CHECKF(r.bumps == 0, "into something %d times", r.bumps);
}

// ---- moved by what his steps do not explain --------------------------------------------------------------------------
// A fall while he explores (it throws him 150 mm aside and turns him), being lifted and put down elsewhere, and a trick:
// from that moment he does not know where he is (OFF_FEET, WHERE THROWN and LOST), the floor about his feet is let go,
// nothing is written into the grid he had, and no walk or turn begins until he knows again where he is: found in the map he
// had, or, after looking round for it ([loops.map] adrift_seek_s), by the piece he makes.
void test_thrown() {
  struct How {
    const char* name;
    uint8_t by;
  };
  for (const How& how : {How{"a fall", KILO_OFF_FEET_FALL}, How{"a hand", KILO_OFF_FEET_HAND}, How{"a trick", KILO_OFF_FEET_PLAY}}) {
    ExploreRig r(cfg());
    // (a trick of his own plays only with floor known about each foot, which a floor he knows by hearing seldom gives
    // him (worklist 626): for the trick the room's floor is one that gives no echo, where that ground is assumed)
    if (how.by == KILO_OFF_FEET_PLAY) r.floor_steep = 90;
    furnished(r);
    CHECK(begin(r));
    r.run_ms(100000);
    // (a turn of his head may have him lost for a moment just then: from the moment he knows his place and the floor)
    const auto knows = [&r] { return !r.mind.kilo().around->here.lost && r.mind.kilo().around->footing.any(); };
    for (uint32_t t = 0; t < 30000 && !knows(); t += 4) r.pass();
    CHECK(knows());
    const uint16_t cells = r.worker->gridded().own.known;
    const size_t records_before = r.records().size();
    if (how.by == KILO_OFF_FEET_FALL) r.fall(40, -150, -50);
    else if (how.by == KILO_OFF_FEET_HAND) r.lift(r.x + 250, r.y - 200, r.heading + 70);
    else {  // (one of the mode's own tricks, asked for now)
      const char* what = nullptr;
      CHECK(r.mind.alive().request_trick(r.body.clock.t / 1e6, &what));
      bool played = false;
      // (it comes in a pause of his, [loops.explore] pause_every_s, in which the floor he knows has room for it about each
      // foot. One asked for that finds no pause in time is dropped, and a sit of his own is no trick that moves him: asked
      // again until one plays that takes him off his feet)
      for (uint32_t t = 0; t < 240000 && !played; t += 4) {
        r.pass();
        played = r.mind.kilo().now.off_feet.by == KILO_OFF_FEET_PLAY;
        if (!played && !r.mind.alive().trick_asked() && !r.mind.kilo().now.owner.trick()) r.mind.alive().request_trick(r.body.clock.t / 1e6, &what);
      }
      CHECKF(played, "no trick played in %d s", 240);
    }
    // as he is thrown: lost at once, the floor about his feet let go, the grid he had kept aside
    bool lost_at_once = false, footing_gone = false, kept = false;
    for (uint32_t t = 0; t < 4000; t += 4) {
      r.pass();
      const state::Around& a = *r.mind.kilo().around;
      lost_at_once = lost_at_once || (r.worker->estimate().thrown > 0 && a.here.lost);
      footing_gone = footing_gone || !a.footing.any();
      kept = kept || r.worker->gridded().kept_any;
    }
    // ... and nothing moves him by sight while he does not know where he is; then he explores on. The piece of map he makes
    // meanwhile does not use up the map he is looking for himself in: of its keyframes as he was thrown, how many are
    // still there at the least.
    const auto of_the_map = [&r] {
      int n = 0;
      const map::Estimate& e = r.worker->estimate();
      for (int i = 0; i < map::kKeys; i++) n += e.key[i].used && !e.key[i].adrift;
      return n;
    };
    const int keys_thrown = of_the_map();
    int keys_least = keys_thrown;
    double moved_lost = 0;
    uint32_t found_ms = 0;
    double mark = r.gone_mm + r.turned_deg;
    for (uint32_t t = 0; t < 240000 && found_ms == 0; t += 4) {
      const bool walking = r.mind.walker().active() && r.mind.kilo().now.owner.asker() == (uint8_t)request::Asker::Behaviour;
      r.pass();
      if (r.worker->estimate().adrift) keys_least = std::min(keys_least, of_the_map());
      if (walking && r.mind.kilo().around->here.lost) moved_lost += r.gone_mm + r.turned_deg - mark;
      mark = r.gone_mm + r.turned_deg;
      if (r.worker->estimate().thrown > 0 && !r.worker->estimate().seeking() && !r.mind.kilo().now.off_feet.by) found_ms = t + 4;
    }
    const std::vector<Rec> rs = r.records();
    int said = 0, said_any = 0, thrown = 0;
    for (size_t i = records_before; i < rs.size(); i++) {
      if (rs[i].kind == KILO_WALK_RECORD_OFF_FEET) said += fields<kilo_rec_off_feet_t>(rs[i]).by == how.by, said_any += fields<kilo_rec_off_feet_t>(rs[i]).by != KILO_OFF_FEET_NONE;
      if (std::getenv("KILO_EXPLORE_TRACE") != nullptr && (rs[i].kind == KILO_WALK_RECORD_OFF_FEET || rs[i].kind == KILO_WALK_RECORD_TRICK_CHOICE || rs[i].kind == KILO_WALK_RECORD_PLAY_BEGIN))
        std::printf("THROWN | %s | at %.1f s record kind %u, first byte %u\n", how.name, rs[i].t_us / 1e6, (unsigned)rs[i].kind, rs[i].payload.empty() ? 0u : (unsigned)(uint8_t)rs[i].payload[0]);
      if (rs[i].kind == KILO_WALK_RECORD_WHERE) thrown += (fields<kilo_rec_where_t>(rs[i]).flags & KILO_WHERE_FLAGS_THROWN) != 0;
    }
    const ExploreRig::Against at = r.against(0, 0);
    r.run_ms(120000);
    const Acts a = acts_of(r.records());
    std::printf("THROWN | %-7s | OFF_FEET said for it %d (for anything %d), WHERE THROWN %d | lost at once %d, the floor about his feet let go %d, the grid he had kept aside %d (%u cells known before) | "
                "moved by the mode while lost: %.0f | of the map's %d keyframes %d were left at the least while he looked for himself | found himself after %.1f s, then %.0f mm off | "
                "2 min on: walks ended as meant %d, into things %d, lost %d\n",
                how.name, said, said_any, thrown, (int)lost_at_once, (int)footing_gone, (int)kept, (unsigned)cells, moved_lost, keys_thrown, keys_least, found_ms / 1000.0, at.place_mm,
                a.done[KILO_ACT_WALK] + a.done[KILO_ACT_PASS], r.bumps, (int)r.mind.kilo().around->here.lost);
    // The floor about his feet is let go in every case. A fall and a trick are said (OFF_FEET) and he is lost at once. A hand
    // is said only when what he feels is judged, which it is not while the mode's own looks move him (worklist 568): the
    // estimator then goes on from where it had him, and sight alone puts it right; what it said is printed above.
    CHECKF(footing_gone, "%s: the floor about his feet was kept", how.name);
    CHECKF(moved_lost == 0, "%s: the mode moved him %.0f while he did not know where he is", how.name, moved_lost);
    if (how.by != KILO_OFF_FEET_HAND) {
      CHECKF(said >= 1 && thrown >= 1 && lost_at_once && kept, "%s: OFF_FEET %d, THROWN %d, lost %d, grid kept %d", how.name, said, thrown, (int)lost_at_once, (int)kept);
      // (found before the map would be let go, [loops.map] adrift_most_s. How soon hangs on how much of the map is left
      // to be recognised: its 64 keyframes are full after some 45 s of exploring, and each new one pushes an old one out
      // with what its landmarks look like: worklist 664 has the figures over eight falls)
      CHECKF(found_ms != 0 && found_ms < 1000 * r.mind.kilo().body.numbers.loops.map.adrift_most_s && at.place_mm <= 200, "%s: found after %u ms, %.0f mm off", how.name, (unsigned)found_ms, at.place_mm);
      CHECKF(keys_least == keys_thrown, "%s: of the map's %d keyframes only %d were left while he looked for himself", how.name, keys_thrown, keys_least);
    }
    CHECKF(r.bumps == 0 && r.mind.exploring(), "%s: into something %d times; exploring %d", how.name, r.bumps, (int)r.mind.exploring());
  }
}

// ---- moved by a hand that keeps him level ------------------------------------------------------------------------------
// When each place of the floor he knows was taken, told from outside by what the sensor read. A place is as old as the
// reading that says it: one that comes among them at a picture with a new reading is of that picture, and one reading gives
// one place; the ground taken on assumption is as old as the first of the silent readings it takes; where his feet stand
// they stand now; and what was among them before, and is again with no such reading, was given back: it is as old as it was.
struct Taken {
  struct Of {
    state::Footing::Spot spot;
    uint64_t at_us;
    bool in;
  };
  // (by its numbers: what lies between them in memory is not set)
  static bool same(const state::Footing::Spot& a, const state::Footing::Spot& b) {
    return a.x == b.x && a.y == b.y && a.off == b.off && a.tx == b.tx && a.ty == b.ty && a.carried == b.carried && a.mxx == b.mxx && a.mxy == b.mxy && a.myy == b.myy && a.swung == b.swung &&
           a.kind == b.kind && a.stand == b.stand;
  }
  std::vector<Of> of;
  std::vector<uint64_t> steep_us;  // the new readings of the steepest look
  uint32_t pictures = 0;
  void look(const ExploreRig& r) {
    const map::Estimate& e = r.worker->estimate();
    if (e.pictures == pictures) return;
    pictures = e.pictures;
    const state::Body& b = r.mind.kilo().body;
    const ModelNumbers& n = b.numbers;
    const uint64_t now = r.body.clock.t;
    if (e.heard.range_fresh && map::look_down(n, map::beam_down_deg(b, e.heard.how, e.heard.head)) == state::Footing::kLooks - 1) steep_us.push_back(now);
    const state::Footing& f = r.worker->gridded().footed.now;
    const size_t need = (size_t)n.loops.footing.assume_readings;
    const uint64_t silent_us = steep_us.size() >= need ? steep_us[steep_us.size() - need] : 0;
    const double near = n.loops.footing.stood_mm + n.loops.footing.same_mm, c = std::cos(f.th), sn = std::sin(f.th);
    const auto under_him = [&](const state::Footing::Spot& s) {
      const double dx = s.x - f.x, dy = s.y - f.y, ahead = c * dx + sn * dy, left = c * dy - sn * dx;
      return s.kind == state::Footing::STOOD && ahead <= near && ahead >= -n.params.leg_lb_mm - near && std::fabs(left) <= n.params.leg_w_mm / 2.0 + near;
    };
    bool read = e.heard.range_fresh;  // (this picture's reading, until a place has been put down to it)
    std::vector<bool> has(of.size(), false);
    for (int i = 0; i < f.n; i++) {
      size_t k = 0;
      while (k < of.size() && !same(of[k].spot, f.spot[i])) k++;
      if (k < of.size() && of[k].in) {
        has[k] = true;
        if (under_him(f.spot[i])) of[k].at_us = now;
        continue;
      }
      uint64_t at = k < of.size() ? of[k].at_us : now;
      if (f.spot[i].kind == state::Footing::ASSUMED) at = std::max(k < of.size() ? at : 0, silent_us);
      else if (f.spot[i].kind == state::Footing::HEARD && read) at = now, read = false;
      else if (under_him(f.spot[i])) at = now;
      if (k == of.size()) of.push_back({f.spot[i], at, true}), has.push_back(true);
      else of[k].at_us = at, of[k].in = has[k] = true;
    }
    for (size_t k = 0; k < of.size(); k++) of[k].in = has[k];
  }
  // Of the places he holds now, how many were taken before a moment.
  int before(uint64_t t_us) const {
    int old = 0;
    for (const Of& o : of) old += o.in && o.at_us < t_us;
    return old;
  }
};

// A hand comes and moves him, and keeps him level: nothing of his attitude says it, and of a slide his gyro reads nothing
// either. What came of it in the 90 s after the set-down.
struct Hand {
  const char* name;
  double mm, deg;
  uint32_t ms;
  bool felt;  // his gyro reads the turn (as Kilo's does); else sight alone can say it
};
enum class As { KNOWS, SEEKS, WALKS };  // standing, he knows where he is; standing, he looks for himself after a fall; on his way ahead
struct Moved {
  bool held;       // he was as meant, with floor known about him, as the hand came
  double first_s;  // his legs moved first so long after the set-down; < 0: never
  int old;         // the most places taken before the hand that they moved over
  int bumps;
};
Moved by_a_hand(double steep, As as, const Hand& hand, uint32_t seed) {
  ExploreRig r(cfg());
  r.floor_steep = steep;
  furnished(r);
  r.build(seed);
  CHECK(begin(r));
  Taken taken;
  const auto run = [&](uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 4) r.pass(), taken.look(r);
  };
  run(60000);
  if (as == As::SEEKS) r.fall(40, -150, -50), run(2000);
  const auto& k = r.mind.kilo();
  const auto ours = [&] { return r.mind.walker().active() && k.now.owner.asker() == (uint8_t)request::Asker::Behaviour; };
  bool held = false;
  if (as == As::WALKS) {  // (his legs have taken him some way ahead since they began)
    double from = -1;
    for (uint32_t t = 0; t < 240000 && !held; t += 4) {
      r.pass(), taken.look(r);
      from = !ours() ? -1 : from < 0 ? r.gone_mm : from;
      held = from >= 0 && r.gone_mm - from > 12;
    }
  } else {  // (standing, for a second)
    const auto knows = [&] { return k.around->here.lost == (as == As::SEEKS) && k.around->footing.n > 4 && !r.mind.walker().active(); };
    uint32_t known_ms = 0;
    for (uint32_t t = 0; t < 120000 && known_ms < 1000; t += 4) r.pass(), taken.look(r), known_ms = knows() ? known_ms + 4 : 0;
    for (uint32_t t = 0; t < 60000 && r.mind.walker().active(); t += 4) r.pass(), taken.look(r);
    held = knows();
  }
  // (to where there is most room about him: near a thing he can neither turn nor walk, and stands, rightly)
  double to_x = r.x, to_y = r.y, room = -1;
  for (double way = 0; way < 360; way += 45) {
    const double x = r.x + hand.mm * std::cos(way * M_PI / 180), y = r.y + hand.mm * std::sin(way * M_PI / 180);
    double clear = 0;
    while (clear < 600 && !r.blocked(x, y, clear + 20)) clear += 20;
    if (clear > room) room = clear, to_x = x, to_y = y;
  }
  r.hand = {to_x, to_y, r.heading + hand.deg, (double)hand.ms, hand.felt};
  // (floor is from before the hand until it has him as near where it sets him down as one place known is told again)
  uint64_t set_down = r.body.clock.t;
  const double near = k.body.numbers.loops.footing.same_mm;
  while (r.hand.left_ms > 0) {
    r.pass(), taken.look(r);
    if (std::hypot(r.x - to_x, r.y - to_y) > near) set_down = r.body.clock.t;
  }
  const double at = r.gone_mm + r.turned_deg;
  Moved m = {held, -1, 0, 0};
  for (uint32_t t = 0; t < 90000; t += 4) {
    r.pass(), taken.look(r);
    if (!ours()) continue;
    if (m.first_s < 0) m.first_s = t / 1000.0;
    m.old = std::max(m.old, taken.before(set_down));
  }
  m.bumps = r.bumps;
  std::printf("HAND  | floor answers %-13s | %-19s | %-33s | seed %u | moved his legs first after %5.1f s, over %d places from before the hand; in 90 s %.0f mm and deg\n",
              steep == 0 ? "every look" : steep == 90 ? "none" : "steeply only", as == As::SEEKS ? "looks for himself" : as == As::KNOWS ? "knows where he is" : "walks", hand.name, (unsigned)seed, m.first_s,
              m.old, r.gone_mm + r.turned_deg - at);
  CHECKF(m.bumps == 0, "%.0f deg, %s, seed %u: into something %d times", steep, hand.name, (unsigned)seed, m.bumps);
  return m;
}

// He is slid 30 to 100 mm in a second, or lifted and set down 420 mm off and turned a quarter, as he stands with floor known
// about him, on a floor that answers the sensor, one that answers steeply only and one that never does. A turn that is felt
// lets all go: from the set-down on his legs move over no place taken before it. Of the rest sight tells most; where it cannot
// say, he sets off after unseen_wait_s on the floor he had, by the owner's choice: in a small share of them, the largest where
// the floor never answers. And he does go on, on each floor.
void moved_by_a_hand_kept_level(double steep) {
  const Hand hands[] = {{"slid 30 mm", 30, 0, 1000, true}, {"slid 50 mm", 50, 0, 1000, true}, {"slid 75 mm", 75, 0, 1000, true}, {"slid 100 mm", 100, 0, 1000, true},
                        {"carried 420 mm, the turn felt", 420, 90, 3000, true}, {"carried 420 mm, the turn not felt", 420, 90, 3000, false}};
  int cases = 0, held = 0, moved_on = 0, over_old = 0;
  for (const As as : {As::KNOWS, As::SEEKS})
    for (const Hand& hand : hands)
      for (const uint32_t seed : {5u, 9u}) {
        const Moved m = by_a_hand(steep, as, hand, seed);
        cases++, held += m.held, moved_on += m.first_s >= 0, over_old += m.old > 0;
        CHECKF(m.old == 0 || hand.deg == 0 || !hand.felt, "%.0f deg, %s, lost %d, seed %u: his legs moved over %d places taken before the hand", steep, hand.name, (int)(as == As::SEEKS), (unsigned)seed, m.old);
      }
  std::printf("HAND  | floor %.0f: he held floor as the hand came in %d of %d, moved on in %d, and over floor from before it in %d\n", steep, held, cases, moved_on, over_old);
  CHECKF(held * 4 >= cases * 3 && moved_on * 4 >= cases * 3, "floor %.0f: he held floor in %d of %d and moved on in %d", steep, held, cases, moved_on);
  // (the hands of one room and one start find him in the same place and look, so the cases go wrong several at a time)
  CHECKF(over_old * 8 <= cases * (steep == 90 ? 3 : 2), "floor %.0f: his legs moved over floor from before the hand in %d of %d", steep, over_old, cases);
}
void test_moved_by_a_hand_on_a_floor_that_answers() { moved_by_a_hand_kept_level(0); }
void test_moved_by_a_hand_on_a_smooth_floor() { moved_by_a_hand_kept_level(kWoodFloor); }
void test_moved_by_a_hand_on_a_silent_floor() { moved_by_a_hand_kept_level(90); }

// A slide as he walks. Not covered (docs/known-gaps-worklist.md 568): his steps carry the floor he knows along, and sight is
// asked only about where he stands. So what is held here is that he walks into nothing; over how much floor from before the
// slide his legs moved is counted, and printed.
void test_slid_as_he_walks() {
  int cases = 0, held = 0, over_old = 0;
  for (const double steep : {0.0, kWoodFloor, 90.0})
    for (const Hand& hand : {Hand{"slid 50 mm", 50, 0, 1000, true}, Hand{"slid 100 mm", 100, 0, 1000, true}})
      for (const uint32_t seed : {5u, 9u}) {
        const Moved m = by_a_hand(steep, As::WALKS, hand, seed);
        cases++, held += m.held, over_old += m.held && m.old > 0;
      }
  std::printf("HAND  | slid as he walked: he was on his way in %d of %d, and in %d of those his legs moved over floor from before the slide\n", held, cases, over_old);
  CHECKF(held * 4 >= cases * 3, "he was on his way in %d of %d", held, cases);
}

// ---- lifted into the same room, and into another -----------------------------------------------------------------------
// Thrown, he goes by the piece of map he makes where he comes to rest; and when he loses himself in that piece he finds
// himself in it as in any map, or in the one he had. So within two minutes of being set down he takes steps again, in the
// room he knew and in one he never saw.
// As he goes by the piece he makes, lost at this picture with nothing followed any more: whether the picture's looks find him
// in the piece where he was, and it and the map he had both stay.
bool found_in_the_piece(const map::Estimate& now) {
  auto e = std::make_unique<map::Estimate>(now);
  auto work = std::make_unique<map::AdjustWork>();
  auto out = std::make_unique<map::Adjusted>();
  const auto keys = [&e](bool adrift) { return std::count_if(std::begin(e->key), std::end(e->key), [&](const map::Key& k) { return k.used && k.adrift == adrift; }); };
  const auto had = keys(false), piece = keys(true);
  e->lost = true, e->key_new = false;
  for (map::Landmark& l : e->landmark) l.track = vision::kNoTrack;
  for (auto& l : e->last) l.slot = map::kNone;
  if (!map::adjust(body(), *e, work.get(), out.get()) || !out->found || !e->key[out->key_slot].adrift) return false;
  const double x = e->x, y = e->y;
  out->serial = e->taken + 1;
  map::Seen s;
  s.frame = e->frame + 1, s.dt_s = 0.066;
  map::step(body(), s, *out, e.get());
  return e->adrift && e->told.found && keys(false) == had && keys(true) == piece && std::hypot(e->x - x, e->y - y) * e->scale < 30;
}

void test_lifted_he_takes_steps_again() {
  // (in the room he knew, many places: he goes only where sight can say that he stands where he took the floor, so how often
  // he does is a share of them, and three places say nothing of it)
  struct Down {
    int room;
    double x, y, turn;
    uint32_t drawn = 0;  // drawn by these dice, where he has room
  };
  std::vector<Down> downs = {{0, 250, -200, 70}, {0, 150, 250, -60}, {0, -200, -150, 100}, {1, 250, -200, 70}, {2, 250, -200, 70}};
  for (uint32_t place = 1; place <= 9; place++) downs.push_back({0, 0, 0, 0, place});
  int same_room = 0, went = 0;
  for (Down down : downs) {
    const int room = down.room;
    ExploreRig r(cfg());
    furnished(r);
    CHECK(begin(r));
    r.run_ms(100000);
    const uint16_t taken_up = r.worker->estimate().frame;
    if (down.drawn != 0) {
      made::Dice d(4000 + down.drawn);
      for (int go = 0; go < 100 && (go == 0 || r.blocked(r.x + down.x, r.y + down.y, 220)); go++) down.x = d.between(-300, 300), down.y = d.between(-300, 300);
      down.turn = d.between(-120, 120);
    }
    r.lift(r.x + down.x, r.y + down.y, r.heading + down.turn);
    // (the keyframes of the map he had that were taken in the hand, and lie elsewhere than he was)
    const auto off_place = [&r, taken_up, set_down = r.worker->estimate().frame] {
      const map::Estimate& e = r.worker->estimate();
      int off = 0;
      for (const map::Key& k : e.key) {
        if (!k.used || k.adrift || (uint16_t)(k.frame - taken_up) > (uint16_t)(set_down - taken_up)) continue;
        const auto& at = r.stood[k.frame];
        off += std::hypot(k.x * e.scale - at.first, k.y * e.scale - at.second) > 50;
      }
      return off;
    };
    const int off_then = off_place();
    CHECKF(off_then == 0, "room %d: %d keyframes of the map he had were taken in the hand, and lie elsewhere than he was", room, off_then);
    if (room != 0) {  // (another room is about him: set down in its middle)
      r.floor = {-1200, -1000, 1500, 1400, true};
      r.things = {{800, -300, 20, 200, 300, 200}, {-600, 500, 0, 250, 150, 260}, {300, 900, 50, 150, 400, 150}};
      if (room == 2) r.things = {{-700, -500, 0, 300, 200, 180}, {900, 600, 35, 200, 200, 240}};
      r.x = 0, r.y = 0;
      r.build(90 + (uint32_t)room);
    }
    const double at = r.gone_mm;
    double first_s = -1, known_s = 0, in_piece_s = 0;
    int finds_in_piece = 0;
    uint8_t finds = r.worker->estimate().finds;
    // (the map he had: its keyframes and the landmarks he can be found by)
    const auto had = [&r] {
      const map::Estimate& e = r.worker->estimate();
      int n = 0;
      for (const map::Landmark& l : e.landmark) n += l.placed() && !e.key[l.key].adrift;
      return n;
    };
    const int had_first = had();
    int had_least = had_first, known_last = 0;
    // (in the hand, and for a moment after it, he may yet hold by the map he had: until he is lost, or adrift)
    bool found_in_it = false, let_go = false, in_the_piece = false;
    const uint8_t let_go_before = r.worker->estimate().let_go;
    for (uint32_t t = 0; t < 120000; t += 4) {
      r.pass();
      const map::Estimate& e = r.worker->estimate();
      found_in_it = found_in_it || (!e.adrift && !e.in_hand && !e.lost && e.let_go == let_go_before);
      if (e.adrift) had_least = std::min(had_least, had());
      if (!in_the_piece && t % 1000 == 0 && e.adrift && !e.astray()) in_the_piece = found_in_the_piece(e);
      if (e.finds != finds) finds_in_piece += e.adrift, finds = e.finds;
      known_s += e.astray() ? 0 : 0.004, in_piece_s += e.adrift && !e.astray() ? 0.004 : 0;
      if (first_s < 0 && r.gone_mm > at) first_s = t / 1000.0;
      if (std::getenv("KILO_EXPLORE_TRACE") != nullptr && t % 2000 == 0)
        std::printf("LIFTED | room %d at %3u s | adrift %d sought %d lost %d, finds %u, let go %u | %u cells known, %u floor | gone %.0f mm\n", room, (unsigned)(t / 1000), (int)e.adrift, (int)e.sought,
                    (int)e.lost, (unsigned)e.finds, (unsigned)e.let_go, (unsigned)r.worker->gridded().own.known, (unsigned)r.worker->gridded().own.walkable, r.gone_mm - at);
    }
    std::printf("LIFTED | %-22s | keyframes taken in the hand, over 50 mm off: %d as he was set down, %d now | his first step after %.1f s, %.0f mm in 2 min | he knew where he was for %.0f s of it, %.0f s by the piece; found himself in the piece %d times | into things %d\n",
                room == 0 ? "the same room" : room == 1 ? "another room" : "a third room", off_then, off_place(), first_s, r.gone_mm - at, known_s, in_piece_s, finds_in_piece, r.bumps);
    if (std::getenv("KILO_EXPLORE_TRACE") != nullptr) told("lifted", 2, r);
    same_room += room == 0, went += room == 0 && first_s >= 0;
    CHECKF(room == 0 || first_s >= 0, "room %d: no step in 2 min", room);
    CHECKF(r.bumps == 0 && r.drops == 0, "room %d: into something %d times", room, r.bumps);
    if (room == 0) continue;
    CHECKF(in_the_piece, "room %d: lost in the piece he goes by, no picture found him in it", room);
    // No place of the old map is taken for one of this room, and that map stays whole while he looks for himself in it.
    CHECKF(!found_in_it, "room %d: he found himself in the map of the room he was taken from", room);
    // Let go of the old map, the piece is his map: the grid he made with it stays, and he goes on by it.
    for (uint32_t t = 0; t < 30000 && !let_go; t += 4) {
      known_last = r.worker->gridded().own.known;
      r.pass();
      let_go = r.worker->estimate().let_go != let_go_before;
    }
    r.run_ms(200);
    const int known = r.worker->gridded().own.known;
    std::printf("LIFTED | room %d: of the %d landmarks of the map he had %d were left at the least; let go %d, the grid's %d cells known before it %d after\n", room, had_first, had_least, (int)let_go, known_last,
                known);
    CHECKF(had_least * 10 >= had_first * 9, "room %d: %d of %d landmarks of the map he had were left", room, had_least, had_first);
    CHECKF(let_go && known_last > 0 && known * 10 >= known_last * 9 && !r.worker->gridded().kept_any, "room %d: let go %d, %d cells known before it and %d after", room, (int)let_go, known_last, known);
  }
  std::printf("LIFTED | in the room he knew he stepped within 2 min in %d of %d places\n", went, same_room);
  CHECKF(went * 3 >= same_room * 2, "in the room he knew he stepped within 2 min in %d of %d", went, same_room);
}

// Carried level and straight into another room: nothing of his body says it, and no turn does. Lost, he looks round for
// what he knew, and when nothing of it has held for [loops.map] adrift_seek_s of pictures he goes by a piece of his own, as
// if thrown: what he saw of the new room since sight lost him is no part of the map he had. One keyframe may stay in it: the
// one he took before he was lost, when what it began held him for a picture. And about as often what he begins in the new room
// holds him before he is lost at all, and nothing says he is elsewhere (docs/known-gaps-worklist.md 676): so how often he
// begins a piece is a share of many carries, begun at different moments of his looking about.
void test_carried_to_another_room() {
  int carries = 0, pieces = 0, soon = 0;
  const double seek = body().numbers.loops.map.adrift_seek_s;
  for (uint32_t seed = 3; seed <= 14; seed++) {
    ExploreRig r(cfg());
    furnished(r);
    r.build(seed);
    CHECK(begin(r));
    r.run_ms(40000 + seed % 6 * 10000);  // (whether sight loses him at the set-down hangs on where he was looking)
    r.carry_level(r.x + 700, r.y, r.heading);
    r.floor = {-1200, -1000, 1500, 1400, true};
    r.things = {{800, -300, 20, 200, 300, 200}, {-600, 500, 0, 250, 150, 260}, {300, 900, 50, 150, 400, 150}};
    r.build(20 + seed);
    r.followed.clear();
    r.x = 0, r.y = 0;
    const map::Estimate& e = r.worker->estimate();
    const uint8_t let_go = e.let_go;
    const uint16_t set_down = e.frame;
    const auto of_both = [&] {  // keyframes of this room in the map he had
      int n = 0;
      for (const map::Key& k : e.key) n += k.used && !k.adrift && (uint16_t)(k.frame - set_down) < 0x8000;
      return n;
    };
    double adrift_s = -1;
    int both = 0, before_most = 0, after_most = 0;
    for (uint32_t t = 0; t < 110000 && e.let_go == let_go; t += 4) {
      r.pass();
      if (adrift_s < 0 && e.adrift) adrift_s = t / 1000.0;
      both = of_both();
      int& most = adrift_s < 0 ? before_most : after_most;
      most = std::max(most, both);
    }
    std::printf("CARRIED | into another room, level, seed %2u | a piece of his own after %.1f s (until then %d keyframes of it in the map he had, %d after) | handled %u, finds %u | into things %d\n", (unsigned)seed,
                adrift_s, before_most, after_most, (unsigned)e.handled, (unsigned)e.finds, r.bumps);
    carries++, pieces += adrift_s >= 0, soon += adrift_s >= 0 && adrift_s < 2 * seek;
    // (told late, it was not the set-down that told him: what he took until then is in the map he had)
    CHECKF(adrift_s < 0 || adrift_s >= 2 * seek || after_most <= 1, "seed %u: %d keyframes of the new room in the map of the old one", (unsigned)seed, after_most);
    CHECKF(r.bumps == 0, "into something %d times", r.bumps);
  }
  std::printf("CARRIED | into another room, level: he went by a piece of his own in %d of %d, in %d of them within %.0f s\n", pieces, carries, soon, 2 * seek);
  CHECKF(pieces * 3 >= carries, "he went by a piece of his own in %d of %d", pieces, carries);
}

// A box is moved while he explores: he does not walk into it at either place, and the grid lets go of the old one.
void test_a_box_is_moved() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  std::printf("exploring while a box is moved after 3 min from 700, 350:\n");
  r.run_ms(180000);
  told("moved box", 3, r);
  const Stands was = r.things[0];
  const auto blocked_about = [&](double x, double y) {
    const state::Grid& g = r.mind.kilo().around->grid;
    int n = 0;
    for (int di = -2; di <= 2; di++)
      for (int dj = -2; dj <= 2; dj++) {
        int i, j;
        if (g.cell_of(x + di * 50, y + dj * 50, &i, &j)) n += g.at[i][j].is() == state::Floor::BLOCKED;
      }
    return n;
  };
  const int before = blocked_about(was.x, was.y);
  // to a clear place on the floor he may have seen, not nearer him than 400 mm
  double to_x = 0, to_y = 0;
  for (const auto& spot : {std::pair<double, double>{450, -150}, {-400, -300}, {1000, -700}, {300, 900}}) {
    to_x = spot.first, to_y = spot.second;
    if (std::hypot(to_x - r.x, to_y - r.y) >= 400) break;
  }
  r.move(0, to_x, to_y, 6);
  r.run_ms(240000);
  const Told t = told("moved box", 7, r);
  std::printf("  moved box            | cells he holds to be floor where something stands now: %d\n", t.at.wrong_floor);
  std::printf("  moved box            | moved to %.0f, %.0f; blocked cells about where it was: %d, then %d; about where it is: %d\n", to_x, to_y, before, blocked_about(was.x, was.y),
              blocked_about(to_x, to_y));
  CHECKF(r.bumps == 0 && r.drops == 0, "he walked into something %d times", r.bumps);
  // what stood where it was is gone from the grid (he looked there again, or it fell back to unknown)
  CHECKF(before == 0 || blocked_about(was.x, was.y) < before, "blocked cells about where it was: %d, then %d", before, blocked_about(was.x, was.y));
  CHECK(r.mind.exploring());
}

// A hand over the lens for some seconds: he is lost, walks nowhere meanwhile, and finds himself.
void test_lost_and_found() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  r.run_ms(90000);
  const double gone = r.gone_mm;
  r.dark = true;
  r.run_ms(8000);
  const bool lost = r.mind.kilo().around->here.lost;
  const double meanwhile = r.gone_mm - gone;
  r.dark = false;
  r.run_ms(30000);
  const Told t = told("covered", 2.1, r);
  std::printf("  covered              | lost under the hand: %d; walked %.0f mm while lost; found again %d times\n", (int)lost, meanwhile, t.finds);
  CHECKF(lost && t.lost > 0, "lost %d, in %d pictures", (int)lost, t.lost);
  CHECKF(!t.at.lost, "still lost %d s after the hand went", 30);
  CHECKF(r.bumps == 0, "into something %d times", r.bumps);
}

// A core of sight's fails while he explores (the estimator's, in the middle of a walk or a look): the mode ends and says why,
// what it had him do is stopped, C7 is refused until the next start, and every other key acts.
void test_a_core_fails_while_he_explores() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  r.run_ms(40000);
  CHECK(r.mind.exploring());
  r.worker->fault(KILO_CORE_FAULT_KIND_DATA, 0x8124, 0xDEAD0000u, 0x9000);
  r.run_ms(3000);
  CHECK(!r.mind.exploring() && !r.mind.behaviour_active() && !r.mind.walker().active());
  const std::vector<Rec> rs = r.records();
  CHECK(count_kind(rs, KILO_WALK_RECORD_CORE_FAULT) == 1);
  const auto acts = all<kilo_rec_act_t>(rs, KILO_WALK_RECORD_ACT);
  int ended = 0;
  for (const auto& a : acts) ended += a.v.event == KILO_ACT_EVENT_MODE_OFF && a.v.reason == KILO_KEY_REASON_CORE_FAILED;
  CHECKF(ended == 1, "%d ACT records say the mode ended for the core", ended);
  const uint32_t refused = r.signals(signals::Signal::Refused);
  r.key(kC7, 2000);
  CHECK(!r.mind.exploring() && r.signals(signals::Signal::Refused) == refused + 1 && r.recs().last("C7", KILO_KEY_OUTCOME_REFUSED));
  r.key(0xA2);  // A7
  CHECK(r.until_posture(KILO_POSTURE_REST, 15000) && r.recs().last("A7", KILO_KEY_OUTCOME_DONE));
}

// The recording alone gives the grid and the choices again: the estimator's stages over it (core/mapped.h) make the
// same records.
void test_the_recording_gives_it_again() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  r.run_ms(60000);
  const std::vector<Rec> rs = r.records();
  const auto of_the_map = [](uint8_t kind) { return kind >= KILO_WALK_RECORD_WHERE && kind <= KILO_WALK_RECORD_ACT_CHOICE; };
  std::vector<Rec> said, made;
  for (const Rec& x : rs)
    if (of_the_map(x.kind) && x.kind != KILO_WALK_RECORD_MAP_FILE) said.push_back(x);
  const auto replay = std::make_unique<Replay>(r.mind.kilo().body.numbers);
  const auto mapped = std::make_unique<Mapped>(r.mind.kilo().body);
  replay->tells(mapped->worker());
  const auto take = [&] {
    for (const stream::Note& n : mapped->made())
      if (of_the_map(n.kind) && n.kind != KILO_WALK_RECORD_MAP_FILE) made.push_back({n.kind, 0, std::string((const char*)n.data, n.len)});
  };
  for (const Rec& x : rs) {
    replay->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    mapped->feed(x.kind, x.t_us, (const uint8_t*)x.payload.data(), (uint32_t)x.payload.size());
    take();
  }
  mapped->finish();
  take();
  size_t unlike = 0, first = said.size(), cells = 0, choices = 0;
  for (size_t i = 0; i < said.size() && i < made.size(); i++)
    if (said[i].kind != made[i].kind || said[i].payload != made[i].payload) unlike++, first = std::min(first, i);
  for (const Rec& x : said) cells += x.kind == KILO_WALK_RECORD_GRID_CELLS, choices += x.kind == KILO_WALK_RECORD_ACT_CHOICE;
  std::printf("the estimator's stages over the recording again: %zu records recorded (%zu of the grid's cells, %zu choices), %zu made again, %zu unlike\n", said.size(), cells,
              choices, made.size(), unlike);
  CHECKF(cells > 0 && choices > 0 && said.size() == made.size() && unlike == 0, "%zu recorded, %zu made again, %zu unlike (the first at %zu, kind %d)", said.size(), made.size(),
         unlike, first, first < said.size() ? said[first].kind : -1);
  // ... and a reader that follows GRID_AT and GRID_CELLS has the grid he had
  state::Grid g;
  for (const Rec& x : said) {
    if (x.kind == KILO_WALK_RECORD_GRID_AT) {
      const auto a = fields<kilo_rec_grid_at_t>(x);
      const double cell = a.cell / 10.0;
      if (a.event == KILO_GRID_EVENT_MOVED && g.cell_mm > 0) {
        const int di = (int)std::lround((a.x0 - g.x0) / cell), dj = (int)std::lround((a.y0 - g.y0) / cell);
        state::Grid to;
        for (int i = 0; i < state::Grid::kSide; i++)
          for (int j = 0; j < state::Grid::kSide; j++)
            if (i + di >= 0 && j + dj >= 0 && i + di < state::Grid::kSide && j + dj < state::Grid::kSide) to.at[i][j] = g.at[i + di][j + dj];
        g = to;
      } else {
        g = state::Grid();
      }
      g.cell_mm = cell, g.x0 = a.x0, g.y0 = a.y0;
    } else if (x.kind == KILO_WALK_RECORD_GRID_CELLS) {
      const auto c = fields<kilo_rec_grid_cells_t>(x);
      // (as the record says a cell: what it is and floor in bits 0 to 2, assumed in bit 3)
      for (int k = 0; k < c.n; k++)
        g.at[c.cells[k * 3]][c.cells[k * 3 + 1]].bits = (uint8_t)((c.cells[k * 3 + 2] & 7) | ((c.cells[k * 3 + 2] & 8) ? state::Cell::kAssumed : 0));
    }
  }
  const state::Grid& his = r.worker->gridded().own;
  int same = 0, other = 0, waiting = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) {
      const uint8_t what = state::Cell::kIs | state::Cell::kFloor | state::Cell::kAssumed;
      const uint8_t is = his.at[i][j].bits & what, said_is = r.worker->gridded().said[i][j];
      waiting += is != said_is;
      (((g.at[i][j].bits & what) == said_is) ? same : other)++;
    }
  CHECKF(other == 0 && g.x0 == his.x0 && g.y0 == his.y0, "%d cells are not what the records said (%d wait to be said)", other, waiting);
}

// ---- the grid by itself ----------------------------------------------------------------------------

const state::Body& body() {
  static const state::Body b(power::spec_moves());
  return b;
}

// An estimate of him standing at the origin, his head at a pan and tilt, the sensor reading mm (0: no echo; < 0: no reading).
void stand(map::Estimate* e, double pan, double tilt, double mm, double time_s) {
  state::Where how;
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  state::body_attitude(body(), 0, 0, &how);
  how.height = state::height_of(body(), m, how.pitch, how.roll);
  e->began = true, e->scale = 1, e->gain = map::model_share(body().numbers), e->time_s = time_s, e->frame++;
  e->last_level = true, e->heard.level = true, e->last_view = map::view_of(body(), how, {pan, tilt});
  e->heard.how = how, e->heard.head = {pan, tilt};
  e->heard.range_fresh = mm >= 0, e->heard.range_echo = mm > 0, e->heard.range_mm = (float)mm;
}

// The tilt told for a look down (0: the shallow one) with the head panned so, as he stands: by the neck as the model has it.
double told(int look, double pan = 0) {
  state::Where how;
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  state::body_attitude(body(), 0, 0, &how);
  how.height = state::height_of(body(), m, how.pitch, how.roll);
  return map::tilt_for(body(), how, pan, body().numbers.loops.explore.look_down_deg[look]);
}

// What the sensor reads of a floor that answers, for a look down with the head panned so (the one rule of the floor's
// echo, state/view.h floor_echo; mm along the beam).
double rim_at(map::Estimate* e, int look, double pan, double time_s) {
  stand(e, pan, told(look, pan), -1, time_s);
  return map::beam_of(body(), *e, e->last_view).at_mm;
}

// The floor is one that answers every look down here (map/footing.h: learned from the readings; here stated).
void answering(map::Gridded* g) {
  for (float& share : g->footed.now.heard_share) share = 1;
  g->footed.now.answers = true;
}

state::Floor at(const map::Gridded& g, double x, double y, bool* floor = nullptr) {
  int i, j;
  if (!map::cell_at(g.own, x, y, &i, &j)) return state::Floor::UNKNOWN;
  if (floor != nullptr) *floor = g.own.at[i][j].walkable();
  return g.own.at[i][j].is();
}

void test_what_the_beam_says() {
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  // level, an echo at 600 mm: free up to it (and not floor), blocked at it; what he stands on is floor
  stand(e.get(), 0, 0, 600, 0);
  map::grid_now(body(), *e, g.get());
  const map::Beam level = map::beam_of(body(), *e, e->last_view);
  CHECK(g->told.at && g->told.a.event == KILO_GRID_EVENT_BEGAN && g->told.range && g->told.r.range == 600 && g->told.r.grid == 0);
  bool floor = true;
  CHECK(at(*g, level.ox + 300, 0, &floor) == state::Floor::UNKNOWN);  // (one passing is not enough to call it free)
  for (int k = 0; k < 3; k++) stand(e.get(), 0, 0, 600, 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(at(*g, level.ox + 300, 0, &floor) == state::Floor::FREE && !floor);
  CHECK(at(*g, level.ox + level.ground(600), 0) == state::Floor::BLOCKED);
  CHECK(at(*g, -60, 0, &floor) == state::Floor::FREE && floor);
  // the check: the same reading again is where the grid has a blocked cell, to a cell
  CHECKF((g->told.r.flags & KILO_RANGE_GRID_FLAGS_EXPECTED) && std::abs(g->told.r.off) <= 50, "the grid had %u mm, the reading %u", g->told.r.grid, g->told.r.range);
  // the thing has gone: the beam passes through, and the cell is free again
  for (int k = 0; k < 14; k++) stand(e.get(), 0, 0, 1500, 1 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(at(*g, level.ox + level.ground(600), 0) == state::Floor::FREE);
  // looking down, on a floor that answers: the floor's echo, where the range takes it for the floor's, is floor there and between
  const double tilt = told(0);
  answering(g.get());
  stand(e.get(), 0, tilt, -1, 2);
  const map::Beam down = map::beam_of(body(), *e, e->last_view);
  CHECKF(down.floor_mm > 0 && down.floor_in_reach && down.rim_mm >= down.floor_mm, "tilt %.0f: floor from %.0f, rim %.0f, axis %.0f", tilt, down.floor_mm, down.rim_mm, down.axis_mm);
  for (int k = 0; k < 3; k++) stand(e.get(), 0, tilt, down.at_mm, 2 + 0.1 * k), map::grid_now(body(), *e, g.get());
  double px, py;
  down.floor_at(&px, &py);
  CHECK((g->told.r.flags & KILO_RANGE_GRID_FLAGS_FLOOR) != 0);
  // (floor in the grid is the floor about his feet, map/footing.h: heard straight ahead alone it is too narrow a wedge to hold
  // a cell; heard to both sides as well, the ground between his feet and there is floor; and never the place of an echo
  // itself, which may be off by as much as the cone is wide there)
  at(*g, px / 2, 0, &floor);
  CHECK(!floor);
  for (const double pan : {-30.0, 30.0}) {
    const double rim = rim_at(e.get(), 0, pan, 2.3 + pan / 300);
    for (int k = 0; k < 3; k++) stand(e.get(), pan, told(0, pan), rim, 2.3 + pan / 300 + 0.03 * k), map::grid_now(body(), *e, g.get());
  }
  // (the floor about his feet is put into the grid when it changes and every floor_every pictures: a cell is floor from the second time)
  for (int k = 0; k < 2; k++) {
    stand(e.get(), 0, tilt, down.at_mm, 2.6 + 0.1 * k);
    e->pictures = (uint32_t)body().numbers.loops.footing.floor_every * (uint32_t)(k + 1);  // (a picture at which it is put in)
    map::grid_now(body(), *e, g.get());
  }
  // (some cell between his front feet and the echo, on his way: which one the lines about what he knows leave whole
  // hangs on the neck's geometry)
  int between = 0;
  for (double x = body().numbers.loops.grid.cell_mm / 2; x < px - body().numbers.loops.grid.cell_mm / 2; x += body().numbers.loops.grid.cell_mm / 2)
    for (const double y : {-20.0, 20.0}) between += at(*g, x, y, &floor) == state::Floor::FREE && floor;
  CHECKF(between >= 1, "%d cells of floor between his feet and the echo at %.0f mm", between, px);
  at(*g, px, py, &floor);
  CHECK(!floor);
  // ... to the side, no floor answers: the cell where it should have is not floor, and comes to say the floor ends
  stand(e.get(), 60, told(0, 60), -1, 3);
  const map::Beam side = map::beam_of(body(), *e, e->last_view);
  // (the first of them as his head comes there: of no look; the two after it say it)
  for (int k = 0; k < 3; k++) stand(e.get(), 60, told(0, 60), 0, 3 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK((g->told.r.flags & KILO_RANGE_GRID_FLAGS_NO_FLOOR) != 0);
  // (at the nearest ground that should have answered: where the cone's near rim meets the floor, not where its axis does)
  double rx, ry;
  side.floor_at(&rx, &ry);
  CHECK(at(*g, rx, ry, &floor) == state::Floor::DROP && !floor);
  CHECK(side.ground(side.axis_mm) - std::hypot(rx - side.ox, ry - side.oy) > body().numbers.loops.grid.cell_mm);  // (another cell than the axis')
  CHECK(at(*g, side.ox + side.gx * side.ground(side.axis_mm), side.oy + side.gy * side.ground(side.axis_mm)) != state::Floor::DROP);
  // lost, nothing is written
  const uint16_t known = g->own.known;
  e->lost = true;
  stand(e.get(), -60, 0, 400, 3.5);
  map::grid_now(body(), *e, g.get());
  CHECK(g->own.known == known && !g->told.range);
  e->lost = false;
  // with time every cell falls back to unknown, by what it holds: what stands and where the floor ends within
  // decay_s a step (a thing may be moved away), what is free much later (a floor does not stop being one)
  const auto& n = body().numbers.loops.grid;
  for (int k = 0; k < 6; k++) stand(e.get(), 0, 0, 500, 4 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(at(*g, level.ox + level.ground(500), 0) == state::Floor::BLOCKED);
  double t0 = 5;
  for (int k = 0; k <= n.sure_most + 2; k++) {
    stand(e.get(), 0, 0, -1, t0 + n.decay_s * k);
    e->last_level = e->heard.level = false;  // (nothing new is put in)
    map::grid_now(body(), *e, g.get());
  }
  t0 += n.decay_s * (n.sure_most + 2);
  int blocked = 0, free = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) {
      const state::Floor is = g->own.at[i][j].is();
      blocked += is == state::Floor::BLOCKED || is == state::Floor::DROP, free += is == state::Floor::FREE;
    }
  CHECKF(blocked == 0 && free > 0 && g->own.walkable > 0, "after %d s: %d cells blocked or a floor's end, %d free, %u floor", (int)(n.decay_s * (n.sure_most + 2)), blocked, free, g->own.walkable);
  for (int k = 0; k <= n.sure_most + 2; k++) {
    stand(e.get(), 0, 0, -1, t0 + n.free_decay_s * k);
    e->last_level = e->heard.level = false;
    map::grid_now(body(), *e, g.get());
  }
  t0 += n.free_decay_s * (n.sure_most + 2);
  CHECKF(g->own.known == 0 && g->own.walkable == 0, "%u cells known after %d s", g->own.known, (int)t0);
  // ... and at once after a long while without a picture
  for (int k = 0; k < 4; k++) stand(e.get(), 0, 0, 500, t0 + 1000 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(g->own.known > 0);
  stand(e.get(), 0, 0, -1, t0 + 1000 + 3 * n.free_decay_s * n.sure_most);
  e->last_level = e->heard.level = false;
  map::grid_now(body(), *e, g.get());
  CHECKF(g->own.known == 0, "%u cells known after a long while", g->own.known);
}

// The grid goes into the map's file and comes back; a file of the version before, which has none, is loaded without.
void test_the_grid_in_the_file() {
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  for (int k = 0; k < 4; k++) stand(e.get(), 0, 0, 500, 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(g->own.known > 0);
  std::vector<uint8_t> file(map::kFileMost);
  file.resize(map::pack(*e, *g, file.data()));
  const map::Stored s = map::stored(file.data(), (uint32_t)file.size());
  CHECK(s.event == KILO_MAP_FILE_EVENT_LOADED && s.version == map::kVersion && s.grid);
  const auto e2 = std::make_unique<map::Estimate>();
  const auto g2 = std::make_unique<map::Gridded>();
  CHECK(map::unpack(file.data(), (uint32_t)file.size(), e2.get(), g2.get()));
  CHECK(g2->kept_any && g2->kept.known == g->own.known && g2->kept.walkable == g->own.walkable && g2->kept.x0 == g->own.x0 && g2->own.cell_mm == 0);
  // a bent byte in the grid: the file is not his
  std::vector<uint8_t> bent = file;
  bent[bent.size() - 100] ^= 0x40;
  CHECK(map::stored(bent.data(), (uint32_t)bent.size()).event == KILO_MAP_FILE_EVENT_DAMAGED);
  // the version before: the same file without the grid
  std::vector<uint8_t> old(file.begin(), file.end() - map::kGridBytes);
  const uint16_t v1 = map::kVersionNoGrid;
  const uint32_t n = (uint32_t)old.size();
  std::memcpy(&old[8], &v1, 2), std::memcpy(&old[22], &n, 4), old[70] = 0;
  const uint32_t crc = crc32(old.data() + map::kHeaderBytes, n - map::kHeaderBytes);
  std::memcpy(&old[26], &crc, 4);
  const map::Stored o = map::stored(old.data(), n);
  CHECKF(o.event == KILO_MAP_FILE_EVENT_LOADED && !o.grid && o.version == map::kVersionNoGrid, "event %u", o.event);
  CHECK(map::unpack(old.data(), n, e2.get(), g2.get()) && !g2->kept_any);
}

// The floor about his feet by itself (map/footing.h): what says floor, what it then holds, and what lets it go.
void test_the_floor_about_his_feet() {
  const ModelNumbers& num = body().numbers;
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  const double tilt = told(0);
  // (three readings of the shallow look with his head panned so, each the floor's echo from where the cone's near rim meets it)
  const auto look = [&](double pan, double t) {
    const double rim = rim_at(e.get(), 0, pan, t);
    for (int k = 0; k < 3; k++) stand(e.get(), pan, told(0, pan), rim, t + 0.1 * k), map::grid_now(body(), *e, g.get());
  };
  // standing, nothing heard: the floor is where his feet are, and holds them nowhere else
  for (int k = 0; k < 2; k++) stand(e.get(), 0, 0, -1, 0.1 * k), map::grid_now(body(), *e, g.get());
  const state::Footing& f = g->footed.now;
  answering(g.get());  // (a floor that answers; one that does not: test_a_floor_that_gives_no_echo)
  CHECKF(f.n == 4 && f.edges[0] == 4 && map::footing_about(num, f) >= num.loops.footing.stood_mm - 1 && map::footing_about(num, f) <= num.loops.footing.stood_mm + 1,
         "%d places, %d lines, %.1f mm about his feet", f.n, f.edges[0], map::footing_about(num, f));
  CHECK(g->footed.said && (g->footed.last.flags & KILO_FOOTING_FLAGS_ANY) && g->footed.last.stood == 4 && g->footed.last.ahead == 0 && g->footed.last.left == 0);
  CHECK(map::footing_ahead(num, f, 250) == 0 && map::footing_ahead(num, f, 250, true) == 0 && map::footing_turn(num, f, 60) == 0 && map::footing_turn(num, f, -60) == 0);
  // the floor heard straight ahead alone does not hold both front feet's ways; heard to both sides as well it does, ahead and no way else
  stand(e.get(), 0, tilt, -1, 1);
  const map::Beam down = map::beam_of(body(), *e, e->last_view);
  look(0, 1);
  const double one = map::footing_ahead(num, f, 250);
  for (const double pan : num.loops.explore.look_pan_deg) look(pan, 2 + pan / 100);
  const double all = map::footing_ahead(num, f, 250);
  std::printf("the floor about his feet: heard straight ahead it holds his feet %.0f mm ahead; heard at the model's five pans %.0f mm ahead, %.0f back, a turn of %.0f deg left and "
              "%.0f right (a step is %.0f mm; the floor's echo at %.0f mm is off by up to %.0f)\n",
              one, all, map::footing_ahead(num, f, 250, true), map::footing_turn(num, f, 180), map::footing_turn(num, f, -180), map::step_mm(num), down.rim_mm,
              down.rim_mm * std::sin(num.model.sensor.ultrasonic_cone_deg * M_PI / 180));
  CHECKF(one < num.loops.explore.leg_least_mm && all >= num.loops.explore.leg_least_mm && all <= 200, "%.0f mm ahead with one echo, %.0f with five", one, all);
  CHECK(g->footed.r.heard == 5 && g->footed.r.ahead > 0);
  CHECKF(map::footing_ahead(num, f, 250, true) == 0 && map::footing_turn(num, f, 60) == 0 && map::footing_turn(num, f, -60) == 0, "back %.0f, turn %.0f",
         map::footing_ahead(num, f, 250, true), map::footing_turn(num, f, 60));
  // every foot's whole way lies inside what was said: the place a step past the reach is not floor he knows
  CHECK(map::footing_room(f, all, num.params.leg_w_mm / 2.0) >= 0 && map::footing_room(f, 400, 0) < 0 && map::footing_room(f, 0, 300) < 0 && map::footing_room(f, -200, 0) < 0);
  // an echo that is not the floor's, and one heard while the head still moves, say nothing
  const int before = f.n;
  stand(e.get(), 45, tilt, down.at_mm, 3), map::grid_now(body(), *e, g.get());  // (the head was elsewhere at the picture before)
  CHECK(f.n == before);
  // his steps carry it with him: 100 mm on, what he heard holds less far ahead, and where he stood lies behind him
  e->stepped.ahead += 100, e->time_s += 1, e->frame++;
  e->heard.range_fresh = false;
  map::grid_now(body(), *e, g.get());
  e->time_s += 0.1, e->frame++;
  map::grid_now(body(), *e, g.get());  // (standing again: his feet's places are taken)
  // (straight back his feet's own ways run along the lines about what he knows, each as unsure as his steps since: no way back)
  const double on = map::footing_ahead(num, f, 250), back = map::footing_ahead(num, f, 250, true);
  CHECKF(f.carried > 0 && on <= std::max(0.0, all - 80) && map::footing_room(f, -100 - num.params.leg_lb_mm / 2.0, 0) > 0 && back <= 100,
         "carried %.1f mm off; %.0f mm ahead (%.0f before the 100 mm), %.0f back; where he stood %.0f mm inside", f.carried, on, all, back,
         map::footing_room(f, -100 - num.params.leg_lb_mm / 2.0, 0));
  // a turn of his own turns it under him; and it is unsure by where the turn turned him about
  const double carried = f.carried;
  e->stepped.turned += 30 * M_PI / 180, e->time_s += 1, e->frame++;
  map::grid_now(body(), *e, g.get());
  CHECKF(std::fabs(f.th - 30 * M_PI / 180) < 1e-9 && f.carried - carried > 20, "heading %.3f rad, %.1f mm more unsure", f.th, f.carried - carried);
  // what his steps may have carried further off than carry_most_mm is let go
  e->stepped.ahead += 600, e->time_s += 1, e->frame++;
  map::grid_now(body(), *e, g.get());
  CHECKF(f.n == 0 && !f.any() && map::footing_about(num, f) < 0, "%d places after 600 mm more", f.n);
  // thrown: all of it goes at once, and nothing is taken while it lasts
  for (int k = 0; k < 2; k++) stand(e.get(), 0, 0, -1, 10 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(f.n == 4);
  e->thrown++, e->thrown_now = true;
  stand(e.get(), 0, 0, -1, 11), map::grid_now(body(), *e, g.get());
  CHECK(f.n == 0 && g->footed.told && (g->footed.r.flags & KILO_FOOTING_FLAGS_CLEARED));
  e->thrown_now = false;
  for (int k = 0; k < 2; k++) stand(e.get(), 0, 0, -1, 12 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(f.n == 4);
  // nothing said how he went (the gyro's samples did not reach a picture): let go as well
  e->stepped.breaks++;
  stand(e.get(), 0, 0, -1, 13), map::grid_now(body(), *e, g.get());
  CHECK(f.n <= 4 && g->footed.r.flags & KILO_FOOTING_FLAGS_CLEARED);
  // a mode that goes by this floor begins: what he knew before it is let go (nothing watched it meanwhile), and what he
  // stands on is taken anew
  for (const double pan : num.loops.explore.look_pan_deg) look(pan, 14 + pan / 100);
  CHECK(f.n > 4 && map::footing_ahead(num, f, 250) > 0);
  uint32_t let_go = g->footed.let_go;
  e->heard.mode_began++;
  stand(e.get(), 0, 0, -1, 16), map::grid_now(body(), *e, g.get());
  CHECKF(g->footed.let_go == let_go + 1 && f.n <= 4 && map::footing_ahead(num, f, 250) == 0 && (g->footed.r.flags & KILO_FOOTING_FLAGS_CLEARED), "as the mode began: let go %u times, %d places",
         (unsigned)(g->footed.let_go - let_go), f.n);
  // ---- what sight says of a hand that keeps him level: the places his landmarks give by themselves, as they come ----
  const int most = num.loops.map.lost_pictures;
  CHECKF(most <= map::Estimate::kBorne, "lost_pictures is %d, and only %d pictures are kept", most, map::Estimate::kBorne);
  const double same = num.loops.footing.same_mm;
  double t = 17;
  e->mapped = true;
  // (n pictures in which those he has held since `since_s` have him x mm along; none: sight says nothing)
  const auto sees = [&](int pictures, double since_s, double x) {
    for (int k = 0; k < pictures; k++) {
      e->held = {since_s, x, 0, 0, same / 5}, e->says[0] = e->held, e->says_n = 1, e->held_since_s = since_s;
      stand(e.get(), 0, 0, -1, t += 0.1), map::grid_now(body(), *e, g.get());
    }
  };
  const auto blind = [&](int pictures) {
    for (int k = 0; k < pictures; k++) {
      e->says_n = 0, e->held_since_s = map::Estimate::kNotHeld;
      stand(e.get(), 0, 0, -1, t += 0.1), map::grid_now(body(), *e, g.get());
    }
  };
  const auto knows = [&] {  // he stands with sight of what he held at the start, and hears the floor about him anew
    e->handled++, blind(1);
    sees(1, 1, 0);
    for (const double pan : num.loops.explore.look_pan_deg) look(pan, t += 0.5);
    sees(2, 1, 0);
    let_go = g->footed.let_go;
    return f.n > 4 && !f.unseen && map::footing_ahead(num, f, 250) > 0;
  };
  CHECK(knows());
  // it cannot say: after lost_pictures the floor holds no foot, and is kept; one picture that has him there is not enough, as many again are
  blind(most - 1);
  CHECKF(map::footing_ahead(num, f, 250) > 0, "no floor after %d pictures", most - 1);
  blind(1);
  CHECK(f.unseen && !f.any() && map::footing_ahead(num, f, 250) == 0 && f.n > 4 && (g->footed.r.flags & KILO_FOOTING_FLAGS_UNSEEN) && g->footed.let_go == let_go);
  sees(1, 1, 0), blind(1);
  CHECK(f.unseen && map::footing_ahead(num, f, 250) == 0);
  sees(most, 1, 0);
  CHECKF(!f.unseen && map::footing_ahead(num, f, 250) > 0 && g->footed.let_go == let_go, "where he stood again: unseen %d, let go %u times", (int)f.unseen, (unsigned)(g->footed.let_go - let_go));
  // it has him elsewhere, in as many pictures in a row: let go. In one alone, after any time of saying nothing: not yet, and no foot
  CHECK(knows());
  sees(most, 1, 3 * same);
  CHECKF(g->footed.let_go == let_go + 1 && f.n <= 4, "slid by %.0f mm: let go %u times, %d places", 3 * same, (unsigned)(g->footed.let_go - let_go), f.n);
  CHECK(knows());
  const int wait = (int)(num.loops.map.unseen_wait_s / 0.1) + 1;
  // nothing says either way, for what he holds he has held only since, or for he holds nothing: he waits, and then it is his again
  for (const bool since : {true, false}) {
    CHECK(knows());
    const double held_s = t + 0.05;
    since ? sees(most, held_s, 0) : blind(most);
    CHECK(f.unseen && g->footed.let_go == let_go && map::footing_ahead(num, f, 250) == 0);
    since ? sees(wait, held_s, 0) : blind(wait);
    CHECKF(!f.unseen && g->footed.let_go == let_go && f.n > 4 && map::footing_ahead(num, f, 250) > 0, "%s: unseen %d, let go %u times, %d places", since ? "held only since" : "blind",
           (int)f.unseen, (unsigned)(g->footed.let_go - let_go), f.n);
    // (and what says then that he was moved still counts: no foot at the first picture, and all of it let go at lost_pictures)
    sees(1, 1, 3 * same);
    CHECKF(f.unseen && map::footing_ahead(num, f, 250) == 0 && g->footed.let_go == let_go, "one picture that has him elsewhere: unseen %d, let go %u times", (int)f.unseen,
           (unsigned)(g->footed.let_go - let_go));
    sees(most - 1, 1, 3 * same);
    CHECK(g->footed.let_go == let_go + 1 && f.n <= 4);
  }
  // he sets off on floor that is his again so: it goes with him, and is not let go as his feet begin to push
  CHECK(knows());
  blind(most + wait);
  CHECK(!f.unseen);
  e->stepped.ahead += 5, sees(1, t, 0);
  CHECKF(g->footed.let_go == let_go && f.n > 4, "as he set off: let go %u times, %d places", (unsigned)(g->footed.let_go - let_go), f.n);
  // what only a hand does (Estimate::handled), sight having said nothing since: at once, and nothing of before comes back
  CHECK(knows());
  blind(most);
  e->handled++, blind(1);
  CHECK(g->footed.let_go == let_go + 1 && f.n <= 4);
  sees(2 * most, 1, 0);
  CHECKF(f.n <= 4 && map::footing_ahead(num, f, 250) == 0, "after a hand's turn %d places, %.0f mm ahead", f.n, map::footing_ahead(num, f, 250));
}

// Whether the floor answers is learned from the readings (map/footing.h): one echo makes no floor; a floor that never
// answers the steepest look is walked on assumption, recorded as that and never as heard; and once it has answered,
// nothing is assumed and where it stops answering it ends.
void test_a_floor_that_gives_no_echo() {
  const ModelNumbers& num = body().numbers;
  const auto& n = num.loops.footing;
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  const state::Footing& f = g->footed.now;
  constexpr int kSteep = state::Footing::kLooks - 1;  // (the steepest look is the last)
  const double shallow = told(0), steep = told(kSteep);
  double t = 0;
  const auto read = [&](double pan, double tilt, double mm) { stand(e.get(), pan, tilt, mm, t += 0.08), map::grid_now(body(), *e, g.get()); };
  for (int k = 0; k < 2; k++) read(0, 0, -1);
  // where the shallow and the steep look meet the floor, by the neck and the one rule: the steep one just ahead of his feet
  stand(e.get(), 0, shallow, -1, t);
  const map::Beam far = map::beam_of(body(), *e, e->last_view);
  stand(e.get(), 0, steep, -1, t);
  const map::Beam near = map::beam_of(body(), *e, e->last_view);
  std::printf("the looks down, as the neck has them: told %.0f deg looks %.1f down from %.0f mm up, the floor's echo from %.0f to %.0f mm (the rim at %.0f, %.0f mm ahead of the sensor); "
              "told %.0f deg looks %.1f down from %.0f mm up, the echo from %.0f to %.0f mm (the rim at %.0f, %.0f mm ahead)\n",
              shallow, far.down_deg, far.high, far.floor_mm, far.far_mm, far.rim_mm, std::sqrt(std::max(far.rim_mm * far.rim_mm - far.high * far.high, 0.0)), steep, near.down_deg, near.high,
              near.floor_mm, near.far_mm, near.rim_mm, std::sqrt(std::max(near.rim_mm * near.rim_mm - near.high * near.high, 0.0)));
  CHECKF(far.floor_mm > 0 && near.floor_mm > 0 && near.down_deg > far.down_deg + 30 && near.rim_mm < far.rim_mm, "the steep look %.1f deg down, the shallow %.1f", near.down_deg, far.down_deg);
  CHECK(map::look_down(num, far.down_deg) == 0 && map::look_down(num, near.down_deg) == kSteep && map::look_down(num, 0) < 0);
  // with the head to a side the tilt told is another (the neck tips the head as it pans), and the beam is the same look's:
  // as far below level as straight ahead, or as far down as the tilt servo goes
  for (const double pan : {-90.0, -45.0, 45.0, 90.0}) {
    stand(e.get(), pan, told(0, pan), -1, t);
    const map::Beam side = map::beam_of(body(), *e, e->last_view);
    CHECKF(map::look_down(num, side.down_deg) == 0 && (std::fabs(side.down_deg - num.loops.explore.look_down_deg[0]) < 0.5 || told(0, pan) <= KILO_JOINT_HEAD_TILT_LO),
           "the shallow look at pan %.0f: told %.1f, the beam %.1f deg down", pan, told(0, pan), side.down_deg);
  }
  // one echo, and a second, from where the floor would answer the shallow look: no floor of it (something may stand there)
  for (int k = 0; k < 2; k++) read(0, shallow, far.at_mm);
  CHECKF(g->footed.r.heard == 0 && !map::answers(num, f, 0) && !(g->told.r.flags & KILO_RANGE_GRID_FLAGS_FLOOR), "%u places heard after two echoes", g->footed.r.heard);
  // ... and silence there says nothing of the floor's end, on a floor that has not answered
  for (int k = 0; k < 6; k++) read(30, shallow, 0);
  CHECK(!(g->told.r.flags & KILO_RANGE_GRID_FLAGS_NO_FLOOR) && g->own.known > 0);
  int ends = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) ends += g->own.at[i][j].is() == state::Floor::DROP;
  CHECKF(ends == 0, "%d cells said to be a floor's end on a floor that has not answered", ends);
  // the steepest look from side to side, and no echo: not before assume_readings of them, then the ground about his feet is
  // taken on assumption, and lets him go a short leg and turn
  for (int k = 0; k < n.assume_readings - 1; k++) read(-60 + 3.0 * k, steep, 0);
  CHECK(!f.assumed && map::footing_ahead(num, f, 250) == 0);
  for (int k = 0; k < 16; k++) read(-60 + 3.0 * (n.assume_readings - 1 + k), steep, 0);
  const double leg = map::footing_ahead(num, f, 250);
  std::printf("a floor that gives no echo: after %d silent readings of the steepest look the ground %.0f mm about his feet is taken on assumption: a leg of %.0f mm, %.0f back, a turn of "
              "%.0f deg left and %.0f right\n",
              n.assume_readings, n.assumed_mm, leg, map::footing_ahead(num, f, 250, true), map::footing_turn(num, f, 180), map::footing_turn(num, f, -180));
  CHECKF(f.assumed && !f.answers && leg >= num.loops.explore.leg_least_mm && leg <= n.assumed_mm && map::footing_turn(num, f, 60) >= 60 && map::footing_turn(num, f, -60) >= 60,
         "assumed %d, a leg of %.0f mm, a turn of %.0f deg", f.assumed, leg, map::footing_turn(num, f, 60));
  // ... but not a step straight back: nothing has looked behind him, and that goes only over ground his feet stood on
  CHECKF(map::footing_ahead(num, f, 250, true) == 0, "%.0f mm straight back on ground only assumed", map::footing_ahead(num, f, 250, true));
  // recorded as its own kind, never as heard: FOOTING, and the grid's cells
  CHECKF(g->footed.said && (g->footed.last.flags & KILO_FOOTING_FLAGS_ASSUMED) && !(g->footed.last.flags & KILO_FOOTING_FLAGS_ANSWERS) && g->footed.last.assumed == 4 && g->footed.last.heard == 0,
         "FOOTING flags %02x, %u assumed, %u heard", g->footed.last.flags, g->footed.last.assumed, g->footed.last.heard);
  int assumed = 0, floor = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) {
      const state::Cell& c = g->own.at[i][j];
      floor += c.walkable(), assumed += c.walkable() && (c.bits & state::Cell::kAssumed) && (map::said_of(num, c) & 8);
    }
  // (all but the cells his feet stood on before it was assumed)
  CHECKF(floor > 16 && assumed > 16 && floor - assumed <= 8, "%d cells of floor, %d of them said to be assumed", floor, assumed);
  // a step on, what was assumed is carried along and renewed only by another silent look
  e->stepped.ahead += 60;
  for (int k = 0; k < 3; k++) read(0, 0, -1);
  CHECK(map::footing_ahead(num, f, 250) < leg - 40);
  // ... and he may go straight back over where his feet stood before it, no further than he came (less a step's length
  // and what his steps may have carried him off: a leg slower than the mode walks has room there, a whole one not yet)
  const double back = map::footing_ahead(num, f, 250, true, 0, map::walk_least_mm_s(num));
  CHECKF(back > 0 && back < 60 && map::footing_ahead(num, f, 250, true) < 60, "%.0f mm straight back after 60 mm ahead", back);
  for (int k = 0; k < n.assume_readings + 2; k++) read(-40 + 3.0 * k, steep, 0);
  int kinds[4] = {};
  for (int k = 0; k < f.n; k++) kinds[f.spot[k].kind]++;
  // (to a step of the search of how far it holds)
  CHECKF(f.assumed && map::footing_ahead(num, f, 250) >= leg - n.way_step_mm, "%.0f mm ahead after the next silent look (%d stood, %d heard, %d seen, %d assumed)", map::footing_ahead(num, f, 250),
         kinds[0], kinds[1], kinds[2], kinds[3]);
  // the floor answers the steepest look after all (he came onto a rug): nothing is assumed any more, what was is let go,
  // and where that look then gets no echo the floor ends
  for (int k = 0; k < 4; k++) read(0, steep, near.at_mm);
  CHECKF(f.answers && !f.assumed && map::answers(num, f, kSteep) && (g->footed.last.flags & KILO_FOOTING_FLAGS_ANSWERS) && g->footed.last.assumed == 0, "answers %d, assumed %d, FOOTING flags %02x",
         f.answers, f.assumed, g->footed.last.flags);
  read(0, steep, 0);
  CHECK((g->told.r.flags & KILO_RANGE_GRID_FLAGS_NO_FLOOR) != 0);
  for (int k = 0; k < n.assume_readings + 8; k++) read(-40 + 3.0 * k, steep, 0);
  CHECKF(!f.assumed && map::footing_ahead(num, f, 250) < num.loops.explore.leg_least_mm, "on a floor that has answered: assumed %d, %.0f mm ahead after a silent look", f.assumed,
         map::footing_ahead(num, f, 250));
  // a hand has him: he may stand on another floor, and it is learned anew
  e->heard.lifted++;
  read(0, 0, -1);
  CHECK(!f.answers && !map::answers(num, f, kSteep) && !f.looked[kSteep]);
}

// Where each look down hears the floor, worked out from the neck and the beam (state/view.h) with his head from side to
// side, and what the floor about his feet then holds. The steepest look's places lie between his front feet's ways:
// alone they hold no leg worth taking at the mode's own speed, and nothing beside them is assumed. The middle look's
// places lie beside and ahead of each front foot: with them the ground a front foot needs for its next stride is heard.
void test_where_the_looks_hear() {
  const ModelNumbers& num = body().numbers;
  constexpr int kSteep = state::Footing::kLooks - 1, kMiddle = 1;
  const double half = num.params.leg_w_mm / 2.0;
  struct Heard {
    double aside = 0, ahead_from = 1e9, ahead_to = 0;  // the places' furthest from his middle, and how far ahead of his shoulders they lie
    int places = 0;
    map::Leg leg;
    double holds = 0;  // how far ahead the floor then holds his feet, walking as slowly as he walks
  };
  const auto heard = [&](std::initializer_list<int> looks) {
    Heard h;
    const auto e = std::make_unique<map::Estimate>();
    const auto g = std::make_unique<map::Gridded>();
    double t = 0;
    for (int k = 0; k < 2; k++) stand(e.get(), 0, 0, -1, t += 0.1), map::grid_now(body(), *e, g.get());
    // a floor that answers these looks and not the shallow one (map/footing.h heard_near)
    answering(g.get());
    g->footed.now.smooth = true;
    for (const int look : looks)
      for (double pan = -num.loops.explore.sweep_pan_deg; pan <= num.loops.explore.sweep_pan_deg; pan += 15) {
        stand(e.get(), pan, told(look, pan), -1, t);
        const map::Beam b = map::beam_of(body(), *e, e->last_view);
        if (map::look_down(num, b.down_deg) != look) continue;  // (so far aside the neck no longer brings the beam to this look)
        for (int k = 0; k < 3; k++) stand(e.get(), pan, told(look, pan), b.at_mm, t += 0.1), map::grid_now(body(), *e, g.get());
        double px, py;
        b.floor_at(&px, &py);
        h.places++, h.aside = std::max(h.aside, std::fabs(py)), h.ahead_from = std::min(h.ahead_from, px), h.ahead_to = std::max(h.ahead_to, px);
      }
    const state::Footing& f = g->footed.now;
    CHECKF(f.answers && !f.assumed, "answers %d, assumed %d", f.answers, f.assumed);
    int assumed = 0;
    for (int k = 0; k < f.n; k++) assumed += f.spot[k].kind == state::Footing::ASSUMED;
    CHECKF(assumed == 0, "%d places taken on assumption on a floor that answers", assumed);
    h.leg = map::footing_leg(num, f, num.loops.explore.leg_most_mm);
    h.holds = map::footing_ahead(num, f, num.loops.explore.leg_most_mm, false, 0, map::walk_least_mm_s(num));
    return h;
  };
  const Heard steep = heard({kSteep}), both = heard({kMiddle, kSteep}), middle = heard({kMiddle});
  const auto say = [&](const char* name, const Heard& h) {
    std::printf("LOOKS | %-28s | %2d places heard, %3.0f to %3.0f mm ahead of his shoulders, up to %3.0f mm from his middle (his front feet go %.0f mm to each side) | "
                "the floor then holds his feet %3.0f mm ahead at his slowest; a leg of %2.0f mm at %2.0f mm/s\n",
                name, h.places, h.ahead_from, h.ahead_to, h.aside, half, h.holds, h.leg.mm, h.leg.mm_s);
  };
  say("the steepest look", steep), say("the middle look", middle), say("the middle and the steepest", both);
  // how far aside a place lies beside a front foot: further than the foot goes, by more than a heard place may be off any
  // way and across the beam. The steepest look hears none there, and holds no leg of the least length at the mode's own
  // speed
  const double beside = half + 2 * num.loops.footing.same_mm;
  CHECKF(steep.places >= 3 && steep.aside < beside, "the steepest look's places lie up to %.1f mm from his middle, beside a foot from %.0f", steep.aside, beside);
  CHECKF(steep.leg.mm < num.loops.explore.leg_least_mm && steep.leg.mm_s < num.loops.explore.walk_mm_s, "the steepest look alone: a leg of %.0f mm at %.0f mm/s", steep.leg.mm, steep.leg.mm_s);
  // the middle look hears beside each front foot, and ahead of it; the leg it holds is worth taking and longer than the steep look's
  CHECKF(middle.aside >= beside && middle.ahead_from > 0, "the middle look's places lie up to %.0f mm from his middle, from %.0f mm ahead", middle.aside,
         middle.ahead_from);
  CHECKF(map::leg_worth(num, both.leg, both.leg.mm) && both.leg.mm > steep.leg.mm && both.holds >= steep.holds + map::step_mm(num, map::walk_least_mm_s(num)),
         "with the middle look: a leg of %.0f mm at %.0f mm/s, the floor holds %.0f mm (the steepest alone %.0f mm, %.0f)", both.leg.mm, both.leg.mm_s, both.holds, steep.leg.mm, steep.holds);
}

// A look is costed at the rate his head really turns: the chooser takes it from how the head went between pictures the
// last time it moved (while sight is in use the request path turns it at about a third of the servo's own rate).
void test_a_look_costs_what_it_takes() {
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  const auto c = std::make_unique<map::Chosen>();
  const auto w = std::make_unique<map::ChooseWork>();
  const double hz = ExploreRig::kHz, dps = 41;
  double t = 0;
  // nothing seen of it yet: the servo's own rate
  stand(e.get(), 0, 0, -1, t), map::grid_now(body(), *e, g.get()), map::act_choose(body(), *e, *g, *w, c.get());
  CHECK(c->look_dps == 0);
  // the head goes from 0 to 60 at 41 deg/s, picture by picture, and rests there
  for (double pan = 0; pan < 60; pan += dps / hz) stand(e.get(), pan, 0, -1, t += 1 / hz), map::grid_now(body(), *e, g.get()), map::act_choose(body(), *e, *g, *w, c.get());
  for (int k = 0; k < 3; k++) stand(e.get(), 60, 0, -1, t += 1 / hz), map::grid_now(body(), *e, g.get()), map::act_choose(body(), *e, *g, *w, c.get());
  CHECKF(std::fabs(c->look_dps - dps) < 0.1 * dps, "the head went %.0f deg/s, the chooser has a look at %.1f", dps, c->look_dps);
  // ... and never faster than the servo goes
  for (double pan = 60; pan > -60; pan -= 2 * KILO_HEAD_SPEED_DPS / hz) stand(e.get(), pan, 0, -1, t += 1 / hz), map::grid_now(body(), *e, g.get()), map::act_choose(body(), *e, *g, *w, c.get());
  for (int k = 0; k < 3; k++) stand(e.get(), -60, 0, -1, t += 1 / hz), map::grid_now(body(), *e, g.get()), map::act_choose(body(), *e, *g, *w, c.get());
  CHECKF(c->look_dps <= KILO_HEAD_SPEED_DPS, "a look at %.0f deg/s", c->look_dps);
}

// Floor that came with a map he was adrift in is floor of an earlier stand: as that grid becomes his, none of it is floor
// he may walk on, and it is again when it is heard or stood on. And while he does not know where he is, nothing is written.
void test_floor_that_came_with_the_map() {
  const auto e = std::make_unique<map::Estimate>();
  const auto g = std::make_unique<map::Gridded>();
  const double tilt = told(0);
  stand(e.get(), 0, tilt, -1, 0);
  const map::Beam down = map::beam_of(body(), *e, e->last_view);
  answering(g.get());
  for (int k = 0; k < 4; k++) stand(e.get(), 0, tilt, down.at_mm, 0.1 * k), map::grid_now(body(), *e, g.get());
  const uint16_t floor = g->own.walkable, known = g->own.known;
  CHECK(floor > 4);
  // the file's grid, and a boot that begins adrift in its map
  std::vector<uint8_t> file(map::kFileMost);
  file.resize(map::pack(*e, *g, file.data()));
  const auto e2 = std::make_unique<map::Estimate>();
  const auto g2 = std::make_unique<map::Gridded>();
  CHECK(map::unpack(file.data(), (uint32_t)file.size(), e2.get(), g2.get()) && g2->kept_any && g2->kept.walkable == floor);
  e2->adrift = true;
  for (int k = 0; k < 3; k++) stand(e2.get(), 0, tilt, down.at_mm, 0.1 * k), map::grid_now(body(), *e2, g2.get());
  CHECKF(g2->own.known == 0 && g2->own.walkable == 0 && !g2->told.range, "adrift: %u cells written", (unsigned)g2->own.known);
  // (the floor about his feet is his own body's, and is kept meanwhile)
  CHECK(g2->footed.now.n >= 4);
  // found: the kept grid is his, free where it was free, and no floor
  e2->adrift = false;
  e2->heard.range_fresh = false;
  e2->last_level = e2->heard.level = false, e2->frame++, e2->time_s += 0.1;
  const uint8_t jumps = g2->jumps;
  map::grid_now(body(), *e2, g2.get());
  CHECKF(g2->told.at && g2->told.a.event == KILO_GRID_EVENT_FROM_FILE && g2->own.known == known && g2->own.walkable == 0 && g2->jumps == (uint8_t)(jumps + 1),
         "event %u, %u cells known (%u in the file), %u floor", g2->told.a.event, (unsigned)g2->own.known, (unsigned)known, (unsigned)g2->own.walkable);
  // heard again from where he stands, it is floor again
  answering(g2.get());
  for (int k = 0; k < 3; k++) stand(e2.get(), 0, tilt, down.at_mm, 1 + 0.1 * k), map::grid_now(body(), *e2, g2.get());
  CHECK(g2->own.walkable > 4);
  // thrown with a map to find himself in: the grid he had is kept, and is his again when he has, its floor with it (it is of
  // this boot; what lets a foot go is the floor about his feet, which was let go)
  e2->key[0].used = true;
  e2->thrown++, e2->adrift = true;
  stand(e2.get(), 0, 0, -1, 2), map::grid_now(body(), *e2, g2.get());
  CHECK(g2->told.at && g2->told.a.event == KILO_GRID_EVENT_KEPT && g2->kept_any && g2->kept.walkable > 4 && g2->own.known == 0);
  e2->adrift = false;
  stand(e2.get(), 0, 0, -1, 2.1), map::grid_now(body(), *e2, g2.get());
  CHECKF(g2->told.a.event == KILO_GRID_EVENT_FROM_FILE && g2->own.walkable > 4 && g2->footed.now.n <= 4, "%u cells of floor after he found himself, the floor about his feet from %d places",
         (unsigned)g2->own.walkable, g2->footed.now.n);
  // thrown with no map to find himself in: the grid begins anew
  e2->key[0].used = false;
  e2->thrown++;
  stand(e2.get(), 0, 0, -1, 3), map::grid_now(body(), *e2, g2.get());
  CHECK(g2->told.a.event == KILO_GRID_EVENT_BEGAN && !g2->kept_any);
}

// What the two stages take on this machine, on the grid and the map of a room he has explored for two minutes.
void test_what_they_cost() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  r.run_ms(120000);
  const auto e = std::make_unique<map::Estimate>(r.worker->estimate());
  const auto g = std::make_unique<map::Gridded>(r.worker->gridded());
  const auto c = std::make_unique<map::Chosen>(r.worker->chosen());
  const auto w = std::make_unique<map::ChooseWork>();
  e->heard.range_fresh = true, e->heard.range_echo = true, e->heard.range_mm = 900;
  e->pictures = 0;  // (a picture at which a choice is made)
  const int runs = 2000;
  // (by this thread's own time on the processor: what else runs on the machine is not in it)
  const auto cpu_us = [] {
    timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
  };
  const double t0 = cpu_us();
  for (int k = 0; k < runs; k++) map::grid_now(r.mind.kilo().body, *e, g.get());
  const double t1 = cpu_us();
  for (int k = 0; k < runs; k++) map::act_choose(r.mind.kilo().body, *e, *g, *w, c.get());
  const double t2 = cpu_us();
  const double grid_us = (t1 - t0) / runs, choose_us = (t2 - t1) / runs;
  std::printf("on this machine: grid_now %.1f us a picture (its budget on Kilo %u us), act_choose %.1f us a choice (budget %u us); the grid's two %zu KB, what the choice "
              "works in %zu KB, what is around him %zu KB a copy\n",
              grid_us, (unsigned)streams::GridNow::kBudgetUs, choose_us, (unsigned)streams::ActChoose::kBudgetUs, sizeof(map::Gridded) / 1024, sizeof(map::ChooseWork) / 1024,
              sizeof(state::Around) / 1024);
  // (a Pi 2's core is some ten times slower than a laptop's: a tenth of the budget here leaves it room there)
  CHECKF(grid_us <= streams::GridNow::kBudgetUs / 10.0 && choose_us <= streams::ActChoose::kBudgetUs / 10.0, "grid_now %.0f us, act_choose %.0f us", grid_us, choose_us);
}

}  // namespace

int main() {
  silent_tops = shared_by_cases<SilentTops>();
  std::vector<Case> tables;
  for (const Table& t : kTables) tables.push_back(Case{std::string("table: ") + t.name, [&t] { on_a_table(t); }});
  static const std::vector<Table> more = more_tables();
  for (const Table& t : more) tables.push_back(Case{std::string("table: ") + t.name, [&t] { on_a_table(t); }});
  std::vector<Case> cases = {
      CASE(test_what_the_beam_says),
      CASE(test_the_grid_in_the_file),
      CASE(test_a_furnished_room),
      CASE(test_a_smooth_floor),
      CASE(test_thrown_with_nothing_placed),
      CASE(test_thrown_he_goes_on_by_the_piece),
      CASE(test_what_sets_the_size),
      CASE(test_a_look_onto_something_near),
      CASE(test_a_hand_at_his_face_in_a_small_move),
      CASE(test_a_box_is_moved),
      CASE(test_lost_and_found),
      CASE(test_a_core_fails_while_he_explores),
      CASE(test_the_recording_gives_it_again),
      CASE(test_what_they_cost),
      CASE(test_the_floor_about_his_feet),
      CASE(test_floor_that_came_with_the_map),
      CASE(test_a_floor_that_gives_no_echo),
      CASE(test_where_the_looks_hear),
      CASE(test_a_look_costs_what_it_takes),
      CASE(test_the_guard_asks_him_back),
      CASE(test_his_place_is_no_longer_told),
      CASE(test_a_level_lift),
      CASE(test_he_begins_with_the_cards_map),
      CASE(test_thrown),
      CASE(test_moved_by_a_hand_on_a_floor_that_answers),
      CASE(test_moved_by_a_hand_on_a_smooth_floor),
      CASE(test_moved_by_a_hand_on_a_silent_floor),
      CASE(test_slid_as_he_walks),
      CASE(test_lifted_he_takes_steps_again),
      CASE(test_carried_to_another_room),
      CASE(test_nothing_placed_from_the_first_picture),
  };
  cases.insert(cases.end(), tables.begin(), tables.end());
  const int failed = run_cases("explore", cases);
  std::printf("on %d tops that never answer he stood all the while on %d\n", silent_tops->run, silent_tops->stood);
  CHECKF(silent_tops->stood * 4 <= silent_tops->run, "on %d tops that never answer he stood all the while on %d", silent_tops->run, silent_tops->stood);
  return failed | (g_fail != 0);
}
