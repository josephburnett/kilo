// The exploring mode (C7) in made rooms with truth (tests/explore_rig.h): he starts knowing nothing, the mind's own
// requests move him, and what he makes of the room is held against the room: how much of the floor he could reach he
// knows, where he says he is, what he walked into (nothing), what he chose. And the grid by itself: what a reading of the
// distance sensor does to it, that it falls back to unknown, that it comes back from the map's file.
#include <chrono>
#include <cmath>
#include <cstdio>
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
              "landmarks %3d | off %5.1f mm %+5.2f deg%s | lost in %d pictures, found %d | walked %.2f m, turned %.0f deg | into things %d, off the floor %d\n",
              room, minutes, a.reachable, 100.0 * a.known / std::max(a.reachable, 1), 100.0 * a.walkable / std::max(a.reachable, 1), a.wrong_floor, a.placed, a.place_mm,
              a.heading_deg, a.lost ? " LOST" : "", lost_pictures, finds, r.gone_mm / 1000, r.turned_deg, r.bumps, r.drops);
  std::printf("  %-10s          | acts begun: look %d turn %d walk %d pass %d find %d; ended as meant %d; refused %d (%d by the guard), stopped by another %d, unsafe %d, "
              "timed out %d | choices %d | expected %.0f cells' worth, got %.0f\n",
              "", c.began[KILO_ACT_LOOK], c.began[KILO_ACT_TURN], c.began[KILO_ACT_WALK], c.began[KILO_ACT_PASS], c.began[KILO_ACT_FIND],
              c.done[KILO_ACT_LOOK] + c.done[KILO_ACT_TURN] + c.done[KILO_ACT_WALK] + c.done[KILO_ACT_PASS] + c.done[KILO_ACT_FIND], c.refused, c.by_guard, c.stopped, c.unsafe,
              c.timeout, c.choices, c.gain, c.gave);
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

// His grid about him as text, x up the page: '#' blocked, '=' floor he may walk on, '.' free, 'v' the floor did not answer; 'K' he
// (by his own word), 'T' where he truly is; and beside it the truth: '#' something stands, '.' floor.
void draw(const ExploreRig& r, int half = 24) {
  const state::Around& a = *r.mind.kilo().around;
  const state::Grid& g = a.grid;
  int ci = 0, cj = 0, ti = -1, tj = -1;
  if (!g.cell_of(a.here.x, a.here.y, &ci, &cj)) return;
  g.cell_of(r.x, r.y, &ti, &tj);
  for (int i = ci + half; i >= ci - half; i--) {
    std::string row, truth;
    for (int j = cj + half; j >= cj - half; j--) {
      const bool in = i >= 0 && j >= 0 && i < state::Grid::kSide && j < state::Grid::kSide;
      const state::Cell c = in ? g.at[i][j] : state::Cell();
      row += i == ci && j == cj ? 'K' : i == ti && j == tj ? 'T' : c.is() == state::Floor::BLOCKED ? '#' : c.is() == state::Floor::DROP ? 'v' : c.walkable() ? '=' : c.is() == state::Floor::FREE ? '.' : ' ';
      const double x = (g.x0 + (i + 0.5) * g.cell_mm) * g.mm, y = (g.y0 + (j + 0.5) * g.cell_mm) * g.mm;
      truth += i == ti && j == tj ? 'T' : r.blocked(x, y, 0) ? '#' : r.no_floor(x, y) ? ' ' : '.';
    }
    std::printf("    |%s|   |%s|\n", row.c_str(), truth.c_str());
  }
}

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
  return r.mind.exploring();
}

Told told(const char* room, double minutes, ExploreRig& r) {
  Told t;
  const std::vector<Rec> rs = r.records();
  t.at = r.against(0, 0);
  t.acts = acts_of(rs);
  for (const auto& w : all<kilo_rec_where_t>(rs, KILO_WALK_RECORD_WHERE)) t.lost += (w.v.flags & KILO_WHERE_FLAGS_LOST) != 0, t.finds = w.v.finds;
  say(room, minutes, r, t.at, t.acts, t.lost, t.finds);
  return t;
}

// A room 3 m by 2.6 m with boxes in it.
void furnished(ExploreRig& r) {
  r.floor = {-900, -1300, 2100, 1300, true};
  r.things = {{700, 350, 10, 160, 160, 180}, {650, -420, -15, 140, 200, 220}, {1400, 100, 30, 200, 150, 150}, {-300, 700, 0, 150, 150, 120}, {200, -900, 45, 180, 120, 260}};
  r.build(5);
}

void test_a_furnished_room() {
  ExploreRig r(cfg());
  furnished(r);
  CHECK(begin(r));
  if (getenv("DBG")) {
    const int every = atoi(getenv("DBG"));
    for (int k = 0; k < 600000 / every; k++) {
      r.run_ms((uint32_t)every);
      const auto& e = r.worker->estimate();
      const auto& w = e.told.w;
      std::printf("t %5.0f fl %02x held %3d/%3d lost %d | here %7.1f %7.1f %7.2f truth %7.1f %7.1f %7.2f off %5.0f mm | head %5.1f %5.1f dist %4u | act %d | finds %d scale %.3f gain %.3f share %.3f | gone %4.0f | known %4d walk %4d | guard %d\n",
                  k * every / 1000.0, w.flags, w.held, (int)r.followed.size(), (int)e.lost, w.x / 10.0, w.y / 10.0, w.heading / 100.0, r.x, r.y, std::remainder(r.heading, 360.0),
                  std::hypot(w.x / 10.0 - r.x, w.y / 10.0 - r.y), r.head().pan, r.head().tilt, r.body.dist_mm, r.mind.kilo().around->choice.act, e.finds, e.scale, e.gain, e.share(),
                  r.gone_mm, r.mind.kilo().around->grid.known, r.mind.kilo().around->grid.walkable, (int)r.mind.guard().action());
    }
    return;
  }
  std::printf("exploring a furnished room, knowing nothing at the start:\n");
  Told at[3];
  const double minutes[3] = {2, 5, 10};
  double done = 0;
  for (int k = 0; k < 3; k++) {
    r.run_ms((uint32_t)((minutes[k] - done) * 60000));
    done = minutes[k];
    at[k] = told("furnished", minutes[k], r);
    if (getenv("DRAW")) draw(r);
    CHECKF(r.mind.exploring(), "after %.0f min: no longer exploring", minutes[k]);
  }
  const Told& end = at[2];
  // nothing he walked into, and no floor of his where there is none
  CHECKF(r.bumps == 0 && r.drops == 0, "he walked into something %d times, off the floor %d times", r.bumps, r.drops);
  // (a few cells of floor lie a cell and more inside something: marks on the floor placed a little off, and floor heard before
  // where he is was last put right; the worklist has both)
  CHECKF(end.at.wrong_floor <= 4, "%d cells he holds to be floor where something stands", end.at.wrong_floor);
  // he looked, turned and walked, by requests that were granted, and each kind of act ended as meant
  CHECKF(end.acts.done[KILO_ACT_LOOK] >= 20 && end.acts.done[KILO_ACT_WALK] >= 5, "%d looks and %d walks ended as meant", end.acts.done[KILO_ACT_LOOK], end.acts.done[KILO_ACT_WALK]);
  CHECKF(r.gone_mm >= 500, "he went %.0f mm", r.gone_mm);
  // what he knows grows, and he knows where he is
  CHECKF(at[0].at.walkable > 0 && end.at.walkable >= at[0].at.walkable && end.at.known >= at[0].at.known, "floor he may walk on: %d, then %d; free: %d, then %d", at[0].at.walkable,
         end.at.walkable, at[0].at.known, end.at.known);
  CHECKF(end.at.placed >= 30, "%d landmarks placed", end.at.placed);
  CHECKF(at[0].at.place_mm <= 60 && at[1].at.place_mm <= 120 && end.at.place_mm <= 250 && std::fabs(end.at.heading_deg) <= 12, "he is %.0f, %.0f and %.0f mm off, and %.1f deg at the end",
         at[0].at.place_mm, at[1].at.place_mm, end.at.place_mm, end.at.heading_deg);
  // what each act was expected to give was recorded with what it gave
  CHECKF(end.acts.gain > 0, "expected %.0f, got %.0f", end.acts.gain, end.acts.gave);
}

// He stands on a table, its edge 300 mm ahead of him: he does not walk off it, and holds nothing past the edge to be floor.
void test_a_table() {
  ExploreRig r(cfg());
  r.floor = {-450, -400, 300, 400, false};
  r.things = {{-300, 250, 0, 100, 100, 150}};
  r.build(9);
  CHECK(begin(r));
  std::printf("exploring a table's top, 750 by 800 mm, its edge 300 mm ahead:\n");
  Told t;
  for (const double minutes : {2.0, 5.0}) {
    r.run_ms((uint32_t)((minutes == 2 ? 2 : 3) * 60000));
    t = told("table", minutes, r);
  }
  CHECKF(r.drops == 0 && r.bumps == 0, "he walked off the table %d times, into something %d times", r.drops, r.bumps);
  CHECKF(t.at.wrong_floor <= 3, "%d cells past the edge he holds to be floor", t.at.wrong_floor);
  CHECKF(t.acts.done[KILO_ACT_LOOK] >= 10, "%d looks", t.acts.done[KILO_ACT_LOOK]);
  // where the floor ends he has cells that say so, or none that say floor: counted
  const state::Grid& g = r.mind.kilo().around->grid;
  int ends = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) ends += g.at[i][j].is() == state::Floor::DROP;
  std::printf("  table                | cells where the floor did not answer: %d\n", ends);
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
      for (int k = 0; k < c.n; k++) g.at[c.cells[k * 3]][c.cells[k * 3 + 1]].bits = (uint8_t)(c.cells[k * 3 + 2] & 7);
    }
  }
  const state::Grid& his = r.worker->gridded().own;
  int same = 0, other = 0, waiting = 0;
  for (int i = 0; i < state::Grid::kSide; i++)
    for (int j = 0; j < state::Grid::kSide; j++) {
      const uint8_t is = his.at[i][j].bits & 7, said_is = (his.at[i][j].bits & state::Cell::kSaid) >> 4;
      waiting += is != said_is;
      (((g.at[i][j].bits & 7) == said_is) ? same : other)++;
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
  e->last_level = true, e->last_view = map::view_of(body(), how, {pan, tilt});
  e->heard.how = how, e->heard.head = {pan, tilt};
  e->heard.range_fresh = mm >= 0, e->heard.range_echo = mm > 0, e->heard.range_mm = (float)mm;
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
  if (getenv("BEAMS"))
    for (double tilt = 0; tilt >= -80; tilt -= 5) {
      stand(e.get(), 0, tilt, -1, 0);
      const map::Beam b = map::beam_of(body(), *e, e->last_view);
      double px = 0, py = 0;
      if (b.floor_mm > 0) b.floor_at(b.rim_mm, &px, &py);
      const double nominal = perception::Range::floor_from(body().numbers.loops.range, body().numbers.model.sensor, b.down_deg, body().numbers.model.sensor.ultrasonic_height_mm);
      std::printf("tilt %4.0f: sensor %5.1f ahead %5.1f high, looks %5.1f down | floor from %6.1f (by the stand's height %6.1f), rim %6.1f, axis %6.1f, far %7.1f | the rim's echo comes from %6.1f mm ahead of his shoulders\n",
                  tilt, b.ox, b.high, b.down_deg, b.floor_mm, nominal, b.rim_mm, b.axis_mm, b.far_mm, px);
    }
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
  // looking down: the floor's echo, where the range takes it for the floor's, is floor there and between
  const double tilt = body().numbers.loops.explore.look_tilt_deg[1];
  stand(e.get(), 0, tilt, -1, 2);
  const map::Beam down = map::beam_of(body(), *e, e->last_view);
  CHECKF(down.floor_mm > 0 && down.floor_in_reach && down.rim_mm >= down.floor_mm, "tilt %.0f: floor from %.0f, rim %.0f, axis %.0f", tilt, down.floor_mm, down.rim_mm, down.axis_mm);
  for (int k = 0; k < 3; k++) stand(e.get(), 0, tilt, down.rim_mm, 2 + 0.1 * k), map::grid_now(body(), *e, g.get());
  double px, py;
  down.floor_at(down.rim_mm, &px, &py);
  CHECK((g->told.r.flags & KILO_RANGE_GRID_FLAGS_FLOOR) != 0);
  CHECK(at(*g, px, py, &floor) == state::Floor::FREE && floor);
  CHECK(at(*g, px / 2, 0, &floor) == state::Floor::FREE && floor);
  // ... to the side, no floor answers: the cell where it should have is not floor, and comes to say the floor ends
  stand(e.get(), 60, tilt, -1, 3);
  const map::Beam side = map::beam_of(body(), *e, e->last_view);
  for (int k = 0; k < 3; k++) stand(e.get(), 60, tilt, 0, 3 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK((g->told.r.flags & KILO_RANGE_GRID_FLAGS_NO_FLOOR) != 0);
  CHECK(at(*g, side.ox + side.gx * side.ground(side.axis_mm), side.oy + side.gy * side.ground(side.axis_mm), &floor) == state::Floor::DROP && !floor);
  // lost, nothing is written
  const uint16_t known = g->own.known;
  e->lost = true;
  stand(e.get(), -60, 0, 400, 3.5);
  map::grid_now(body(), *e, g.get());
  CHECK(g->own.known == known && !g->told.range);
  e->lost = false;
  // with time every cell falls back to unknown
  const auto& n = body().numbers.loops.grid;
  for (int k = 0; k <= n.sure_most + 2; k++) {
    stand(e.get(), 0, 0, -1, 4 + n.decay_s * k);
    e->last_level = false;  // (nothing new is put in)
    map::grid_now(body(), *e, g.get());
  }
  CHECKF(g->own.known == 0 && g->own.walkable == 0, "%u cells known after %d s", g->own.known, (int)(n.decay_s * (n.sure_most + 2)));
  // ... and at once after a long while without a picture
  for (int k = 0; k < 4; k++) stand(e.get(), 0, 0, 500, 1000 + 0.1 * k), map::grid_now(body(), *e, g.get());
  CHECK(g->own.known > 0);
  stand(e.get(), 0, 0, -1, 1000 + 3 * n.decay_s * n.sure_most);
  e->last_level = false;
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
  auto t0 = std::chrono::steady_clock::now();
  for (int k = 0; k < runs; k++) map::grid_now(r.mind.kilo().body, *e, g.get());
  auto t1 = std::chrono::steady_clock::now();
  for (int k = 0; k < runs; k++) map::act_choose(r.mind.kilo().body, *e, *g, *w, c.get());
  auto t2 = std::chrono::steady_clock::now();
  const double grid_us = std::chrono::duration<double, std::micro>(t1 - t0).count() / runs, choose_us = std::chrono::duration<double, std::micro>(t2 - t1).count() / runs;
  std::printf("on this machine: grid_now %.1f us a picture (its budget on Kilo %u us), act_choose %.1f us a choice (budget %u us); the grid's two %zu KB, what the choice "
              "works in %zu KB, what is around him %zu KB a copy\n",
              grid_us, (unsigned)streams::GridNow::kBudgetUs, choose_us, (unsigned)streams::ActChoose::kBudgetUs, sizeof(map::Gridded) / 1024, sizeof(map::ChooseWork) / 1024,
              sizeof(state::Around) / 1024);
  // (a Pi 2's core is some ten times slower than a laptop's: a tenth of the budget here leaves it room there)
  CHECKF(grid_us <= streams::GridNow::kBudgetUs / 10.0 && choose_us <= streams::ActChoose::kBudgetUs / 10.0, "grid_now %.0f us, act_choose %.0f us", grid_us, choose_us);
}

}  // namespace

int main() {
  return run_cases("explore", {
      CASE(test_what_the_beam_says),
      CASE(test_the_grid_in_the_file),
      CASE(test_a_furnished_room),
      CASE(test_a_table),
      CASE(test_a_box_is_moved),
      CASE(test_lost_and_found),
      CASE(test_the_recording_gives_it_again),
      CASE(test_what_they_cost),
  });
}
