#include "map/grid.h"
#include "map/num.h"
#include "perception/range.h"
#include "planner/fmath.h"
#include "util/mem.h"

namespace kilo {
namespace map {

namespace {

using planner::real;
constexpr int kSide = Grid::kSide;
double sine(double a) { return (double)planner::m_sin((real)a); }
double cosine(double a) { return (double)planner::m_cos((real)a); }
double tangent(double a) { return (double)planner::m_tan((real)a); }
double root(double a) { return (double)planner::m_sqrt((real)a); }
int16_t s16(double v) { return (int16_t)d_round(d_clamp(v, -32768, 32767)); }
uint16_t u16(double v) { return (uint16_t)d_round(d_clamp(v, 0, 65535)); }
int32_t s32(double v) { return (int32_t)d_round(d_clamp(v, -2147483647.0, 2147483647.0)); }

// What of a cell is recorded: what it is, whether it is floor he may walk on, and whether that is assumed.
uint8_t said_bits(const Cell& c) { return (uint8_t)(c.bits & (Cell::kIs | Cell::kFloor | Cell::kAssumed)); }

// One grid being written, with the model's numbers and the rows to say.
struct Pen {
  const ModelNumbers::Loops::Grid& n;
  Grid& g;
  uint64_t* unsaid;
  const uint8_t (*said)[kSide];  // each cell as last recorded (said_bits)

  // What its evidence makes a cell now; its row is to be said when that is not what was last said.
  void settle(int i, int j) { settle(i, j, g.at[i][j].walkable()); }
  // walked: he might walk on it before what was just put in.
  void settle(int i, int j, bool walked) {
    Cell& c = g.at[i][j];
    const Floor was = c.is();
    const Floor is = c.odds >= n.blocked_at ? ((c.bits & Cell::kNoFloor) ? Floor::DROP : Floor::BLOCKED)
                     : c.odds <= -n.free_at ? Floor::FREE
                                            : Floor::UNKNOWN;
    if (is != Floor::FREE) c.bits &= (uint8_t)~(Cell::kFloor | Cell::kAssumed);  // (floor is said of free cells only: unknown again, it is to be looked at again)
    if (c.odds <= 0) c.bits &= (uint8_t)~Cell::kNoFloor;
    c.bits = (uint8_t)((c.bits & ~Cell::kIs) | (uint8_t)is);
    g.known = (uint16_t)(g.known + (is != Floor::UNKNOWN) - (was != Floor::UNKNOWN));
    g.walkable = (uint16_t)(g.walkable + c.walkable() - walked);
    if (said_bits(c) != said[i][j]) unsaid[i / 64] |= 1ull << (i % 64);
  }
  void step(int i, int j, int by) {
    Cell& c = g.at[i][j];
    const int to = c.odds + by;
    c.odds = (int8_t)(to > n.sure_most ? n.sure_most : to < -n.sure_most ? -n.sure_most : to);
  }
  // assumed: the floor there is taken on assumption (what has been heard, seen or stood on stays that).
  void free(int i, int j, bool floor, bool assumed = false) {
    Cell& c = g.at[i][j];
    const bool walked = c.walkable();
    step(i, j, -n.free_step);
    if (floor && c.odds <= -n.free_at) {
      if (!assumed) c.bits &= (uint8_t)~Cell::kAssumed;
      else if (!(c.bits & Cell::kFloor)) c.bits |= Cell::kAssumed;
      c.bits |= Cell::kFloor;
    }
    settle(i, j, walked);
  }
  void block(int i, int j, int by, bool no_floor) {
    Cell& c = g.at[i][j];
    if (c.odds <= 0) c.bits = (uint8_t)(no_floor ? c.bits | Cell::kNoFloor : c.bits & ~Cell::kNoFloor);
    else if (!no_floor) c.bits &= (uint8_t)~Cell::kNoFloor;  // (something stands where the floor was thought to end)
    step(i, j, by);
    settle(i, j);
  }
  // Every cell whose middle lies from r0 to r1 along (gx, gy) from (ox, oy) and no further aside than `tan` of how far along
  // (and half a cell: the axis' own cells always).
  template <typename F>
  void sector(double ox, double oy, double gx, double gy, double r0, double r1, double tan, F&& each) {
    if (!(r1 > r0)) return;
    const double wide = r1 * tan + g.cell_mm, ax = ox + gx * r0, ay = oy + gy * r0, bx = ox + gx * r1, by = oy + gy * r1;
    int i0 = (int)((d_min(ax, bx) - wide - g.x0) / g.cell_mm), i1 = (int)((d_max(ax, bx) + wide - g.x0) / g.cell_mm);
    int j0 = (int)((d_min(ay, by) - wide - g.y0) / g.cell_mm), j1 = (int)((d_max(ay, by) + wide - g.y0) / g.cell_mm);
    i0 = i0 < 0 ? 0 : i0, j0 = j0 < 0 ? 0 : j0, i1 = i1 >= kSide ? kSide - 1 : i1, j1 = j1 >= kSide ? kSide - 1 : j1;
    for (int i = i0; i <= i1; i++)
      for (int j = j0; j <= j1; j++) {
        const double dx = middle(g, i, g.x0) - ox, dy = middle(g, j, g.y0) - oy, along = dx * gx + dy * gy;
        if (along < r0 || along > r1 || d_fabs(dy * gx - dx * gy) > along * tan + g.cell_mm / 2) continue;
        each(i, j);
      }
  }
  // ... within r of a place.
  template <typename F>
  void about(double x, double y, double r, F&& each) {
    int i0 = (int)((x - r - g.x0) / g.cell_mm), i1 = (int)((x + r - g.x0) / g.cell_mm);
    int j0 = (int)((y - r - g.y0) / g.cell_mm), j1 = (int)((y + r - g.y0) / g.cell_mm);
    i0 = i0 < 0 ? 0 : i0, j0 = j0 < 0 ? 0 : j0, i1 = i1 >= kSide ? kSide - 1 : i1, j1 = j1 >= kSide ? kSide - 1 : j1;
    for (int i = i0; i <= i1; i++)
      for (int j = j0; j <= j1; j++) {
        const double dx = middle(g, i, g.x0) - x, dy = middle(g, j, g.y0) - y;
        if (dx * dx + dy * dy <= (r + g.cell_mm / 2) * (r + g.cell_mm / 2)) each(i, j);
      }
  }
};

void begin(Grid* g, double cell_mm, double x, double y) {
  renew(g);
  g->cell_mm = cell_mm;
  g->x0 = (d_round(x / cell_mm) - kSide / 2) * cell_mm, g->y0 = (d_round(y / cell_mm) - kSide / 2) * cell_mm;
}

void say_at(const Grid& g, uint32_t frame, uint8_t event, Gridded::Told* t) {
  t->at = true;
  t->a = {frame, s32(g.x0), s32(g.y0), u16(g.cell_mm * 10), (uint8_t)kSide, event};
}

void all_unsaid(Gridded* g) {
  for (uint64_t& w : g->unsaid) w = 0;
  for (int i = 0; i < kSide; i++)
    for (int j = 0; j < kSide; j++) {
      g->said[i][j] = 0;
      if (said_bits(g->own.at[i][j]) != 0) g->unsaid[i / 64] |= 1ull << (i % 64);
    }
}

// He is nearer its edge than he may be: moved by whole cells so that he is at its middle.
void follow(const ModelNumbers::Loops::Grid& n, double x, double y, uint32_t frame, Gridded* out) {
  Grid& g = out->own;
  int i = 0, j = 0;
  const bool in = cell_at(g, x, y, &i, &j);
  if (in && i >= n.edge_cells && j >= n.edge_cells && i < kSide - n.edge_cells && j < kSide - n.edge_cells) return;
  const double a = (x - g.x0) / g.cell_mm - kSide / 2, b = (y - g.y0) / g.cell_mm - kSide / 2;
  const int di = (int)d_round(d_clamp(a, -4.0 * kSide, 4.0 * kSide)), dj = (int)d_round(d_clamp(b, -4.0 * kSide, 4.0 * kSide));
  g.known = g.walkable = 0;
  for (uint64_t& w : out->unsaid) w = 0;
  // (in place: towards where the cells come from)
  for (int p = 0; p < kSide; p++) {
    const int to_i = di >= 0 ? p : kSide - 1 - p, from_i = to_i + di;
    for (int q = 0; q < kSide; q++) {
      const int to_j = dj >= 0 ? q : kSide - 1 - q, from_j = to_j + dj;
      Cell c;
      uint8_t said = 0;
      if (from_i >= 0 && from_i < kSide && from_j >= 0 && from_j < kSide) c = g.at[from_i][from_j], said = out->said[from_i][from_j];
      g.at[to_i][to_j] = c, out->said[to_i][to_j] = said;
      g.known = (uint16_t)(g.known + (c.is() != Floor::UNKNOWN)), g.walkable = (uint16_t)(g.walkable + c.walkable());
      if (said_bits(c) != said) out->unsaid[to_i / 64] |= 1ull << (to_i % 64);
    }
  }
  g.x0 += di * g.cell_mm, g.y0 += dj * g.cell_mm;
  say_at(g, frame, KILO_GRID_EVENT_MOVED, &out->told);
}

// What a new reading of the distance sensor is at this picture: the beam, what the grid had along it (the first blocked
// cell along the axis; 0: none), and whether it is something that stands, the floor, or no floor where it should have
// answered. The one place that says what an echo of the floor is.
struct Heard {
  Beam b;
  double reading = 0, expected = 0;
  // echo: it comes from where a floor could answer from (state/view.h floor_echo: the wide window); own: from where the
  // floor he stands on answers, and from nowhere else (FloorEcho::own); is_floor: and is taken for that floor
  bool echo = false, own = false, is_floor = false, no_floor = false, thing = false;
};
// rests: his head is at rest. *look: which of the looks down the beam is then of (map/footing.h look_down, by how far below
// level it looks; -1: none). Where the floor is not taken to answer that look here, an echo from where the floor would
// answer may be the floor's or of something that stands there and says nothing, and no echo says nothing: a floor that
// gives no echo has no end he could hear.
Heard heard_of(const state::Body& body, const Estimate& e, const Grid& g, bool rests, const Footing& floor, int* look_out) {
  const ModelNumbers& num = body.numbers;
  Heard h;
  h.b = beam_of(body, e, e.last_view);
  const Beam& b = h.b;
  *look_out = -1;
  if (!b.any) return h;
  const int look = rests ? look_down(num, b.down_deg) : -1;
  const bool answers = map::answers(num, floor, look);
  *look_out = look;
  const double mm = e.scale, most = num.loops.range.max_mm;
  h.reading = e.heard.range_echo ? (double)e.heard.range_mm : 0;
  const double reach = b.ground(b.floor_in_reach ? d_min(b.axis_mm, most) : most);
  for (double t = g.cell_mm / 2; g.cell_mm > 0 && t <= reach && h.expected == 0; t += g.cell_mm / 2) {
    int i, j;
    if (!cell_at(g, b.ox + b.gx * t, b.oy + b.gy * t, &i, &j)) break;
    if (g.at[i][j].is() == Floor::BLOCKED) h.expected = t * mm / b.flat;
  }
  // An echo from where the floor would answer is the floor's, unless the grid has something standing just there: then it
  // is that thing again.
  const bool known_thing = h.expected > 0 && d_fabs(h.reading - h.expected) <= g.cell_mm * mm;
  h.echo = h.reading > 0 && b.floor_mm > 0 && h.reading >= b.floor_mm && h.reading <= b.far_mm && !known_thing;
  h.own = h.echo && h.reading >= b.own_lo_mm && h.reading <= b.own_hi_mm;
  h.is_floor = h.own && (look < 0 || answers);
  // (no echo, or one from further than his floor's own: where the near rim meets the floor nothing answered)
  h.no_floor = look >= 0 && answers && b.floor_in_reach && !h.own && !known_thing && (h.reading == 0 || h.reading > b.own_hi_mm);
  // (something that stands: an echo with the beam level, or from nearer than the floor would answer. One from where the
  // floor would answer, on a floor not taken to answer, may be either: it says nothing. Nor does one from beyond.)
  h.thing = h.reading > 0 && (known_thing || !(b.floor_mm > 0 && h.reading >= b.floor_mm));
  return h;
}

// The beam at this picture: what the grid had along it, then what the reading says of the cells.
void beam(const state::Body& body, const Estimate& e, const Heard& h, Pen& pen, Gridded::Told* told) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.grid;
  const Beam& b = h.b;
  if (!b.any) return;
  const double mm = e.scale, reading = h.reading, expected = h.expected;
  const bool is_floor = h.is_floor, no_floor = h.no_floor, thing = h.thing;
  const Grid& g = pen.g;
  told->range = true;
  told->r = {e.frame, u16(reading), u16(expected), (int16_t)(reading > 0 && expected > 0 ? s16(reading - expected) : 0), u16(b.floor_mm),
             (uint8_t)((reading > 0 ? KILO_RANGE_GRID_FLAGS_ECHO : 0) | (is_floor ? KILO_RANGE_GRID_FLAGS_FLOOR : 0) |
                       (expected > 0 ? KILO_RANGE_GRID_FLAGS_EXPECTED : 0) | (no_floor ? KILO_RANGE_GRID_FLAGS_NO_FLOOR : 0))};

  const double clear_tan = tangent(n.clear_deg * kRad), block_tan = tangent(n.block_deg * kRad);
  if (thing) {
    if (b.high + reading * e.last_view.beam[2] > n.over_mm) return;  // (over him)
    const double at = b.ground(reading);
    pen.sector(b.ox, b.oy, b.gx, b.gy, 0, at - n.clear_short_mm / mm, clear_tan, [&](int i, int j) { pen.free(i, j, false); });
    pen.sector(b.ox, b.oy, b.gx, b.gy, at - g.cell_mm / 2, at + g.cell_mm / 2, block_tan, [&](int i, int j) { pen.block(i, j, n.block_step, false); });
  } else if (is_floor) {
    // nothing stands between him and where the floor answered (that it is floor there is the footing's to say: floor_known)
    pen.sector(b.ox, b.oy, b.gx, b.gy, 0, b.heard_mm / mm - n.clear_short_mm / mm, clear_tan, [&](int i, int j) { pen.free(i, j, false); });
  } else if (no_floor) {
    // nothing stood nearer than the floor should be; and the nearest ground that should have answered, where the cone's
    // near rim meets the floor, did not
    const double at = b.heard_mm / mm;
    pen.sector(b.ox, b.oy, b.gx, b.gy, 0, b.ground(b.floor_mm) - n.clear_short_mm / mm, clear_tan, [&](int i, int j) { pen.free(i, j, false); });
    // (the cell that place lies in, whichever way the beam crosses it)
    pen.about(b.ox + b.gx * at, b.oy + b.gy * at, g.cell_mm / 4, [&](int i, int j) {
      if (!pen.g.at[i][j].walkable()) pen.block(i, j, n.drop_step, true);  // (floor he has heard or stood on is not unsaid by one silence)
    });
  }
}

// A few landmarks, each in its turn: those he follows in the pictures now. One he has not seen since says what stood
// there when he last looked, not what stands there now: like an echo's, its evidence falls back with time, and a thing
// that was moved away is gone from the grid without his having to look there from five keyframes.
// silent: the floor gives the sensor no echo (Footing::silent). Only there does a mark at the floor's height say floor,
// and on assumption: where the sensor can answer, the echo alone says floor.
void landmarks(const ModelNumbers& num, const Estimate& e, bool silent, Pen& pen, uint16_t* at) {
  const auto& n = num.loops.grid;
  const double floor = num.loops.map.range_floor_mm;
  for (int k = 0; k < n.landmarks_a_picture; k++) {
    const Landmark& l = e.landmark[*at];
    *at = (uint16_t)((*at + 1) % kLandmarks);
    float p[3];
    if (!l.placed() || l.track == kNoTrack || !e.by_now(l) || !e.place(l, p)) continue;
    const double far = e.scale / l.rho, sd = far * root(l.var) / l.rho;
    int i, j;
    if (!(sd <= n.landmark_sd_mm) || !cell_at(pen.g, p[0] / e.scale, p[1] / e.scale, &i, &j)) continue;
    if (d_fabs(p[2]) < floor) pen.free(i, j, silent, true);
    else if (p[2] >= floor && p[2] <= n.over_mm && pen.g.at[i][j].odds < n.sure_most - n.landmark_step) pen.block(i, j, n.landmark_step, false);
  }
}

// The floor he knows from where he stands (map/footing.h: where his feet stand, where the floor was heard, where a mark on
// it is seen, and the ground between) is floor in the grid, at where he holds himself to be.
void floor_known(const Estimate& e, const Footing& f, Pen& pen) {
  if (!f.any()) return;
  const double mm = e.scale, c = cosine(e.th), s = sine(e.th);
  // (about him as far as any of its places lies)
  double far = 0;
  for (int k = 0; k < f.n; k++) far = d_max(far, root(((double)f.spot[k].x - f.x) * (f.spot[k].x - f.x) + ((double)f.spot[k].y - f.y) * (f.spot[k].y - f.y)));
  pen.about(e.x, e.y, far / mm, [&](int i, int j) {
    const double dx = (middle(pen.g, i, pen.g.x0) - e.x) * mm, dy = (middle(pen.g, j, pen.g.y0) - e.y) * mm;
    if (footing_room(f, dx * c + dy * s, dy * c - dx * s) >= 0) pen.free(i, j, true, f.assumed);
  });
}

// Evidence goes a step back towards unknown: that something stands or the floor ends there (sign +) every decay_s, for a
// thing may be moved away and a floor's end is heard anew where it is; that nothing stands there (sign -) every
// free_decay_s, for a floor does not stop being one and only a thing put there would unsay it.
void decay(const ModelNumbers::Loops::Grid& n, double every_s, int sign, double time_s, Pen& pen, double* done) {
  const double due = time_s * kSide / every_s;
  if (due < *done) *done = due;  // (the estimate began anew)
  const double behind = due - *done;
  // a whole pass or more behind (a while without a picture): every cell as many steps at once; else a row or so a picture
  const bool whole = behind >= kSide;
  const int by = !whole ? 1 : behind / kSide >= n.sure_most ? n.sure_most : (int)(behind / kSide), rows = whole ? kSide : (int)behind;
  for (int r = 0; r < rows; r++) {
    const int i = (int)((uint64_t)(*done + r) % kSide);
    for (int j = 0; j < kSide; j++) {
      Cell& c = pen.g.at[i][j];
      if (c.odds == 0 || (c.odds > 0) != (sign > 0)) continue;
      c.odds = (int8_t)(c.odds > by ? c.odds - by : c.odds < -by ? c.odds + by : 0);
      pen.settle(i, j);
    }
  }
  *done = whole && by == n.sure_most ? due : *done + (double)by * rows;
}

// The cells that are no longer what was last said, row by row, as many as a picture may say.
void say(const ModelNumbers& num, uint32_t frame, Gridded* out) {
  Gridded::Told& t = out->told;
  constexpr int kARecord = sizeof(kilo_rec_grid_cells_t::cells) / 3;  // cells a record holds
  const int most = num.loops.grid.told_most < kARecord * Gridded::Told::kCellsMost ? num.loops.grid.told_most : kARecord * Gridded::Told::kCellsMost;
  int said = 0;
  for (int i = 0; i < kSide && said < most; i++) {
    if (!(out->unsaid[i / 64] >> (i % 64) & 1)) continue;
    bool whole = true;
    for (int j = 0; j < kSide; j++) {
      const Cell& c = out->own.at[i][j];
      if (said_bits(c) == out->said[i][j]) continue;
      if (said >= most) {
        whole = false;
        break;
      }
      kilo_rec_grid_cells_t& r = t.c[said / kARecord];
      if (said % kARecord == 0) r = {}, r.frame = frame, t.cells = (uint8_t)(said / kARecord + 1);
      r.cells[r.n * 3] = (uint8_t)i, r.cells[r.n * 3 + 1] = (uint8_t)j, r.cells[r.n * 3 + 2] = said_of(num, c);
      r.n++, said++;
      out->said[i][j] = said_bits(c);
    }
    if (whole) out->unsaid[i / 64] &= ~(1ull << (i % 64));
  }
}

}  // namespace

Beam beam_of(const state::Body& body, const Estimate& e, const View& v) {
  Beam b;
  const double c = cosine(e.th), s = sine(e.th);
  b.mm = e.scale;
  b.flat = root((double)v.beam[0] * v.beam[0] + (double)v.beam[1] * v.beam[1]);
  if (!(b.flat > 0.05)) return b;  // (it looks straight down or up: no way along the floor)
  const double bx = v.beam[0] / b.flat, by = v.beam[1] / b.flat;
  b.any = true;
  b.gx = c * bx - s * by, b.gy = s * bx + c * by;
  b.ox = e.x + (c * v.beam_at[0] - s * v.beam_at[1]) / b.mm, b.oy = e.y + (s * v.beam_at[0] + c * v.beam_at[1]) / b.mm;
  b.high = v.beam_at[2];
  b.down_deg = (double)planner::m_atan2((real)-v.beam[2], (real)b.flat) / kRad;
  // what the floor's echo is for it: the one rule (state/view.h)
  const state::FloorEcho floor = state::floor_echo(body, b.down_deg, b.high);
  b.floor_mm = floor.from, b.axis_mm = floor.axis, b.rim_mm = floor.rim, b.far_mm = floor.far, b.floor_in_reach = floor.in_reach;
  b.own_lo_mm = floor.lo, b.own_hi_mm = floor.hi, b.at_mm = floor.at, b.heard_mm = floor.ground;
  return b;
}

void Beam::floor_at(double* x, double* y) const {
  const double at = heard_mm / mm;
  *x = ox + gx * at, *y = oy + gy * at;
}

void feet_of(const ModelNumbers& num, const Estimate& e, double* x, double* y) {
  *x = e.x - cosine(e.th) * num.params.leg_lb_mm / 2 / e.scale, *y = e.y - sine(e.th) * num.params.leg_lb_mm / 2 / e.scale;
}

uint8_t said_of(const ModelNumbers& n, const Cell& c) {
  const int sure = c.sure() * 0xF / (n.loops.grid.sure_most > 0 ? n.loops.grid.sure_most : 1);
  return (uint8_t)((c.bits & (Cell::kIs | Cell::kFloor)) | ((c.bits & Cell::kAssumed) ? 0x08 : 0) | (sure > 0xF ? 0xF : sure) << 4);
}

void grid_clear(uint32_t frame, Gridded* g) {
  const double cell = g->own.cell_mm;
  renew(g);
  if (cell > 0) say_at(g->own, frame, KILO_GRID_EVENT_CLEARED, &g->told);
}

void grid_now(const state::Body& body, const Estimate& e, Gridded* out) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.grid;
  out->told = Gridded::Told();
  if (!e.began) return;
  // Something his steps do not explain moved him: the grid he had is of where he was. With a map to find himself in it is
  // kept until he does; with none it begins anew.
  if (e.thrown != out->thrown && out->own.cell_mm > 0) {
    if (e.adrift && !out->kept_any) out->kept = out->own, out->kept_any = true, out->kept_own = true;
    begin(&out->own, n.cell_mm, e.x, e.y);
    all_unsaid(out);
    out->was = false;
    say_at(out->own, e.frame, e.adrift ? KILO_GRID_EVENT_KEPT : KILO_GRID_EVENT_BEGAN, &out->told);
  }
  out->thrown = e.thrown;
  // The map he was adrift in let go: its grid with it. The piece he made is his map now, and the grid of it stays his.
  const bool let_go = e.let_go != out->let_go;
  if (let_go) out->kept_any = false, out->let_go = e.let_go;
  // found in the map he was adrift in: the grid kept for it is his
  const bool found = out->adrift && !e.adrift && !let_go;
  bool card = false;  // the grid that becomes his came with the card's map
  if (found) {
    const bool kept = out->kept_any;
    card = kept && !out->kept_own;
    if (kept) out->own = out->kept, out->kept_any = false;
    else begin(&out->own, n.cell_mm, e.x, e.y);
    all_unsaid(out);
    out->was = false, out->jumps++;
    say_at(out->own, e.frame, kept ? KILO_GRID_EVENT_FROM_FILE : KILO_GRID_EVENT_LET_GO, &out->told);
  }
  out->adrift = e.adrift;
  if (!(out->own.cell_mm > 0)) {
    begin(&out->own, n.cell_mm, e.x, e.y);
    say_at(out->own, e.frame, KILO_GRID_EVENT_BEGAN, &out->told);
  }
  out->own.mm = e.scale;
  Pen pen{n, out->own, out->unsaid, out->said};
  // Floor that came with the card's map is of an earlier boot: every cell's is taken back.
  const auto no_floor = [&] {
    for (int i = 0; i < kSide; i++)
      for (int j = 0; j < kSide; j++)
        if (out->own.at[i][j].bits & Cell::kFloor) {
          const bool walked = out->own.at[i][j].walkable();
          out->own.at[i][j].bits &= (uint8_t)~(Cell::kFloor | Cell::kAssumed);
          pen.settle(i, j, walked);
        }
  };
  if (card) no_floor();
  decay(n, n.decay_s, 1, e.time_s, pen, &out->decayed);
  decay(n, n.free_decay_s, -1, e.time_s, pen, &out->decayed_free);
  // A new reading of the distance sensor with his head at rest: what it is, for the grid and for the floor about his feet.
  const double rest = num.loops.footing.head_rest_deg;
  const double swept = d_max(d_fabs(e.heard.head.pan - out->head_pan), d_fabs(e.heard.head.tilt - out->head_tilt));
  const bool rests = swept < rest;
  out->head_pan = e.heard.head.pan, out->head_tilt = e.heard.head.tilt;
  Heard h;
  Sounding echo;
  if (e.heard.level && e.heard.range_fresh) {
    const Footing& floor = out->footed.now;
    int look = -1;
    h = heard_of(body, e, out->own, rests, floor, &look);
    echo.fresh = h.b.any && h.b.floor_mm > 0 && look >= 0, echo.look = look;
    echo.near = echo.fresh && h.echo;
    if (echo.fresh && h.own) {
      double px, py;
      h.b.floor_at(&px, &py);
      const double c = cosine(e.th), s = sine(e.th), dx = (px - e.x) * e.scale, dy = (py - e.y) * e.scale;
      const double ox = (h.b.ox - e.x) * e.scale, oy = (h.b.oy - e.y) * e.scale;
      echo.any = true, echo.ahead = c * dx + s * dy, echo.left = c * dy - s * dx, echo.reading = h.b.rim_mm;
      echo.from_ahead = c * ox + s * oy, echo.from_left = c * oy - s * ox, echo.swept_deg = swept;
    }
  }
  // (while he does not know where he is in the map, nothing he hears is put anywhere in it)
  if (!e.astray() && e.last_level) {
    // moved further than his steps carry him: counted, for whoever moves him by his place
    const double dt = e.time_s - out->was_s, far = root((e.x - out->was_x) * (e.x - out->was_x) + (e.y - out->was_y) * (e.y - out->was_y)) * e.scale;
    if (out->was && dt >= 0 && far > 2 * d_fabs((double)e.told.w.speed) * dt + n.jump_mm) out->jumps++;
    out->was = true, out->was_x = e.x, out->was_y = e.y, out->was_s = e.time_s;
    follow(n, e.x, e.y, e.frame, out);
    if (e.heard.range_fresh) beam(body, e, h, pen, &out->told);
    landmarks(num, e, out->footed.now.silent, pen, &out->landmark_at);
  }
  footing_now(body, e, echo, &out->footed);
  if (!e.astray() && e.heard.level && (out->footed.changed || e.pictures % (uint32_t)(num.loops.footing.floor_every > 0 ? num.loops.footing.floor_every : 1) == 0))
    floor_known(e, out->footed.now, pen);
  say(num, e.frame, out);
}

// The file's part: the cell's side, where its corner lies, and each cell's evidence and what it is (nothing of what was
// said: a recording begins with every cell unknown).
bool grid_pack(const Gridded& g, uint8_t* out) {
  const Grid& of = g.adrift ? g.kept : g.own;
  if ((g.adrift && !g.kept_any) || !(of.cell_mm > 0)) return false;
  const double head[4] = {of.cell_mm, of.x0, of.y0, 0};
  mem_copy(out, head, sizeof head);
  uint8_t* at = out + sizeof head;
  for (int i = 0; i < kSide; i++)
    for (int j = 0; j < kSide; j++) *at++ = (uint8_t)of.at[i][j].odds, *at++ = of.at[i][j].bits;
  return true;
}

bool grid_unpack(const uint8_t* in, Gridded* g) {
  double head[4];
  mem_copy(head, in, sizeof head);
  Grid& to = g->kept;
  renew(&to);
  g->kept_any = false;
  if (!(head[0] > 1 && head[0] < 1000) || !d_isfinite(head[1]) || !d_isfinite(head[2])) return false;
  to.cell_mm = head[0], to.x0 = head[1], to.y0 = head[2];
  const uint8_t* at = in + sizeof head;
  for (int i = 0; i < kSide; i++)
    for (int j = 0; j < kSide; j++) {
      Cell& c = to.at[i][j];
      c.odds = (int8_t)*at++, c.bits = (uint8_t)(*at++ & (Cell::kIs | Cell::kFloor | Cell::kNoFloor | Cell::kAssumed));
      to.known = (uint16_t)(to.known + (c.is() != Floor::UNKNOWN)), to.walkable = (uint16_t)(to.walkable + c.walkable());
    }
  g->kept_any = true, g->kept_own = false;
  return true;
}

}  // namespace map
}  // namespace kilo
