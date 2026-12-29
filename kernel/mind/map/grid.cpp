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

uint8_t said_bits(const Cell& c) { return (uint8_t)((c.bits & (Cell::kIs | Cell::kFloor)) << 4); }

// One grid being written, with the model's numbers and the rows to say.
struct Pen {
  const ModelNumbers::Loops::Grid& n;
  Grid& g;
  uint64_t* unsaid;

  // What its evidence makes a cell now; its row is to be said when that is not what was last said.
  void settle(int i, int j) { settle(i, j, g.at[i][j].walkable()); }
  // walked: he might walk on it before what was just put in.
  void settle(int i, int j, bool walked) {
    Cell& c = g.at[i][j];
    const Floor was = c.is();
    const Floor is = c.odds >= n.blocked_at ? ((c.bits & Cell::kNoFloor) ? Floor::DROP : Floor::BLOCKED)
                     : c.odds <= -n.free_at ? Floor::FREE
                                            : Floor::UNKNOWN;
    if (is != Floor::FREE) c.bits &= (uint8_t)~Cell::kFloor;  // (floor is said of free cells only: unknown again, it is to be looked at again)
    if (c.odds <= 0) c.bits &= (uint8_t)~Cell::kNoFloor;
    c.bits = (uint8_t)((c.bits & ~Cell::kIs) | (uint8_t)is);
    g.known = (uint16_t)(g.known + (is != Floor::UNKNOWN) - (was != Floor::UNKNOWN));
    g.walkable = (uint16_t)(g.walkable + c.walkable() - walked);
    if (said_bits(c) != (c.bits & Cell::kSaid)) unsaid[i / 64] |= 1ull << (i % 64);
  }
  void step(int i, int j, int by) {
    Cell& c = g.at[i][j];
    const int to = c.odds + by;
    c.odds = (int8_t)(to > n.sure_most ? n.sure_most : to < -n.sure_most ? -n.sure_most : to);
  }
  void free(int i, int j, bool floor) {
    Cell& c = g.at[i][j];
    const bool walked = c.walkable();
    step(i, j, -n.free_step);
    if (floor && c.odds <= -n.free_at) c.bits |= Cell::kFloor;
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
  *g = Grid();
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
      Cell& c = g->own.at[i][j];
      c.bits &= (uint8_t)~Cell::kSaid;
      if (said_bits(c) != 0) g->unsaid[i / 64] |= 1ull << (i % 64);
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
      if (from_i >= 0 && from_i < kSide && from_j >= 0 && from_j < kSide) c = g.at[from_i][from_j];
      g.at[to_i][to_j] = c;
      g.known = (uint16_t)(g.known + (c.is() != Floor::UNKNOWN)), g.walkable = (uint16_t)(g.walkable + c.walkable());
      if (said_bits(c) != (c.bits & Cell::kSaid)) out->unsaid[to_i / 64] |= 1ull << (to_i % 64);
    }
  }
  g.x0 += di * g.cell_mm, g.y0 += dj * g.cell_mm;
  say_at(g, frame, KILO_GRID_EVENT_MOVED, &out->told);
}

// The beam at this picture: what the grid had along it, then what the reading says of the cells.
void beam(const state::Body& body, const Estimate& e, Pen& pen, Gridded::Told* told) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.grid;
  const Beam b = beam_of(body, e, e.last_view);
  if (!b.any) return;
  const double mm = e.scale, most = num.loops.range.max_mm, reading = e.heard.range_echo ? (double)e.heard.range_mm : 0;
  // The check: the first blocked cell along the axis, as the grid had it.
  const Grid& g = pen.g;
  double expected = 0;
  const double reach = b.ground(b.floor_in_reach ? d_min(b.axis_mm, most) : most);
  for (double t = g.cell_mm / 2; t <= reach && expected == 0; t += g.cell_mm / 2) {
    int i, j;
    if (!cell_at(g, b.ox + b.gx * t, b.oy + b.gy * t, &i, &j)) break;
    if (g.at[i][j].is() == Floor::BLOCKED) expected = t * mm / b.flat;
  }
  // An echo from where the floor would answer is the floor's, unless the grid has something standing just there: then it
  // is that thing again.
  const bool known_thing = expected > 0 && d_fabs(reading - expected) <= g.cell_mm * mm;
  const bool is_floor = reading > 0 && b.floor_mm > 0 && reading >= b.floor_mm && reading <= b.far_mm && !known_thing;
  const bool no_floor = b.floor_in_reach && !is_floor && !known_thing && (reading == 0 || reading > b.far_mm);
  const bool thing = reading > 0 && !is_floor && !no_floor;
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
    double px, py;
    b.floor_at(reading, &px, &py);
    double fx, fy;
    feet_of(num, e, &fx, &fy);
    const double from = root((px - fx) * (px - fx) + (py - fy) * (py - fy));
    if (from > 0 && from <= n.floor_fill_mm / mm)
      pen.sector(fx, fy, (px - fx) / from, (py - fy) / from, 0, from, 0, [&](int i, int j) { pen.free(i, j, true); });
    else
      pen.sector(b.ox, b.oy, b.gx, b.gy, 0, b.ground(reading) - n.clear_short_mm / mm, clear_tan, [&](int i, int j) { pen.free(i, j, false); });
    pen.about(px, py, n.floor_patch_mm / mm, [&](int i, int j) { pen.free(i, j, true); });
  } else if (no_floor) {
    // nothing stood nearer than the floor should be; where the axis should have met the floor it did not answer
    const double at = b.ground(b.axis_mm);
    pen.sector(b.ox, b.oy, b.gx, b.gy, 0, b.ground(b.floor_mm) - n.clear_short_mm / mm, clear_tan, [&](int i, int j) { pen.free(i, j, false); });
    pen.sector(b.ox, b.oy, b.gx, b.gy, at - g.cell_mm / 2, at + g.cell_mm / 2, 0, [&](int i, int j) {
      if (!pen.g.at[i][j].walkable()) pen.block(i, j, n.drop_step, true);  // (floor he has heard or stood on is not unsaid by one silence)
    });
  }
}

// A few landmarks, each in its turn.
void landmarks(const ModelNumbers& num, const Estimate& e, Pen& pen, uint16_t* at) {
  const auto& n = num.loops.grid;
  const double floor = num.loops.map.range_floor_mm;
  for (int k = 0; k < n.landmarks_a_picture; k++) {
    const Landmark& l = e.landmark[*at];
    *at = (uint16_t)((*at + 1) % kLandmarks);
    float p[3];
    if (!l.placed() || e.key[l.key].adrift != e.adrift || !e.place(l, p)) continue;
    const double far = e.scale / l.rho, sd = far * root(l.var) / l.rho;
    int i, j;
    if (!(sd <= n.landmark_sd_mm) || !cell_at(pen.g, p[0] / e.scale, p[1] / e.scale, &i, &j)) continue;
    if (d_fabs(p[2]) < floor) pen.free(i, j, true);
    else if (p[2] >= floor && p[2] <= n.over_mm && pen.g.at[i][j].odds < n.sure_most - n.landmark_step) pen.block(i, j, n.landmark_step, false);
  }
}

// Where he stands is floor: his feet's rectangle.
void stood(const ModelNumbers& num, const Estimate& e, Pen& pen) {
  const double mm = e.scale, c = cosine(e.th), s = sine(e.th), more = num.loops.grid.stood_mm;
  const double back = (num.params.leg_lb_mm + more) / mm, ahead = more / mm, aside = (num.params.leg_w_mm + more) / mm;
  const double mid = (ahead - back) / 2, half = (ahead + back) / 2;
  pen.about(e.x + c * mid, e.y + s * mid, half + aside, [&](int i, int j) {
    const double dx = middle(pen.g, i, pen.g.x0) - e.x, dy = middle(pen.g, j, pen.g.y0) - e.y, along = dx * c + dy * s, across = dy * c - dx * s;
    if (along >= -back && along <= ahead && d_fabs(across) <= aside) pen.free(i, j, true);
  });
}

void decay(const ModelNumbers::Loops::Grid& n, double time_s, Pen& pen, double* done) {
  const double due = time_s * kSide / n.decay_s;
  if (due < *done) *done = due;  // (the estimate began anew)
  const double behind = due - *done;
  // a whole pass or more behind (a while without a picture): every cell as many steps at once; else a row or so a picture
  const bool whole = behind >= kSide;
  const int by = !whole ? 1 : behind / kSide >= n.sure_most ? n.sure_most : (int)(behind / kSide), rows = whole ? kSide : (int)behind;
  for (int r = 0; r < rows; r++) {
    const int i = (int)((uint64_t)(*done + r) % kSide);
    for (int j = 0; j < kSide; j++) {
      Cell& c = pen.g.at[i][j];
      if (c.odds == 0) continue;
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
      Cell& c = out->own.at[i][j];
      if (said_bits(c) == (c.bits & Cell::kSaid)) continue;
      if (said >= most) {
        whole = false;
        break;
      }
      kilo_rec_grid_cells_t& r = t.c[said / kARecord];
      if (said % kARecord == 0) r = {}, r.frame = frame, t.cells = (uint8_t)(said / kARecord + 1);
      r.cells[r.n * 3] = (uint8_t)i, r.cells[r.n * 3 + 1] = (uint8_t)j, r.cells[r.n * 3 + 2] = said_of(num, c);
      r.n++, said++;
      c.bits = (uint8_t)((c.bits & ~Cell::kSaid) | said_bits(c));
    }
    if (whole) out->unsaid[i / 64] &= ~(1ull << (i % 64));
  }
}

}  // namespace

Beam beam_of(const state::Body& body, const Estimate& e, const View& v) {
  const ModelNumbers& num = body.numbers;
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
  const double down = -v.beam[2], cone = num.model.sensor.ultrasonic_cone_deg, most = num.loops.range.max_mm;
  b.down_deg = (double)planner::m_atan2((real)down, (real)b.flat) / kRad;
  b.floor_mm = b.high > 0 ? perception::Range::floor_rim_from(num.loops.range, num.model.sensor, b.down_deg, b.high) : 0;
  if (b.floor_mm > 0) {
    b.axis_mm = b.high / down;
    b.rim_mm = b.high / sine(d_min(b.down_deg + cone, 90.0) * kRad);
    // (the floor answers no shallower than state::sensor_hears() has it: the furthest of it the cone can hear)
    b.far_mm = d_min(b.high / sine(d_max(b.down_deg - cone, state::sensor_hears(body).steep) * kRad), most) * (1 + num.loops.grid.floor_far_pct / 100);
    b.floor_in_reach = b.axis_mm <= most;
  }
  return b;
}

void Beam::floor_at(double reading, double* x, double* y) const {
  const double at = root(d_max(reading * reading - high * high, 0)) / mm;
  *x = ox + gx * at, *y = oy + gy * at;
}

void feet_of(const ModelNumbers& num, const Estimate& e, double* x, double* y) {
  *x = e.x - cosine(e.th) * num.params.leg_lb_mm / 2 / e.scale, *y = e.y - sine(e.th) * num.params.leg_lb_mm / 2 / e.scale;
}

uint8_t said_of(const ModelNumbers& n, const Cell& c) {
  const int sure = c.sure() * 0x1F / (n.loops.grid.sure_most > 0 ? n.loops.grid.sure_most : 1);
  return (uint8_t)((c.bits & (Cell::kIs | Cell::kFloor)) | (sure > 0x1F ? 0x1F : sure) << 3);
}

void grid_clear(uint32_t frame, Gridded* g) {
  const double cell = g->own.cell_mm;
  *g = Gridded();
  if (cell > 0) say_at(g->own, frame, KILO_GRID_EVENT_CLEARED, &g->told);
}

void grid_now(const state::Body& body, const Estimate& e, Gridded* out) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.grid;
  out->told = Gridded::Told();
  if (!e.began) return;
  // found in the card's map: its grid is his, and the piece's is let go
  if (out->adrift && !e.adrift) {
    const bool from_file = out->kept_any;
    if (from_file) out->own = out->kept, out->kept_any = false;
    else begin(&out->own, n.cell_mm, e.x, e.y);
    all_unsaid(out);
    say_at(out->own, e.frame, from_file ? KILO_GRID_EVENT_FROM_FILE : KILO_GRID_EVENT_LET_GO, &out->told);
  }
  out->adrift = e.adrift;
  if (!(out->own.cell_mm > 0)) {
    begin(&out->own, n.cell_mm, e.x, e.y);
    say_at(out->own, e.frame, KILO_GRID_EVENT_BEGAN, &out->told);
  }
  out->own.mm = e.scale;
  Pen pen{n, out->own, out->unsaid};
  decay(n, e.time_s, pen, &out->decayed);
  // (lost, where he is is carried on by his steps alone: nothing he then hears is put anywhere)
  if (!e.lost && e.last_level) {
    // moved further than his steps carry him: the floor he knew is of another place
    const double dt = e.time_s - out->was_s, far = root((e.x - out->was_x) * (e.x - out->was_x) + (e.y - out->was_y) * (e.y - out->was_y)) * e.scale;
    if (out->was && dt >= 0 && far > 2 * d_fabs((double)e.told.w.speed) * dt + n.jump_mm)
      for (int i = 0; i < kSide; i++)
        for (int j = 0; j < kSide; j++)
          if (out->own.at[i][j].bits & Cell::kFloor) {
            const bool walked = out->own.at[i][j].walkable();
            out->own.at[i][j].bits &= (uint8_t)~Cell::kFloor;
            pen.settle(i, j, walked);
          }
    out->was = true, out->was_x = e.x, out->was_y = e.y, out->was_s = e.time_s;
    follow(n, e.x, e.y, e.frame, out);
    if (e.heard.range_fresh) beam(body, e, pen, &out->told);
    landmarks(num, e, pen, &out->landmark_at);
    stood(num, e, pen);
  }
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
    for (int j = 0; j < kSide; j++) *at++ = (uint8_t)of.at[i][j].odds, *at++ = (uint8_t)(of.at[i][j].bits & ~Cell::kSaid);
  return true;
}

bool grid_unpack(const uint8_t* in, Gridded* g) {
  double head[4];
  mem_copy(head, in, sizeof head);
  Grid& to = g->kept;
  to = Grid();
  g->kept_any = false;
  if (!(head[0] > 1 && head[0] < 1000) || !d_isfinite(head[1]) || !d_isfinite(head[2])) return false;
  to.cell_mm = head[0], to.x0 = head[1], to.y0 = head[2];
  const uint8_t* at = in + sizeof head;
  for (int i = 0; i < kSide; i++)
    for (int j = 0; j < kSide; j++) {
      Cell& c = to.at[i][j];
      c.odds = (int8_t)*at++, c.bits = (uint8_t)(*at++ & ~Cell::kSaid);
      to.known = (uint16_t)(to.known + (c.is() != Floor::UNKNOWN)), to.walkable = (uint16_t)(to.walkable + c.walkable());
    }
  g->kept_any = true;
  return true;
}

}  // namespace map
}  // namespace kilo
