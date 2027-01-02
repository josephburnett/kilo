#include "map/choose.h"
#include "map/num.h"
#include "planner/fmath.h"
#include "util/mem.h"

namespace kilo {
namespace map {

namespace {

using planner::real;
constexpr int kSide = Grid::kSide, kHalf = ChooseWork::kHalf, kWin = ChooseWork::kWin;
constexpr int kSectors = 36;  // of 10 degrees, about him
constexpr uint16_t kNotReached = 0xFFFF;
constexpr int kStep[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};

double sine(double a) { return (double)planner::m_sin((real)a); }
double cosine(double a) { return (double)planner::m_cos((real)a); }
double root(double a) { return (double)planner::m_sqrt((real)a); }
double angle(double y, double x) { return (double)planner::m_atan2((real)y, (real)x); }
uint16_t u16(double v) { return (uint16_t)d_round(d_clamp(v, 0, 65535)); }
int16_t s16(double v) { return (int16_t)d_round(d_clamp(v, -32768, 32767)); }

// Ground nobody has said is floor, and nothing stands on: what going there or looking there may show.
bool open(const Cell& c) { return !c.walkable() && c.is() != Floor::BLOCKED && c.is() != Floor::DROP; }

struct Best {
  double gain = 0, cost = 1, score = 0;
  state::Choice c;
};

// All the scoring of one choice: the estimate, the grid, and the best of each kind so far.
struct Scorer {
  const state::Body& body;
  const ModelNumbers::Loops::Explore& n;
  const Estimate& e;
  const Grid& g;
  const Footing& floor;  // the floor about his feet, as it lies from him: what lets a foot go anywhere
  ChooseWork& w;
  Chosen* out;
  Best best[KILO_ACT_FIND + 1] = {};
  int ci = 0, cj = 0;       // his cell
  bool in = false;
  int half = 0;             // the window's cells to each side
  double unknown[kSectors] = {}, marks[kSectors] = {};  // by the way they lie from him, less his heading: cells nobody has said anything of; placed landmarks

  void offer(uint8_t act, double gain, double cost, const state::Choice& c) {
    if (!(gain > 0) || !(cost > 0)) return;
    Best& b = best[act];
    if (gain / cost <= b.score) return;
    b.gain = gain, b.cost = cost, b.score = gain / cost, b.c = c;
    b.c.act = act, b.c.gain = (float)gain, b.c.cost_s = (float)cost;
  }
  static int sector(double rad) {
    const int k = (int)d_round(wrapped(rad) / kRad / (360.0 / kSectors));
    return (k % kSectors + kSectors) % kSectors;
  }
  // What lies within `wide` degrees of `at` (from his heading); less: and not within it of `not_at`.
  double within(const double* of, double at, double wide, double not_at, bool less) const {
    double sum = 0;
    for (int k = 0; k < kSectors; k++) {
      const double a = (k > kSectors / 2 ? k - kSectors : k) * (360.0 / kSectors);
      const double d = d_fabs(wrapped((a - at) * kRad)) / kRad, was = d_fabs(wrapped((a - not_at) * kRad)) / kRad;
      if (d <= wide && !(less && was <= wide)) sum += of[k];
    }
    return sum;
  }

  void survey() {
    in = cell_at(g, e.x, e.y, &ci, &cj);
    half = n.window_cells < kHalf ? n.window_cells : kHalf;
    if (in && !e.astray()) {
      const int r = (int)(n.reach_mm / e.scale / g.cell_mm) + 1;
      for (int i = ci - r < 0 ? 0 : ci - r; i <= ci + r && i < kSide; i++)
        for (int j = cj - r < 0 ? 0 : cj - r; j <= cj + r && j < kSide; j++) {
          if (g.at[i][j].is() != Floor::UNKNOWN) continue;
          const double dx = middle(g, i, g.x0) - e.x, dy = middle(g, j, g.y0) - e.y;
          if (dx * dx + dy * dy <= (n.reach_mm / e.scale) * (n.reach_mm / e.scale)) unknown[sector(angle(dy, dx) - e.th)]++;
        }
    }
    if (e.lost && !e.adrift)  // (adrift, nothing says where the map's landmarks lie from him)
      for (int i = 0; i < kLandmarks; i += 2) {  // (every other one: enough to say where most are)
        const Landmark& l = e.landmark[i];
        float p[3];
        if (l.placed() && e.place(l, p)) marks[sector(angle(p[1] / e.scale - e.y, p[0] / e.scale - e.x) - e.th)] += 2;
      }
  }

  // A look down from side to side: how far to each side, and the tilt told on the way: by the neck, what holds the beam as
  // far below level as the look has it (map/footing.h tilt_for). It goes as far aside as the beam is still of this look
  // (found to a degree), to sweep_pan_deg at most: the floor heard beside him is what holds a turn's swing once his steps have brought him
  // level with it. False: the neck does not bring the beam there.
  struct Sweep {
    double wide = 0, tilt = 0, tilt_mid = 0, tilt_side = 0;
    double at(double pan) const {
      const double a = d_fabs(pan), half = wide / 2;
      if (!(half > 0)) return tilt;
      return a <= half ? tilt + (tilt_mid - tilt) * a / half : tilt_mid + (tilt_side - tilt_mid) * d_min((a - half) / half, 1.0);
    }
  };
  bool sweep_of(int look, Sweep* s) const {
    // (as last worked out, while his body is tipped as it was then to a quarter of what counts as there)
    Chosen::SweepKept& kept = out->sweep[look];
    const state::Where& how = e.heard.how;
    if (kept.any && d_fabs(how.pitch - kept.pitch) < n.there_deg / 4 && d_fabs(how.roll - kept.roll) < n.there_deg / 4) {
      s->wide = kept.wide, s->tilt = kept.tilt, s->tilt_mid = kept.tilt_mid, s->tilt_side = kept.tilt_side;
      return kept.reaches;
    }
    kept.any = true, kept.pitch = how.pitch, kept.roll = how.roll;
    kept.reaches = sweep_anew(look, s);
    kept.wide = s->wide, kept.tilt = s->tilt, kept.tilt_mid = s->tilt_mid, kept.tilt_side = s->tilt_side;
    return kept.reaches;
  }
  bool sweep_anew(int look, Sweep* s) const {
    const double down = n.look_down_deg[look], by = (n.look_pan_deg[1] - n.look_pan_deg[0]) / 2;
    const auto of_look = [&](double pan, double* tilt) {
      *tilt = tilt_for(body, e.heard.how, pan, down);
      return look_down(body.numbers, beam_down_deg(body, e.heard.how, {pan, *tilt})) == look;
    };
    if (!of_look(0, &s->tilt)) return false;
    // (the further aside, the less far below level the neck brings the beam: halved until the widest is found to a degree)
    double other;
    const auto both = [&](double pan) { return of_look(pan, &s->tilt_side) && of_look(-pan, &other); };
    double wide = 0, past = n.sweep_pan_deg;
    if (both(past)) wide = past;
    else
      for (int k = 0; k < 7; k++) {
        const double mid = (wide + past) / 2;
        (both(mid) ? wide : past) = mid;
      }
    if (!(by > 0) || wide < by || !both(wide)) return false;
    s->wide = wide;
    s->tilt_mid = tilt_for(body, e.heard.how, wide / 2, down);
    return true;
  }

  void looks() {
    const double own = kSpec.head.speed_dps > 0 ? kSpec.head.speed_dps : 1, speed = out->look_dps > 0 ? out->look_dps : own;
    const double see = angle(0.5, body.numbers.model.camera.focal) / kRad;  // half of what the picture is wide
    // Down at the floor: one look from side to side, the echo taken on the way (the floor he knows from where he stands
    // is not kept for long: this is what renews it, at every stand). What it is worth: the ground between his feet and
    // where each way would hear the floor that is not floor he knows now.
    // While he does not know where he is, only after he has looked level each way: what he could find himself by stands
    // round about him, a floor has little of it, and no foot goes anywhere until he has.
    bool level_first = false;
    for (int p = 0; e.astray() && p < kPans; p++) level_first = level_first || !out->looked[p][0].any;
    for (int look = 0; look < Footing::kLooks && !level_first; look++) {
      const int t = look + 1, steep = Footing::kLooks - 1;
      const auto& fn = body.numbers.loops.footing;
      Sweep sweep;
      if (!sweep_of(look, &sweep)) continue;
      // Whether the floor answers this look here (map/footing.h). The steepest is the one that hears a floor where any
      // can. A shallower one is worth its time on a floor that answers it (Footing::wide), when it has not been tried,
      // and on a floor that has not answered it again once he has gone retry_mm since it last heard nothing.
      if (look != steep && !floor.wide && floor.looked[look] && !answers(body.numbers, floor, look) && floor.carried - floor.looked_at[look] < fn.retry_mm) continue;
      double gain = 0;
      bool any = false;
      const bool shows = look != steep || floor.answers || !floor.looked[look];
      for (int p = 0; p < kPans; p++) {
        if (d_fabs(n.look_pan_deg[p]) > sweep.wide || out->looked[p][t].any) continue;
        any = true;
        const Beam b = beam_of(body, e, view_of(body, e.heard.how, {n.look_pan_deg[p], sweep.at(n.look_pan_deg[p])}));
        if (b.any && shows) gain += floor_shown(b);
      }
      if (!any) continue;
      if (shows && sweep.wide > n.look_pan_deg[kPans - 1])
        for (int side = -1; side <= 1; side += 2) {
          const Beam b = beam_of(body, e, view_of(body, e.heard.how, {side * sweep.wide, sweep.tilt_side}));
          if (b.any) gain += floor_shown(b);
        }
      // (on a floor that has not answered, the steepest look is what lets the ground about his feet be taken on
      // assumption: worth the ground ahead that he does not hold as floor now)
      if (look == steep && !floor.answers && floor.looked[look]) {
        const double cell = body.numbers.loops.grid.cell_mm;
        const double half = body.numbers.params.leg_w_mm / 2.0;  // (by where his front feet go: one mark straight ahead holds neither)
        for (double at = cell / 2; at <= fn.assumed_mm; at += cell) gain += n.floor_gain * (footing_room(floor, at, half) < 0 || footing_room(floor, at, -half) < 0);
      }
      if (!(gain > 0)) continue;
      const double at = e.heard.head.pan;
      const bool from_lo = d_fabs(at + sweep.wide) <= d_fabs(at - sweep.wide);
      state::Choice c;
      c.pan = (float)(from_lo ? sweep.wide : -sweep.wide), c.tilt = (float)sweep.tilt, c.tilt_mid = (float)sweep.tilt_mid, c.tilt_side = (float)sweep.tilt_side, c.sweep = true;
      const double cost = (d_fabs(at - (from_lo ? -sweep.wide : sweep.wide)) + 2 * sweep.wide) / speed + n.look_dwell_s;
      offer(e.astray() ? KILO_ACT_FIND : KILO_ACT_LOOK, gain + n.bearing_gain, cost, c);
    }
    // Level: for what stands, and for points to follow.
    const double tilt = n.look_tilt_deg;
    for (int p = 0; p < kPans; p++) {
      if (out->looked[p][0].any) continue;
      const double pan = n.look_pan_deg[p];
      const double cost = d_max(d_fabs(pan - e.heard.head.pan), d_fabs(tilt - e.heard.head.tilt)) / speed + n.look_dwell_s;
      double gain = n.bearing_gain;
      state::Choice c;
      c.pan = (float)pan, c.tilt = (float)tilt;
      if (e.astray()) {
        gain += n.find_gain * within(marks, pan, see, pan, false);
        offer(KILO_ACT_FIND, gain, cost, c);
        continue;
      }
      const Beam b = beam_of(body, e, view_of(body, e.heard.how, {pan, tilt}));
      if (b.any && in) gain += along(b);
      offer(KILO_ACT_LOOK, gain, cost, c);
    }
  }
  // The cells nobody has said anything of along a level beam, up to the first blocked one.
  double along(const Beam& b) const {
    double sum = 0;
    int li = -1, lj = -1;
    for (double t = g.cell_mm / 2; t <= n.reach_mm / e.scale; t += g.cell_mm / 2) {
      int i, j;
      if (!cell_at(g, b.ox + b.gx * t, b.oy + b.gy * t, &i, &j) || g.at[i][j].is() == Floor::BLOCKED) break;
      if (i == li && j == lj) continue;
      li = i, lj = j;
      sum += g.at[i][j].is() == Floor::UNKNOWN;
    }
    return sum;
  }
  // The ground between his feet and where a beam that looks down would hear the floor that is not yet floor he knows from
  // where he stands (map/footing.h), in cells' lengths.
  double floor_shown(const Beam& b) const {
    if (!b.floor_in_reach || !(b.floor_mm > 0)) return 0;
    double px, py, fx, fy;
    b.floor_at(&px, &py);
    feet_of(body.numbers, e, &fx, &fy);
    const double far = root((px - fx) * (px - fx) + (py - fy) * (py - fy)), cell = body.numbers.loops.grid.cell_mm / e.scale;
    if (!(far > 0)) return 0;
    const double c = cosine(e.th), s = sine(e.th);
    // (asked as finely as a walk's way is: a short leg's worth of new ground counts as that share of a cell)
    const double by = d_min(cell, (body.numbers.loops.footing.way_step_mm > 0 ? body.numbers.loops.footing.way_step_mm : 10) / e.scale);
    double sum = 0;
    for (double t = by / 2; t <= far + by / 2; t += by) {
      const double dx = (fx + (px - fx) / far * t - e.x) * e.scale, dy = (fy + (py - fy) / far * t - e.y) * e.scale;
      sum += (footing_room(floor, c * dx + s * dy, c * dy - s * dx) < 0) * by / cell;
    }
    return sum * n.floor_gain;
  }

  // How unsure he is of where he stands (mm, one standard deviation, the worse way): what the grid says of a place is
  // off by that much from where he would come to stand.
  double unsure_mm() const {
    double x, y, cov[3][3];
    e.world(&x, &y, cov);
    return root(cov[0][0] > cov[1][1] ? cov[0][0] : cov[1][1]);
  }
  // The grid's whole width (map mm): nothing is asked of it further off, however unsure he is of his place.
  double span() const { return kSide * g.cell_mm; }
  // How far from where he is his hind feet come as he turns on the spot.
  double swing_mm() const {
    const auto& p = body.numbers.params;
    return root((double)p.leg_lb_mm * p.leg_lb_mm + (double)p.leg_w_mm * p.leg_w_mm / 4);
  }
  // A turn on the spot swings him about his shoulders or about the middle of his feet (which is not measured): nothing the
  // grid has standing where his body then comes, from his nose to his hind feet and as wide as his feet stand, at any
  // part of the turn, nearer than the margin and what he is unsure of his place. (Whether there is floor for it, and
  // where it ends, is not the grid's to say: fits().)
  bool swing_clear(double deg) const {
    if (!(g.cell_mm > 0) || deg == 0) return true;
    const auto& p = body.numbers.params;
    const auto& head = body.numbers.model.head;
    const double room = n.margin_mm + unsure_mm(), front = head.neck_x_mm + head.len_mm + room, back = -(p.leg_lb_mm + room), half = p.leg_w_mm / 2.0 + room;
    const double pivot[2] = {0, -p.leg_lb_mm / 2.0};
    const double far = root(d_max(front * front, back * back) + half * half) + p.leg_lb_mm / 2.0, mm = e.scale * g.cell_mm;
    const double by = body.numbers.loops.footing.turn_step_deg > 0 ? body.numbers.loops.footing.turn_step_deg : 5, way = deg < 0 ? -1 : 1;
    const double c0 = cosine(e.th), s0 = sine(e.th);
    // (no further than the grid goes, however unsure he is of his place)
    const int r = (int)d_min(planner::ceil_i((real)(far / mm)), kSide);
    int ci, cj;
    if (!cell_at(g, e.x, e.y, &ci, &cj)) return true;
    for (int di = -r; di <= r; di++)
      for (int dj = -r; dj <= r; dj++) {
        const int i = ci + di, j = cj + dj;
        if (i < 0 || j < 0 || i >= kSide || j >= kSide || g.at[i][j].is() != Floor::BLOCKED) continue;
        const double dx = (middle(g, i, g.x0) - e.x) * e.scale, dy = (middle(g, j, g.y0) - e.y) * e.scale;
        const double ahead = c0 * dx + s0 * dy, left = c0 * dy - s0 * dx;
        if (ahead * ahead + left * left > far * far) continue;
        // (where it stands already within that room of him as he is, the turn is not what brings him to it: the
        // distance guard has what is before his nose)
        if (ahead >= back && ahead <= front && d_fabs(left) <= half) continue;
        for (const double about : pivot)
          for (double a = by;; a += by) {
            if (a > d_fabs(deg)) a = d_fabs(deg);
            const double c = cosine(way * a * kRad), s = sine(way * a * kRad);
            const double x = about + c * (ahead - about) + s * left, y = -s * (ahead - about) + c * left;
            if (x >= back && x <= front && d_fabs(y) <= half) return false;
            if (a >= d_fabs(deg)) break;
          }
      }
    return true;
  }
  // How far before him (mm, from his body's origin) a thing may stand at the nearest for the distance guard to let him
  // stand: the sensor's place before him, [loops.range] stand_blue_mm and its way out, and what he is unsure of his place.
  double stands_off() const {
    const auto& r = body.numbers.loops.range;
    const Beam b = beam_of(body, e, view_of(body, e.heard.how, {0, n.look_tilt_deg}));
    const double head = b.any ? ((b.ox - e.x) * cosine(e.th) + (b.oy - e.y) * sine(e.th)) * e.scale : 0;
    return head + r.stand_blue_mm + r.stand_blue_exit_mm + unsure_mm();
  }
  // Turned by `deg` he would not stand with something the grid has standing nearer before his head than the distance
  // guard lets him stand at ([loops.range] stand_blue_mm and its way out): the guard would sit him down for it.
  bool faces_clear(double deg) const {
    if (!(g.cell_mm > 0)) return true;
    const double far = d_min(stands_off() / e.scale, span()), cone = body.numbers.model.sensor.ultrasonic_cone_deg;
    for (double off = -cone; off <= cone; off += cone / 2) {
      const double a = e.th + (deg + off) * kRad, c = cosine(a), s = sine(a);
      for (double t = g.cell_mm / 2; t <= far; t += g.cell_mm / 2) {
        int i, j;
        if (cell_at(g, e.x + c * t, e.y + s * t, &i, &j) && g.at[i][j].is() == Floor::BLOCKED) return false;
      }
    }
    return true;
  }
  // How far of a turn on the spot the floor he knows from where he stands holds all four feet, each way.
  double turn_held(bool left) {
    double& most = turn_most[left];  // (worked out once a choice)
    if (most < 0) most = footing_turn(body.numbers, floor, left ? 180 : -180);
    return most;
  }
  // ... through a turn by `deg`, and then `mm` ahead.
  bool fits(double deg, double mm) {
    if (deg != 0 && (turn_held(deg > 0) < d_fabs(deg) || !swing_clear(deg))) return false;
    return !(mm > 0) || footing_ahead(body.numbers, floor, mm, false, deg) >= mm;
  }
  double turn_most[2] = {-1, -1};
  // (Not while he does not know where he is: he looks with his head only, and nothing is turned by time.)
  void turns() {
    if (e.astray()) return;
    const double wide = d_fabs(n.look_pan_deg[0]) + body.numbers.loops.grid.clear_deg + 180.0 / kSectors;
    for (const double by : n.turn_deg)
      for (int side = 0; side < 2; side++) {
        // (as far of it as the floor he knows holds his feet, when that is far enough for him to look anew: looked_deg)
        const double held = d_min(by, turn_held(side == 0));
        if (held < n.looked_deg) continue;
        const double a = side == 0 ? held : -held;
        if (side == 1 && d_fabs(d_fabs(wrapped(by * kRad)) - kPi) < kRad && held >= by) continue;  // (half a turn is one turn, either way)
        state::Choice c;
        c.turn = (float)a;
        const double cost = d_fabs(a) / n.turn_dps + n.settle_s;
        const double gain = n.turn_share * within(unknown, a, wide, 0, true);
        if (gain > 0 && faces_clear(a) && fits(a, 0)) offer(KILO_ACT_TURN, gain, cost, c);
      }
  }

  // ---- the ways over the floor: the cells about him, [half] to each side ----
  bool cell(int a, int b, int* i, int* j) const {
    *i = ci + a - kHalf, *j = cj + b - kHalf;
    return a >= kHalf - half && a <= kHalf + half && b >= kHalf - half && b <= kHalf + half && *i >= 0 && *j >= 0 && *i < kSide && *j < kSide;
  }
  // Where he may stand: floor all about for half his feet's width to each side, and nothing blocked or no floor's end as far as his feet swing
  // when he turns there, the margin and what he is unsure of his place.
  void standable() {
    const double mm = e.scale * g.cell_mm;
    // (no further than the window goes, however unsure he is of his place)
    const int feet = (int)planner::ceil_i((real)(body.numbers.params.leg_w_mm / 2.0 / mm)), room = (int)d_min(planner::ceil_i((real)((swing_mm() + n.margin_mm + unsure_mm()) / mm)), kWin);
    for (int a = 0; a < kWin; a++)
      for (int b = 0; b < kWin; b++) {
        int i, j;
        bool ok = cell(a, b, &i, &j);
        for (int di = -feet; di <= feet && ok; di++)
          for (int dj = -feet; dj <= feet && ok; dj++) ok = i + di >= 0 && j + dj >= 0 && i + di < kSide && j + dj < kSide && g.at[i + di][j + dj].walkable();
        w.ok[a][b] = ok;
        w.far[a][b] = kNotReached;
      }
    for (int a = 0; a < kWin; a++)
      for (int b = 0; b < kWin; b++) {
        int i, j;
        if (!cell(a, b, &i, &j) || (g.at[i][j].is() != Floor::BLOCKED && g.at[i][j].is() != Floor::DROP)) continue;
        for (int da = -room; da <= room; da++)
          for (int db = -room; db <= room; db++)
            if (a + da >= 0 && b + db >= 0 && a + da < kWin && b + db < kWin && da * da + db * db <= room * room) w.ok[a + da][b + db] = 0;
      }
  }
  // From where he stands (which is floor, whatever the grid has about it) over cells he may stand on.
  void reach() {
    int head = 0, tail = 0;
    w.far[kHalf][kHalf] = 0, w.from[kHalf][kHalf] = 0xFF;
    w.queue[tail++] = (uint16_t)(kHalf * kWin + kHalf);
    while (head < tail) {
      const int a = w.queue[head] / kWin, b = w.queue[head] % kWin;
      head++;
      for (int k = 0; k < 4; k++) {
        const int na = a + kStep[k][0], nb = b + kStep[k][1];
        if (na < 0 || nb < 0 || na >= kWin || nb >= kWin || !w.ok[na][nb] || w.far[na][nb] != kNotReached) continue;
        w.far[na][nb] = (uint16_t)(w.far[a][b] + 10), w.from[na][nb] = (uint8_t)k;
        w.queue[tail++] = (uint16_t)(na * kWin + nb);
      }
    }
    reached = tail;
  }
  int reached = 0;
  // Every cell between him and (a, b) in a straight line is one he may stand on.
  bool straight(int a, int b) const {
    const int da = a - kHalf, db = b - kHalf, steps = 2 * ((da < 0 ? -da : da) + (db < 0 ? -db : db));
    for (int s = 1; s <= steps; s++) {
      const int qa = kHalf + (int)d_round((double)da * s / steps), qb = kHalf + (int)d_round((double)db * s / steps);
      if (!w.ok[qa][qb]) return false;
    }
    return true;
  }
  double mm_of(int a, int b) const { return root((double)((a - kHalf) * (a - kHalf) + (b - kHalf) * (b - kHalf))) * g.cell_mm * e.scale; }
  // A walk's choice: the leg towards (a, b), as he stands, as far as the floor he knows from where he stands holds his
  // feet: the turn to face it first when that floor holds them through it, else straight ahead when it lies no further
  // off his heading than his head looks aside. False: no leg of leg_least_mm.
  bool leg(int a, int b, state::Choice* c, double* mm_s) {
    *c = state::Choice();
    int i, j;
    cell(a, b, &i, &j);
    const double x = middle(g, i, g.x0), y = middle(g, j, g.y0);
    c->x = (float)(x * e.scale), c->y = (float)(y * e.scale);
    double turn = wrapped(angle(y - e.y, x - e.x) - e.th) / kRad;
    if (d_fabs(turn) <= n.aim_deg) turn = 0;
    else if (!fits(turn, 0)) {
      if (d_fabs(turn) > d_fabs(n.look_pan_deg[0])) return false;
      turn = 0;
    }
    const double far = root((x - e.x) * (x - e.x) + (y - e.y) * (y - e.y)) * e.scale;
    // (as fast as the floor he knows from where he stands holds a leg: map/footing.h footing_leg)
    const Leg held = footing_leg(body.numbers, floor, n.leg_most_mm, false, turn);
    const double go = d_min(far, hears() ? n.leg_most_mm : held.mm);
    if (!leg_worth(body.numbers, held, go)) return false;
    c->turn = (float)turn, c->leg_mm = (float)go, c->walk_tilt = (float)walk_tilt();
    *mm_s = held.mm_s;
    return true;
  }
  // The floor answers the first look down here: he walks with his head held so (behaviour/explore.h), the floor is heard
  // on the way, and a leg goes on while it keeps answering ahead. Else a leg is as long as the floor he knows now holds.
  bool hears() const { return answers(body.numbers, floor, 0); }
  // The tilt told for the shallow look down straight ahead: his head is held so on a leg where the floor answers it.
  double walk_tilt() const { return tilt_for(body, e.heard.how, 0, n.look_down_deg[0]); }
  double leg_cost(const state::Choice& c, double way_mm, double mm_s) const {
    const double turn = d_fabs(c.turn) > n.aim_deg ? d_fabs(c.turn) / n.turn_dps + n.settle_s : 0;
    return turn + way_mm / (mm_s > 0 ? mm_s : n.walk_mm_s) + n.settle_s;
  }
  // The straight leg of the way to (a, b) that is asked for first: back along the way until he can go there straight
  // and it is no longer than a leg may be. False: no such leg is long enough.
  bool first_leg(int a, int b, int* la, int* lb) const {
    while (!(mm_of(a, b) <= n.leg_most_mm && straight(a, b))) {
      const uint8_t k = w.from[a][b];
      if (k == 0xFF) return false;
      a -= kStep[k][0], b -= kStep[k][1];
    }
    *la = a, *lb = b;
    return mm_of(a, b) >= n.leg_least_mm;
  }
  void walks() {
    if (!in) return;
    for (int i = 0; i < kLandmarks; i++) placed_n += e.landmark[i].placed();
    standable();
    w.ok[kHalf][kHalf] = 1;
    reach();
    const int see = (int)(n.see_mm / e.scale / g.cell_mm);
    int scored = 0;
    // (in the order they were reached: the nearest first)
    for (int q = 1; q < reached && scored < n.frontier_most; q++) {
      const int a = w.queue[q] / kWin, b = w.queue[q] % kWin;
      int i, j;
      cell(a, b, &i, &j);
      bool border = false;
      for (int di = -2; di <= 2 && !border; di++)
        for (int dj = -2; dj <= 2 && !border; dj++)
          border = i + di >= 0 && j + dj >= 0 && i + di < kSide && j + dj < kSide && open(g.at[i + di][j + dj]);
      if (!border || (a + b) % 2 != 0) continue;  // (every other one: neighbours show the same ground)
      int la, lb;
      if (!first_leg(a, b, &la, &lb)) continue;
      scored++;
      double gain = 0;
      for (int di = -see; di <= see; di += 2)
        for (int dj = -see; dj <= see; dj += 2)
          if (i + di >= 0 && j + dj >= 0 && i + di < kSide && j + dj < kSide && di * di + dj * dj <= see * see) gain += 4 * open(g.at[i + di][j + dj]);
      // (asked of the floor about his feet only when it could be the best: without a turn it costs no less than this)
      const double way = w.far[a][b] / 10.0 * g.cell_mm * e.scale;
      if (gain / (way / n.walk_mm_s + n.settle_s) <= best[KILO_ACT_WALK].score) continue;
      state::Choice c;
      double mm_s = 0;
      if (leg(la, lb, &c, &mm_s)) offer(KILO_ACT_WALK, gain, leg_cost(c, way, mm_s), c);
    }
    // Straight ahead, as far as the floor he knows from where he stands holds his feet and nothing in the grid stands or ends:
    // for the ground not known about where that takes him. (On a floor that shows no marks the grid has little to find
    // a way on; the floor about his feet is then all there is to go by.)
    {
      const Leg held = footing_leg(body.numbers, floor, n.leg_most_mm);
      const double c = cosine(e.th), s = sine(e.th), cell = g.cell_mm;
      double go = hears() ? n.leg_most_mm : d_min(n.leg_most_mm, held.mm);
      // (nothing the grid has standing, and no end of the floor, on the way or beside it as far as his feet stand apart,
      // the margin and what he is unsure of)
      const double aside = d_min((body.numbers.params.leg_w_mm / 2.0 + n.margin_mm + unsure_mm()) / e.scale, span());
      for (double t = cell / 2; t <= d_min((go + d_max(swing_mm(), stands_off())) / e.scale, span()) && go > 0; t += cell / 2)
        for (double a = -aside; a <= aside + cell / 4; a += cell / 2) {
          int i, j;
          if (!cell_at(g, e.x + c * t - s * a, e.y + s * t + c * a, &i, &j) || (g.at[i][j].is() != Floor::BLOCKED && g.at[i][j].is() != Floor::DROP)) continue;
          go = d_min(go, t * e.scale - d_max(swing_mm(), stands_off()));
        }
      int i, j;
      if (leg_worth(body.numbers, held, go) && cell_at(g, e.x + c * go / e.scale, e.y + s * go / e.scale, &i, &j)) {
        double gain = 0;
        for (int di = -see; di <= see; di += 2)
          for (int dj = -see; dj <= see; dj += 2)
            if (i + di >= 0 && j + dj >= 0 && i + di < kSide && j + dj < kSide && di * di + dj * dj <= see * see) gain += 4 * open(g.at[i + di][j + dj]);
        // (with no landmark placed yet, a step is what gives the points he follows a distance: looks alone do not)
        if (placed_n == 0) gain += n.find_gain * n.weak_min;
        state::Choice ahead;
        ahead.x = (float)(middle(g, i, g.x0) * e.scale), ahead.y = (float)(middle(g, j, g.y0) * e.scale), ahead.leg_mm = (float)go, ahead.walk_tilt = (float)walk_tilt();
        offer(KILO_ACT_WALK, gain, leg_cost(ahead, go, held.mm_s), ahead);
      }
    }
    // Straight back, over the ground his own feet have stood on (map/footing.h: nothing looks behind him), when nothing
    // the grid has stands on the way: for the ways he then looks anew from there. It is what takes him out from before a
    // thing he stands too near to turn away from: the last thing he does, on offer only when there is no way on and no
    // turn (a turn that the floor holds is worth more than going over the same ground twice).
    if (!(best[KILO_ACT_WALK].score > 0) && !(best[KILO_ACT_TURN].score > 0)) {
      const Leg held = footing_leg(body.numbers, floor, n.leg_most_mm, true);
      const double c = cosine(e.th), s = sine(e.th), cell = g.cell_mm;
      double go = d_min(n.back_mm, held.mm);
      const double aside = d_min((body.numbers.params.leg_w_mm / 2.0 + n.margin_mm + unsure_mm()) / e.scale, span()), tail = body.numbers.params.leg_lb_mm + n.margin_mm + unsure_mm();
      for (double t = cell / 2; t <= d_min((go + tail) / e.scale, span()) && go > 0; t += cell / 2)
        for (double a = -aside; a <= aside + cell / 4; a += cell / 2) {
          int i, j;
          if (!cell_at(g, e.x - c * t - s * a, e.y - s * t + c * a, &i, &j) || g.at[i][j].is() != Floor::BLOCKED) continue;
          go = d_min(go, t * e.scale - tail);
        }
      if (leg_worth(body.numbers, held, go)) {
        state::Choice back;
        back.x = (float)((e.x - c * go / e.scale) * e.scale), back.y = (float)((e.y - s * go / e.scale) * e.scale), back.leg_mm = (float)-go;
        offer(KILO_ACT_WALK, n.bearing_gain * kPans, leg_cost(back, go, held.mm_s), back);
      }
    }
    // aside, for the points whose distance he does not know
    int weak = 0;
    for (int i = 0; i < kLandmarks; i++) weak += e.landmark[i].used() && !e.landmark[i].placed() && e.landmark[i].track != kNoTrack;
    weak_n = weak;
    if (weak < n.weak_min) return;
    for (int k = 0; k < 2; k++) {
      const double side = k == 0 ? 1 : -1, th = e.th + side * kPi / 2, far = n.base_mm / e.scale / g.cell_mm;
      const int a = kHalf + (int)d_round(cosine(th) * far), b = kHalf + (int)d_round(sine(th) * far);
      if (a < 0 || b < 0 || a >= kWin || b >= kWin || w.far[a][b] == kNotReached || !straight(a, b)) continue;
      state::Choice c;
      double mm_s = 0;
      if (leg(a, b, &c, &mm_s)) offer(KILO_ACT_PASS, weak * n.weak_gain, leg_cost(c, mm_of(a, b), mm_s), c);
    }
  }
  int weak_n = 0, placed_n = 0;
};

// How fast his head turns in a look, from how it went between this picture and the one before (Chosen::look_dps).
void head_rate(const state::Body& body, const Estimate& e, Chosen* out) {
  const auto& n = body.numbers.loops.explore;
  const double dt = e.time_s - out->head_s, moved = d_max(d_fabs(e.heard.head.pan - out->head_pan), d_fabs(e.heard.head.tilt - out->head_tilt));
  if (out->head_any && e.heard.level && dt > 0 && dt < n.fresh_s) {
    // (it moves while it goes further in a picture than a quarter of what counts as being there: behaviour/explore.h)
    if (moved > n.there_deg / 4) out->moving_dps = d_max(out->moving_dps, moved / dt);
    else if (out->moving_dps > 0) out->look_dps = d_min(out->moving_dps, (double)KILO_HEAD_SPEED_DPS), out->moving_dps = 0;
  }
  if (e.heard.level) out->head_any = true, out->head_pan = e.heard.head.pan, out->head_tilt = e.heard.head.tilt, out->head_s = e.time_s;
}

// The way the head looks now is one of the ways to choose among: he has looked it from here. And what he looked from
// elsewhere is to be looked at again.
void look_kept(const state::Body& body, const Estimate& e, Chosen* out) {
  const auto& n = body.numbers.loops.explore;
  // (what he looked at while he did not know where he is, the grid has not: looked again)
  const bool anew = out->astray && !e.astray();
  out->astray = e.astray();
  for (int p = 0; p < kPans; p++)
    for (int t = 0; t < kTilts; t++) {
      Chosen::Looked& l = out->looked[p][t];
      if (anew && t == 0) l.any = false;
      if (!l.any) continue;
      // (down, a look is of the floor about his feet as he stands: a step from there it is to be looked again, the
      // shortest leg he takes too)
      const double far = (t > 0 ? d_min(n.arrive_mm, at_speed(body.numbers, n.leg_least_mm, walk_least_mm_s(body.numbers))) : n.looked_mm) / e.scale;
      if ((l.x - e.x) * (l.x - e.x) + (l.y - e.y) * (l.y - e.y) > far * far || d_fabs(wrapped(l.th - e.th)) > n.looked_deg * kRad) l.any = false;
      // (and after looked_s: what stood there may have gone, and lost he may find himself at another look)
      if (e.time_s < l.time_s || e.time_s - l.time_s > n.looked_s) l.any = false;
    }
  // (where the head is is known by his attitude and its keys, whatever the picture shows: a dark one has been looked at too)
  if (!e.heard.level) return;
  // (which look it is: down at the floor, by how far below level the beam looks; else the level one, by what the head is told)
  const double pan_half = (n.look_pan_deg[1] - n.look_pan_deg[0]) / 2;
  const int down = look_down(body.numbers, beam_down_deg(body, e.heard.how, e.heard.head));
  const int t = down >= 0 ? down + 1 : d_fabs(e.heard.head.tilt - n.look_tilt_deg) <= body.numbers.loops.footing.head_rest_deg ? 0 : -1;
  for (int p = 0; p < kPans && t >= 0; p++)
    if (d_fabs(e.heard.head.pan - n.look_pan_deg[p]) <= pan_half / 2) out->looked[p][t] = {true, e.x, e.y, e.th, out->looked[p][t].any ? out->looked[p][t].time_s : e.time_s};
}

}  // namespace

void act_choose(const state::Body& body, const Estimate& e, const Gridded& grid, ChooseWork& work, Chosen* out) {
  const auto& n = body.numbers.loops.explore;
  out->told = false;
  if (!e.began) return;
  // (all the floor he knew was let go: what he looked at down at it from here is to be looked at again)
  if (grid.footed.let_go != out->floor_let_go) {
    out->floor_let_go = grid.footed.let_go;
    for (int p = 0; p < kPans; p++)
      for (int t = 1; t < kTilts; t++) out->looked[p][t].any = false;
  }
  look_kept(body, e, out);
  head_rate(body, e, out);
  if (n.choose_every > 1 && e.pictures % (uint32_t)n.choose_every != 0) return;
  const Grid& g = grid.own;
  Scorer s{body, n, e, g, grid.footed.now, work, out, {}};
  s.survey();
  s.looks();
  s.turns();
  if (!e.astray() && g.cell_mm > 0) s.walks();
  const Best* best = nullptr;
  for (int a = KILO_ACT_LOOK; a <= KILO_ACT_FIND; a++)
    if (s.best[a].score >= n.least_score && (best == nullptr || s.best[a].score > best->score)) best = &s.best[a];
  state::Choice c = best != nullptr ? best->c : state::Choice();
  const state::Choice& was = out->now;
  // (a walk's turn is to its place as he stands now: the same place is the same walk)
  const bool walk = c.act == KILO_ACT_WALK || c.act == KILO_ACT_PASS;
  const bool same = c.act == was.act && c.pan == was.pan && d_fabs(c.tilt - was.tilt) < 1 && c.sweep == was.sweep && c.x == was.x && c.y == was.y && (walk || c.turn == was.turn);
  if (same) c.turn = was.turn, c.leg_mm = d_min(c.leg_mm, was.leg_mm);  // (asked as it was first chosen, no further)
  uint16_t placed = 0;
  for (int i = 0; i < kLandmarks; i++) placed = (uint16_t)(placed + e.landmark[i].placed());
  c.serial = same ? was.serial : (uint16_t)(was.serial == 0xFFFF ? 1 : was.serial + 1);
  c.frame = e.frame, c.lost = e.astray(), c.placed = placed;
  out->now = c;
  if (same) return;
  out->told = true;
  kilo_rec_act_choice_t& r = out->c;
  r = {};
  r.frame = e.frame, r.serial = c.serial, r.act = c.act;
  r.flags = (uint8_t)((e.astray() ? KILO_ACT_FLAGS_LOST : 0) | (g.cell_mm > 0 ? 0 : KILO_ACT_FLAGS_NO_GRID) | (c.sweep ? KILO_ACT_FLAGS_SWEEP : 0));
  r.pan = (int8_t)d_round(c.pan), r.tilt = (int8_t)d_round(c.tilt), r.turn = s16(c.turn * 10), r.x = s16(c.x), r.y = s16(c.y);
  r.gain = u16(c.gain * 10), r.cost = u16(c.cost_s * 100);
  r.known = g.known, r.walkable = g.walkable, r.placed = placed, r.weak = (uint8_t)(s.weak_n > 0xFF ? 0xFF : s.weak_n);
  for (int a = KILO_ACT_LOOK; a <= KILO_ACT_FIND; a++) r.score[a - KILO_ACT_LOOK] = u16(s.best[a].score * 100);
}

}  // namespace map
}  // namespace kilo
