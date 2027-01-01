#include "map/footing.h"
#include "engine/posture.h"
#include "map/num.h"
#include "planner/fmath.h"

namespace kilo {
namespace map {

namespace {

using planner::real;
constexpr int kSpots = Footing::kSpots;

double sine(double a) { return (double)planner::m_sin((real)a); }
double cosine(double a) { return (double)planner::m_cos((real)a); }
double root(double a) { return (double)planner::m_sqrt((real)a); }
uint16_t u16(double v) { return (uint16_t)d_round(d_clamp(v, 0, 65535)); }

// His four feet as he stands, from his body's origin (mm: ahead, left): the front ones under his shoulders.
void feet_of(const ModelNumbers& n, double feet[4][2]) {
  const double back = n.params.leg_lb_mm, half = n.params.leg_w_mm / 2.0;
  const double at[4][2] = {{0, half}, {0, -half}, {-back, half}, {-back, -half}};
  for (int k = 0; k < 4; k++) feet[k][0] = at[k][0], feet[k][1] = at[k][1];
}

// How far a place may lie from where the frame has it, across a line whose normal is (nx, ny): what its source may have
// it off, and what his steps and the gyro may have carried him wrong since it was taken.
double off_across(const Footing& f, const Footing::Spot& s, double nx, double ny) {
  const double far = root((s.x - f.x) * (s.x - f.x) + (s.y - f.y) * (s.y - f.y));
  const double across = nx * nx * (f.mxx - s.mxx) + 2 * nx * ny * (f.mxy - s.mxy) + ny * ny * (f.myy - s.myy);
  return s.off + d_fabs(s.tx * nx + s.ty * ny) + root(d_max((f.carried - s.carried) * across, 0)) + far * (f.swung - s.swung);
}
// ... and at most, whichever way.
double age(const Footing& f, const Footing::Spot& s) {
  const double far = root((s.x - f.x) * (s.x - f.x) + (s.y - f.y) * (s.y - f.y));
  return f.carried - s.carried + far * (f.swung - s.swung);
}
double unsure(const Footing& f, const Footing::Spot& s) { return s.off + root((double)s.tx * s.tx + (double)s.ty * s.ty) + age(f, s); }

// The lines about the places: their hull, the ground to the left of each line (Andrew's chain); of the places of this
// stand, of the last two, of the last three, and of all.
// stood_mm: where a foot stood is taken that far about the foot ([loops.footing] stood_mm: the foot is somewhere in it).
// That much about a foot is floor for the ground between places where feet stood; it is not ground anything heard. So a
// line that runs from such a place to one of another kind is drawn in by it at that end: it runs from the foot itself,
// and what lies beside the foot, towards an edge nobody heard, is not floor he knows.
void enclose(Footed* out, double stood_mm) {
  Footing& f = out->now;
  for (bool& v : out->vertex) v = false;
  uint8_t order[kSpots];
  for (int i = 0; i < f.n; i++) {
    int at = i;
    for (; at > 0; at--) {
      const Footing::Spot &a = f.spot[order[at - 1]], &b = f.spot[i];
      if (a.x < b.x || (a.x == b.x && a.y <= b.y)) break;
      order[at] = order[at - 1];
    }
    order[at] = (uint8_t)i;
  }
  const auto cross = [&f](int o, int a, int b) {
    return ((double)f.spot[a].x - f.spot[o].x) * ((double)f.spot[b].y - f.spot[o].y) - ((double)f.spot[a].y - f.spot[o].y) * ((double)f.spot[b].x - f.spot[o].x);
  };
  for (int level = 0; level < Footing::kHulls; level++) {
    f.edges[level] = 0;
    const bool all = level == Footing::kLevels - 1, stood = level == Footing::kStood;
    uint8_t of[kSpots], hull[2 * kSpots];
    int m = 0, k = 0;
    for (int i = 0; i < f.n; i++)
      if (stood ? f.spot[order[i]].kind == Footing::STOOD : all || (uint16_t)(f.stand - f.spot[order[i]].stand) <= level) of[m++] = order[i];
    if (m < 3) continue;
    for (int i = 0; i < m; i++) {
      while (k >= 2 && cross(hull[k - 2], hull[k - 1], of[i]) <= 0) k--;
      hull[k++] = of[i];
    }
    for (int i = m - 2, lower = k + 1; i >= 0; i--) {
      while (k >= lower && cross(hull[k - 2], hull[k - 1], of[i]) <= 0) k--;
      hull[k++] = of[i];
    }
    k--;  // (the last is the first again)
    if (k < 3) continue;
    for (int i = 0; i < k && f.edges[level] < kSpots; i++) {
      const Footing::Spot &a = f.spot[hull[i]], &b = f.spot[hull[(i + 1) % k]];
      out->vertex[hull[i]] = true;
      // (the ground is to the left of the line: across it, outward, is to its right)
      const double dx = (double)b.x - a.x, dy = (double)b.y - a.y, len = root(dx * dx + dy * dy);
      if (!(len > 0)) continue;
      const double nx = dy / len, ny = -dx / len;
      const bool mixed = (a.kind == Footing::STOOD) != (b.kind == Footing::STOOD);
      f.edge[level][f.edges[level]++] = {a.x,
                                         a.y,
                                         b.x,
                                         b.y,
                                         (float)(off_across(f, a, nx, ny) + (mixed && a.kind == Footing::STOOD ? stood_mm : 0)),
                                         (float)(off_across(f, b, nx, ny) + (mixed && b.kind == Footing::STOOD ? stood_mm : 0))};
    }
  }
}

void in_frame(const Footing& f, double ahead, double left, double* x, double* y) {
  const double c = cosine(f.th), s = sine(f.th);
  *x = f.x + c * ahead - s * left, *y = f.y + s * ahead + c * left;
}

// A place said to be floor, as it lies from him: off by `off` any way, and by (across_ahead, across_left) more along
// that line alone. One of its kind that near is that one, told again.
bool put(Footed* out, double same, uint8_t kind, double ahead, double left, double off, double across_ahead = 0, double across_left = 0) {
  Footing& f = out->now;
  double x, y;
  in_frame(f, ahead, left, &x, &y);
  const double c = cosine(f.th), sn = sine(f.th);
  Footing::Spot is;
  is.x = (float)x, is.y = (float)y, is.off = (float)off;
  is.tx = (float)(c * across_ahead - sn * across_left), is.ty = (float)(sn * across_ahead + c * across_left);
  is.carried = (float)f.carried, is.mxx = (float)f.mxx, is.mxy = (float)f.mxy, is.myy = (float)f.myy, is.swung = (float)f.swung;
  is.kind = kind, is.stand = f.stand;
  for (int i = 0; i < f.n; i++) {
    Footing::Spot& s = f.spot[i];
    const double apart2 = (s.x - x) * (s.x - x) + (s.y - y) * (s.y - y);
    if (s.kind != kind || apart2 > same * same) continue;
    // (it stands for this one too, unless this says it better by more than the two lie apart. Taken before his steps
    // last carried him, it gives way to this one when this says it no worse: so what he hears as he walks goes on
    // ahead of him, and each stand's places take the place of the last stand's beside them)
    const bool before = s.carried < is.carried;
    if (before ? unsure(f, is) > unsure(f, s) + root(apart2) : unsure(f, s) <= unsure(f, is) + root(apart2)) return false;
    s = is;
    return true;
  }
  // (It lies in floor he knows. Not so for the floor's echo while that floor rests on assumption: what is heard is
  // kept, for it is what is left when the floor is known to answer and what was assumed is let go.)
  if (kind != Footing::STOOD && (kind != Footing::HEARD || !f.assumed) && footing_room(f, ahead, left) >= 0) return false;
  int at = f.n;
  if (f.n == kSpots) {  // full: the one that may be furthest off goes, of those no line runs through first
    at = 0;
    for (int i = 1; i < f.n; i++)
      if (out->vertex[i] != out->vertex[at] ? !out->vertex[i] : age(f, f.spot[i]) > age(f, f.spot[at])) at = i;
  } else {
    f.n++;
  }
  f.spot[at] = is;
  out->vertex[at] = true;  // (until the lines are drawn again)
  return true;
}

void forget(Footed* out) {
  Footing& f = out->now;
  f.n = 0;
  for (int& edges : f.edges) edges = 0;
  f.assumed = false;
  out->stood_at = out->assumed_at = -1;
  out->stood = Footed::Readings();
}

// Places of one list added to another, each once, as far as there is room; and the counts of a stand's readings.
void add(const Footing::Spot* from, int n, Footing::Spot* to, int* of) {
  for (int i = 0; i < n && *of < kSpots; i++) {
    bool has = false;
    for (int j = 0; j < *of && !has; j++) has = to[j].kind == from[i].kind && to[j].x == from[i].x && to[j].y == from[i].y;
    if (!has) to[(*of)++] = from[i];
  }
}
void add(const Footed::Readings& from, Footed::Readings* to) {
  const auto sum = [](uint16_t a, uint16_t b) { return (uint16_t)(a + b < 0xFFFF ? a + b : 0xFFFF); };
  for (int k = 0; k < Footing::kLooks; k++) {
    to->sounded[k] = sum(to->sounded[k], from.sounded[k]), to->echoed[k] = sum(to->echoed[k], from.echoed[k]);
    to->neared[k] = sum(to->neared[k], from.neared[k]);
  }
}

// What sight says of whether he has been moved since it had him at a place, his feet having taken him nowhere. It can say so
// only by what it has held in the same map since then (Estimate::held_since_s): MOVED when he is further from there than
// same_mm, for a place as far from him as his hind feet are.
enum class Since { UNSEEN, STANDS, MOVED };
Since since(const ModelNumbers& n, const Estimate& e, const Footed::At& at) {
  if (e.astray() || at.adrift != e.adrift || at.let_go != e.let_go || e.held_since_s > at.time_s) return Since::UNSEEN;
  const double off = root((e.x - at.x) * (e.x - at.x) + (e.y - at.y) * (e.y - at.y)) * e.scale;
  return off + d_fabs(wrapped(e.th - at.th)) * n.params.leg_lb_mm <= n.loops.footing.same_mm ? Since::STANDS : Since::MOVED;
}

Footed::At at_now(const Estimate& e) { return {true, e.adrift, e.let_go, e.x, e.y, e.th, e.time_s}; }

// What he knows of the floor is set aside: from here on he may have been moved with nothing to show it. Where sight had him
// stays as it was while something is still set aside from before.
void set_aside(const Estimate& e, Footed* out) {
  Footed::Before& b = out->before;
  if (!b.at.any) b = Footed::Before(), b.at = at_now(e);
  add(out->now.spot, out->now.n, b.spot, &b.n);
  add(out->stood, &b.stood);
}

// The places of a kind are let go. True: there were some.
bool drop(Footed* out, uint8_t kind) {
  Footing& f = out->now;
  bool any = false;
  for (int i = 0; i < f.n;) {
    if (f.spot[i].kind != kind) {
      i++;
      continue;
    }
    f.spot[i] = f.spot[--f.n], out->vertex[i] = out->vertex[f.n];
    any = true;
  }
  return any;
}

// Marks on the floor that are in the picture now: where each one's ray meets the floor, when the map has it there too.
bool marks(const state::Body& body, const Estimate& e, Footed* out) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.footing;
  const View& v = e.last_view;
  double hx, hy, cov[3][3];
  e.world(&hx, &hy, cov);
  const double c = cosine(e.th), s = sine(e.th);
  bool any = false;
  for (int i = 0; i < e.last_n; i++) {
    if (e.last[i].slot == kNone) continue;
    const Landmark& l = e.landmark[e.last[i].slot];
    float p[3];
    if (!l.placed() || !e.place(l, p) || !(d_fabs(p[2]) < num.loops.map.range_floor_mm)) continue;
    if (!(e.scale / l.rho * root(l.var) / l.rho <= num.loops.grid.landmark_sd_mm)) continue;
    float m[3], d[3];
    ray(body, e.last[i].u, e.last[i].v, m);
    mul(v.A, m, d);
    if (!(d[2] < -0.05f)) continue;  // (it looks level or up: no place on the floor)
    const double t = -v.c[2] / d[2], ahead = v.c[0] + t * d[0], left = v.c[1] + t * d[1];
    if (ahead * ahead + left * left > n.seen_most_mm * n.seen_most_mm) continue;
    // ... and from him by the map
    const double mx = c * (p[0] - hx) + s * (p[1] - hy), my = -s * (p[0] - hx) + c * (p[1] - hy);
    if ((mx - ahead) * (mx - ahead) + (my - left) * (my - left) > n.seen_off_mm * n.seen_off_mm) continue;
    any = put(out, n.same_mm, Footing::SEEN, ahead, left, num.loops.grid.landmark_sd_mm) || any;
  }
  if (any) out->now.assumed = true;
  return any;
}

// Whether he stands on his four feet as the model has them: level, and as high as he stands.
bool stands(const state::Body& body, const Estimate& e) {
  if (!e.heard.level) return false;
  const state::Where& how = e.heard.how;
  const double level = body.numbers.loops.footing.level_deg;
  if (d_fabs(how.pitch) > level || d_fabs(how.roll) > level) return false;
  state::Moment m;
  engine::posture_moment(KILO_POSTURE_STAND, &m);
  const double high = state::height_of(body, m, how.pitch, how.roll);
  return d_fabs(how.height - high) <= high * body.numbers.loops.footing.height_pct / 100;
}

}  // namespace

// His steps are taken at the model's share of his feet's push (model_share: nothing here says which gait pushes, and
// nothing of sight is asked). The share he really goes has lain as far from that as [loops.map] share_off_most in the
// recorded walks: so far a step may carry him further, or less far, along the way he goes.
double carry_mm_mm(const ModelNumbers& n) { return n.loops.map.share_off_most / model_share(n); }
// (what a turn turns him about is not measured: his shoulders or the middle of his feet, half his legs' length apart)
double carry_mm_rad(const ModelNumbers& n) { return n.params.leg_lb_mm / 2.0; }

double step_mm(const ModelNumbers& n) {
  double most = 0;
  for (const auto stride : n.loops.gaits.stride_mm) most = d_max(most, (double)stride);
  return most / 2;
}

double beam_down_deg(const state::Body& body, const state::Where& how, const state::Head& head) {
  const View v = view_of(body, how, head);
  return (double)planner::m_atan2((real)-v.beam[2], planner::m_sqrt((real)(v.beam[0] * v.beam[0] + v.beam[1] * v.beam[1]))) / kRad;
}

int look_down(const ModelNumbers& n, double down_deg) {
  const auto& looks = n.loops.explore.look_down_deg;
  static_assert(sizeof looks / sizeof looks[0] == Footing::kLooks, "the looks down are [loops.explore] look_down_deg");
  if (!(down_deg > n.model.sensor.ultrasonic_floor_tilt_deg)) return -1;
  int k = 0;
  for (int i = 1; i < Footing::kLooks; i++)
    if (down_deg >= (looks[i - 1] + looks[i]) / 2) k = i;
  return k;
}

double tilt_for(const state::Body& body, const state::Where& how, double pan, double down_deg) {
  // (the further down the head is told, the further down the beam looks: halved until it is found to a tenth of a degree)
  double lo = KILO_JOINT_HEAD_TILT_LO, hi = 0;
  if (beam_down_deg(body, how, {pan, lo}) <= down_deg) return lo;
  if (beam_down_deg(body, how, {pan, hi}) >= down_deg) return hi;
  for (int k = 0; k < 10; k++) {
    const double mid = (lo + hi) / 2;
    (beam_down_deg(body, how, {pan, mid}) > down_deg ? lo : hi) = mid;
  }
  return (lo + hi) / 2;
}

namespace {
// ... by the lines about the places of `from` to `to` (state::Footing: of the last stands, of all, of where he stood).
double room_in(const Footing& f, int from, int to, double ahead, double left) {
  double x, y, best = -1e9;
  in_frame(f, ahead, left, &x, &y);
  for (int level = from; level <= to; level++) {
    if (f.edges[level] < 3) continue;
    // Each line may truly run anywhere within what its ends may be off, a share of each by how far along it: so the
    // place is surely inside when it is inside every line and further from each, as the line runs between its two ends
    // and no further, than the line may be off where it is nearest. (Not from the line carried on past its ends: there
    // it is the next lines that bound the ground, and a far line that points past a place says nothing of it.)
    double room = 1e9, inside = 1e9;
    for (int i = 0; i < f.edges[level]; i++) {
      const Footing::Edge& e = f.edge[level][i];
      const double dx = (double)e.bx - e.ax, dy = (double)e.by - e.ay, len2 = dx * dx + dy * dy;
      if (!(len2 > 0)) continue;
      const double len = root(len2), in = (dx * (y - e.ay) - dy * (x - e.ax)) / len;
      const double u = d_clamp((dx * (x - e.ax) + dy * (y - e.ay)) / len2, 0, 1);
      const double off = e.a_off + u * (e.b_off - e.a_off), qx = e.ax + u * dx - x, qy = e.ay + u * dy - y;
      room = d_min(room, root(qx * qx + qy * qy) - off);
      inside = d_min(inside, in);
    }
    // (beyond a line it is not floor he knows at all)
    best = d_max(best, inside < 0 ? d_min(inside, room) : room);
  }
  return best;
}
}  // namespace

double footing_room(const Footing& f, double ahead, double left) { return room_in(f, 0, Footing::kHulls - 1, ahead, left); }
double footing_stood(const Footing& f, double ahead, double left) { return room_in(f, Footing::kStood, Footing::kStood, ahead, left); }

namespace {
// How far straight ahead the floor he knows holds his four feet, mm of their way, looked at as far as `far`; back: how
// far straight back the ground his feet have stood on does (nothing looks behind him: state::Footing kStood).
// turned_deg: after a turn on the spot by that much.
double reach_of(const ModelNumbers& n, const Footing& f, double far, bool back, double turned_deg) {
  double feet[4][2];
  feet_of(n, feet);
  const double way = back ? -1 : 1, by = n.loops.footing.way_step_mm > 0 ? n.loops.footing.way_step_mm : 10;
  // (a turn first: about his shoulders or the middle of his feet, so he may then stand as far from where this has him
  // as the chord between the two)
  const double c = cosine(turned_deg * kRad), s = sine(turned_deg * kRad), turned = 2 * carry_mm_rad(n) * d_fabs(sine(turned_deg * kRad / 2));
  double reach = -1;
  for (double t = 0;; t += by) {
    if (t > far) t = far;  // (and its very end)
    bool ok = true;
    for (int k = 0; k < 4 && ok; k++) {
      const double x = feet[k][0] + way * t, y = feet[k][1];
      ok = (back ? footing_stood(f, c * x - s * y, s * x + c * y) : footing_room(f, c * x - s * y, s * x + c * y)) >= turned;
    }
    if (!ok) break;
    reach = t;
    if (t >= far) break;
  }
  return reach;
}
}  // namespace

double at_speed(const ModelNumbers& n, double mm, double mm_s) {
  const double full = n.loops.explore.walk_mm_s;
  return mm_s < 0 || mm_s >= full || !(full > 0) ? mm : mm * mm_s / full;
}

double step_mm(const ModelNumbers& n, double mm_s) { return at_speed(n, step_mm(n), mm_s); }

double walk_least_mm_s(const ModelNumbers& n) { return n.loops.explore.stride_least_mm / (n.loops.gaits.cycle_ticks[0] * KILO_TICK_MS / 1000.0); }

double footing_ahead(const ModelNumbers& n, const Footing& f, double most, bool back, double turned_deg, double mm_s) {
  // His steps may carry him further than he asks, by carry_mm_mm of the way, and a foot lands a step's length ahead of
  // that: the ground is asked as far as that takes each foot.
  const double step = step_mm(n, mm_s), far = (most + step) * (1 + carry_mm_mm(n));
  const double reach = reach_of(n, f, far, back, turned_deg);
  // (whole: said as that, not as what the sums round it to)
  return reach >= far ? most : d_clamp(reach / (1 + carry_mm_mm(n)) - step, 0, most);
}

Leg footing_leg(const ModelNumbers& n, const Footing& f, double most, bool back, double turned_deg) {
  const auto& x = n.loops.explore;
  const double carry = 1 + carry_mm_mm(n), full = x.walk_mm_s;
  if (!(full > 0)) return {};
  const double reach = reach_of(n, f, (most + step_mm(n)) * carry, back, turned_deg);
  // the way asked, a step's length and the stale way, each by the speed v: reach / carry - step(v) - fresh_s v >= least(v)
  const double v = d_min(full, reach / carry / ((step_mm(n) + x.leg_least_mm) / full + x.fresh_s));
  // (slower than he walks elsewhere only on a floor that does not answer the shallow look: footing.h)
  if (!(v >= (heard_near(f) ? walk_least_mm_s(n) : full))) return {};
  Leg leg;
  leg.mm_s = v, leg.mm = d_min(most, reach / carry - step_mm(n, v)) - x.fresh_s * v;
  return leg;
}

double leg_mm_s(const ModelNumbers& n, const Footing& f, const Leg& leg, double go) {
  const auto& x = n.loops.explore;
  if (!heard_near(f) || !(x.leg_least_mm > 0)) return leg.mm_s;
  return d_min(leg.mm_s, d_max(walk_least_mm_s(n), go * x.walk_mm_s / x.leg_least_mm));
}

bool leg_worth(const ModelNumbers& n, const Leg& leg, double go) {
  return leg.mm > 0 && d_round(go) >= d_round(at_speed(n, n.loops.explore.leg_least_mm, leg.mm_s));
}

double footing_turn(const ModelNumbers& n, const Footing& f, double deg) {
  double feet[4][2];
  feet_of(n, feet);
  const double far = d_fabs(deg), way = deg < 0 ? -1 : 1, by = n.loops.footing.turn_step_deg > 0 ? n.loops.footing.turn_step_deg : 5;
  // the two places a turn may turn him about: his shoulders, and the middle of his feet
  const double pivot[2] = {0, -n.params.leg_lb_mm / 2.0};
  // a step's length along the swing of the foot that swings widest
  const double swing = root((double)n.params.leg_lb_mm * n.params.leg_lb_mm + (double)n.params.leg_w_mm * n.params.leg_w_mm / 4);
  const double step = step_mm(n) / swing / kRad;
  double reach = -1;
  for (double a = 0;; a += by) {
    if (a > far + step) a = far + step;  // (and its very end)
    const double c = cosine(way * a * kRad), s = sine(way * a * kRad);
    bool ok = true;
    for (int p = 0; p < 2 && ok; p++)
      for (int k = 0; k < 4 && ok; k++) {
        const double rx = feet[k][0] - pivot[p], ry = feet[k][1];
        ok = footing_room(f, pivot[p] + c * rx - s * ry, s * rx + c * ry) >= 0;
      }
    if (!ok) break;
    reach = a;
    if (a >= far + step) break;
  }
  return reach >= far + step ? far : d_clamp(reach - step, 0, far);
}

double footing_about(const ModelNumbers& n, const Footing& f) {
  double feet[4][2], room = 1e9;
  feet_of(n, feet);
  for (int k = 0; k < 4; k++) room = d_min(room, footing_room(f, feet[k][0], feet[k][1]));
  return room;
}

void footing_now(const state::Body& body, const Estimate& e, const Sounding& echo, Footed* out) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.footing;
  Footing& f = out->now;
  out->told = false;
  bool changed = false, cleared = false;
  // ---- his steps since the last picture carry him on in it ----
  // (tipped further than he ever is on his feet: a hand has him, or he sits or lies; what he knew is of before it)
  const double level = n.level_deg;
  // (not while a posture of his own has him sit: his feet stay where they stand, and what he knew is kept for when he is up)
  const bool tipped = !e.heard.posed && (d_fabs(e.heard.how.pitch) > level || d_fabs(e.heard.how.roll) > level);
  const double ahead = e.stepped.ahead - out->ahead;
  // While his feet push him nowhere and the gyro turns him less than a turn on the spot does (still_deg a picture), his
  // feet stand where they stood: he has not turned, whatever the gyro reads (what it reads at rest is not known to the
  // last, and would turn the floor he knows under him and let it go while he only stands and looks, or plays a small
  // move of his own).
  const bool planted = ahead == 0 && d_fabs(e.stepped.turned - out->turned) < n.still_deg * kRad;
  const double turned = planted ? 0 : e.stepped.turned - out->turned;
  // Sight no longer knows where he is, where it did at the picture before: something may have moved him that neither
  // his steps nor his attitude show (a hand that lifts him and keeps him level). Sight does not place the floor he
  // knows, but it is a witness to his having been moved, and the one there is for that. While it does not know there is
  // none: what he takes for floor then is no floor either once it knows again, until it has said that he was not moved.
  const bool turned_astray = e.astray() != out->astray;
  out->astray = e.astray();
  const bool moved = !out->began || e.thrown != out->thrown || e.stepped.breaks != out->breaks || tipped || e.heard.mode_began != out->mode_began;
  // ... and while it knows, it says so itself: his feet took him nowhere, and he is somewhere else.
  const bool carried = out->at.any && planted && since(num, e, out->at) == Since::MOVED;
  if (moved || carried || !planted) out->before = Footed::Before();
  else if (turned_astray) set_aside(e, out);
  const bool other_map = out->at.adrift != e.adrift || out->at.let_go != e.let_go;
  if (moved || carried || turned_astray || !planted || other_map) out->at = Footed::At();
  if (!out->at.any && !e.astray()) out->at = at_now(e);
  if (moved || carried || turned_astray) {
    cleared = f.n > 0;
    forget(out);
    out->let_go++;
    out->mode_began = e.heard.mode_began;
  } else if (!planted) {
    if (ahead != 0 || turned != 0) {
      // a step is off along the way he goes; a turn has him go aside of the way he heads, by where it turned him about
      const double mid = f.th + turned / 2, c = cosine(mid), s = sine(mid);
      const double step = d_fabs(ahead) * carry_mm_mm(num), swing = d_fabs(turned) * carry_mm_rad(num);
      f.x += ahead * c, f.y += ahead * s, f.th = wrapped(f.th + turned);
      f.mxx += step * c * c + swing * s * s, f.mxy += (step - swing) * c * s, f.myy += step * s * s + swing * c * c;
      f.carried += step + swing;
      changed = true;
    }
    // (how well the gyro's rest reading is known: unsure of it, he is turned the longer the more)
    const double dt = e.time_s - out->time_s, swung = dt > 0 ? d_sqrt(d_max(e.P[3][3], 0)) * dt : 0;
    f.swung += swung;
    out->swung_said += swung;
    if (out->swung_said > kRad / 2) out->swung_said = 0, changed = true;
  }
  out->began = true, out->ahead = e.stepped.ahead, out->turned = e.stepped.turned, out->thrown = e.thrown, out->breaks = e.stepped.breaks;
  out->time_s = e.time_s;
  // What is set aside is floor again where sight has him standing where he stood then, and gone for good where not.
  const Since is = out->before.at.any ? since(num, e, out->before.at) : Since::UNSEEN;
  if (is == Since::STANDS) add(out->before.spot, out->before.n, f.spot, &f.n), add(out->before.stood, &out->stood), changed = true;
  if (is != Since::UNSEEN || (!e.astray() && (out->before.at.adrift != e.adrift || out->before.at.let_go != e.let_go))) out->before.at.any = false;
  // (thrown, where he comes to rest is where he stands from then on)
  if (e.astray() && !e.thrown_now && !out->before.at.any) set_aside(e, out);
  // ---- whether the floor answers (footing.h) ----
  constexpr int kSteep = Footing::kLooks - 1;
  if (e.heard.lifted != out->lifted) {  // a hand had him, or his servos were off: he may stand on another floor
    out->lifted = e.heard.lifted;
    for (int k = 0; k < Footing::kLooks; k++) f.heard_share[k] = 0, f.looked[k] = false, f.looked_at[k] = 0;
    f.answers = f.silent = f.wide = f.smooth = false;
    out->between_tried = out->between_heard = false;
  }
  const bool stepped = ahead != 0 || d_fabs(turned) >= n.still_deg * kRad;
  if (stepped) {
    out->stepped = true;
    out->stood = Footed::Readings();
  }
  // (whether this look's echo is taken for the floor is judged before this reading is counted in: one echo makes no floor)
  const bool taken = echo.fresh && echo.any && answers(num, f, echo.look);
  if (echo.fresh && echo.look >= 0 && echo.look < Footing::kLooks && !e.thrown_now && !e.heard.posed) {
    float& share = f.heard_share[echo.look];
    share += (float)(((echo.any ? 1.0 : 0.0) - share) / (n.answer_readings > 1 ? n.answer_readings : 1));
    f.looked[echo.look] = true, f.looked_at[echo.look] = f.carried;
    if (out->stood.sounded[echo.look] < 0xFFFF)
      out->stood.sounded[echo.look]++, out->stood.echoed[echo.look] = (uint16_t)(out->stood.echoed[echo.look] + echo.any), out->stood.neared[echo.look] = (uint16_t)(out->stood.neared[echo.look] + echo.near);
    // It does answer: the steepest look has its echo (little else can stand where that is expected), or a shallower one
    // has had it over as many readings at one stand as a silent floor is assumed after (nothing that stands is so wide).
    // What was assumed of it is let go; what may still be assumed of a smooth one is below.
    const bool sure = echo.look == kSteep ? answers(num, f, kSteep) : out->stood.echoed[echo.look] >= n.assume_readings;
    if (!f.answers && echo.any && sure) {
      f.answers = true;
      f.assumed = f.silent = false;
      changed = drop(out, Footing::ASSUMED) || changed;
      changed = drop(out, Footing::SEEN) || changed;
    }
    // ... and it is heard a leg ahead, as wide as he goes, once the shallowest look has answered so.
    if (!f.wide && echo.any && echo.look == 0 && sure) f.wide = true, f.smooth = false;
    // ... and smooth where that look, held from side to side at this stand, has had not one echo of the floor.
    if (!f.wide && echo.look == 0 && out->stood.sounded[0] >= n.assume_readings && out->stood.echoed[0] == 0) f.smooth = true;
    if (echo.look > 0 && echo.look < kSteep) {
      out->between_tried = out->between_tried || out->stood.sounded[echo.look] >= n.assume_readings;
      // (heard is more than now and then: over a corner it hears the floor in part of its way from side to side, on a smooth
      // floor nowhere. What was assumed until then is let go.)
      const bool heard = sure || (out->stood.sounded[echo.look] >= n.assume_readings && out->stood.echoed[echo.look] > n.end_share * out->stood.sounded[echo.look]);
      if (echo.any && heard && !out->between_heard) out->between_heard = true, changed = drop(out, Footing::ASSUMED) || changed;
    }
  }
  for (int i = 0; i < f.n;) {
    if (age(f, f.spot[i]) <= n.carry_most_mm) {
      i++;
      continue;
    }
    f.spot[i] = f.spot[--f.n], out->vertex[i] = out->vertex[f.n];
    changed = true;
  }
  if (changed) enclose(out, n.stood_mm);
  // ---- what says floor at this picture ----
  bool more = false;
  const bool still = ahead == 0 && d_fabs(turned) < n.still_deg * kRad;
  if (e.thrown_now) {
    // (nothing is taken while something his steps do not explain has him)
  } else {
    // (he stands somewhere else than last once his feet have pushed him or he has turned: not for what the gyro's noise
    // adds to how far he may have been carried while a stream of keys has him and he stands)
    if (still && stands(body, e) && (out->stood_at < 0 || out->stepped)) {
      if (out->stood_at >= 0) f.stand++;
      out->stepped = false;
      const double about = n.stood_mm, back = num.params.leg_lb_mm + about, half = num.params.leg_w_mm / 2.0 + about;
      const double corner[4][2] = {{about, half}, {about, -half}, {-back, half}, {-back, -half}};
      for (const auto& c : corner) more = put(out, n.same_mm, Footing::STOOD, c[0], c[1], 0) || more;
      out->stood_at = f.carried;
    }
    if (more) enclose(out, n.stood_mm), more = false, changed = true;
    if (taken && !e.heard.posed) {
      // An echo of the floor: as far from the sensor as it is long (to same_mm: a place that near is the same one), and
      // somewhere across the beam: off its axis by no more than the cone is wide there and the head has moved since
      // the picture before.
      const double dx = echo.ahead - echo.from_ahead, dy = echo.left - echo.from_left, far = root(dx * dx + dy * dy);
      const double across = echo.reading * (sine(num.model.sensor.ultrasonic_cone_deg * kRad) + echo.swept_deg * kRad);
      if (far > 0) more = put(out, n.heard_apart_mm, Footing::HEARD, echo.ahead, echo.left, n.same_mm, -dy / far * across, dx / far * across);
    }
    if (more) enclose(out, n.stood_mm), more = false, changed = true;
    // A mark is known to lie on the floor only through the map and where it has him: never where the sensor can say
    // floor, and only while enough of the map holds to say where he is. On a floor that has been looked at steeply
    // and stayed silent, marks widen what is taken on assumption.
    if (f.silent && !e.astray() && e.held_since_s < Estimate::kNotHeld && e.last_level && !e.heard.posed && marks(body, e, out)) enclose(out, n.stood_mm), changed = true;
    // A floor that has never answered: once the steepest look has been held from side to side at this stand
    // (assume_readings new readings of it) with no echo from where a floor could answer from, the ground assumed_mm
    // about his feet is taken as floor on assumption. (An echo from there that is not his own floor's, by the narrow
    // rule, is no silence: something answers, and nothing is assumed of it.)
    // A floor that answers the steep look alone (a smooth one: heard_near): that echo is of the ground under his head,
    // and says nothing of the ground his feet go on beside and beyond it, as on a floor that never answers. There too
    // the ground about his feet is taken on assumption, by the owner's decision, once the steep look has been held from
    // side to side at this stand and the floor answered it all the way: its echo in at least answer_share of the
    // readings, and no echo of it, or one from beyond, in no more than end_share of them. Where more of them got
    // none, the floor ends under his head: nothing is assumed at this stand, and he does not go past it.
    // And only where the look between the two has been tried and has had the floor's echo in no more than end_share of its
    // readings: a floor that answers that one is no smooth one, and where it heard nothing it looked past the floor's end,
    // over an edge or a corner he was set down before. On such a floor he goes by what he hears alone.
    const double looked = out->stood.sounded[kSteep], beyond = looked - out->stood.neared[kSteep];
    const bool never = !f.answers && out->stood.neared[kSteep] == 0;
    const bool below = heard_near(f) && out->between_tried && !out->between_heard && out->stood.echoed[kSteep] >= n.answer_share * looked && beyond <= n.end_share * looked;
    if ((never || below) && !stepped && stands(body, e) && out->stood.sounded[kSteep] >= n.assume_readings && out->assumed_at != f.carried) {
      const double about = n.assumed_mm, back = num.params.leg_lb_mm + about, half = num.params.leg_w_mm / 2.0 + about;
      const double corner[4][2] = {{about, half}, {about, -half}, {-back, half}, {-back, -half}};
      if (drop(out, Footing::ASSUMED)) enclose(out, n.stood_mm);  // (what was assumed at the last stand is taken anew from this one)
      for (const auto& c : corner) put(out, n.same_mm, Footing::ASSUMED, c[0], c[1], 0);
      f.assumed = true, f.silent = never, out->assumed_at = f.carried;
      enclose(out, n.stood_mm), changed = true;
    }
  }
  {  // (what he knows rests on assumption while such a place is among it)
    bool any = false;
    for (int i = 0; i < f.n; i++) any = any || f.spot[i].kind == Footing::ASSUMED || f.spot[i].kind == Footing::SEEN;
    f.assumed = any;
  }
  out->changed = changed || cleared;
  out->unsaid = out->unsaid || out->changed;
  if (!out->unsaid && out->said) return;  // (what it holds is what it held)
  // (what it lets him do is asked of every line about it: worked out for the record when it is let go, and else every
  // floor_every pictures, not at each one a look from side to side adds a place in)
  if (!cleared && out->said && n.floor_every > 1 && e.pictures % (uint32_t)n.floor_every != 0) return;
  out->unsaid = false;
  // ---- said when what it lets him do is another thing ----
  kilo_rec_footing_t& r = out->r;
  r = {};
  r.frame = e.frame;
  for (int i = 0; i < f.n; i++)
    (f.spot[i].kind == Footing::STOOD ? r.stood : f.spot[i].kind == Footing::HEARD ? r.heard : f.spot[i].kind == Footing::SEEN ? r.seen : r.assumed)++;
  // (how far it holds his feet, walking as fast as it lets him: footing_leg)
  const auto& x = num.loops.explore;
  const auto held = [&](bool back) {
    const Leg leg = footing_leg(num, f, x.leg_most_mm, back);
    return footing_ahead(num, f, x.leg_most_mm, back, 0, leg.mm > 0 ? leg.mm_s : -1);
  };
  r.ahead = u16(held(false)), r.back = u16(held(true));
  r.left = u16(footing_turn(num, f, 180) * 10), r.right = u16(footing_turn(num, f, -180) * 10);
  r.room = u16(footing_about(num, f)), r.carried = u16(f.carried);
  r.flags = (uint8_t)((f.any() ? KILO_FOOTING_FLAGS_ANY : 0) | (cleared ? KILO_FOOTING_FLAGS_CLEARED : 0) | (f.answers ? KILO_FOOTING_FLAGS_ANSWERS : 0) |
                      (f.assumed ? KILO_FOOTING_FLAGS_ASSUMED : 0));
  const kilo_rec_footing_t& was = out->last;
  const auto far = [](uint16_t a, uint16_t b, double by) { return d_fabs((double)a - b) >= by; };
  if (out->said && !cleared && r.flags == was.flags && !far(r.ahead, was.ahead, n.told_mm) && !far(r.back, was.back, n.told_mm) && !far(r.left, was.left, n.told_deg * 10) &&
      !far(r.right, was.right, n.told_deg * 10) && !far(r.room, was.room, n.told_mm))
    return;
  out->told = out->said = true;
  out->last = r;
}

}  // namespace map
}  // namespace kilo
