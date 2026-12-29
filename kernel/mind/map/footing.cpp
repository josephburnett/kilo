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

double age(const Footing& f, const Footing::Spot& s) { return f.carried - s.carried; }

// The lines about the places: their hull, the ground to the left of each line (Andrew's chain); of the places of this
// stand, of the last two, of the last three, and of all.
void enclose(Footed* out) {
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
  for (int level = 0; level < Footing::kLevels; level++) {
    f.edges[level] = 0;
    const bool all = level == Footing::kLevels - 1;
    uint8_t of[kSpots], hull[2 * kSpots];
    int m = 0, k = 0;
    for (int i = 0; i < f.n; i++)
      if (all || (uint16_t)(f.stand - f.spot[order[i]].stand) <= level) of[m++] = order[i];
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
      f.edge[level][f.edges[level]++] = {a.x, a.y, b.x, b.y, (float)(a.off + age(f, a)), (float)(b.off + age(f, b))};
    }
  }
}

void in_frame(const Footing& f, double ahead, double left, double* x, double* y) {
  const double c = cosine(f.th), s = sine(f.th);
  *x = f.x + c * ahead - s * left, *y = f.y + s * ahead + c * left;
}

// A place said to be floor, as it lies from him. One of its kind that near is that one, told again.
bool put(Footed* out, double same, uint8_t kind, double ahead, double left, double off) {
  Footing& f = out->now;
  double x, y;
  in_frame(f, ahead, left, &x, &y);
  for (int i = 0; i < f.n; i++) {
    Footing::Spot& s = f.spot[i];
    if (s.kind != kind || (s.x - x) * (s.x - x) + (s.y - y) * (s.y - y) > same * same) continue;
    if (s.off + age(f, s) <= off) return false;  // (it is known as well as this says)
    s = {(float)x, (float)y, (float)off, (float)f.carried, kind, f.stand};
    return true;
  }
  if (kind != Footing::STOOD && footing_room(f, ahead, left) >= 0) return false;  // (it lies in floor he knows)
  int at = f.n;
  if (f.n == kSpots) {  // full: the one that may be furthest off goes, of those no line runs through first
    at = 0;
    for (int i = 1; i < f.n; i++)
      if (out->vertex[i] != out->vertex[at] ? !out->vertex[i] : age(f, f.spot[i]) > age(f, f.spot[at])) at = i;
  } else {
    f.n++;
  }
  f.spot[at] = {(float)x, (float)y, (float)off, (float)f.carried, kind, f.stand};
  out->vertex[at] = true;  // (until the lines are drawn again)
  return true;
}

void forget(Footed* out) {
  Footing& f = out->now;
  f.n = 0;
  for (int& edges : f.edges) edges = 0;
  out->stood_at = -1;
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

double carry_mm_mm(const ModelNumbers& n) { return n.loops.map.share_sd / model_share(n); }
// (what a turn turns him about is not measured: his shoulders or the middle of his feet, half his legs' length apart)
double carry_mm_rad(const ModelNumbers& n) { return n.params.leg_lb_mm / 2.0; }

double step_mm(const ModelNumbers& n) {
  double most = 0;
  for (const auto stride : n.loops.gaits.stride_mm) most = d_max(most, (double)stride);
  return most / 2;
}

double footing_room(const Footing& f, double ahead, double left) {
  double x, y, best = -1e9;
  in_frame(f, ahead, left, &x, &y);
  for (int level = 0; level < Footing::kLevels; level++) {
    if (f.edges[level] < 3) continue;
    double room = 1e9;
    for (int i = 0; i < f.edges[level] && room > best; i++) {
      const Footing::Edge& e = f.edge[level][i];
      const double dx = (double)e.bx - e.ax, dy = (double)e.by - e.ay, len2 = dx * dx + dy * dy;
      if (!(len2 > 0)) continue;
      const double len = root(len2), in = (dx * (y - e.ay) - dy * (x - e.ax)) / len;
      const double u = d_clamp((dx * (x - e.ax) + dy * (y - e.ay)) / len2, 0, 1);
      room = d_min(room, in - (e.a_off + u * (e.b_off - e.a_off)));
    }
    best = d_max(best, room);
  }
  return best;
}

double footing_ahead(const ModelNumbers& n, const Footing& f, double most, bool back, double turned_deg) {
  double feet[4][2];
  feet_of(n, feet);
  const double step = step_mm(n), way = back ? -1 : 1, by = n.loops.footing.way_step_mm > 0 ? n.loops.footing.way_step_mm : 10;
  const double c = cosine(turned_deg * kRad), s = sine(turned_deg * kRad), turned = d_fabs(turned_deg) * kRad * carry_mm_rad(n);
  double reach = -1;
  for (double t = 0;; t += by) {
    if (t > most + step) t = most + step;  // (and its very end)
    bool ok = true;
    for (int k = 0; k < 4 && ok; k++) {
      const double x = feet[k][0] + way * t, y = feet[k][1];
      ok = footing_room(f, c * x - s * y, s * x + c * y) >= turned + t * carry_mm_mm(n);
    }
    if (!ok) break;
    reach = t;
    if (t >= most + step) break;
  }
  return d_clamp(reach - step, 0, most);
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
  return d_clamp(reach - step, 0, far);
}

double footing_about(const ModelNumbers& n, const Footing& f) {
  double feet[4][2], room = 1e9;
  feet_of(n, feet);
  for (int k = 0; k < 4; k++) room = d_min(room, footing_room(f, feet[k][0], feet[k][1]));
  return room;
}

void footing_now(const state::Body& body, const Estimate& e, const FloorEcho& echo, Footed* out) {
  const ModelNumbers& num = body.numbers;
  const auto& n = num.loops.footing;
  Footing& f = out->now;
  out->told = false;
  bool changed = false, cleared = false;
  // ---- his steps since the last picture carry him on in it ----
  // (tipped further than he ever is on his feet: a hand has him, or he sits or lies; what he knew is of before it)
  const double level = n.level_deg;
  const bool tipped = d_fabs(e.heard.how.pitch) > level || d_fabs(e.heard.how.roll) > level;
  const double ahead = e.stepped.ahead - out->ahead, turned = e.stepped.turned - out->turned;
  if (!out->began || e.thrown != out->thrown || e.stepped.breaks != out->breaks || tipped) {
    cleared = f.n > 0;
    forget(out);
  } else if (ahead != 0 || turned != 0) {
    const double mid = f.th + turned / 2;
    f.x += ahead * cosine(mid), f.y += ahead * sine(mid), f.th = wrapped(f.th + turned);
    f.carried += d_fabs(ahead) * carry_mm_mm(num) + d_fabs(turned) * carry_mm_rad(num);
    changed = true;
  }
  out->began = true, out->ahead = e.stepped.ahead, out->turned = e.stepped.turned, out->thrown = e.thrown, out->breaks = e.stepped.breaks;
  for (int i = 0; i < f.n;) {
    if (age(f, f.spot[i]) <= n.carry_most_mm) {
      i++;
      continue;
    }
    f.spot[i] = f.spot[--f.n], out->vertex[i] = out->vertex[f.n];
    changed = true;
  }
  if (changed) enclose(out);
  // ---- what says floor at this picture ----
  bool more = false;
  const bool still = ahead == 0 && d_fabs(turned) < 0.5 * kRad;
  if (e.thrown_now) {
    // (nothing is taken while something his steps do not explain has him)
  } else {
    if (still && stands(body, e) && out->stood_at != f.carried) {
      if (out->stood_at >= 0) f.stand++;  // (he stands somewhere else than last)
      const double about = n.stood_mm, back = num.params.leg_lb_mm + about, half = num.params.leg_w_mm / 2.0 + about;
      const double corner[4][2] = {{about, half}, {about, -half}, {-back, half}, {-back, -half}};
      for (const auto& c : corner) more = put(out, n.same_mm, Footing::STOOD, c[0], c[1], 0) || more;
      out->stood_at = f.carried;
    }
    if (more) enclose(out), more = false, changed = true;
    if (echo.any) more = put(out, n.same_mm, Footing::HEARD, echo.ahead, echo.left, echo.reading * sine(num.model.sensor.ultrasonic_cone_deg * kRad));
    if (more) enclose(out), more = false, changed = true;
    if (!e.astray() && e.last_level && marks(body, e, out)) enclose(out), changed = true;
  }
  out->changed = changed || cleared;
  if (!out->changed && out->said) return;  // (what it holds is what it held)
  // ---- said when what it lets him do is another thing ----
  kilo_rec_footing_t& r = out->r;
  r = {};
  r.frame = e.frame;
  for (int i = 0; i < f.n; i++) (f.spot[i].kind == Footing::STOOD ? r.stood : f.spot[i].kind == Footing::HEARD ? r.heard : r.seen)++;
  const auto& x = num.loops.explore;
  r.ahead = u16(footing_ahead(num, f, x.leg_most_mm)), r.back = u16(footing_ahead(num, f, x.leg_most_mm, true));
  r.left = u16(footing_turn(num, f, 180) * 10), r.right = u16(footing_turn(num, f, -180) * 10);
  r.room = u16(footing_about(num, f)), r.carried = u16(f.carried);
  r.flags = (uint8_t)((f.any() ? KILO_FOOTING_FLAGS_ANY : 0) | (cleared ? KILO_FOOTING_FLAGS_CLEARED : 0));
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
