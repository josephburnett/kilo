#include "vision/follow.h"
#include "cross/checks.h"
#include "planner/fmath.h"
#include "state/kilo.h"
#include "state/view.h"
#include "util/dmath.h"
#include "util/mem.h"
#include "vision/match.h"

namespace kilo {
namespace vision {
namespace {

constexpr int kHalfLook = kLook / 2, kHalfPatch = kPatch / 2;
constexpr int kRim = kPatch + 2;  // the patch with the pixel around it that its gradients need
constexpr int kN = kPatch * kPatch;
static_assert(kPatch <= kAlignCols, "align takes the patch");
static_assert(kPointEdge >= kHalfPatch + 3, "a point can be looked for where it is");
static_assert(kLook >= kRim + 4, "the look holds the patch turned any way");
static_assert(kSubPx % kPlace == 0, "a place of a track is whole 1/256 px");
static_assert(Tracks::kMost <= kMostShared && Tracks::kMost % 8 == 0, "the tracks' shared motion takes them all");

struct Settings {
  int room, search, search_new, step, least_cost, refresh_cost, lost, apart, merge, own, rounds, blur_16, most;
  double hold_us;
  template <class F>
  explicit Settings(const F& f)
      : room(min_i(int(f.room_px), kPointEdge - kHalfPatch - 2)), search(int(f.search_px)), search_new(int(f.search_new_px)), step(max_i(1, int(f.search_every_px))),
        least_cost(kCostFull - int(f.match_pct) * kCostFull / 100), refresh_cost(kCostFull - int(f.refresh_pct) * kCostFull / 100),
        lost(int(f.lost_pictures)), apart(int(f.apart_px * kSubPx)), merge(int(f.merge_px * kSubPx)), own(int(f.own_px * kSubPx)),
        rounds(int(f.align_rounds)), blur_16(int(16 * f.blur_px)),
        most(min_i(int(f.tracks_most), int(Tracks::kMost))), hold_us(double(f.hold_ms) * 1000) {}
};

// The picture between its pixels at (x, y), 1/256 px from pixel (0, 0)'s middle; the caller keeps it inside.
inline int between(const Working& p, int x, int y) {
  const int ix = x >> 8, iy = y >> 8, fx = x & 255, fy = y & 255;
  const uint8_t* q = p.px + iy * p.width + ix;
  const int top = q[0] * (256 - fx) + q[1] * fx, bottom = q[p.width] * (256 - fx) + q[p.width + 1] * fx;
  return (top * (256 - fy) + bottom * fy + 32768) >> 16;
}

// The look of the place (x, y), 1/256 px from the picture's top left corner: the place is its middle pixel's middle.
void take_look(const Working& p, int32_t x, int32_t y, uint8_t* look) {
  for (int v = 0; v < kLook; ++v)
    for (int u = 0; u < kLook; ++u)
      *look++ = uint8_t(between(p, x - kSubPx / 2 + (u - kHalfLook) * kSubPx, y - kSubPx / 2 + (v - kHalfLook) * kSubPx));
}

// The look's middle kRim x kRim as it is seen when the picture has rolled by `roll` (deg/256, clockwise) since.
void turned_look(const uint8_t* look, int32_t roll, uint8_t* out) {
  if (roll == 0) {
    for (int v = 0; v < kRim; ++v) mem_copy(out + v * kRim, look + (v + kHalfLook - kRim / 2) * kLook + kHalfLook - kRim / 2, kRim);
    return;
  }
  const double rad = planner::radians((planner::real)(roll / 256.0));
  const int c = d_iround(16384 * (double)planner::m_cos((planner::real)rad)), s = d_iround(16384 * (double)planner::m_sin((planner::real)rad));
  const int most = (kLook - 1) * 256 - 1;
  for (int v = -kRim / 2; v <= kRim / 2; ++v)
    for (int u = -kRim / 2; u <= kRim / 2; ++u) {
      // what is at (u, v) from the point now was at the turn undone of it, in the look
      int x = kHalfLook * 256 + ((c * u + s * v + 32) >> 6), y = kHalfLook * 256 + ((-s * u + c * v + 32) >> 6);
      x = x < 0 ? 0 : x > most ? most : x;
      y = y < 0 ? 0 : y > most ? most : y;
      const int ix = x >> 8, iy = y >> 8, fx = x & 255, fy = y & 255;
      const uint8_t* q = look + iy * kLook + ix;
      const int top = q[0] * (256 - fx) + q[1] * fx, bottom = q[kLook] * (256 - fx) + q[kLook + 1] * fx;
      *out++ = uint8_t((top * (256 - fy) + bottom * fy + 32768) >> 16);
    }
}

// The lens, for one pixel: a place of the picture (1/256 px) to where it looks, and back (state/view.h).
struct Lens {
  const state::Body& body;
  int w, h;
  void out(int32_t x, int32_t y, double* nx, double* ny) const {
    const state::P3 p = state::looks_along(body, x / (256.0 * w), y / (256.0 * h));
    *nx = p.x, *ny = p.y;
  }
  bool in(double nx, double ny, int32_t* x, int32_t* y) const {
    double u, v;
    if (!state::seen_at(body, {nx, ny, 1}, &u, &v) || !(u > -1 && u < 2 && v > -1 && v < 2)) return false;
    *x = d_iround(u * w * 256), *y = d_iround(v * h * 256);
    return true;
  }
};

struct Found {
  int32_t x, y;
  int cost;
};

// The track's look in the picture near (px, py), within `reach` px: false when it is not there.
bool find(const Settings& set, const Working& p, const View& view, const Kept& k, int32_t roll, int32_t px, int32_t py, int reach,
          Found* out) {
  // Every pixel read stays inside: the patch, the refinement's room, one to interpolate; and for the search as far as
  // it may then reach.
  const int margin = kHalfPatch + set.room + 2;
  const int cx = px >> 8, cy = py >> 8;  // the pixel it lies in
  if (cx < margin || cy < margin || cx >= p.width - margin || cy >= p.height - margin) return false;
  reach = min_i(reach, min_i(min_i(cx, cy), min_i(p.width - 1 - cx, p.height - 1 - cy)) - margin) / set.step * set.step;
  if (!view.clear({cx - kHalfPatch, cy - kHalfPatch, cx + kHalfPatch + 1, cy + kHalfPatch + 1})) return false;
  uint8_t rim[kRim * kRim];
  turned_look(k.look, roll - k.roll, rim);
  const uint8_t* a = rim + kRim + 1;  // the patch in it
  int16_t gx[kN], gy[kN], patch[kN];
  const Texture t = texture(a, kRim, kPatch, kPatch, gx, gy);
  const int64_t va = int64_t(t.sum2) * kN - int64_t(t.sum) * t.sum;
  if (va <= 0) return false;
  const auto found = [&](int dx, int dy, int cost) {
    out->x = dx + kHalfPatch * kSubPx + kSubPx / 2;
    out->y = dy + kHalfPatch * kSubPx + kSubPx / 2;
    out->cost = cost;
    return true;
  };
  // Where it is predicted, first: the patch's first pixel lies kHalfPatch before the place. A match there that needs no
  // new look is it.
  int dx = px - kSubPx / 2 - kHalfPatch * kSubPx, dy = py - kSubPx / 2 - kHalfPatch * kSubPx, cost = kCostFull;
  const bool there = align(a, kRim, p.px, p.width, kPatch, kPatch, t, gx, gy, patch, set.rounds, set.room * kSubPx, &dx, &dy, &cost);
  if (there && cost <= set.refresh_cost) return found(dx, dy, cost);
  // Else the best of the places around, and from there.
  int best = kCostFull + 1, bx = 0, by = 0;
  for (int oy = -reach; oy <= reach; oy += set.step)
    for (int ox = -reach; ox <= reach; ox += set.step) {
      const uint8_t* b = p.px + (cy + oy - kHalfPatch) * p.width + cx + ox - kHalfPatch;
      uint32_t sb = 0, sbb = 0, sab = 0;
      for (int v = 0; v < kPatch; ++v) {
        const uint8_t *pa = a + v * kRim, *pb = b + v * p.width;
        for (int u = 0; u < kPatch; ++u) {
          const uint32_t q = pb[u];
          sb += q;
          sbb += q * q;
          sab += q * pa[u];
        }
      }
      const int c = cost_of(int64_t(sab) * kN - int64_t(t.sum) * sb, uint64_t(va), uint64_t(sbb) * kN - uint64_t(sb) * sb);
      // (of two as good, the one nearer the predicted place)
      if (c < best || (c == best && ox * ox + oy * oy < bx * bx + by * by)) best = c, bx = ox, by = oy;
    }
  if (best > kCostFull) return false;
  int sx = (cx + bx - kHalfPatch) * kSubPx, sy = (cy + by - kHalfPatch) * kSubPx, searched;
  if (align(a, kRim, p.px, p.width, kPatch, kPatch, t, gx, gy, patch, set.rounds, set.room * kSubPx, &sx, &sy, &searched) &&
      (!there || searched < cost))
    dx = sx, dy = sy, cost = searched;
  else if (!there)
    return false;
  if (cost > set.least_cost) return false;
  return found(dx, dy, cost);
}

bool can_begin(const Working& p, const View& view, int32_t x, int32_t y) {
  const int cx = x >> 8, cy = y >> 8, m = kHalfLook + 2;
  return cx >= m && cy >= m && cx < p.width - m && cy < p.height - m &&
         view.clear({cx - kHalfPatch, cy - kHalfPatch, cx + kHalfPatch + 1, cy + kHalfPatch + 1});
}

// The middle one of n values (they are put in order), held within 16 bits.
int32_t middle(int32_t* v, int n) {
  for (int i = 1; i < n; ++i) {
    const int32_t x = v[i];
    int j = i;
    for (; j > 0 && v[j - 1] > x; --j) v[j] = v[j - 1];
    v[j] = x;
  }
  const int32_t mid = v[n / 2];
  return mid < -32767 ? -32767 : mid > 32767 ? 32767 : mid;
}

int64_t apart2(const Kept& a, int32_t x, int32_t y) {
  const int64_t dx = a.x - x, dy = a.y - y;
  return dx * dx + dy * dy;
}

}  // namespace

double follow_dps(const state::Body& body, double gathered_us) {
  return gathered_us > 0 ? body.numbers.model.follow.blur_px / (gathered_us / 1e6 * state::px_per_deg(body, kWorkingW)) : 1e9;
}

double follow_us(const state::Body& body, double px_s) { return px_s > 0 ? body.numbers.model.follow.blur_px / px_s * 1e6 : 1e12; }

void follow(const state::Body& body, const Working& picture, const Points& points, const SelfMotionResult& motion,
            const cross::Samples& raw, const state::Reading& telemetry, const state::Sent& sent, FollowWork& work, Followed* io) {
  Followed& f = *io;
  const Settings set(body.numbers.model.follow);
  Tracks& out = f.tracks;
  out.frame = picture.seq;
  // (a picture smeared too far for new points may still show the tracks there are)
  const bool smeared = points.blur != 0xFFFF && points.blur > set.blur_16;
  out.say = points.say != TracksSay::BLURRED ? points.say : smeared ? TracksSay::BLURRED : TracksSay::OK;
  out.n = out.begun = out.dropped = out.looks = 0;
  mem_zero(out.moved, sizeof out.moved);
  f.shared_any = false;
  f.both = 0;
  f.off_x = f.off_y = 0;
  if (picture.width != kWorkingW || picture.height != kWorkingH) {
    out.say = TracksSay::NO_PICTURE;
    return;
  }
  const View view(body.numbers.model.camera, picture.width, picture.height);
  const Lens lens{body, picture.width, picture.height};

  // How the camera turned since the picture before: by the gyro and the head; when they do not say, how the picture
  // itself moved (MOTION of the same two pictures).
  double way[3] = {0, 0, 0};
  const bool first = f.t_us == 0;
  f.turn_known = !first && cross::picture_turned(body, raw, sent, (double)f.t_us, (double)picture.t_us, set.hold_us, way);
  if (!f.turn_known) way[0] = way[1] = way[2] = 0;
  for (int k = 0; k < 3; ++k) f.turn[k] = (int16_t)d_iround(d_clamp(way[k] * 256, -32767, 32767));
  const SelfMotion& m = motion.motion;
  const bool moved_known = !first && m.seq == picture.seq && m.before == f.seq && m.quality != 0;
  f.by_motion = !f.turn_known && moved_known;
  f.roll += f.turn_known ? f.turn[2] : f.by_motion ? m.roll : 0;
  // (the pictures do not come evenly: the camera's frame is longer while he is still in the dark. What a track did beyond
  // the turn goes on by the time, not by the picture; within a quarter and four times, what the frame's lengths are apart)
  const uint64_t since = first ? 0 : picture.t_us - f.t_us, before = f.period_us;
  // (two pictures as far apart as the two before, to a hundredth: as it went, exactly)
  const bool other = since != 0 && before != 0 && (since * 100 > before * 101 || since * 101 < before * 100);
  const int64_t num = other ? int64_t(since > 4 * before ? 4 * before : since * 4 < before ? (before + 3) / 4 : since) : 1;
  const int64_t den = other ? int64_t(before) : 1;
  f.period_us = uint32_t(since < 0xFFFFFFFFull ? since : 0);
  f.t_us = picture.t_us;
  f.seq = picture.seq;
  // (the picture's own motion: about its middle, in the reduced picture's pixels)
  const int by = picture.width / kMidW;  // working pixels in one of the reduced picture
  const double rad = (double)planner::radians((planner::real)(m.roll / 256.0));
  const double mc = (double)planner::m_cos((planner::real)rad), ms = (double)planner::m_sin((planner::real)rad);
  const int32_t mid_x = picture.width * kSubPx / 2, mid_y = picture.height * kSubPx / 2;
  const auto by_picture = [&](int32_t x0, int32_t y0, int32_t* rx, int32_t* ry) {
    const double x = x0 - mid_x, y = y0 - mid_y;
    *rx = mid_x + d_iround(mc * x - ms * y) + m.shift_x * by;
    *ry = mid_y + d_iround(ms * x + mc * y) + m.shift_y * by;
  };
  const auto turned = [&](const Kept& k, int32_t* rx, int32_t* ry) {
    if (f.by_motion) {
      by_picture(k.x, k.y, rx, ry);
      return true;
    }
    double nx, ny, tx, ty;
    lens.out(k.x, k.y, &nx, &ny);
    return cross::picture_place(way, nx, ny, &tx, &ty) && lens.in(tx, ty, rx, ry);
  };

  // Each track: where the turn has it, where it is.
  int32_t off_x[Tracks::kMost], off_y[Tracks::kMost];
  int offs = 0;
  bool was[Tracks::kMost];
  for (int i = 0; i < f.n; ++i) {
    Kept& k = f.kept[i];
    const bool was_seen = was[i] = k.seen;
    k.seen = k.moved = k.both = false;
    k.was_x = k.x, k.was_y = k.y;
    int32_t rx, ry;
    if (!turned(k, &rx, &ry)) {
      k.lost = 255;  // out of sight
      continue;
    }
    const int32_t px = rx + int32_t(k.own_x * num / den), py = ry + int32_t(k.own_y * num / den);
    // (further for one whose own motion is not known yet; not when nothing says how the picture went: what is found
    // far off then is as likely something else)
    const bool told = f.turn_known || f.by_motion;
    const int reach = told && (k.age == 0 || !was_seen) ? set.search_new : set.search;
    Found at;
    bool found = out.say == TracksSay::OK && find(set, picture, view, k, f.roll, px, py, reach, &at);
    if (!found && out.say == TracksSay::OK && f.turn_known && moved_known) {
      // Not where the gyro and the head have it: where the picture's own motion has it, when that is another place. (The
      // lens's scale, the head's delay and the picture's own are not measured: in a fast turn the two are pixels apart.)
      int32_t mx, my;
      by_picture(k.was_x, k.was_y, &mx, &my);
      if (abs_i(mx - px) > kSubPx || abs_i(my - py) > kSubPx) found = find(set, picture, view, k, f.roll, mx, my, set.search, &at);
    }
    if (!found) {
      // not seen: carried on by the turn; gone once that takes it out of the picture or it was not seen too often
      k.x = rx, k.y = ry;
      const int cx = rx >> 8, cy = ry >> 8;
      const bool inside = cx >= kPointEdge && cy >= kPointEdge && cx < picture.width - kPointEdge && cy < picture.height - kPointEdge;
      k.lost = !inside || k.lost >= set.lost ? 255 : uint8_t(k.lost + 1);
      continue;
    }
    k.x = at.x, k.y = at.y;
    k.seen = true;
    k.both = was_seen;
    k.own_x = at.x - rx, k.own_y = at.y - ry;
    k.match = uint8_t((kCostFull - at.cost) * 255 / kCostFull);
    if (k.age < 255) ++k.age;
    k.lost = 0;
    k.moved = f.turn_known && (abs_i(k.own_x) > set.own || abs_i(k.own_y) > set.own);
    if (f.turn_known && was_seen) off_x[offs] = k.own_x, off_y[offs++] = k.own_y;
    if (at.cost > set.refresh_cost && can_begin(picture, view, k.x, k.y)) {
      take_look(picture, k.x, k.y, k.look);
      k.roll = f.roll;
    }
  }
  if (offs > 0) f.off_x = int16_t(middle(off_x, offs)), f.off_y = int16_t(middle(off_y, offs));
  // Two that have come to one place: the younger goes.
  for (int i = 0; i < f.n; ++i)
    for (int j = i + 1; j < f.n; ++j) {
      Kept &a = f.kept[i], &b = f.kept[j];
      if (!a.seen || !b.seen || apart2(a, b.x, b.y) >= int64_t(set.merge) * set.merge) continue;
      Kept& goes = b.age < a.age ? b : a.age < b.age ? a : b;
      goes.seen = false;
      goes.lost = 255;
    }
  // Those gone leave; the rest keep their order.
  int n = 0, dropped = 0;
  for (int i = 0; i < f.n; ++i) {
    dropped += was[i] && !f.kept[i].seen;
    if (f.kept[i].lost == 255) continue;
    if (n != i) f.kept[n] = f.kept[i];
    ++n;
  }
  f.n = uint8_t(n);
  out.dropped = uint8_t(dropped);

  // What the tracks seen in both pictures did together, as MOTION has it: the reduced picture's pixels, from its middle.
  int both = 0;
  for (int i = 0; i < f.n; ++i) {
    const Kept& k = f.kept[i];
    if (!k.seen || !k.both) continue;
    Block& b = work.blocks[both++];
    b = {int16_t(k.was_x / by - picture.width / by * kSubPx / 2), int16_t(k.was_y / by - picture.height / by * kSubPx / 2),
         int16_t((k.x - k.was_x) / by), int16_t((k.y - k.was_y) / by), 0, 0, KILO_BLOCK_STATE_DIFFERS};
  }
  f.both = uint8_t(both);
  f.shared_any = both >= 2 && shared_motion(body, work.blocks, both, kMidW, &f.shared);

  // New ones: the corners with no track near, the strongest first.
  for (int i = 0; i < points.n && f.n < set.most && points.say == TracksSay::OK; ++i) {
    const int32_t x = points.of[i].x * (kSubPx / kPlace), y = points.of[i].y * (kSubPx / kPlace);
    if (!can_begin(picture, view, x, y)) continue;
    bool near = false;
    for (int j = 0; j < f.n && !near; ++j) near = apart2(f.kept[j], x, y) < int64_t(set.apart) * set.apart;
    if (near) continue;
    // (the numbers come round after 65536 tracks: one a live track has is passed over, and the one that is nobody's)
    for (bool taken = true; taken; f.next_id += taken) {
      taken = f.next_id == kNoTrack;
      for (int j = 0; j < f.n && !taken; ++j) taken = f.kept[j].id == f.next_id;
    }
    Kept& k = f.kept[f.n++];
    k = {};
    k.id = f.next_id++;
    ++f.ids;
    k.match = 255;
    k.seen = true;
    k.x = k.was_x = x, k.y = k.was_y = y;
    k.roll = f.roll;
    take_look(picture, x, y, k.look);
    ++out.begun;
  }
  for (int i = 0; i < f.n; ++i) {
    const Kept& k = f.kept[i];
    if (!k.seen) continue;
    if (k.moved) out.moved[out.n / 8] |= uint8_t(1u << (out.n % 8));
    out.of[out.n++] = {k.id, uint16_t(k.x / (kSubPx / kPlace)), uint16_t(k.y / (kSubPx / kPlace)), k.age, k.match};
  }
  // What the tracks look like, for those nobody was told of yet.
  double upright = 0;
  if (telemetry.any() && telemetry.settled && !telemetry.failed()) {
    state::Where how;
    state::body_attitude(body, telemetry.t.pitch / 16.0, telemetry.t.roll / 16.0, &how);
    const double tick = raw.size() > 0 ? raw.tick_at((double)picture.t_us) : 0;
    double pan[2], tilt[2];
    cross::head_turned(body, sent, tick, tick, pan, tilt);
    upright = state::upright_deg(state::camera_in_world(body, how, {pan[1], tilt[1]}));
  }
  for (int i = 0, at = 0; i < f.n && out.looks < Tracks::kLooks; ++i) {
    Kept& k = f.kept[i];
    if (!k.seen) continue;
    const int of = at++;
    if (k.described || !describe(picture, out.of[of].x, out.of[of].y, upright, out.look[out.looks])) continue;
    k.described = true;
    out.look_of[out.looks++] = uint8_t(of);
  }
}

void tracks_check(const state::Body&, const Followed& f, const SelfMotionResult& m, TracksOff* out) {
  out->any = f.t_us != 0;
  if (!out->any) return;
  kilo_rec_tracks_residual_t& r = out->residual;
  r = {};
  r.seq = f.tracks.frame;
  r.tracks = f.both;
  for (unsigned i = 0; i < f.tracks.n; ++i) r.moved = uint8_t(r.moved + (f.tracks.moved[i / 8] >> (i % 8) & 1));
  if (f.by_motion) r.flags |= KILO_TRACKS_FLAGS_BY_MOTION;
  if (f.turn_known) {
    r.flags |= KILO_TRACKS_FLAGS_TURN;
    r.turn_x = f.off_x, r.turn_y = f.off_y;
  }
  if (!f.shared_any) return;
  r.agreeing = f.shared.agreeing;
  r.spread = f.shared.spread;
  if (m.motion.seq != f.tracks.frame || m.motion.quality == 0) return;
  r.flags |= KILO_TRACKS_FLAGS_MOTION;
  r.x = int16_t(f.shared.shift_x - m.motion.shift_x);
  r.y = int16_t(f.shared.shift_y - m.motion.shift_y);
  r.roll = int16_t(f.shared.roll - m.motion.roll);
}

void record_of(const Followed& f, kilo_rec_tracks_t* out) {
  static_assert(sizeof out->age == Tracks::kMost && sizeof out->moved == sizeof f.tracks.moved, "a value for every track");
  const Tracks& t = f.tracks;
  mem_zero(out, sizeof *out);
  out->seq = t.frame;
  out->say = (uint8_t)t.say;
  out->n = t.n;
  out->begun = t.begun;
  out->dropped = t.dropped;
  for (unsigned i = 0; i < t.n; ++i) {
    out->id[i] = t.of[i].id;
    out->x[i] = t.of[i].x;
    out->y[i] = t.of[i].y;
    out->age[i] = t.of[i].age;
    out->match[i] = t.of[i].match;
  }
  mem_copy(out->moved, t.moved, sizeof t.moved);
  static_assert(sizeof out->look == sizeof t.look && sizeof out->look_of == sizeof t.look_of, "a place for every look");
  out->looks = t.looks;
  mem_copy(out->look_of, t.look_of, sizeof t.look_of);
  mem_copy(out->look, t.look, sizeof t.look);
}

void tracks_of(const kilo_rec_tracks_t& r, Tracks* out) {
  mem_zero(out, sizeof *out);
  out->frame = r.seq;
  out->say = (TracksSay)r.say;
  out->n = r.n <= Tracks::kMost ? r.n : (uint8_t)Tracks::kMost;
  out->begun = r.begun;
  out->dropped = r.dropped;
  for (unsigned i = 0; i < out->n; ++i) out->of[i] = {r.id[i], r.x[i], r.y[i], r.age[i], r.match[i]};
  mem_copy(out->moved, r.moved, sizeof out->moved);
  out->looks = r.looks <= Tracks::kLooks ? r.looks : (uint8_t)Tracks::kLooks;
  mem_copy(out->look_of, r.look_of, sizeof out->look_of);
  mem_copy(out->look, r.look, sizeof out->look);
}

// ---- what a point looks like, for much later --------------------------------------------------------------------

namespace {
// The spots' places: the same every time, from one seed. Each of a pair within the reach less the spot's own size.
struct Spots {
  int8_t at[kDescribed * 8][4];
  constexpr Spots() : at() {
    uint32_t h = 0x9E3779B1u;
    const int most = kDescribedReach - 2;
    for (int i = 0; i < kDescribed * 8; ++i)
      for (int k = 0; k < 4; k += 2) {
        int x = 0, y = 0;
        do {  // inside the circle: turned any way it stays in reach
          h = h * 1664525u + 1013904223u;
          x = int((h >> 16) % uint32_t(2 * most + 1)) - most;
          h = h * 1664525u + 1013904223u;
          y = int((h >> 16) % uint32_t(2 * most + 1)) - most;
        } while (x * x + y * y > most * most);
        at[i][k] = int8_t(x);
        at[i][k + 1] = int8_t(y);
      }
  }
};
constexpr Spots kSpots;
}  // namespace

bool describe(const Working& p, uint16_t x, uint16_t y, double upright_deg, uint8_t out[kDescribed]) {
  const int cx = x / kPlace, cy = y / kPlace, m = kDescribedReach + 2;
  if (cx < m || cy < m || cx >= p.width - m || cy >= p.height - m) return false;
  const double rad = planner::radians((planner::real)upright_deg);
  const int c = d_iround(16384 * (double)planner::m_cos((planner::real)rad)), s = d_iround(16384 * (double)planner::m_sin((planner::real)rad));
  // A spot: the mean of 3 x 3 pixels about where the turn puts it.
  const auto spot = [&](int u, int v) {
    const int px = cx + ((c * u - s * v + 8192) >> 14), py = cy + ((s * u + c * v + 8192) >> 14);
    const uint8_t* q = p.px + py * p.width + px;
    int sum = 0;
    for (int j = -1; j <= 1; ++j)
      for (int i = -1; i <= 1; ++i) sum += q[j * p.width + i];
    return sum;
  };
  for (int i = 0; i < kDescribed; ++i) {
    uint8_t bits = 0;
    for (int b = 0; b < 8; ++b) {
      const int8_t* a = kSpots.at[i * 8 + b];
      bits |= uint8_t((spot(a[0], a[1]) < spot(a[2], a[3])) << b);
    }
    out[i] = bits;
  }
  return true;
}

int described_apart(const uint8_t a[kDescribed], const uint8_t b[kDescribed]) {
  int n = 0;
  for (int i = 0; i < kDescribed; ++i)
    for (uint8_t v = uint8_t(a[i] ^ b[i]); v != 0; v = uint8_t(v & (v - 1))) ++n;  // each bit set, counted off
  return n;
}

}  // namespace vision
}  // namespace kilo
