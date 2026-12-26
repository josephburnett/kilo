// The mind's body model in double precision for the laptop: this file and the sources it uses are compiled
// with KILO_PLANNER_DOUBLE and the namespace renamed (kernel/host/Makefile, DBL), so the numbers and the
// arithmetic are the Pi's own source.
#include <string.h>
#include "core.h"
#include "fields.h"
#include "planner/model.h"

using namespace kilo::planner;
static_assert(std::is_same_v<real, double>);

namespace {
#include "body_fields.h"
KC_DESCRIBE(kcd_play_ask, KCD_PLAY_ASK)
KC_DESCRIBE(kcd_played_says, KCD_PLAYED)
KC_DESCRIBE(kcd_event, KCD_EVENT)
KC_DESCRIBE(kcd_rigid_says, KCD_RIGID)
const kc_struct kExact[] = {kc::described<BodyModel>("body_exact", kBody), KC_DESCRIBED(kcd_play_ask),
                            KC_DESCRIBED(kcd_played_says), KC_DESCRIBED(kcd_event),
                            KC_DESCRIBED(kcd_rigid_says)};
constexpr int kNExact = sizeof kExact / sizeof kExact[0];
const BodyModel& M(const void* b) { return *(const BodyModel*)b; }
}  // namespace

extern "C" {
int kcd_struct_count() { return kNExact; }
const kc_struct* kcd_struct_at(int i) { return i >= 0 && i < kNExact ? &kExact[i] : nullptr; }
void kcd_body_init(void* b) { *(BodyModel*)b = BodyModel(); }
double kcd_total_g(const void* b) { return M(b).total_g(); }
double kcd_min_reach(const void* b) { return M(b).min_reach_mm(); }
void kcd_com(const void* b, const double* xs, const double* zs, double* out) {
  V3 c = M(b).com(xs, zs);
  out[0] = c.x;
  out[1] = c.y;
  out[2] = c.z;
}
void kcd_ik(const void* b, int leg, double x, double z, double* out) { M(b).ik(leg, x, z, &out[0], &out[1]); }
void kcd_fk(const void* b, double t1, double t2, double* out) { M(b).fk(t1, t2, &out[0], &out[1]); }
void kcd_reach(const void* b, int joint, double zero, double* out) {
  static const int8_t limits[16][2] = KILO_JOINT_LIMITS_INIT;
  M(b).reach(joint & 15, zero, limits[joint & 15][0], limits[joint & 15][1], &out[0], &out[1]);
}
void kcd_leg_lengths(const void* b, const double* xs, double height, double pitch, double roll, double* zs) {
  leg_lengths(M(b), xs, height, pitch, roll, zs);
}
void kcd_fit_attitude(const void* b, const double* xs, const double* zs, int support, double prev_pitch,
                      double prev_roll, double reg, double* out) {
  Attitude a = fit_attitude(M(b), xs, zs, (uint8_t)support, {prev_pitch, prev_roll}, reg);
  out[0] = a.pitch;
  out[1] = a.roll;
}
void kcd_attitude_of(double a, double b, double* out) {
  Attitude t = attitude_of(a, b);
  out[0] = t.pitch;
  out[1] = t.roll;
}
void kcd_plane_coeffs(double pitch, double roll, double* out) { plane_coeffs(pitch, roll, &out[0], &out[1]); }
void kcd_rotation(double pitch, double roll, double* R) {
  real r[3][3];
  rotation(pitch, roll, r);
  memcpy(R, r, sizeof r);
}
void kcd_world_points(const void* b, const double* xs, const double* zs, double pitch, double roll, double* out) {
  V3 c, f[kLegs];
  world_points(M(b), xs, zs, pitch, roll, &c, f);
  const V3 all[5] = {c, f[0], f[1], f[2], f[3]};
  memcpy(out, all, sizeof all);
}
int kcd_hull(const double* xy, int n, double* out) {
  V2 p[kLegs], o[kLegs];
  if (n < 0 || n > kLegs) return -1;
  memcpy(p, xy, sizeof(V2) * (size_t)n);
  int k = hull(p, n, o);
  memcpy(out, o, sizeof(V2) * (size_t)k);
  return k;
}
double kcd_margin(double x, double y, const double* poly, int n) { return margin({x, y}, (const V2*)poly, n); }
double kcd_stability(const void* b, const double* xs, const double* zs, int support, double pitch, double roll) {
  return stability(M(b), xs, zs, (uint8_t)support, pitch, roll);
}
int kcd_solve3(const double* m, const double* v, double* x) {
  return solve3(*(const double(*)[3][3])m, *(const double(*)[3])v, *(double(*)[3])x);
}
}  // extern "C"
