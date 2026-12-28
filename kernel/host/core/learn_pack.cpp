// The library's calls for what the recordings teach of the battery (learn.h): a recording run through the mind's own
// stages (replay.h), and what learn/pack.h makes of that.
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "learn.h"
#include "learn/pack.h"
#include "over.h"

using namespace kilo;
using namespace kilo::learn;

static_assert(kKlLoads == kLoads && kKlLevels == kLevels);

namespace {
const Pack& pack_in(const void* p) { return *static_cast<const Pack*>(p); }
const BootCharge& charge_in(const void* p) { return *static_cast<const BootCharge*>(p); }

template <int N>
void say(char (&to)[N], const std::string& s) {
  snprintf(to, N, "%s", s.c_str());
}
template <class To, class From>
void copy(To* to, const From& from) {
  std::copy(from.begin(), from.end(), to);
}

Pack pack_of(const recording::Recording& r) {
  std::vector<PackReading> readings;
  std::vector<PackRest> rests;
  for (const auto& b : r.of<kilo_now_battery_t>(KILO_WALK_RECORD_BATTERY)) rests.push_back({b.t_us, b.v.rested_mv});
  const bool recorded = !rests.empty();
  over_readings(r, [&](const Replay& over) {
    const state::Reading& x = over.reading();
    readings.push_back({(int64_t)x.at_us, over.pack_expected().any ? x.t.batt_mv : (uint16_t)0, over.load(),
                        (x.t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) != 0});
    if (!recorded) rests.push_back({(int64_t)x.at_us, over.battery().now().rested_mv});
  });
  return Pack(std::move(readings), std::move(rests), recorded, recording::maintenance(r));
}
}  // namespace

extern "C" {

void* kl_pack_of(const void* r) { return new Pack(pack_of(*static_cast<const recording::Recording*>(r))); }
void kl_pack_free(void* pack) { delete static_cast<Pack*>(pack); }
int kl_pack_recorded(const void* pack) { return pack_in(pack).recorded(); }

int kl_pack_readings(const void* pack, kl_pack_reading* o, int cap) {
  int n = 0;
  for (const PackReading& r : pack_in(pack).all())
    if (n++ < cap) o[n - 1] = {r.t_us, r.mv, r.load, r.servos};
  return n;
}

int kl_pack_at(const void* pack, int64_t t_us, int boot_start, int* covered) {
  *covered = pack_in(pack).covers(t_us, boot_start != 0);
  return pack_in(pack).at(t_us);
}

void kl_pack_dip(const void* pack, int64_t begin_us, int64_t end_us, int64_t next_us, int boot_start, kl_dip* o) {
  const Dip d = dip_of(pack_in(pack), begin_us, end_us, next_us, boot_start != 0);
  *o = {(int32_t)d.why, d.rested_mv, d.low_mv, d.cut, d.low_us, d.until_us};
}

int kl_count(kl_need* table, int n, int cap, const kl_taken* plays, int n_plays, int floor_mv, int empty_mv, int since_boot, kl_counted* o) {
  std::vector<Need> t;
  std::vector<Taken> ps;
  for (int i = 0; i < n; i++) {
    const kl_need& e = table[i];
    t.push_back({e.move, e.limit_mv, e.plays, e.design, e.first_boot, e.last_boot, e.last_ms});
  }
  for (int i = 0; i < n_plays; i++) {
    const kl_taken& p = plays[i];
    ps.push_back({p.move, p.boot, p.t_us, p.dip_mv, p.design, p.design_now, p.whole != 0});
  }
  for (const Counted& c : count(&t, ps, floor_mv, empty_mv, since_boot)) *o++ = {(int32_t)c.why, c.limit_mv};
  for (int i = 0; i < (int)t.size() && i < cap; i++) {
    const Need& e = t[(size_t)i];
    table[i] = {{}, e.limit_mv, e.plays, e.design, e.first_boot, e.last_boot, e.last_ms};
    say(table[i].move, e.move);
  }
  return (int)t.size();
}

void* kl_charge_of(const void* pack, int64_t start_us, kl_boot_charge* o) {
  auto c = std::make_unique<BootCharge>();
  if (!charge_of(pack_in(pack), start_us, c.get())) return nullptr;
  *o = {c->span_s, (int32_t)c->points.size(), (int32_t)c->servo_steps.size(), (int32_t)c->spells.size()};
  return c.release();
}
void kl_charge_read(const void* charge, kl_charge_point* points, double* servo_steps, kl_spell* spells) {
  const BootCharge& c = charge_in(charge);
  for (const BootCharge::Point& p : c.points) {
    points->t_s = p.t_s, points->mv = p.mv;
    copy(points++->spent, p.spent);
  }
  copy(servo_steps, c.servo_steps);
  for (const Spell& s : c.spells) *spells++ = {s.start_s, s.span_s, s.mv_per_min, s.load, s.first_mv, s.last_mv};
}
void kl_charge_free(void* charge) { delete static_cast<BootCharge*>(charge); }

void kl_charge_fit(const void* const* charges, int n, kl_charge* o) {
  std::vector<BootCharge> boots;
  for (int i = 0; i < n; i++) boots.push_back(charge_in(charges[i]));
  const Charge c = charge(boots);
  *o = {};
  o->enough = c.enough, o->used = c.used, o->widest_mv = c.widest_mv, o->curve_span_mv = c.curve_span_mv, o->curve_enough = c.curve_enough;
  copy(o->fitted, c.fitted), copy(o->told, c.told), copy(o->seconds, c.seconds), copy(o->full_s, c.full_s), copy(o->untold_s, c.untold_s);
  copy(o->mv_per_min, c.mv_per_min), copy(o->mv_per_min_sd, c.mv_per_min_sd);
  copy(o->factor, c.factor), copy(o->factor_sd, c.factor_sd), copy(o->spec, c.spec);
  for (int k = 0; k < kLoads; k++) copy(o->quartiles + 3 * k, c.quartiles[(size_t)k]);
  o->left_out_s = c.left_out_s;
}
double kl_charge_pct(double mv) { return charge_pct(mv); }

void kl_sag_of(const void* pack, kl_sag_sums* o) {
  const SagSums s = sag_of(pack_in(pack));
  for (int k = 0; k < kLoads; k++) copy(o->xx + kLoads * k, s.xx[(size_t)k]);
  copy(o->xy, s.xy), copy(o->seconds, s.seconds);
  o->yy = s.yy, o->n = s.n;
}
void kl_sag_fit(const kl_sag_sums* boots, int n, kl_sag* o) {
  std::vector<SagSums> all((size_t)n);
  for (int i = 0; i < n; i++) {
    SagSums& s = all[(size_t)i];
    for (int k = 0; k < kLoads; k++) std::copy_n(boots[i].xx + kLoads * k, kLoads, s.xx[(size_t)k].begin());
    std::copy_n(boots[i].xy, kLoads, s.xy.begin()), std::copy_n(boots[i].seconds, kLoads, s.seconds.begin());
    s.yy = boots[i].yy, s.n = boots[i].n;
  }
  const Sag s = sag(all);
  *o = {};
  o->boots = s.boots, o->rms = s.rms, o->rms_without = s.rms_without;
  copy(o->known, s.known), copy(o->seconds, s.seconds), copy(o->mv, s.mv), copy(o->sd, s.sd);
}

}  // extern "C"
