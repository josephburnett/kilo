// The library's calls for what the recordings teach of the battery (learn.h): a recording run through the mind's own
// stages (replay.h), and what learn/pack.h makes of that.
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "learn.h"
#include "learn/evidence.h"
#include "learn/held_out.h"
#include "learn/low.h"
#include "learn/pack.h"
#include "over.h"

using namespace kilo;
using namespace kilo::learn;

static_assert(kKlFails == kFails);
static_assert(kKlLoads == kLoads && kKlLevels == kLevels);
static_assert(kKlGroups == engine::kServoGroups && kKlLevelsAsked == engine::kLoadLevels);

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
  for (const recording::PackState& b : recording::pack_states(r)) rests.push_back({b.t_us, b.v.rested_mv});
  const bool recorded = !rests.empty();
  over_readings(r, [&](const Replay& over) {
    const state::Reading& x = over.reading();
    readings.push_back({(int64_t)x.heard_us, over.pack_expected().any ? x.t.batt_mv : (uint16_t)0, over.load(),
                        (x.t.flags & KILO_TELEMETRY_FLAGS_SERVOS_POWERED) != 0});
    if (!recorded) rests.push_back({(int64_t)x.heard_us, over.battery().now().rested_mv});
  });
  return Pack(std::move(readings), std::move(rests), recorded, recording::maintenance(r));
}
std::vector<SagSums> sums_in(const kl_sag_sums* boots, int n) {
  std::vector<SagSums> all((size_t)n);
  for (int i = 0; i < n; i++) {
    SagSums& s = all[(size_t)i];
    for (int k = 0; k < kLoads; k++) std::copy_n(boots[i].xx + kLoads * k, kLoads, s.xx[(size_t)k].begin());
    std::copy_n(boots[i].xy, kLoads, s.xy.begin()), std::copy_n(boots[i].seconds, kLoads, s.seconds.begin());
    s.yy = boots[i].yy, s.n = boots[i].n;
  }
  return all;
}
kl_held_out said(const HeldOut& h) { return {h.boots, h.left_out, h.left_out_sd, h.told, h.nothing}; }
std::vector<Shown> shown_in(const kl_shown* plays, int n) {
  std::vector<Shown> all((size_t)n);
  for (int i = 0; i < n; i++) {
    const kl_shown& x = plays[i];
    Shown& s = all[(size_t)i];
    s.move = x.move, s.design = (uint16_t)x.design, s.from = (uint8_t)x.from, s.boot = x.boot, s.body = (uint8_t)x.body, s.off_deg = x.off_deg, s.outcome = (Outcome)x.outcome, s.legs = (Legs)x.legs;
    s.gave_group = x.gave_group;
    static_assert(sizeof s.past_s == sizeof x.past_s);
    memcpy(s.past_s, x.past_s, sizeof s.past_s);
  }
  return all;
}
Rests rests_in(const kl_rests* x) {
  Rests r;
  if (x == nullptr) return r;
  r.boots = x->boots, r.his_body = x->his_body != 0, r.tally = x->tally != 0, r.by_hand = x->by_hand != 0;
  if (x->boots_min > 0) r.boots_min = x->boots_min;
  r.told = x->told, r.value = x->value, r.tolerance = x->tolerance;
  r.left_out = x->left_out, r.left_out_sd = x->left_out_sd, r.nothing = x->nothing;
  return r;
}
}  // namespace

extern "C" {

void kl_ruled(const kl_rests* now, const kl_rests* was, int accepted, kl_ruling* o) {
  const Ruling r = ruled(rests_in(now), rests_in(was), accepted != 0);
  *o = {r.differs, r.enough, r.worse, r.refused, r.writes, (r.cautions & kFewBoots) != 0, (r.cautions & kNotHisBody) != 0,
        (r.cautions & kNoBetterThanNone) != 0};
}
void kl_tally(const kl_shown* plays, int n, kl_load_tally* loads, int* n_loads, kl_balance_tally* balance, int* n_balance, uint32_t* boots, int cap) {
  const Tally t = tally(shown_in(plays, n));
  int at = 0, i = 0;
  const auto of = [&](const std::vector<uint32_t>& theirs, int32_t* from, int32_t* many) {
    *from = at, *many = (int32_t)theirs.size();
    for (uint32_t b : theirs)
      if (at++ < cap) boots[at - 1] = b;
  };
  *n_loads = (int)t.loads.size(), *n_balance = (int)t.balance.size();
  for (const LoadTally& r : t.loads) {
    if (i >= cap) break;
    kl_load_tally& x = loads[i++];
    x = {};
    say(x.move, r.move);
    x.group = r.group, x.gave = r.gave;
    copy(x.past_s, r.past_s);
    of(r.boots, &x.boots_at, &x.n_boots);
  }
  i = 0;
  for (const BalanceTally& r : t.balance) {
    if (i >= cap) break;
    kl_balance_tally& x = balance[i++];
    x = {};
    say(x.move, r.move);
    x.body = r.body, x.design = r.design, x.from = r.from, x.held = r.held, x.off = r.off, x.fell = r.fell, x.gave = r.gave, x.off_deg = r.off_deg;
    of(r.boots, &x.boots_at, &x.n_boots);
  }
}

int kl_low(const kl_low_boot* boots, int n, const kl_low_sign* signs, kl_low_bound* bounds, const int32_t* raises, int cell_floor_mv, int* n_signs,
           int* unforeseen) {
  std::vector<LowBoot> all;
  std::vector<std::vector<int>> places;  // of each boot's signs in the list
  for (int i = 0; i < n; i++) {
    const kl_low_boot& x = boots[i];
    all.push_back({x.boot, x.low_mv, x.held_low_mv, x.flag_read != 0, {}});
    places.emplace_back();
    for (int j = x.signs_at; j < x.signs_at + x.n_signs; j++)
      if (signs[j].kind >= 0) all.back().signs.push_back({(Fails)signs[j].kind, signs[j].mv, signs[j].ms, signs[j].at_low != 0}), places.back().push_back(j);
  }
  LowBounds had;
  std::array<bool, kFails> up{};
  for (int k = 0; k < kFails; k++) {
    LowBound& h = had[(size_t)k];
    h.survived_mv = bounds[k].survived_mv, h.survived_boot = bounds[k].survived_boot;
    h.failed_mv = bounds[k].failed_mv, h.failed_boot = bounds[k].failed_boot, h.failed_ms = bounds[k].failed_ms;
    up[(size_t)k] = raises[k] != 0;
  }
  const LowBounds b = low_bounds(all, had);
  for (int k = 0; k < kFails; k++) {
    const LowBound& x = b[(size_t)k];
    bounds[k] = {x.survived_mv, x.survived_boot, x.failed_mv, x.failed_boot, x.boot_at < 0 ? -1 : places[(size_t)x.boot_at][(size_t)x.sign_at], x.failed_ms};
  }
  const LowJudged j = low_judged(all);
  *n_signs = j.signs, *unforeseen = j.unforeseen;
  return low_floor(cell_floor_mv, up, b);
}
double kl_sd(const double* v, int n) { return sd(Values(v, v + n)); }
void kl_held_out_middle(const double* boots, int n, int median, double told, kl_held_out* o) {
  *o = said(held_out(Values(boots, boots + n), median != 0 ? Middle::Median : Middle::Mean, told));
}
void kl_held_out_sag(const kl_sag_sums* boots, int n, const double* told, kl_held_out* o) {
  std::array<double, kLoads> mv{};
  std::copy_n(told, kLoads, mv.begin());
  *o = said(held_out(sums_in(boots, n), mv));
}
void kl_held_out_misses(const kl_miss* misses, int n, kl_held_out* o) {
  std::vector<Miss> all;
  for (int i = 0; i < n; i++) all.push_back({misses[i].boot, misses[i].off, misses[i].nothing});
  *o = said(held_out(all));
}
void kl_judged(const kl_shown* plays, int n, const void* body, kl_judged_says* o) {
  const std::vector<Shown> all = shown_in(plays, n);
  for (const Judged& j : body != nullptr ? loads_judged(all, static_cast<const planner::BodyModel*>(body)->probe_step_s) : balance_judged(all))
    *o++ = {j.any ? j.says.says : -1, j.says.held, j.says.gave, j.failed_allowed(), j.held_refused()};
}

void* kl_pack_of(const void* r) { return new Pack(pack_of(*static_cast<const recording::Recording*>(r))); }
void kl_pack_free(void* pack) { delete static_cast<Pack*>(pack); }
int kl_pack_recorded(const void* pack) { return pack_in(pack).recorded(); }

int kl_pack_samples(const void* h, int reported, kl_pack_sample* o, int cap) {
  const recording::Recording& r = *static_cast<const recording::Recording*>(h);
  std::vector<kl_pack_sample> all;
  if (reported != 0) {
    for (const auto& t : r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY))
      if (power::reads_pack(t.v)) all.push_back({t.t_us, t.v.tick, 0, 0, t.v.batt_mv, 0});
  } else {
    for (const auto& s : r.of<kilo_battery_raw_t>(KILO_WALK_RECORD_RX, KILO_MSG_BATTERY_RAW))
      if (power::reads_pack(s.v, numbers())) all.push_back({s.t_us, s.v.tick, s.v.pack_counts, s.v.supply_counts, 0, 0});
  }
  const auto hellos = r.of<kilo_hello_t>(KILO_WALK_RECORD_RX, KILO_MSG_HELLO);
  size_t met = 0;
  for (kl_pack_sample& x : all) {
    while (met < hellos.size() && hellos[met].t_us <= x.t_us) met++;
    x.restarts = met > 0 ? (int32_t)met - 1 : 0;  // (the first is the link meeting it)
  }
  std::copy_n(all.begin(), std::min((size_t)cap, all.size()), o);
  return (int)all.size();
}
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
  for (const Counted& c : count(&t, ps, floor_mv, empty_mv, since_boot)) *o++ = {(int32_t)c.why, c.limit_mv, c.before_mv};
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
void* kl_charge_again(const kl_charge_point* points, int n, const double* servo_steps, int n_steps) {
  auto c = std::make_unique<BootCharge>();
  for (int i = 0; i < n; i++) {
    c->points.push_back({points[i].t_s, points[i].mv, {}});
    std::copy_n(points[i].spent, kLoads, c->points.back().spent.begin());
  }
  c->servo_steps.assign(servo_steps, servo_steps + n_steps);
  return c.release();
}
void kl_charge_held_out(const void* const* charges, int n, kl_held_out* o) {
  std::vector<BootCharge> boots;
  for (int i = 0; i < n; i++) boots.push_back(charge_in(charges[i]));
  *o = said(charge_held_out(boots));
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
  const Sag s = sag(sums_in(boots, n));
  *o = {};
  o->boots = s.boots, o->rms = s.rms, o->rms_without = s.rms_without;
  copy(o->known, s.known), copy(o->seconds, s.seconds), copy(o->mv, s.mv), copy(o->sd, s.sd);
}

}  // extern "C"
