#include "learn/travel.h"
#include <algorithm>
#include <map>
#include <set>
#include <tuple>
#include "perception/stillness.h"
#include "util/seeded_random.h"

namespace kilo {
namespace learn {

namespace {
constexpr double kTickS = KILO_TICK_MS / 1000.0;
constexpr size_t kMinTicks = KILO_LOOP_TRAVEL_MIN_TICKS;

int gait_index(const std::string& name) {
  const engine::Gait* g = engine::find_gait(name.c_str());
  return g == nullptr ? -1 : (int)(g - engine::kGaitTable);
}

// The gyro's resting offset just before the walk: the still readings', but no turn's. NAN: too few.
double offset_before(const Recording& r, int64_t begin_us) {
  perception::Stillness still{ModelNumbers()};
  Values rates;
  for (const auto& t : r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY)) {
    if (t.t_us < begin_us - (int64_t)(KILO_LOOP_TRAVEL_OFFSET_WINDOW_S * 1e6) || t.t_us >= begin_us) continue;
    still.on_telemetry((uint64_t)t.t_us, t.v);
    const double yaw = t.v.rate_yaw / 16.0;
    if (still.still(perception::Still::Level) && fabs(yaw) < engine::kBiasTurn) rates.push_back(yaw);
  }
  return rates.size() >= KILO_LOOP_TRAVEL_OFFSET_READINGS ? median(rates) : NAN;
}

// The most less the least over each whole step cycle, the mean over the cycles. NAN: no whole one.
double swing(const Values& v, size_t cycle) {
  Values all;
  for (size_t i = 0; cycle >= 2 && i + cycle <= v.size(); i += cycle) {
    double lo = INFINITY, hi = -INFINITY;
    size_t n = 0;
    for (size_t k = i; k < i + cycle; k++)
      if (!isnan(v[k])) lo = std::min(lo, v[k]), hi = std::max(hi, v[k]), n++;
    if ((double)n >= (double)cycle * KILO_LOOP_TRAVEL_SWING_MIN_SHARE) all.push_back(hi - lo);
  }
  return rounded(mean(all), 2);
}

// How much further back the right side's standing feet went than the left's from one tick to the next (mm).
bool sides(const Tick& a, const Tick& b, double* out) {
  if (a.sent == nullptr || b.sent == nullptr) return false;
  const uint8_t down = a.support() & b.support();
  double back[2] = {};
  int n[2] = {};
  for (int leg = 0; leg < 4; leg++) {
    if (!(down >> leg & 1) || !a.sent->foot[leg] || !b.sent->foot[leg]) continue;
    const int side = planner::kLeft[leg] ? 0 : 1;
    back[side] += a.sent->x[leg] - b.sent->x[leg], n[side]++;
  }
  if (n[0] == 0 || n[1] == 0) return false;
  *out = back[1] / n[1] - back[0] / n[0];
  return true;
}

// A line through the stretches' points, and its spread: the same line over the boots drawn again, for the stretches of
// one boot are not independent (the floor, the pack and the heading hold's state are theirs in common).
struct FromBoot {
  uint32_t boot;
  Point at;
};
Trend trend(const std::vector<FromBoot>& from, double least_spread, int slope_digits, int at0_digits) {
  Trend t;
  std::vector<Point> all;
  std::map<uint32_t, std::vector<Point>> by;
  for (const FromBoot& f : from) all.push_back(f.at), by[f.boot].push_back(f.at);
  t.line = weighted_line(all, least_spread);
  if (!t.line.any) return t;
  if (by.size() >= KILO_LOOP_TRAVEL_DRAWS_MIN_BOOTS) {
    std::vector<const std::vector<Point>*> boots;
    for (const auto& b : by) boots.push_back(&b.second);
    constexpr int kDraws = KILO_LOOP_TRAVEL_DRAWS;
    SeededRandom chance(1);
    Values slopes, at0s;
    for (int i = 0; i < kDraws; i++) {
      std::vector<Point> again;
      for (size_t k = 0; k < boots.size(); k++) {
        const auto& b = *boots[(size_t)(chance.random() * (double)boots.size())];
        again.insert(again.end(), b.begin(), b.end());
      }
      const Weighted w = weighted_line(again, least_spread);
      if (w.any) slopes.push_back(w.slope), at0s.push_back(w.at0);
    }
    if ((double)slopes.size() >= kDraws * KILO_LOOP_TRAVEL_DRAWS_MIN_SHARE)
      t.slope_sd = rounded(sd(slopes), slope_digits), t.at0_sd = rounded(sd(at0s), at0_digits);
  }
  t.line.slope = rounded(t.line.slope, slope_digits);
  t.line.at0 = rounded(t.line.at0, at0_digits);
  t.line.rms = rounded(t.line.rms, 2);
  return t;
}

}  // namespace

std::vector<Stretch> stretches_of(const Walk& w, const planner::BodyModel& m) {
  std::vector<Stretch> out;
  const std::map<int64_t, Tick> ticks = w.ticks();
  if (ticks.empty() || w.read.empty()) return out;
  double offset = w.run.begin_us != recording::kNoTime ? offset_before(w.r, w.run.begin_us) : NAN;
  if (isnan(offset))
    for (const auto& h : w.of<kilo_rec_walk_heading_t>(KILO_WALK_RECORD_WALK_HEADING))
      offset = h.v.offset_known ? h.v.gyro_offset / 1000.0 : NAN;
  const int64_t end = std::max_element(w.read.begin(), w.read.end(), [](const Read& a, const Read& b) { return a.tick < b.tick; })->tick;
  for (size_t i = 0; i < w.settings.size(); i++) {
    const Setting& set = w.settings[i];
    if (!set.walking || !set.pending.empty()) continue;
    const auto from = ticks.lower_bound(set.tick + KILO_LOOP_TRAVEL_SETTLE_TICKS);
    const int64_t until = i + 1 < w.settings.size() ? w.settings[i + 1].tick : end;
    Values yaw, turned, corr_roll, corr_nose, roll, roll_plan, nose, nose_plan;
    int64_t first = 0, last = 0;
    Stretch s;
    for (auto k = from; k != ticks.end() && k->first < until; ++k) {
      const Tick& t = k->second;
      if (t.read == nullptr || t.read->t.mode != KILO_MODE_STREAM) continue;
      const kilo_telemetry_t& r = t.read->t;
      if (yaw.empty()) first = k->first;
      last = k->first;
      yaw.push_back(r.rate_yaw / 16.0 - offset);
      corr_roll.push_back(r.corr_roll / 16.0), corr_nose.push_back(r.corr_pitch / 16.0);
      if (r.batt_mv != 0 && !(r.flags & KILO_TELEMETRY_FLAGS_NO_BATTERY)) s.low_mv = isnan(s.low_mv) ? r.batt_mv : std::min(s.low_mv, (double)r.batt_mv);
      const auto before = ticks.find(k->first - 1);
      double d;
      if (before != ticks.end() && t.planned() && before->second.planned() && sides(before->second, t, &d)) turned.push_back(d);
    }
    if (yaw.size() < kMinTicks) continue;
    for (auto k = ticks.find(first); k != ticks.end() && k->first <= last; ++k) {
      const Tick& t = k->second;
      roll.push_back(t.read != nullptr ? t.read->t.roll / 16.0 : NAN), roll_plan.push_back(t.planned() ? t.roll() : NAN);
      nose.push_back(t.read != nullptr ? t.read->t.pitch / 16.0 : NAN), nose_plan.push_back(t.planned() ? t.pitch() : NAN);
    }
    const size_t cycle = (size_t)lrint(set.period_ms() / 1000 / kTickS);
    s.clocked = set.v.cadence != 0;
    s.gait = set.gait, s.direction = set.v.direction;
    s.speed = set.speed(), s.steer = set.steer(), s.period_ms = set.period_ms(), s.swing_ticks = set.v.swing_ticks;
    s.from_s = (double)(first - w.settings[0].tick) * kTickS;
    s.seconds = rounded((double)yaw.size() * kTickS, 2);
    s.offset = rounded(offset, 3);
    s.yaw = rounded(mean(yaw), 2);
    if (turned.size() * 2 >= kMinTicks) s.wheels = rounded(mean(turned) / kTickS / m.track_mm * (180 / kPi), 2);
    s.roll_swing = swing(roll, cycle), s.roll_swing_plan = swing(roll_plan, cycle);
    s.nose_swing = swing(nose, cycle), s.nose_swing_plan = swing(nose_plan, cycle);
    s.corr_roll = rounded(mean(corr_roll), 2), s.corr_nose = rounded(mean(corr_nose), 2);
    out.push_back(s);
  }
  return out;
}

double model_yaw(const planner::BodyModel& m, const std::string& gait, Motion mo, double wheels) {
  const int g = gait_index(gait);
  return g < 0 ? NAN : engine::model_wheel_share(m, g, mo) * wheels + engine::model_own_dps(m, g, mo);
}

double own_yaw(const planner::BodyModel& m, const Stretch& s) {
  const int g = gait_index(s.gait);
  return g < 0 ? NAN : s.yaw - engine::model_wheel_share(m, g, motion_of(s.direction)) * s.wheels;
}

std::vector<Turning> turning(const std::vector<Stretch>& all, const planner::BodyModel& m) {
  std::vector<Turning> out;
  for (int g = 0; g < engine::kGaits; g++) {
    for (Motion mo : {Motion::Straight, Motion::Turn}) {
      Turning t;
      t.gait = g, t.motion = mo;
      std::vector<FromBoot> by_wheels, by_speed, by_pack;
      std::map<uint32_t, std::pair<double, double>> own;  // weighted sum, weight
      double weights = 0, off = 0, square = 0;
      for (const Stretch& s : all) {
        if (gait_index(s.gait) != g || motion_of(s.direction) != mo || isnan(s.yaw) || isnan(s.wheels)) continue;
        if (!s.clocked) {
          t.unclocked++;
          continue;
        }
        t.stretches++;
        t.seconds += s.seconds;
        t.wheels_least = fmin(t.wheels_least, s.wheels), t.wheels_most = fmax(t.wheels_most, s.wheels);
        const double w = std::min(s.seconds, (double)KILO_LOOP_TRAVEL_WEIGHT_MAX_S), his = own_yaw(m, s);
        const double o = s.yaw - model_yaw(m, s.gait, mo, s.wheels);
        weights += w, off += o * w, square += o * o * w;
        own[s.boot].first += his * w, own[s.boot].second += w;
        by_wheels.push_back({s.boot, {s.wheels, s.yaw, w}});
        by_speed.push_back({s.boot, {s.speed, his, w}});
        if (!isnan(s.rested_mv)) by_pack.push_back({s.boot, {s.rested_mv / 1000, his, w}});
      }
      if (t.stretches == 0 && t.unclocked == 0) continue;
      if (t.stretches > 0) {
        Values boots;
        for (const auto& [boot, x] : own) {
          boots.push_back(x.first / x.second);
          t.boots.push_back({boot, rounded(boots.back(), 2)});
        }
        t.seconds = rounded(t.seconds, 1);
        t.own = rounded(mean(boots), 2), t.own_sd = rounded(sd(boots), 2);
        t.off = rounded(off / weights, 2), t.off_rms = rounded(sqrt(square / weights), 2);
        t.by_wheels = trend(by_wheels, KILO_LOOP_TRAVEL_SPREAD_MIN_DPS, 3, 2);
        t.by_speed = trend(by_speed, KILO_LOOP_TRAVEL_SPREAD_MIN_MM_S, 4, 2);
        t.by_pack = trend(by_pack, KILO_LOOP_TRAVEL_SPREAD_MIN_V, 2, 1);
      }
      out.push_back(t);
    }
  }
  return out;
}

bool ground_counts(double commanded_mm, double ground_err) {
  return commanded_mm >= KILO_LOOP_TRAVEL_GROUND_PUSH_MIN_MM && ground_err <= KILO_LOOP_TRAVEL_GROUND_ERR_MAX;
}

Ground ground(const Values& counted) {
  return {(int)counted.size(), rounded(mean(counted), 3), rounded(sd(counted), 3)};
}

std::vector<Rock> rocks(const std::vector<Stretch>& all) {
  std::map<std::tuple<bool, std::string, double>, Rock> by;
  for (const Stretch& s : all) {
    if (motion_of(s.direction) != Motion::Straight || isnan(s.roll_swing) || isnan(s.roll_swing_plan)) continue;
    Rock& r = by[{!s.clocked, s.gait, s.speed}];
    r.clocked = s.clocked, r.gait = s.gait, r.speed = s.speed;
    r.stretches++, r.seconds += s.seconds;
    r.roll += s.roll_swing * s.seconds, r.roll_plan += s.roll_swing_plan * s.seconds;
    r.nose += s.nose_swing * s.seconds, r.nose_plan += s.nose_swing_plan * s.seconds;
    r.boots.push_back(s.boot);
  }
  std::vector<Rock> out;
  for (auto& [key, r] : by) {
    for (double* v : {&r.roll, &r.roll_plan, &r.nose, &r.nose_plan}) *v = rounded(*v / r.seconds, 2);
    r.seconds = rounded(r.seconds, 1);
    const std::set<uint32_t> once(r.boots.begin(), r.boots.end());
    r.boots.assign(once.begin(), once.end());
    out.push_back(r);
  }
  return out;
}

}  // namespace learn
}  // namespace kilo
