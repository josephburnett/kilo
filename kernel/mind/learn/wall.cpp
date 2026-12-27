#include "learn/wall.h"
#include <algorithm>
#include "perception/range.h"
#include "perception/stillness.h"

namespace kilo {
namespace learn {

namespace {
constexpr double kTickS = KILO_TICK_MS / 1000.0;
constexpr double kStrayMm = KILO_LOOP_WALL_STRAY_MM, kSkipS = KILO_LOOP_WALL_STEADY_SKIP_S;
constexpr int64_t kSettleUs = KILO_LOOP_WALL_HEAD_SETTLE_MS * 1000ll;

// When the head was straight ahead: from kSettleUs after it was told to be, or was let go (it follows the posture,
// whose head is straight); held elsewhere, after the board lets go by itself.
class Head {
 public:
  explicit Head(const Walk& w) {
    kilo_set_head_t was = {};
    for (const auto& h : w.r.of<kilo_set_head_t>(KILO_WALK_RECORD_TX, KILO_MSG_SET_HEAD)) {
      if (!w.in(h.t_us)) continue;
      const bool held = h.v.mode == KILO_HEAD_MODE_HOLD, straight = !held || (h.v.pan == 0 && h.v.tilt == 0);
      if (said_.empty() || h.v.mode != was.mode || h.v.pan != was.pan || h.v.tilt != was.tilt)
        said_.push_back({h.t_us, h.t_us + kSettleUs});
      if (!straight) said_.back().straight_us = h.t_us + KILO_HEAD_HOLD_MS * 1000ll + kSettleUs;
      was = h.v;
    }
  }
  // held: the board says something holds it. With no command in the recording it is straight where the posture has it.
  bool straight(int64_t t_us, bool held) const {
    const Said* now = nullptr;
    for (const Said& s : said_)
      if (s.t_us <= t_us) now = &s;
    return now == nullptr ? !held : t_us >= now->straight_us;
  }

 private:
  struct Said {
    int64_t t_us, straight_us;
  };
  std::vector<Said> said_;
};

// How far the body has been pushed at a tick: it follows the plan as late as its servos do.
double pushed_at(const std::map<int64_t, double>& push, double tick) {
  const auto after = push.upper_bound((int64_t)floor(tick));
  return after == push.begin() ? after->second : std::prev(after)->second;
}

struct Range {
  double t;  // s from the first step
  double heading, pushed, wall;
};

}  // namespace

const char* left_name(Left l) {
  static const char* const kNames[] = {"",      "after (posture)", "no echo", "too far", "head not straight", "not standing still",
                                       "floor", "turned too far",  "jump"};
  return l < Left::kCount ? kNames[(int)l] : nullptr;
}

const char* term_name(Term t) {
  static const char* const kNames[] = {"start reading", "end reading",       "speed of sound",        "square to the wall at the start",
                                       "heading",       "heading (unknown)", "pitch and sensor place"};
  return t < Term::kCount ? kNames[(int)t] : nullptr;
}

Ranged ranged(const planner::BodyModel& m, double raw_mm, double pitch_deg, double heading_deg) {
  const double tilt = radians(pitch_deg - m.imu_pitch_deg);
  const double along = (raw_mm + m.outline.nose_x) * cos(tilt) + m.outline.nose_z * sin(tilt);
  const double wall = along * cos(radians(heading_deg));
  return {wall, along - (raw_mm + m.outline.nose_x), wall - along};
}

bool wall_walk(const Walk& w, const planner::BodyModel& m, bool taped, WallWalk* out) {
  *out = WallWalk();
  WallWalk& o = *out;
  std::fill(std::begin(o.err), std::end(o.err), NAN);
  if (w.settings.empty() || !w.settings[0].walking || w.settings[0].v.direction != KILO_WALK_DIRECTION_FORWARD || w.read.size() < 10)
    return false;

  std::map<int64_t, Sent> feet;
  int64_t first_us = 0, last_us = 0;  // the plan's first and last tick, as sent
  for (const Sent& s : w.sent) {
    if (!s.four_feet()) continue;
    if (feet.empty()) first_us = s.t_us;
    feet[s.tick] = s;
    last_us = s.t_us;
  }
  if (feet.size() < 5) return false;
  const std::map<int64_t, double> push = pushed(feet);
  int64_t k0 = 0, k1 = 0;  // the tick before the first that pushed him, and the last
  bool moved = false;
  for (const auto& [k, x] : push) {
    const auto before = push.find(k - 1);
    if (before == push.end() || fabs(x - before->second) <= 0.01) continue;
    if (!moved) k0 = k - 1;
    k1 = k, moved = true;
  }
  if (!moved) return false;
  const double lag_ticks = (m.servo_lag_ms + m.servo_tau_ms) / KILO_TICK_MS;

  for (size_t i = 0; i < w.settings.size() && w.settings[i].walking; i++) {
    const Setting& s = w.settings[i];
    const int64_t to = i + 1 < w.settings.size() ? w.settings[i + 1].tick : k1;
    AtSpeed a;
    a.gait = s.gait;
    a.speed_set = s.v.direction == KILO_WALK_DIRECTION_BACK ? -s.speed_set() : s.speed_set();
    a.steer = s.steer();
    a.period_ms = s.period_ms();
    a.from_s = (double)(s.tick - k0) * kTickS;
    a.to_s = (double)(to - k0) * kTickS;
    o.stretches.push_back(a);
    if (a.period_ms > 0) o.cycles += (a.to_s - a.from_s) * 1000 / a.period_ms;
    o.commanded_speed += a.speed_set * (a.to_s - a.from_s);
    o.steered = o.steered || a.steer != 0;
  }
  const std::vector<AtSpeed> stretches = std::move(o.stretches);
  o.stretches.clear();
  o.gait = stretches[0].gait;
  o.speed_set = stretches[0].speed_set;
  for (const auto& g : w.of<kilo_rec_walk_goal_t>(KILO_WALK_RECORD_WALK_GOAL))
    o.steered = o.steered || (g.v.step == KILO_WALK_GOAL_STEP_CHANGE && g.v.steer != 0);
  o.seconds = (double)(k1 - k0) * kTickS;
  o.commanded = push.at(k1) - push.at(k0);
  for (const auto& d : w.of<kilo_rec_walk_odometry_t>(KILO_WALK_RECORD_WALK_ODOMETRY))
    o.mind_pushed = d.v.pushed / 10.0, o.mind_travel = d.v.travel / 10.0, o.mind_ground = d.v.ground_frac / 1000.0;

  // how still he was at each reading, and the heading: the yaw rate less what it read standing still before
  std::vector<bool> held;
  perception::Stillness still{ModelNumbers()};
  Values offsets;
  for (const Read& x : w.read) {
    still.on_telemetry((uint64_t)x.t_us, x.t);
    held.push_back(still.still(perception::Still::Held));
    if (x.tick < k0 && held.back()) offsets.push_back(x.t.rate_yaw / 16.0);
  }
  std::vector<double> heading(w.read.size(), 0.0);
  double offset_err = 0;
  o.offset_known = offsets.size() >= KILO_LOOP_WALL_OFFSET_MIN_READINGS;
  if (o.offset_known) {
    const double offset = median(offsets);
    offset_err = std::max((double)KILO_LOOP_WALL_OFFSET_ERR_MIN_DPS, kMedianSd * robust_sd(offsets) / sqrt((double)offsets.size()));
    o.offset = rounded(offset, 3);
    for (size_t i = 1; i < w.read.size(); i++)
      if (w.read[i].tick > k0)
        heading[i] = heading[i - 1] + (w.read[i].t.rate_yaw / 16.0 - offset) * (double)(w.read[i].tick - w.read[i - 1].tick) * kTickS;
  }

  // the posture before: STAND, reached. (STANCE as the walk starts is fine: STAND's feet stand as far ahead of the hips
  // as behind them, so the body goes to it without going forward.) The posture after: until another than these.
  int64_t stood_us = INT64_MAX, until_us = INT64_MAX;
  int asked = -1;
  for (const auto& p : w.r.of<kilo_set_posture_t>(KILO_WALK_RECORD_TX, KILO_MSG_SET_POSTURE)) {
    if (!w.in(p.t_us)) continue;
    if (p.t_us < first_us && p.v.posture != asked) {
      asked = p.v.posture;
      if (asked == KILO_POSTURE_STAND) stood_us = p.t_us + KILO_LOOP_WALL_STAND_MS * 1000ll;
      else if (asked != KILO_POSTURE_STANCE) stood_us = INT64_MAX;
    }
    if (p.t_us > last_us && until_us == INT64_MAX && p.v.posture != KILO_POSTURE_STANCE && p.v.posture != KILO_POSTURE_STAND)
      until_us = p.t_us - (int64_t)(m.servo_lag_ms * 1000);
  }

  // each new reading as the wall's distance, or why it is none
  const Head head(w);
  const ModelNumbers numbers;
  const perception::Range floor(numbers);
  std::vector<Range> good;
  auto leave = [&o](Left why) { o.readings++, o.left[(int)why]++; };
  for (size_t i = 0; i < w.read.size(); i++) {
    const Read& x = w.read[i];
    if (!(x.t.flags & KILO_TELEMETRY_FLAGS_DIST_FRESH)) continue;
    const double t = (double)(x.tick - k0) * kTickS, pitch = x.t.pitch / 16.0;
    const double from_mm = floor.floor_from(pitch - m.imu_pitch_deg);
    if (x.t_us >= until_us) leave(Left::Posture);
    else if (t < -KILO_LOOP_WALL_STILL_WINDOW_S || t > o.seconds + KILO_LOOP_WALL_END_WINDOW_S) continue;
    else if (x.t.dist_mm == 0) leave(Left::NoEcho);
    else if (x.t.dist_mm > numbers.loops.range.max_mm) leave(Left::TooFar);
    else if (!head.straight(x.t_us, x.t.flags & KILO_TELEMETRY_FLAGS_HEAD_HELD)) leave(Left::Head);
    else if (x.tick < k0 && (x.t_us < stood_us || x.t.mode != KILO_MODE_IDLE || !held[i])) leave(Left::NotStill);
    else if (from_mm > 0 && from_mm <= x.t.dist_mm) leave(Left::Floor);
    else if (fabs(heading[i]) > KILO_LOOP_WALL_HEADING_MAX_DEG) leave(Left::Turned);
    else {
      const Ranged r = ranged(m, x.t.dist_mm, pitch, heading[i]);
      o.pitch_corr = std::max(o.pitch_corr, fabs(r.by_pitch));
      o.heading_corr = std::max(o.heading_corr, fabs(r.by_heading));
      good.push_back({t, heading[i], pushed_at(push, (double)x.tick - lag_ticks) - push.at(k0), r.wall});
      o.readings++;
    }
  }
  {
    std::vector<Range> kept;
    for (size_t i = 0; i < good.size(); i++) {  // a stray echo: one reading far off its neighbours
      Values near;
      for (size_t j = i < 2 ? 0 : i - 2; j < std::min(good.size(), i + 3); j++) near.push_back(good[j].wall);
      if (near.size() >= 3 && fabs(good[i].wall - median(near)) > KILO_LOOP_WALL_JUMP_MM) o.left[(int)Left::Jump]++;
      else kept.push_back(good[i]);
    }
    good = kept;
  }
  o.used = (int)good.size();
  if (o.used < KILO_LOOP_WALL_MIN_READINGS) return true;

  // one flat wall: its distance falls by the ground's share of the push
  Values at, walls;
  for (const Range& g : good) at.push_back(g.pushed), walls.push_back(g.wall);
  const Line all = robust_line(at, walls, kStrayMm);
  o.noise = rounded(neighbours_noise(walls), 1);
  const double sigma = std::max(o.noise, 1.0);
  if (all.any) {
    o.fit_ground = rounded(-all.b, 4), o.fit_ground_se = rounded(all.b_se, 4);
    o.fit_rms = rounded(all.rms, 1);
    if (all.rms > KILO_LOOP_WALL_ONE_WALL_NOISES * sigma + KILO_LOOP_WALL_ONE_WALL_MM) o.no_wall = NoWall::NotOneWall;
  }
  Values before, after;
  for (const Range& g : good) {
    if (g.t <= 0) before.push_back(g.wall);
    if (g.t >= o.seconds + lag_ticks * kTickS + 0.1) after.push_back(g.wall);
  }
  double err[(int)Term::kCount];
  std::fill(std::begin(err), std::end(err), NAN);
  auto end_of = [&](const Values& stood, double pushed_mm, Term term) {
    End e;
    e.n = (int)stood.size();
    e.still = e.n >= KILO_LOOP_WALL_STILL_MIN_READINGS;
    if (e.still) {
      e.mm = rounded(median(stood), 1);
      err[(int)term] = kMedianSd * sigma / sqrt((double)e.n);
    } else if (all.any) {
      e.mm = rounded(all.a + all.b * pushed_mm, 1);
      err[(int)term] = hypot(sigma / sqrt((double)good.size()), all.b_se * o.commanded / 2);
    } else {
      e.n = 0;
    }
    return e;
  };
  o.start = end_of(before, 0, Term::Start);
  o.end = end_of(after, o.commanded, Term::End);
  if (isnan(o.start.mm) || isnan(o.end.mm)) return true;
  o.travel = rounded(o.start.mm - o.end.mm, 1);
  if (!taped) err[(int)Term::Sound] = KILO_LOOP_WALL_SOUND_SHARE * fabs(o.travel);
  err[(int)Term::Square] = o.start.mm * (1 - cos(radians(KILO_LOOP_WALL_START_SQUARE_DEG)));
  if (o.offset_known) {
    std::map<int64_t, double> turned;
    for (size_t i = 0; i < w.read.size(); i++) turned[w.read[i].tick] = heading[i];
    const auto next = turned.upper_bound(k1);
    const double last = next == turned.begin() ? 0 : std::prev(next)->second;
    o.heading = rounded(last, 1);
    o.heading_err = rounded(offset_err * o.seconds, 2);
    err[(int)Term::Heading] = o.end.mm * fabs(sin(radians(last))) * radians(o.heading_err);
    // sideways: he went along his heading at the pace the readings say
    const double share = o.commanded != 0 ? o.travel / o.commanded : 1;
    double y = 0, was = push.at(k0);
    for (auto p = push.upper_bound(k0); p != push.end() && p->first <= k1; ++p) {
      const auto h = turned.find(p->first);
      y += (p->second - was) * share * sin(radians(h != turned.end() ? h->second : last));
      was = p->second;
    }
    o.drift = rounded(y, 1);
  } else {
    err[(int)Term::NoHeading] = fabs(o.travel) * KILO_LOOP_WALL_NO_HEADING_SHARE;
  }
  err[(int)Term::Pitch] = o.pitch_corr / 2;
  double square = 0;
  for (int i = 0; i < (int)Term::kCount; i++) {
    o.err[i] = rounded(err[i], 1);
    if (!isnan(err[i])) square += err[i] * err[i];
  }
  o.travel_err = rounded(sqrt(square), 1);
  if (o.commanded > 0) {
    o.ground = rounded(o.travel / o.commanded, 3);
    o.ground_err = rounded(o.travel_err / o.commanded, 3);
  }

  o.stretches = stretches;
  bool forward = true;
  for (AtSpeed& s : o.stretches) {
    Values t, wall, feet_mm;
    const double from = s.from_s + kSkipS;
    for (const Range& g : good)
      if (g.t >= from && g.t <= s.to_s) t.push_back(g.t), wall.push_back(g.wall), feet_mm.push_back(g.pushed);
    s.n = (int)t.size();
    forward = forward && s.speed_set > 0;
    if (s.n < KILO_LOOP_WALL_STRETCH_MIN_READINGS || s.to_s - s.from_s - kSkipS < KILO_LOOP_WALL_STRETCH_MIN_S) continue;
    const Line speed = robust_line(t, wall, kStrayMm), fed = line(t, feet_mm);
    if (speed.any) s.speed = rounded(-speed.b, 1), s.speed_se = rounded(speed.b_se, 1);
    if (fed.any) s.feet = rounded(fed.b, 1);
    if (s.period_ms > 0) s.per_cycle = rounded(s.speed * s.period_ms / 1000, 1), s.feet_per_cycle = rounded(s.feet * s.period_ms / 1000, 1);
  }
  if (o.no_wall == NoWall::Is) o.no_wall = o.left[(int)Left::Turned] > 0 ? NoWall::Turned : forward ? NoWall::Is : NoWall::NotForward;
  return true;
}

bool says_ground(const WallWalk& w) {
  return w.no_wall == NoWall::Is && !isnan(w.ground) && w.used >= KILO_LOOP_TRAVEL_WALL_READINGS && !w.steered &&
         std::all_of(w.stretches.begin(), w.stretches.end(), [&w](const AtSpeed& s) { return s.gait == w.gait; });
}

}  // namespace learn
}  // namespace kilo
