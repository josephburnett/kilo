// The library's calls for what the plays, the held poses and the trots teach (learn.h). A play is put on the model here:
// how the watch judged it, as it ran on Kilo (EXPECTED, RESIDUAL, JUDGED), else as it runs again on his keys (asked.h); whether
// he fell in it (falls.h); what the predictor of today says of it. What that means is learn/play.h's.
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "asked.h"
#include "learn/numbers.h"
#include "engine/pop.h"
#include "falls.h"
#include "learn.h"
#include "learn/held.h"
#include "learn/pack.h"
#include "learn/play.h"
#include "learn/rock.h"
#include "util/angle.h"

using namespace kilo;
using namespace kilo::learn;
using recording::kNoTime;
using recording::Play;
using recording::Recording;

namespace {
constexpr int64_t kNoEndUs = 30000000;  // a play whose end is not in the data is looked at this long
constexpr int64_t kBeforeUs = 200000, kKeyBeforeUs = 100000;
constexpr double kA16 = 1 / 16.0;
constexpr int kFrames = 128;

const Recording& rec(const void* r) { return *static_cast<const Recording*>(r); }

template <int N>
void say(char (&to)[N], const std::string& s) {
  snprintf(to, N, "%s", s.c_str());
}
template <class T>
struct Room {
  T* at;
  int cap, n = 0;
  void add(const T& v) {
    if (n++ < cap) at[n - 1] = v;
  }
};

struct Asked {
  kr_asked says{};
  std::vector<kr_asked_frame> frames = std::vector<kr_asked_frame>(kFrames);
  std::vector<kr_watched> watched;
  bool any = false;  // the predictor had something to say
};
Asked ask(const Recording& r, const Play& p, bool own) {
  Asked a;
  a.watched = recording::watched_again(r, p, own, &a.says, a.frames.data(), kFrames);
  a.any = a.says.n > 0;
  return a;
}

// A play on the model, and by what: the watch as it ran, or run again on the attitudes of the mind of then or of today.
struct Judged {
  enum { Nothing, Kilo, Then, Today } by = Nothing;
  kr_tally_t says{};
  std::vector<kr_watched> seen;
  Asked asked;  // by Then, Today
  bool stopped() const { return by != Nothing && says.stop >= 0; }
};

class Plays {
 public:
  explicit Plays(const Recording& r) : r_(r), falls_(r) {
    for (const auto& w : recording::watched(r)) {
      if (w.move != KILO_WATCH_MOVE_PLAY) continue;
      kr_watched x{};
      x.t_us = w.t_us, x.frame = w.frame, x.watched = w.watched, x.action = w.action, x.rule = w.rule, x.axis = w.axis;
      for (int a = 0; a < 2; a++) x.off[a] = w.off[a] * kA16, x.expected[a] = w.expected[a] * kA16;
      watched_.push_back(x);
    }
    tel_ = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
    poses_ = r.of<kilo_pose_t>(KILO_WALK_RECORD_TX, KILO_MSG_POSE);
    for (const Play& p : recording::plays(r))
      if (p.play_us != kNoTime && !(p.end_us != kNoTime && (p.reason == "FAILED" || p.reason == "REFUSED"))) all_.push_back(p);
  }
  const std::vector<Play>& all() const { return all_; }
  const std::vector<recording::At<kilo_telemetry_t>>& tel() const { return tel_; }

  // His readings from just before it to its end.
  std::vector<const recording::At<kilo_telemetry_t>*> readings(const Play& p) const {
    std::vector<const recording::At<kilo_telemetry_t>*> out;
    const int64_t end = p.end_us != kNoTime ? p.end_us : p.play_us + kNoEndUs;
    for (const auto& t : tel_)
      if (t.t_us >= p.play_us - kBeforeUs && t.t_us <= end) out.push_back(&t);
    return out;
  }
  // Its keys: joint angles, every leg. get_up: he lies.
  bool keys(const Play& p, bool* get_up) const {
    const int64_t end = p.end_us != kNoTime ? p.end_us : p.play_us + kNoEndUs;
    bool any = false;
    *get_up = false;
    for (const auto& k : poses_)
      if (k.t_us >= p.play_us - kKeyBeforeUs && k.t_us <= end && (k.v.flags & 0x0F) == 0x0F)
        any = true, *get_up = *get_up || (k.v.flags & KILO_POSE_FLAGS_FALL_OK) != 0;
    return any;
  }

  Judged judged(const Play& p) const {
    Judged j;
    const int64_t end = p.end_us != kNoTime ? p.end_us : p.play_us + kNoEndUs;
    bool said = false;
    for (const kr_watched& w : watched_)
      if (w.t_us >= p.play_us && w.t_us <= end) j.seen.push_back(w), said = said || w.action >= 0;
    bool get_up = false;
    if (said) {
      j.by = Judged::Kilo;
    } else {
      j.seen.clear();
      if (readings(p).empty() || !keys(p, &get_up)) return j;
      j.asked = ask(r_, p, true);
      if (!j.asked.any) return j;
      j.by = get_up || j.asked.says.own ? Judged::Then : Judged::Today;
      j.seen = j.asked.watched;
    }
    kr_tally(j.seen.data(), (int)j.seen.size(), &j.says, nullptr, 0);
    return j;
  }

  kl_play fact(const Play& p, const Pack& pack) const {
    kl_play f{};
    say(f.move, p.trick);
    say(f.reason, p.end_us != kNoTime ? p.reason : "?");
    f.run = p.run, f.t_us = p.play_us, f.end_us = p.end_us;
    f.rule_s = f.load_kgcm = f.over_s = f.margin_mm = f.worst_deg = f.worst_nose_up = f.worst_roll = NAN;
    f.load_joint = f.tips = f.gave_group = -1;
    f.own_path = kr_own_checks(p.trick.c_str());
    const tricks::MoveId is = tricks::move_of(p.trick.c_str());
    say(f.asked, is.move);
    f.design = is.design != 0 ? p.design : 0, f.known = is.known;
    f.from = p.get_up ? (uint8_t)KILO_POSTURE_LIMP : recording::began_from(r_, p);
    const Judged j = judged(p);
    const auto& v = p.verdict;
    const int64_t fell = falls_.in(p.play_us, p.end_us);
    if (j.stopped()) {
      const kr_watched& w = j.seen[(size_t)j.says.stop];
      f.rule = w.rule, f.rule_s = rounded((double)(w.t_us - p.play_us) / 1e6, 2);
    }
    // (with a motion sensor that failed nobody saw how it went: it shows nothing)
    const auto seen = readings(p);
    const bool blind = std::any_of(seen.begin(), seen.end(), [](const auto* t) { return state::sensor_failed(t->v); });
    Outcome o = outcome_of(fell != kNoTime || p.reason == "FELL", p.off_balance(), p.end_us != kNoTime && p.reason == "DONE",
                                 p.stop_cause == KILO_STOP_CAUSE_REPLACED, (uint8_t)f.rule);
    if (blind && (o == Outcome::Held || o == Outcome::Lurched)) o = Outcome::Stopped;
    f.outcome = (int32_t)o;
    say(f.why, !p.stop_why.empty() ? p.stop_why : !p.why.empty() || o != Outcome::Replaced ? p.why : "replaced by a key");
    f.legs = (int32_t)(blind ? Legs::None : legs_of((uint8_t)f.rule, o));
    f.rested_mv = pack.at(p.play_us);
    const int64_t until = (p.end_us != kNoTime ? p.end_us : p.play_us) + play_after_us();
    for (const PackReading& x : pack.pack())
      if (x.t_us >= p.play_us && x.t_us <= until && (f.low_mv == 0 || x.mv < f.low_mv)) f.low_mv = x.mv;
    numbers(p, j, &f);
    if (j.by != Judged::Nothing && !j.seen.empty()) {
      f.worst_nose_up = rounded(j.says.worst[1], 1), f.worst_roll = rounded(j.says.worst[0], 1);
      f.worst_deg = std::max(fabs(f.worst_nose_up), fabs(f.worst_roll));
    } else if (p.has_verdict && v.has_worst) {
      f.worst_deg = abs(v.worst) * kA16;
      const PitchRoll<int32_t> off = tilt_off_a16(v.measured[1], v.measured[0], v.model[1], v.model[0]);
      if (v.found) f.worst_nose_up = rounded(-off.pitch * kA16, 2), f.worst_roll = rounded(off.roll * kA16, 2);
    } else if (j.by == Judged::Nothing && !readings(p).empty()) {
      bool get_up;
      if (!keys(p, &get_up)) from_the_start(p, &f);
    }
    return f;
  }

  // What the play asked of his servos (kl_play loads).
  void loads(const Play& p, kl_play* f) const {
    bool get_up = false;
    if (!keys(p, &get_up)) return;
    engine::ServoLoad load;
    const bool gave = (Legs)f->legs == Legs::GaveWay;
    if (get_up) {
      // his keys go out by his own roll: the engine's own throw, the side that asks less at each level
      if ((Outcome)f->outcome != Outcome::Held || p.design != tricks::move_design("pop")) return;
      const auto a = std::make_unique<engine::Pop>(), b = std::make_unique<engine::Pop>();
      engine::PopGoal right, left;
      left.left = true;
      if (!a->build(body_, right, body_.on_back_pitch_deg, body_.on_back_roll_deg) || !b->build(body_, left, body_.on_back_pitch_deg, body_.on_back_roll_deg)) return;
      for (int g = 0; g < engine::kServoGroups; g++)
        for (int l = 0; l < engine::kLoadLevels; l++)
          load.past_s[g][l] = std::min(a->prediction().load.past_s[g][l], b->prediction().load.past_s[g][l]);
    } else if ((Legs)f->legs == Legs::None || !recording::asked_load(r_, p, gave ? f->rule_s : INFINITY, &load)) {
      return;
    }
    f->loads = 1;
    for (int g = 0; g < engine::kServoGroups; g++)
      for (int l = 0; l < engine::kLoadLevels; l++) f->past_s[g * engine::kLoadLevels + l] = (float)rounded(load.past_s[g][l], 2);
    if (!gave || get_up) return;
    const auto heavier = [&](int a, int b) {  // the one with the most time at the heaviest level reached
      for (int l = engine::kLoadLevels - 1; l >= 0; l--)
        if (load.past_s[a][l] != load.past_s[b][l]) return load.past_s[a][l] > load.past_s[b][l];
      return false;
    };
    f->gave_group = 0;
    for (int g = 1; g < engine::kServoGroups; g++)
      if (heavier(g, f->gave_group)) f->gave_group = g;
  }

  // Each run of its frames on one support, by today's predictor, up to where he left the model.
  void held_runs(const Play& p, double servo_s, Room<kl_held_run>* out) const {
    bool get_up = false;
    if (!keys(p, &get_up) || get_up) return;
    const auto tel = readings(p);
    if (tel.empty()) return;
    const Asked a = ask(r_, p, false);
    const Judged j = judged(p);
    const int64_t cut = j.stopped() ? p.play_us + (int64_t)(rounded((double)(j.seen[(size_t)j.says.stop].t_us - p.play_us) / 1e6, 2) * 1e6) : INT64_MAX;
    const int lag = (int)lrint(servo_s * 1000 / KILO_TICK_MS);  // ticks: a key's pose is read this long after it
    for (int f = 0; f < a.says.n;) {
      int g = f;
      while (g + 1 < a.says.n && a.frames[(size_t)g + 1].support == a.frames[(size_t)f].support) g++;
      const int lo = a.frames[(size_t)f].first + lag, hi = a.frames[(size_t)g].last + lag;
      const double s = (hi - lo) * KILO_TICK_MS / 1000.0;
      Values nose, roll, model_nose, model_roll;
      for (const auto* t : tel) {
        const int at = (int16_t)(uint16_t)(t->v.tick - (uint16_t)a.says.base_tick);
        if (t->t_us < cut && at >= lo && at <= hi) nose.push_back(-t->v.pitch * kA16), roll.push_back(t->v.roll * kA16);
      }
      if (s >= learn::numbers().loops.plays.run_min_s && nose.size() >= (size_t)learn::numbers().loops.plays.run_min_readings) {
        for (int k = f; k <= g; k++) model_nose.push_back(-a.frames[(size_t)k].pitch), model_roll.push_back(a.frames[(size_t)k].roll);
        kl_held_run x{};
        say(x.move, p.trick);
        x.t_us = p.play_us, x.first = f, x.last = g, x.support = a.frames[(size_t)f].support, x.n = (int32_t)nose.size();
        x.s = rounded(s, 2);
        x.model_nose_up = rounded(mean(model_nose), 2), x.model_roll = rounded(mean(model_roll), 2);
        x.off_nose_up = rounded(mean(nose) - mean(model_nose), 2), x.off_roll = rounded(mean(roll) - mean(model_roll), 2);
        out->add(x);
      }
      f = g + 1;
    }
  }

 private:
  // The load and the margin the mind of then gave it; what it did not say, today's predictor asked again.
  void numbers(const Play& p, const Judged& j, kl_play* f) const {
    const auto& v = p.verdict;
    if (p.has_verdict && v.loaded) {
      f->load_kgcm = v.load / 100.0, f->over_s = v.over / 100.0, f->load_joint = v.load_joint;
      if (v.margin != INT16_MIN) f->margin_mm = v.margin / 10.0;
      f->by_watch = 1;
    }
    if (j.by == Judged::Nothing) return;
    const Asked again = j.by == Judged::Today ? j.asked : ask(r_, p, false);
    if (!again.any) return;
    const kr_asked& q = again.says;
    // (the corners' verdict on a move with checks of its own is not the mind's)
    if (!f->own_path || j.by == Judged::Today) f->tips = q.tips && !q.own_checks;
    if (q.get_up || (!isnan(f->load_kgcm) && !isnan(f->margin_mm))) return;
    if (isnan(f->load_kgcm) && q.load_kgcm > 0)
      f->load_kgcm = rounded(q.load_kgcm, 2), f->over_s = rounded(q.over_s, 2), f->load_joint = q.load_joint;
    if (isnan(f->margin_mm)) f->margin_mm = rounded(q.margin_mm, 1);
    f->by_asking = 1;
  }
  // No keys: the roll from where he started is all there is.
  void from_the_start(const Play& p, kl_play* f) const {
    const auto tel = readings(p);
    double most = -1;
    for (const auto* t : tel) {
      const double d = abs(wrap_a16(t->v.roll - tel[0]->v.roll)) * kA16;
      if (d > most) most = d, f->worst_roll = rounded(t->v.roll * kA16, 1);
    }
    f->worst_deg = rounded(most, 1);
  }

  const Recording& r_;
  const planner::BodyModel body_;
  const recording::Falls falls_;
  std::vector<kr_watched> watched_;
  std::vector<recording::At<kilo_telemetry_t>> tel_;
  std::vector<recording::At<kilo_pose_t>> poses_;
  std::vector<Play> all_;
};

Diagonal diagonal_of(const kl_diagonal& x) {
  Diagonal d;
  d.boot = x.boot, d.build = x.build, d.tick = x.tick, d.direction = (uint8_t)x.direction, d.speed = x.speed, d.stride = x.stride;
  d.swing_ticks = x.swing_ticks, d.lift = x.lift, d.land = x.land, d.sign = x.sign;
  d.roll.assign(x.roll, x.roll + x.n_roll);
  return d;
}
}  // namespace

extern "C" {

int kl_plays(const void* r, const void* pack, int loads, kl_play* o, int cap) {
  Room<kl_play> room{o, cap};
  const Plays plays(rec(r));
  if (o == nullptr) return (int)plays.all().size();
  for (const Play& p : plays.all()) {
    kl_play f = plays.fact(p, *static_cast<const Pack*>(pack));
    if (loads != 0) plays.loads(p, &f);
    room.add(f);
  }
  return room.n;
}
int kl_held_runs(const void* r, const void* body, kl_held_run* o, int cap) {
  Room<kl_held_run> room{o, cap};
  const Plays plays(rec(r));
  const double servo_s = watch::servo_us(*static_cast<const planner::BodyModel*>(body)) / 1e6;
  for (const Play& p : plays.all()) plays.held_runs(p, servo_s, &room);
  return room.n;
}
int kl_holds(const void* r, kl_hold* o, int cap) {
  Room<kl_hold> room{o, cap};
  for (const Hold& h : holds_of(rec(r))) {
    kl_hold x{};
    say(x.pose, h.pose), say(x.kind, h.kind);
    x.t_us = h.t_us, x.n = h.n, x.as_asked = h.as_asked, x.s = h.s, x.corr_nose_up = h.corr_nose_up, x.corr_roll = h.corr_roll;
    x.nose_up = h.nose_up, x.roll = h.roll, x.off_nose_up = h.off_nose_up, x.off_roll = h.off_roll;
    room.add(x);
  }
  return room.n;
}

const char* kl_outcome_name(int outcome) { return outcome >= 0 ? outcome_name((Outcome)outcome) : nullptr; }
int kl_legs(int rule, int outcome) { return (int)legs_of((uint8_t)rule, (Outcome)outcome); }

void kl_strength_of(const kl_pull* plays, int n, double hold_kgcm, kl_strength* o) {
  std::vector<Pull> all;
  for (int i = 0; i < n; i++) all.push_back({plays[i].kgcm, plays[i].rested_mv, (Legs)plays[i].legs});
  const Strength s = strength(all, hold_kgcm);
  *o = {s.held, s.gave, s.span_mv, s.enough, s.separates, s.high_kgcm, s.held_most, s.gave_least, s.kgcm, s.kgcm_sd, s.per_volt, s.per_volt_sd};
}
void kl_margin_of(const kl_kept* plays, int n, kl_margin* o) {
  std::vector<Kept> all;
  for (int i = 0; i < n; i++) all.push_back({plays[i].margin_mm, plays[i].held != 0, plays[i].own_path != 0, (int8_t)plays[i].tips});
  const Margin m = margin(all);
  *o = {m.held, m.over, m.own_held, m.own_over, m.asked, m.over_refused, m.over_passed, m.held_refused, m.held_passed,
        m.known, m.overlap, m.enough, m.between, m.over_most, m.held_least, m.rule};
}
void kl_lasting_of(const double* v, int n, kl_lasting* o) {
  const Lasting l = lasting(Values(v, v + n));
  *o = {l.mean, l.sd, l.off_zero};
}

int kl_diagonals(const void* r, uint32_t run, int64_t lo, int64_t hi, kl_diagonal* o, int cap) {
  Room<kl_diagonal> room{o, cap};
  for (const Diagonal& d : diagonals_of(Walk(rec(r), recording::Run{run, KILO_RUN_KIND_WALK}, {lo, hi}))) {
    if (d.roll.size() > (size_t)kKlRoll) continue;  // (no trot swings that long)
    kl_diagonal x{};
    x.build = d.build, x.tick = d.tick, x.direction = d.direction, x.speed = d.speed, x.stride = d.stride;
    x.swing_ticks = d.swing_ticks, x.lift = d.lift, x.land = d.land, x.sign = d.sign;
    x.n_roll = (int32_t)d.roll.size();
    std::copy(d.roll.begin(), d.roll.end(), x.roll);
    room.add(x);
  }
  return room.n;
}
double kl_tip(const kl_diagonal* like, int n) {
  std::vector<Diagonal> all;
  std::vector<const Diagonal*> at;
  for (int i = 0; i < n; i++) all.push_back(diagonal_of(like[i]));
  for (const Diagonal& d : all) at.push_back(&d);
  return tip_of(at);
}
int kl_rocking(const void* body, const kl_diagonal* all, int n, kl_rock_says* says, kl_rock_group* o, int cap, uint32_t* boots, int boots_cap) {
  const auto& m = *static_cast<const planner::BodyModel*>(body);
  std::vector<Diagonal> ds;
  for (int i = 0; i < n; i++) ds.push_back(diagonal_of(all[i]));
  const RockSays s = rocking(ds, m);
  *says = {(int32_t)s.groups.size(), s.few, s.fitted, m.trot_rock_extra_ms, s.catch_deg, s.rms, s.fitted_rms, s.best_extra_ms, s.best_rms, s.longer_off};
  Room<kl_rock_group> room{o, cap};
  Room<uint32_t> list{boots, boots_cap};
  for (const RockGroup& g : s.groups) {
    kl_rock_group x{g.like.build, g.like.direction, g.like.swing_ticks, g.lift, g.diagonals, list.n, (int32_t)g.boots.size(),
                    g.like.speed, g.like.stride, g.land, g.tip, g.tip_sd, g.model};
    for (uint32_t b : g.boots) list.add(b);
    room.add(x);
  }
  return room.n;
}
void kl_rock_held_out(const void* body, const kl_diagonal* all, int n, double* sd_ms, kl_held_out* o) {
  std::vector<Diagonal> ds;
  for (int i = 0; i < n; i++) ds.push_back(diagonal_of(all[i]));
  const HeldOut h = rock_held_out(ds, *static_cast<const planner::BodyModel*>(body), sd_ms);
  *o = {h.boots, h.left_out, h.left_out_sd, h.told, h.nothing};
}
double kl_caught(const void* body, const kl_rock_group* groups, int n, double extra_ms, double* catch_deg) {
  std::vector<RockGroup> gs((size_t)n);
  for (int i = 0; i < n; i++) {
    RockGroup& g = gs[(size_t)i];
    g.like.direction = (uint8_t)groups[i].direction, g.like.speed = groups[i].speed, g.like.swing_ticks = groups[i].swing_ticks;
    g.land = groups[i].land, g.tip = groups[i].tip;
  }
  const Catch c = caught(gs, *static_cast<const planner::BodyModel*>(body), extra_ms);
  *catch_deg = c.deg;
  return c.rms;
}

}  // extern "C"
