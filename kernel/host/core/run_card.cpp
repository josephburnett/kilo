// run_card: what mattered in one boot, worst first, from every record of it (kr_card and its lists,
// recording.h). It reads what the board and the mind recorded, never their sentences; tools/kilo/logs/card.py
// lays it out on one screen. Its thresholds are [loops.card] (protocol/model.toml).
//
//   blocks    the recording's blocks are numbered: one that is not there is a stretch nothing is known of, and no
//             count of zero is a "none" then.
//   falls     every FELL of the board's; what comes while he is still down (the reflex tripping again as he is
//             turned) belongs to the same fall, which lasts until he is upright (intent::upright) by the mind's own
//             account (POSTURE, STATE), or by the state estimate run over the recording where it has none. And
//             the mind's "down" with no FELL. And every hard landing (falls.h): one after which he goes over in the
//             same move is the beginning of that fall.
//   loads     plays whose servo load, as the model gives it, is past what the planners keep a held pose under.
//   probes    plays a step past what he has been shown to do (limits/limits.h): what the recorded plays said of it,
//             and how it ended.
//   refused   what was asked and did not become; a move the model's check refused, with the evidence of its VERDICT.
//             A key a newer one took the place of is not refused: it is counted by itself (replaced).
//   stopped   plays the watch stopped (at the reading it stopped them on, by which rule), how far off he was on
//             the way down, and walks that ended against the plan.
//   near      moves that finished but came close to one of the watch's rules (watch/stages.h): the share of what the
//             rule allows. ROOM: the error seen or coming over the room, where the board does not take it back by
//             itself. GET_UP_BAND: the error over the get-up's band. LOSING: on fewer than four feet, how far his roll is
//             past the move's way over the band, or how much farther off he got over the growth allowed, whichever
//             is less (both must be past for a stop). A play recorded before the watch's readings has no room to hold it against: near_deg.
//             A walk: when he tipped far enough that a swinging leg was landed at once (PLANNER catches).
//   maintenance  when nothing might move him. The battery's readings then are the charger's as much as the pack's,
//             and no picture is recorded: neither counts here. And when his servos were on all the same, and why.
//   surprise  the largest measured less modelled of each move, by the same share (a walk: of the tilt that lands a
//             leg at once), so that a small error in a narrow stand outranks a large one in a wide one. What the
//             board takes back by itself comes after what it does not.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <map>
#include <memory>
#include "proto/kilo_names.h"
#include "asked.h"
#include "engine/solve.h"
#include "falls.h"
#include "learn/stats.h"
#include "platform.h"
#include "recording.h"
#include "remote/keys.h"
#include "state/kilo.h"
#include "util/pass_watch.h"
#include "watch/records.h"
#include "watch/stages.h"

using namespace kilo;
using namespace kilo::recording;

namespace {

constexpr int64_t kStartUs = KILO_LOOP_CARD_START_MS * 1000ll;
constexpr int64_t kSameUs = KILO_LOOP_CARD_TOLD_MS * 1000ll;
constexpr double kA16 = 1 / 16.0;
constexpr int64_t kLostUs = KILO_BODY_LOST_MS * 1000ll;

struct Card {
  kr_card head{};
  std::vector<kr_fell> fells;
  std::vector<kr_fall> falls;
  std::vector<kr_off> stops, near, surprises;
  std::vector<kr_refused> refused;
  std::vector<kr_load> loads, probes;
  std::vector<kr_health> health;
  std::vector<kr_run> maintenance;
  std::vector<kr_not_limp> not_limp;
};

template <int N>
void say(char (&to)[N], std::string_view s) {
  const size_t n = std::min(s.size(), (size_t)N - 1);
  memcpy(to, s.data(), n);
  to[n] = 0;
}

std::string lower(std::string s) {
  for (char& x : s) x = x >= 'A' && x <= 'Z' ? (char)(x + 32) : x;
  return s;
}

// One walk, with its name and its end.
struct Walk {
  Run run;
  std::string name;
  const At<kilo_rec_walk_end_t>* end;
};

class Maker {
 public:
  Maker(const Recording& r, int64_t t0) : r_(r), falls_(r) {
    goals_ = r.of<kilo_rec_walk_goal_t>(KILO_WALK_RECORD_WALK_GOAL);
    ends_ = r.of<kilo_rec_walk_end_t>(KILO_WALK_RECORD_WALK_END);
    tel_ = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
    events_ = r.of<kilo_event_t>(KILO_WALK_RECORD_RX, KILO_MSG_EVENT);
    watch_ = watched(r, INT64_MIN, INT64_MAX, &lost_);
    for (const Item& i : r.items()) {
      if (i.kind == KILO_WALK_RECORD_PATH) {
        ways_.push_back({i.t_us, std::make_unique<watch::Path>()});
        watch::begin_path(r.as<kilo_rec_path_t>(i), ways_.back().path.get());
      } else if (i.kind == KILO_WALK_RECORD_WAY && !ways_.empty()) {
        watch::add_way(r.as<kilo_rec_way_t>(i), ways_.back().path.get());
      }
    }
    keys_ = r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY);
    for (const Play& p : plays(r))
      if (p.play_us != kNoTime && p.reason != "REFUSED") plays_.push_back(p);
      else not_played_.push_back(p);
    for (const Run& w : runs(r)) {
      if (w.kind != KILO_RUN_KIND_WALK || w.begin_us == kNoTime) continue;
      Walk x{w, "walk", nullptr};
      for (const auto& g : goals_)
        if (g.v.run == w.id && g.v.step == KILO_WALK_GOAL_STEP_SETUP)
          x.name = std::string(r.text(*g.item, 0)) + " " + lower(kilo_walk_direction_name(g.v.direction));
      for (const auto& e : ends_)
        if (e.v.run == w.id) x.end = &e;
      walks_.push_back(x);
    }
    serviced_ = maintenance(r);
    head(t0);
    for (const Span& s : serviced_) c_.maintenance.push_back({0, 0, at(s.from_us), at(s.to_us)});
    not_limp();
  }

  Card make() {
    falls();
    moves();
    walks();
    refusals();
    health();
    auto worst = [](const kr_off& a, const kr_off& b) {
      return a.board_takes != b.board_takes ? a.board_takes < b.board_takes
             : a.share != b.share           ? a.share > b.share
                                            : fabs(a.off_deg) > fabs(b.off_deg);
    };
    std::stable_sort(c_.near.begin(), c_.near.end(), worst);
    std::stable_sort(c_.surprises.begin(), c_.surprises.end(), worst);
    std::stable_sort(c_.loads.begin(), c_.loads.end(),
                     [](const kr_load& a, const kr_load& b) { return a.load_kgcm > b.load_kgcm; });
    std::stable_sort(c_.refused.begin(), c_.refused.end(), [](const kr_refused& a, const kr_refused& b) { return a.t_us < b.t_us; });
    return c_;
  }

 private:
  int64_t at(int64_t t) const { return t == kNoTime ? t : t - c_.head.t0_us; }

  void head(int64_t t0) {
    kr_card& h = c_.head;
    const auto boots = r_.of<kilo_rec_boot_t>(KILO_WALK_RECORD_BOOT);
    h.t0_us = t0;
    h.first_us = r_.first_us() - h.t0_us;
    h.last_us = at(r_.last_us());
    for (const Block& b : r_.blocks())
      if (h.boot == 0 && b.read()) h.boot = (int32_t)b.boot;
    for (const Item& i : r_.items()) h.records += !(i.flags & Item::kMade);
    h.typed = r_.typed();
    if (!boots.empty()) h.mind_build = boots.front().v.build;
    for (const auto& p : r_.of<kilo_rec_play_begin_t>(KILO_WALK_RECORD_PLAY_BEGIN)) {
      if (h.mind_build == 0) h.mind_build = p.v.mind_build;
      if (h.body_build == 0) h.body_build = p.v.body_build;
    }
    for (const auto& x : r_.of<kilo_hello_t>(KILO_WALK_RECORD_RX, KILO_MSG_HELLO)) {
      if (h.body_starts == 0 || x.v.fw_build != h.body_build || x.v.reset_cause != last_cause_) h.body_starts++;
      last_cause_ = x.v.reset_cause;
      h.body_build = x.v.fw_build;
      h.body_proto = x.v.proto_major * 100 + x.v.proto_minor;
      if (x.v.reset_cause == KILO_RESET_CAUSE_FLASHED) h.flashed = 1;
    }
    for (const Block& b : r_.blocks())
      if (b.read()) h.blocks_read++, h.heartbeats += (int32_t)b.skipped;
    for (const auto& g : r_.gaps()) h.blocks_missing += (int32_t)g.n;
    h.flash_us = kNoTime;
    for (const auto& f : r_.of<kilo_rec_flash_t>(KILO_WALK_RECORD_FLASH)) {
      h.flash_us = at(f.t_us);
      say(h.flash, kilo_flash_outcome_name(f.v.outcome));
      say(h.flash_error, kilo_flash_error_name(f.v.error));
      say(h.flash_why, r_.text(*f.item, 0));
      if (f.v.outcome == KILO_FLASH_OUTCOME_FLASHED) h.flashed = 1;
    }
    h.battery_low_us = kNoTime;
    for (const auto& t : tel_) {
      const int32_t mv = t.v.batt_mv;
      if (!power::reads_pack(t.v) || std::any_of(serviced_.begin(), serviced_.end(), [&](const Span& s) { return s.has(t.t_us); })) continue;
      if (h.battery_first_mv == 0) h.battery_first_mv = mv;
      h.battery_last_mv = mv;
      if (h.battery_low_mv == 0 || mv < h.battery_low_mv) h.battery_low_mv = mv, h.battery_low_us = at(t.t_us);
    }
    h.telemetry = (int32_t)tel_.size();
    h.events = (int32_t)events_.size();
    h.plays = (int32_t)plays_.size();
    h.walks = (int32_t)walks_.size();
    h.watch_samples = (int32_t)watch_.size();
    h.near_share = KILO_LOOP_CARD_NEAR_SHARE;
    h.near_deg = KILO_LOOP_CARD_NEAR_DEG;
    h.surprise_share = KILO_LOOP_CARD_SURPRISE_SHARE;
    h.hold_kgcm = numbers_.model.servo.hold_kgcm;
  }

  // ---- the falls --------------------------------------------------------------------------------------
  void what_he_did(int64_t t, kr_fall* f) const {
    f->move_us = f->stop_us = kNoTime;
    f->frame = -1;
    for (const Play& p : plays_) {
      if (p.play_us > t || t > falls_.until(p.play_us, p.end_us) || p.get_up) continue;
      say(f->move, p.trick);
      f->move_us = at(p.play_us);
      f->stop_us = at(p.watch_stop_us);
      for (const auto& w : watch_)
        if (w.t_us >= p.play_us && w.t_us <= t) f->frame = w.frame;
    }
    for (const Walk& w : walks_)
      if (w.run.begin_us <= t && t <= falls_.until(w.run.begin_us, w.run.end_us)) {
        say(f->move, w.name);
        f->move_us = at(w.run.begin_us);
      }
  }

  // Until when what befalls him at t is of the move he is in, or was.
  int64_t whose_till(int64_t t) const {
    int64_t out = t;
    for (const Play& p : plays_)
      if (p.play_us <= t && t <= falls_.until(p.play_us, p.end_us)) out = falls_.until(p.play_us, p.end_us);
    for (const Walk& w : walks_)
      if (w.run.begin_us <= t && t <= falls_.until(w.run.begin_us, w.run.end_us)) out = falls_.until(w.run.begin_us, w.run.end_us);
    return out;
  }

  void falls() {
    c_.head.lands = falls_.told();
    const std::vector<Moment>& ms = falls_.moments();
    c_.head.states = (int32_t)ms.size();
    struct Begin {
      int64_t t;
      int32_t arg;
      bool board;
      const Hard* hard;
    };
    std::vector<Begin> begins;
    for (const auto& e : events_)
      if (e.v.code == KILO_EVENT_FELL) begins.push_back({e.t_us, e.v.arg, true, nullptr});
    for (const Moment& m : ms)
      if (m.down) begins.push_back({m.t_us, 0, false, nullptr});
    for (const Hard& h : falls_.hard()) begins.push_back({h.t_us, 0, false, &h});
    std::stable_sort(begins.begin(), begins.end(), [](const Begin& a, const Begin& b) { return a.t < b.t; });
    int64_t down_till = INT64_MIN;
    for (const Begin& b : begins) {
      if (b.t >= down_till) {
        kr_fall f{};
        f.t_us = at(b.t);
        f.up_us = kNoTime;
        what_he_did(b.t, &f);
        // after a hard landing he goes over in the same move, or stays on his feet
        int64_t down_us = b.t;
        if (b.hard != nullptr) {
          const int64_t till = whose_till(b.t);
          const auto over = std::find_if(begins.begin(), begins.end(), [&](const Begin& x) { return x.hard == nullptr && x.t >= b.t && x.t <= till; });
          f.hard = 1, f.turn_nose_down = b.hard->v.rate_pitch, f.turn_roll = b.hard->v.rate_roll, f.jolt_g = b.hard->v.jolt / 1000.0;
          if (over == begins.end()) {
            f.up_us = f.t_us;
            down_till = till;
            c_.falls.push_back(f);
            continue;
          }
          down_us = over->t;
        }
        int64_t up_us = kNoTime;
        intent::State lay = intent::State::Unknown;
        for (const Moment& m : ms) {
          if (m.t_us <= down_us) continue;
          if (lay == intent::State::Unknown && intent::fallen(m.state)) lay = m.state;
          if (!m.upright()) continue;
          up_us = m.t_us;
          say(f.up_as, kilo_estimate_state_name((uint8_t)m.state));
          break;
        }
        if (lay != intent::State::Unknown) say(f.lay, kilo_estimate_state_name((uint8_t)lay));
        f.up_us = at(up_us);
        down_till = up_us == kNoTime ? INT64_MAX : up_us;
        f.last = up_us == kNoTime;
        got_up(down_us, down_till, &f);
        c_.falls.push_back(f);
      }
      kr_fall& f = c_.falls.back();
      if (b.hard != nullptr) continue;
      if (!b.board) {
        f.mind = 1;
        continue;
      }
      if (f.fells++ == 0) f.axis = b.arg;
      c_.fells.push_back({at(b.t), b.arg, (int32_t)c_.falls.size() - 1});
    }
  }

  static bool rights(uint16_t arg) {
    const remote::Key* k = remote::key_for((uint8_t)arg);
    return k != nullptr && k->kind == remote::Kind::Righting;
  }

  // Whether and how he got up between his fall and his standing again.
  void got_up(int64_t from, int64_t to, kr_fall* f) const {
    for (const Play& p : plays_)
      if (p.get_up && p.begin_us >= from && p.begin_us <= to) f->tries++, f->over_left = p.mirror;
    if (f->tries == 0) {
      if (to != INT64_MAX) say(f->up_by, "NO MOVE");  // turned by a hand, or by the board's own recovery of old
      return;
    }
    const char* by = "HIMSELF";
    for (const auto& a : r_.of<kilo_now_activity_t>(KILO_WALK_RECORD_ACTIVITY))
      if (a.t_us >= from && a.t_us <= to && a.v.holder == KILO_ACTIVITY_GET_UP && a.v.asker != KILO_REQUEST_ASKER_MIND)
        by = kilo_request_asker_name(a.v.asker);
    for (const auto& k : keys_)
      if (k.t_us >= from && k.t_us <= to && k.v.outcome == KILO_KEY_OUTCOME_DONE && rights(k.v.arg)) by = "KEY";
    say(f->up_by, by);
  }

  // ---- the plays against the model --------------------------------------------------------------------
  // One reading against one of the watch's rules, on one axis (nose up, not TELEMETRY's pitch).
  struct Look {
    const Watched* w;
    uint8_t rule;  // enum watch_rule
    bool roll, takes;
    double off, ahead, room, model;  // room 0: the recording has none
    double share;                    // of what the rule allows: of the room, by the error seen or coming, the larger
    double grown = 0, least = 0;     // LOSING: how much farther off he got, how much is allowed
  };

  static bool on_the_way_down(const Watched& w) { return w.move == KILO_WATCH_MOVE_LANDING || w.move == KILO_WATCH_MOVE_WAY_BACK; }

  // A play's way on the model: as the recording has it (PATH), else its keys put to the predictor again.
  struct Way {
    int64_t from_us;
    std::unique_ptr<watch::Path> path;
  };

  // What LOSING made of a reading; start: his first one's attitude in this play.
  watch::Losing losing(const watch::Path& path, uint32_t us, const Watched& w, const int16_t start[2]) const {
    watch::Expected e;
    watch::Residual r;
    state::Reading reading;
    const uint32_t dead = watch::servo_dead_us(body_);
    float at;
    if (path.move != KILO_WATCH_MOVE_PLAY || !watch::path_at(path, start, us > dead ? us - dead : 0, watch::kRoll, &at, &e.seg) ||
        path.seg[e.seg].down)
      return {};
    for (int a = 0; a < 2; a++)
      e.start[a] = start[a], e.predicted[a] = w.predicted[a], r.off[a] = w.off[a], r.rate[a] = w.rate[a], r.grown[a] = w.grown[a];
    reading.t.roll = (int16_t)wrap_a16(w.expected[watch::kRoll] + w.off[watch::kRoll]);
    return watch::losing(body_, path, reading, e, r);
  }

  // What NOT_UP made of a reading.
  watch::NotUp short_of(const watch::Path& path, uint32_t us, const Watched& w, const int16_t start[2]) const {
    watch::Expected e;
    const uint32_t dead = watch::servo_dead_us(body_);
    float at;
    if (!watch::path_at(path, start, us > dead ? us - dead : 0, watch::kPitch, &at, &e.seg)) return {};
    e.predicted[watch::kPitch] = w.predicted[watch::kPitch];
    return watch::not_up(body_, path, us, (int16_t)wrap_a16(w.expected[watch::kPitch] + w.off[watch::kPitch]), e);
  }

  std::vector<Look> looks(const Play& p) const {
    std::vector<Look> out;
    std::unique_ptr<watch::Path> asked;
    kr_asked says{};
    if (ways_.empty()) {
      std::vector<kr_asked_frame> frames(watch::kMaxSegments);
      std::vector<const Item*> tel;
      asked = asked_path(r_, p, true, &says, frames.data(), (int)frames.size(), &tel);
    }
    size_t way = 0;
    const Watched* first = nullptr;
    int16_t start[2] = {};
    const int64_t end = p.end_us != kNoTime ? p.end_us : INT64_MAX;
    for (const Watched& w : watch_) {
      if (w.t_us < p.play_us || w.t_us > end || w.move != KILO_WATCH_MOVE_PLAY) continue;
      if (first == nullptr) {
        first = &w;
        for (int a = 0; a < 2; a++) start[a] = (int16_t)wrap_a16(w.expected[a] + w.off[a]);
      }
      while (way + 1 < ways_.size() && ways_[way + 1].from_us <= w.t_us) way++;
      const watch::Path* path = ways_.empty() ? asked.get() : ways_[way].path.get();
      const uint32_t us = ways_.empty() ? (uint32_t)std::max(0, (int)(int16_t)(uint16_t)(w.tick - (uint16_t)says.base_tick)) * KILO_TICK_MS * 1000u
                                        : w.at_ms * 1000u;
      for (const int a : {watch::kRoll, watch::kPitch}) {
        if (!w.predicted[a]) continue;
        const double up = a == watch::kRoll ? 1 : -1;  // (nose up: TELEMETRY's pitch turned round)
        Look l{&w, KILO_WATCH_RULE_NONE, a == watch::kRoll, w.takes[a], up * w.off[a] * kA16, up * w.ahead[a] * kA16,
               w.room[a] * kA16, up * w.expected[a] * kA16, 0};
        if (w.watched && l.room > 0) {
          l.rule = w.own_band ? KILO_WATCH_RULE_GET_UP_BAND : KILO_WATCH_RULE_ROOM;
          l.share = (w.own_band ? fabs(l.off) : std::max(fabs(l.off), fabs(l.ahead))) / l.room;
        } else {
          l.room = 0;
        }
        out.push_back(l);
        if (!l.roll && w.action == KILO_WATCH_ACTION_STOP && w.rule == KILO_WATCH_RULE_NOT_UP && path != nullptr) {
          // how far his nose was from where the frame that stopped him has it, by the rule's own reckoning
          const watch::NotUp q = short_of(*path, us, w, start);
          l.rule = KILO_WATCH_RULE_NOT_UP;
          l.takes = false, l.ahead = 0;
          l.off = up * q.off * kA16, l.room = q.band * kA16, l.share = q.band > 0 ? fabs(l.off) / l.room : 0;
          if (q.may) out.push_back(l);
          continue;
        }
        if (!l.roll || !w.watched || w.own_band || path == nullptr) continue;
        const watch::Losing q = losing(*path, us, w, start);
        if (!q.may) continue;
        l.rule = KILO_WATCH_RULE_LOSING;
        l.room = q.band * kA16, l.takes = false, l.ahead = q.lost * kA16;
        l.share = q.share(), l.grown = q.grown * kA16, l.least = q.least * kA16;
        out.push_back(l);
      }
    }
    return out;
  }

  kr_off row(const std::string& move, int64_t move_us, const Look* l) const {
    kr_off o{};
    say(o.move, move);
    o.move_us = o.t_us = at(move_us);
    o.frame = -1;
    if (l == nullptr) return o;
    o.t_us = at(l->w->t_us);
    o.frame = l->w->frame;
    o.roll_axis = l->roll;
    o.off_deg = l->off, o.ahead_deg = l->ahead, o.room_deg = l->room, o.share = l->share;
    o.measured_deg = l->model + l->off, o.model_deg = l->model;
    o.board_takes = l->takes;
    if (l->rule != KILO_WATCH_RULE_NONE) say(o.rule, kilo_watch_rule_name(l->rule));
    o.grown_deg = l->grown, o.grown_room_deg = l->least;
    o.todays = l->rule == KILO_WATCH_RULE_LOSING && l->w->action < 0;  // (LOSING came with JUDGED)
    return o;
  }

  // A play's row from its verdict alone (no reading of the watch's in the recording, or not the one it names).
  kr_off verdict_row(const Play& p) const {
    kr_off o = row(p.trick, p.play_us, nullptr);
    if (!p.has_verdict || !p.verdict.has_worst) return o;
    const auto& v = p.verdict;
    const int a = v.worst_axis;
    const double up = a == watch::kRoll ? 1 : -1;
    o.roll_axis = a == watch::kRoll;
    if (v.found) {
      o.off_deg = up * wrap_a16(v.measured[a] - v.model[a]) * kA16;
      o.measured_deg = up * v.measured[a] * kA16, o.model_deg = up * v.model[a] * kA16;
    } else {
      o.off_deg = up * v.worst * kA16;
    }
    o.t_us = o.move_us + (int64_t)v.worst_at_ms * 1000;
    o.frame = v.worst_frame;
    return o;
  }

  // What the recorded plays said of a move, as its verdict has it.
  template <class Verdict, class Row>
  static void evidence(const Verdict& of, Row* o) {
    o->limit = of.limit, o->limit_group = of.limit_group, o->limit_held = of.limit_held, o->limit_gave = of.limit_gave;
    o->limit_kgcm = of.limit_level / 100.0, o->limit_s = of.limit_asks / 100.0;
  }

  void moves() {
    for (const Play& p : plays_) {
      const double worst = p.has_verdict && p.verdict.has_worst ? abs(p.verdict.worst) * kA16 : 0;
      const auto& of = p.verdict;
      const bool over = of.loaded && of.load / 100.0 > c_.head.hold_kgcm, probe = of.limit >= KILO_LIMIT_SAYS_PROBE;  // (nothing says it holds, or his plays say it does not)
      if (p.has_verdict && !of.refused && (over || probe)) {
        kr_load l{};
        say(l.move, p.trick);
        l.move_us = at(p.play_us);
        l.load_kgcm = of.load / 100.0, l.over_s = of.over / 100.0;
        l.joint = of.load_joint, l.frame = of.load_frame;
        evidence(of, &l);
        say(l.end, p.reason);
        if (over) c_.loads.push_back(l);
        if (probe) c_.probes.push_back(l);
      }
      if (p.verdict.adapted > 0) c_.head.held_plays++, c_.head.holds += p.verdict.adapted;
      const std::vector<Look> ls = looks(p);
      const bool judged = std::any_of(ls.begin(), ls.end(), [](const Look& l) { return l.rule != KILO_WATCH_RULE_NONE; });
      if (judged) c_.head.plays_watched++;
      else (worst > 0 || !ls.empty() ? c_.head.plays_verdict : c_.head.plays_bare)++;
      // the largest surprise: what the board cannot take back before what it can; where nothing judged it, the largest
      const Look *big = nullptr, *close = nullptr, *past = nullptr;
      const auto more = [&](const Look& a, const Look& b) {
        return a.takes != b.takes ? !a.takes : judged ? a.share > b.share : fabs(a.off) > fabs(b.off);
      };
      for (const Look& l : ls) {
        if (l.rule != KILO_WATCH_RULE_LOSING && (l.rule != KILO_WATCH_RULE_NONE || !judged) && (big == nullptr || more(l, *big))) big = &l;
        if (l.rule != KILO_WATCH_RULE_NONE && !l.takes && (close == nullptr || l.share > close->share)) close = &l;
        if (l.w->t_us > p.watch_stop_us || l.rule == KILO_WATCH_RULE_NONE) continue;
        if (l.w->action < 0 ? l.rule != KILO_WATCH_RULE_LOSING && !l.takes && l.w->past && l.share > 1  // (a recording that does not say which)
                            : l.w->action == KILO_WATCH_ACTION_STOP && l.rule == l.w->rule && l.roll == (l.w->axis == watch::kRoll))
          past = &l;
      }
      kr_off v = verdict_row(p);
      v.worst_deg = worst;
      if (big != nullptr) {
        kr_off o = row(p.trick, p.play_us, big);
        o.worst_deg = worst;
        c_.surprises.push_back(o);
      } else if (worst > 0) {
        c_.surprises.push_back(v);
      }
      if (p.off_balance()) {
        kr_off o = past != nullptr ? row(p.trick, p.play_us, past) : v;
        o.t_us = at(p.watch_stop_us);
        for (const Watched& w : watch_)  // (its rule holds where the reading's numbers for it are not there)
          if (past == nullptr && w.action == KILO_WATCH_ACTION_STOP && w.t_us >= p.play_us && w.t_us <= p.watch_stop_us)
            say(o.rule, kilo_watch_rule_name(w.rule));
        o.worst_deg = worst;
        for (const Watched& w : watch_)
          if (w.t_us >= p.watch_stop_us && (p.end_us == kNoTime || w.t_us <= p.end_us) && on_the_way_down(w))
            for (const int a : {watch::kRoll, watch::kPitch}) o.down_deg = std::max(o.down_deg, abs(w.off[a]) * kA16);
        say(o.why, p.stop_why);
        c_.stops.push_back(o);
        continue;
      }
      if (p.reason == "FELL" || p.reason == "FAILED") continue;
      if (close != nullptr && close->share >= c_.head.near_share) {
        kr_off o = row(p.trick, p.play_us, close);
        o.worst_deg = worst;
        for (const Look& l : ls) o.count += l.rule == close->rule && !l.takes && l.share >= c_.head.near_share;
        c_.near.push_back(o);
      } else if (!judged && worst >= c_.head.near_deg) {
        c_.near.push_back(v);
      }
    }
  }

  void walks() {
    const auto counts = r_.of<kilo_walk_planner_t>(KILO_WALK_RECORD_PLANNER);
    const double catch_deg = numbers_.loops.walk.catch_deg;
    for (const Walk& w : walks_) {
      const int64_t from = w.run.begin_us, to = w.run.end_us != kNoTime ? w.run.end_us : INT64_MAX;
      kr_off big = row(w.name, from, nullptr);
      big.room_deg = catch_deg;
      big.walk = 1;
      for (const Watched& x : watch_) {
        if (x.move != KILO_WATCH_MOVE_WALK || x.t_us < from || x.t_us > to) continue;
        for (const int a : {watch::kRoll, watch::kPitch}) {
          if (!x.predicted[a] || abs(x.off[a]) * kA16 <= fabs(big.off_deg)) continue;
          const double up = a == watch::kRoll ? 1 : -1;
          big.off_deg = up * x.off[a] * kA16, big.model_deg = up * x.expected[a] * kA16;
          big.measured_deg = big.model_deg + big.off_deg;
          big.roll_axis = a == watch::kRoll;
          big.t_us = at(x.t_us);
          big.share = fabs(big.off_deg) / catch_deg;
        }
      }
      big.worst_deg = fabs(big.off_deg);
      if (big.off_deg != 0) c_.surprises.push_back(big);
      kr_off caught = big;
      for (const auto& p : counts)
        if (p.t_us >= from && p.t_us <= to && (int32_t)p.v.catches > caught.count) {
          if (caught.count == 0) caught.t_us = at(p.t_us);
          caught.count = (int32_t)p.v.catches;
        }
      const bool stopped = w.end != nullptr && !w.end->v.ok;
      if (stopped) {
        kr_off o = big;
        o.t_us = at(w.end->t_us);
        o.share = o.room_deg = 0;
        say(o.why, r_.text(*w.end->item, 0));
        c_.stops.push_back(o);
      }
      if (!stopped && (caught.count > 0 || caught.worst_deg >= c_.head.near_deg)) c_.near.push_back(caught);
    }
  }

  // ---- what was asked and did not become -----------------------------------------------------------------
  bool told(int64_t t) const {
    for (const kr_refused& x : c_.refused)
      if (llabs(x.t_us - at(t)) <= kSameUs) return true;
    return false;
  }

  void refuse(int64_t t, std::string_view key, std::string_view what, const char* how, const char* reason, std::string_view detail) {
    kr_refused x{};
    x.t_us = at(t);
    say(x.key, key);
    say(x.what, what);
    say(x.how, how);
    say(x.reason, reason);
    say(x.detail, detail);
    if (strcmp(reason, kilo_key_reason_name(KILO_KEY_REASON_BATTERY)) == 0) {
      int64_t near = kSameUs;
      for (const auto& p : r_.of<kilo_rec_pack_refusal_t>(KILO_WALK_RECORD_PACK_REFUSAL))
        if (llabs(p.t_us - t) <= near) near = llabs(p.t_us - t), x.pack_mv = p.v.mv, x.need_mv = p.v.need_mv;
    }
    if (strcmp(reason, kilo_key_reason_name(KILO_KEY_REASON_MODEL)) == 0) {
      int64_t near = kSameUs;
      for (const auto& m : r_.of<kilo_rec_made_t>(KILO_WALK_RECORD_MADE)) {
        if (m.v.ready || llabs(m.t_us - t) > near) continue;
        near = llabs(m.t_us - t);
        say(x.not_made, kilo_not_made_name(m.v.why_not));
        say(x.where, r_.text(*m.item, 2));
        x.made_value = m.v.misses;
      }
    }
    // the verdict of the move it is about: the nearest one refused at that moment
    int64_t nearest = kSameUs;
    for (const std::vector<Play>* list : {&not_played_, &plays_})
      for (const Play& p : *list)
        if (p.has_verdict && p.verdict.refused_by != KILO_MOVE_CHECK_NONE && llabs(p.begin_us - t) <= nearest) {
          nearest = llabs(p.begin_us - t);
          x.check = p.verdict.refused_by;
          evidence(p.verdict, &x);
        }
    c_.refused.push_back(x);
  }

  void not_limp() {
    for (const Span& s : maintenance_not_limp(r_)) {
      kr_not_limp x{};
      x.begin_us = at(s.from_us), x.end_us = at(s.to_us);
      const char* reason = kilo_key_reason_name(KILO_KEY_REASON_NONE);
      // A7 stopped him on his way down: the wish cleared. (In a recording made when C7 froze him: that key.)
      for (const auto& k : keys_)
        if (s.has(k.t_us) && k.v.outcome == KILO_KEY_OUTCOME_DONE && r_.text(*k.item, 0) == "C7" && r_.text(*k.item, 1) == "freeze") x.stopped = 1;
      for (const auto& w : r_.of<kilo_now_want_t>(KILO_WALK_RECORD_WANT)) {
        if (s.has(w.t_us) && w.v.step == KILO_WANT_STEP_REFUSED) reason = kilo_key_reason_name(w.v.reason);
        if (s.has(w.t_us) && w.v.step == KILO_WANT_STEP_CLEARED && w.v.reason == KILO_KEY_REASON_STOPPED) x.stopped = 1;
      }
      say(x.reason, reason);
      c_.not_limp.push_back(x);
    }
  }

  void refusals() {
    for (const auto& k : keys_) {
      if (!(k.v.arg & 0x100) && k.v.outcome == KILO_KEY_OUTCOME_REPLACED) {
        c_.head.replaced++;
        continue;
      }
      if ((k.v.arg & 0x100) || k.v.outcome == KILO_KEY_OUTCOME_DONE || k.v.outcome == KILO_KEY_OUTCOME_ACCEPTED) continue;
      refuse(k.t_us, r_.text(*k.item, 0), r_.text(*k.item, 1), kilo_key_outcome_name(k.v.outcome), kilo_key_reason_name(k.v.reason),
             r_.text(*k.item, 2));
    }
    // a press the remote says nothing of; one it took to its action and says no more of
    for (const auto& e : events_) {
      if (e.v.code != KILO_EVENT_IR_KEY || (e.v.arg & 0x100)) continue;
      c_.head.presses++;
      const At<kilo_rec_key_t>*first = nullptr, *last = nullptr;
      for (const auto& k : keys_) {
        if (k.t_us < e.t_us || (k.v.arg & 0xFF) != (e.v.arg & 0xFF) || (k.v.arg & 0x100)) continue;
        if (first == nullptr && k.t_us > e.t_us + kSameUs && r_.typed()) break;
        if (first == nullptr) first = &k;
        last = &k;
        if (k.v.outcome != KILO_KEY_OUTCOME_ACCEPTED) break;
      }
      char code[12];
      snprintf(code, sizeof code, "0x%02X", e.v.arg & 0xFF);
      if (first == nullptr) refuse(e.t_us, code, "", "NOT SEEN", "NONE", "the board sent it, the remote says nothing of it");
      else if (last->v.outcome == KILO_KEY_OUTCOME_ACCEPTED && r_.typed())
        refuse(e.t_us, r_.text(*last->item, 0), r_.text(*last->item, 1), "NO OUTCOME", "NONE", "taken to its action, no more recorded");
    }
    for (const auto& w : r_.of<kilo_now_want_t>(KILO_WALK_RECORD_WANT))
      if (w.v.step == KILO_WANT_STEP_REFUSED && !told(w.t_us))
        refuse(w.t_us, r_.text(*w.item, 0), r_.text(*w.item, 1), "REFUSED", kilo_key_reason_name(w.v.reason), r_.text(*w.item, 2));
    for (const auto& q : r_.of<kilo_rec_request_t>(KILO_WALK_RECORD_REQUEST)) {
      if (q.v.what == KILO_REQUEST_WHAT_RELEASE) continue;  // the end of a hold, not something asked
      c_.head.requests++;
      if (!q.v.accepted && !told(q.t_us))
        refuse(q.t_us, kilo_request_asker_name(q.v.asker), r_.text(*q.item, 0), "REFUSED", kilo_key_reason_name(q.v.reason),
               r_.text(*q.item, 1));
    }
    for (const auto& i : r_.of<kilo_rec_intent_t>(KILO_WALK_RECORD_INTENT))
      if (i.v.event == KILO_INTENT_EVENT_GAVE_UP)
        refuse(i.t_us, "", "to " + lower(kilo_estimate_state_name(i.v.goal)), "GAVE UP", "NONE", r_.text(*i.item, 0));
    for (const std::vector<Play>* list : {&not_played_, &plays_})
      for (const Play& p : *list)
        if ((p.reason == "REFUSED" || p.reason == "FAILED") && !told(p.begin_us))
          refuse(p.begin_us, "", p.trick, p.reason.c_str(), "NONE", p.why);
  }

  // ---- the data's own health ----------------------------------------------------------------------------
  kr_health& count(const char* what, int64_t of, const char* of_what) {
    kr_health h{};
    say(h.what, what);
    h.of = of;
    say(h.of_what, of_what);
    h.worst_us = kNoTime;
    c_.health.push_back(h);
    return c_.health.back();
  }
  void one(kr_health* h, int64_t t, int64_t n = 1) const {
    if (h->n_at < 4) h->at_us[h->n_at++] = at(t);
    h->count += n;
  }
  void worst(kr_health* h, int64_t t, double v) const {
    if (fabs(v) > fabs(h->worst)) h->worst = v, h->worst_us = at(t);
  }
  int event_count(const char* what, uint8_t code) {
    kr_health& h = count(what, (int64_t)events_.size(), "events");
    for (const auto& e : events_)
      if (e.v.code == code) {
        one(&h, e.t_us);
        if (code == KILO_EVENT_JOINT_TRAVEL) {
          const JointTravel t = joint_travel(e.v.arg);
          if (fabs(t.cut_deg) > fabs(h.worst))
            snprintf(h.detail, sizeof h.detail, "joint %d %+.1f deg", t.joint, t.cut_deg);
          worst(&h, e.t_us, t.cut_deg);
        }
      }
    return (int)h.count;
  }

  // The board reached its last key with none queued. It says so of a stream that is late and of a move that has ended or
  // is held back (a gate, the watch) alike. A play's key goes out with the whole of its own time ahead of it, so none of
  // them is late; a walk has a key for every tick, and is late when more of them were still to come.
  void waited() {
    kr_health& h = count("board waited for a pose", (int64_t)events_.size(), "events");
    std::vector<int64_t> keys;
    for (const auto& k : r_.of<kilo_pose_t>(KILO_WALK_RECORD_TX, KILO_MSG_POSE)) keys.push_back(k.t_us);
    int ends = 0;
    for (const auto& e : events_) {
      if (e.v.code != KILO_EVENT_POSE_UNDERRUN) continue;
      int64_t till = e.t_us;  // the end of the walk under way
      for (const Walk& w : walks_)
        if (w.run.begin_us <= e.t_us && w.run.end_us != kNoTime && e.t_us <= w.run.end_us) till = std::max(till, w.run.end_us);
      const auto next = std::upper_bound(keys.begin(), keys.end(), e.t_us);
      if (next != keys.end() && *next <= till) one(&h, e.t_us);
      else ends++;
    }
    if (ends > 0) snprintf(h.detail, sizeof h.detail, "%d more as a move ended or was held", ends);
  }

  // The motion sensor's raw samples: one is due every so many of the board's ticks as it was asked for them (SET_STREAM;
  // older minds asked for one a second), whether or not any ever came. The ticks are TELEMETRY's and the samples' own, so
  // a stretch with none is counted when it ends: at the next sample, or where the asking, the board or the recording does.
  // Not counted: across a restart of the board, a change of the rate, a lost block. When the Pi's loop stood still its
  // frames come late and then all at once, less those the serial line lost: the ticks go on, and what is lost is counted.
  // Clipped: at the end of a count's 16 bits (2000 deg/s, 2 g), so he may have turned or been knocked harder.
  void raw_imu() {
    constexpr int64_t kStallUs = KILO_LOOP_CARD_IMU_STALL_MS * 1000ll;
    constexpr int64_t kTakenUs = KILO_LOOP_CARD_IMU_TAKEN_MS * 1000ll;
    constexpr int64_t kAskedAgainUs = KILO_LOOP_CARD_IMU_ASKED_AGAIN_MS * 1000ll;
    const auto lost = r_.gaps();
    kr_health& h = count("motion samples missed", 0, "motion samples due");
    kr_health& full = count("motion samples clipped", 0, "motion samples");
    kr_health& none = count("ticks without a fresh motion sample", 0, "ticks");
    int64_t div = 0, from_us = kNoTime;            // asked for one in div ticks; due from this time on
    int64_t now = 0, heard_us = kNoTime;           // the board's ticks since the start, and when the last was heard
    int64_t late_us = 0;                           // how far the ticks heard are behind the time they are heard at
    uint16_t tick = 0;
    int64_t last = -1;                             // the tick of the last sample, or the first one from which they are due
    bool came = false;                             // any since the asking
    const auto over = [&](int64_t t) {             // the stretch since the last sample ends here
      // (the sample of the newest tick may still be on its way)
      const int64_t n = last < 0 || div == 0 ? 0 : (now - 1 - last) / div;
      if (n > 0) h.of += n, one(&h, t, n);
      last = -1;
    };
    for (const Item& i : r_.items()) {
      if ((i.flags & Item::kOld) && i.msg != KILO_MSG_IMU_RAW) continue;
      if (i.kind == KILO_WALK_RECORD_TX && i.msg == KILO_MSG_SET_STREAM) {
        const int64_t d = r_.as<kilo_set_stream_t>(i).imu_raw_div;
        if (d != div) over(i.t_us), came = false;
        if (d != div || last < 0) from_us = i.t_us + kTakenUs;
        div = d;
        continue;
      }
      const bool raw = i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_IMU_RAW;
      if (!raw && !(i.kind == KILO_WALK_RECORD_RX && i.msg == KILO_MSG_TELEMETRY)) continue;
      const uint16_t t = raw ? r_.as<kilo_imu_raw_t>(i).tick : r_.as<kilo_telemetry_t>(i).tick;
      const int64_t step = (int16_t)(uint16_t)(t - tick);
      const bool gap = heard_us != kNoTime && std::any_of(lost.begin(), lost.end(), [&](const auto& g) {
        return g.from_us < i.t_us && g.to_us > heard_us;
      });
      const int64_t behind = i.t_us - heard_us - step * KILO_TICK_MS * 1000;
      if (heard_us != kNoTime && !gap && step >= -2 && behind <= kStallUs && -behind <= kLostUs + late_us) {
        now += step;
        late_us = std::clamp<int64_t>(late_us + behind, 0, kStallUs);
      } else if (heard_us != kNoTime) {
        over(heard_us);
        late_us = 0;
        if (!gap && div != 0) from_us = i.t_us + kAskedAgainUs;
      }
      tick = t, heard_us = i.t_us;
      if (!raw) {
        if (last < 0 && div != 0 && i.t_us >= from_us) last = now;
        continue;
      }
      auto v = r_.as<kilo_imu_raw_t>(i);
      if (i.flags & Item::kOld) {  // (one sample, and whether it was fresh is not said)
        v.taken = v.n = 1;
        memcpy(v.samples, r_.payload(i) + sizeof v.tick, sizeof v.samples[0]);
      } else {
        none.of++;
        if (v.taken == 0) one(&none, i.t_us);
      }
      for (int k = 0; k < v.n; k++) {
        const kilo_imu_sample_t& s = v.samples[k];
        for (const int16_t x : {s.accel_x, s.accel_y, s.accel_z, s.gyro_x, s.gyro_y, s.gyro_z})
          if (x == INT16_MAX || x == INT16_MIN) {
            one(&full, i.t_us);
            break;
          }
        full.of++;
      }
      h.of++;
      const int64_t n = last < 0 || div == 0 ? 0 : (now - last) / div - 1;
      if (n > 0) h.of += n, one(&h, i.t_us, n);
      last = now, came = true;
    }
    if (heard_us != kNoTime) over(heard_us);
    if (div != 0 && !came && h.count > 0) say(h.detail, "none came after they were last asked for");
  }

  // The pack against the model with sight's two cores at work and without, under the load there is most of both of: the model has the
  // electronics as one draw, so what the cores add shows as the difference.
  void sight_power() {
    const auto expected = r_.of<kilo_rec_pack_expected_t>(KILO_WALK_RECORD_PACK_EXPECTED);
    std::vector<int64_t> at_work;
    for (const auto& t : r_.of<kilo_rec_timing_t>(KILO_WALK_RECORD_TIMING))
      if ((t.v.stage == KILO_STAGE_FOLLOW || t.v.stage == KILO_STAGE_WHERE_NOW) && t.v.result <= KILO_STAGE_RESULT_OVERRAN) at_work.push_back(t.t_us);
    std::map<int, std::vector<double>> off[2];  // by load
    size_t k = 0;
    for (const auto& x : r_.of<kilo_rec_pack_residual_t>(KILO_WALK_RECORD_PACK_RESIDUAL)) {
      while (k + 1 < expected.size() && expected[k + 1].item < x.item) k++;
      if (expected.empty()) return;
      const auto after = std::upper_bound(at_work.begin(), at_work.end(), x.t_us);
      const bool on = after != at_work.begin() && x.t_us - *(after - 1) < 1000000;
      off[on][expected[k].v.load].push_back(x.v.off_mv);
    }
    size_t most = 0;
    for (auto& [load, on] : off[1]) {
      auto& without = off[0][load];
      const size_t n = std::min(on.size(), without.size());
      if (n <= most) continue;
      most = n;
      c_.head.power_load = load, c_.head.power_on_mv = (int32_t)lround(learn::median(on)), c_.head.power_off_mv = (int32_t)lround(learn::median(without));
      c_.head.power_on = (int32_t)on.size(), c_.head.power_off = (int32_t)without.size();
    }
  }

  void health() {
    sight_power();
    c_.health.reserve(64);  // (count() gives references into it)
    {
      kr_health& h = count("blocks missing", c_.head.blocks_read + c_.head.blocks_missing, "blocks");
      for (const auto& g : r_.gaps()) one(&h, g.from_us != INT64_MIN ? g.from_us : g.to_us, g.n);
    }
    const int64_t records = c_.head.records;
    {
      kr_health& h = count("records damaged", records, "records");
      h.count = r_.bad_records();
      for (const Block& b : r_.blocks())
        if (!b.read()) one(&h, b.t0_us, b.records);
      if (r_.garbage() > 0) snprintf(h.detail, sizeof h.detail, "%u bytes between blocks", r_.garbage());
    }
    {
      // the watch's records and a play's verdict name the reading they are about
      kr_health& h = count("watch readings not found", c_.head.watch_samples, "readings");
      h.count = lost_;
      for (const Play& p : plays_)
        if (p.has_verdict && p.verdict.has_worst && !p.verdict.found) one(&h, p.play_us + (int64_t)p.verdict.worst_at_ms * 1000);
    }
    const auto sheds = r_.of<kilo_rec_shed_t>(KILO_WALK_RECORD_SHED);
    for (const bool pictures : {false, true}) {
      kr_health& h = count(pictures ? "pictures not kept" : "records not kept", records, "records");
      std::map<uint8_t, int64_t> last;  // SHED counts since the boot
      for (const auto& s : sheds) {
        if (is_picture(s.v.kind) != pictures || s.v.why == KILO_SHED_WHY_SIGHT) continue;
        if (s.v.why != KILO_SHED_WHY_RECORDED_AGAIN) one(&h, s.t_us, 0);
        last[s.v.kind] = std::max<int64_t>(last[s.v.kind], s.v.count);
      }
      std::string names;
      for (const auto& k : last) {
        h.count += k.second;
        names += (names.empty() ? "" : ", ") + std::to_string(k.second) + " " + kilo_walk_record_name(k.first);
      }
      say(h.detail, names);
    }
    {
      kr_health& h = count("readings sight did not get", records, "records");
      std::map<uint8_t, int64_t> last;
      for (const auto& s : sheds) {
        if (s.v.why != KILO_SHED_WHY_SIGHT) continue;
        one(&h, s.t_us, 0);
        last[s.v.kind] = std::max<int64_t>(last[s.v.kind], s.v.count);
      }
      for (const auto& k : last) h.count += k.second;
    }
    const auto timings = r_.of<kilo_rec_timing_t>(KILO_WALK_RECORD_TIMING);
    // every run of a camera stage is a TIMING; a control loop's are added up in TIMES, but for one over its budget: a TIMING
    int64_t stage_runs = 0;
    const auto times = r_.of<kilo_rec_times_t>(KILO_WALK_RECORD_TIMES);
    for (const auto& t : times) stage_runs += t.v.runs;
    stage_runs += (int64_t)timings.size();
    for (const bool over : {true, false}) {
      kr_health& h = count(over ? "stages over their budget" : "stages skipped", stage_runs, "stage runs");
      std::map<std::string, int> kinds;
      for (const auto& t : timings) {
        const bool ran = t.v.result == KILO_STAGE_RESULT_RAN || t.v.result == KILO_STAGE_RESULT_OVERRAN;
        if (over ? t.v.result != KILO_STAGE_RESULT_OVERRAN : ran) continue;
        one(&h, t.t_us);
        if (over) worst(&h, t.t_us, t.v.took_us / 1000.0);
        kinds[kilo_stage_name(t.v.stage) + (over ? std::string() : std::string(" ") + kilo_stage_result_name(t.v.result))]++;
      }
      std::string names;
      for (const auto& k : kinds) names += (names.empty() ? "" : ", ") + std::to_string(k.second) + " " + k.first;
      say(h.detail, names);
    }
    {
      const auto frames = r_.of<kilo_rec_frame_t>(KILO_WALK_RECORD_FRAME);
      kr_health& h = count("camera frames missed", frames.empty() ? 0 : frames.back().v.seq - frames.front().v.seq + 1, "camera frames");
      for (size_t i = 1; i < frames.size(); i++)
        if (frames[i].v.seq > frames[i - 1].v.seq + 1 &&
            std::none_of(serviced_.begin(), serviced_.end(), [&](const Span& s) { return s.from_us < frames[i].t_us && !s.has(frames[i].t_us) && s.to_us > frames[i - 1].t_us; }))
          one(&h, frames[i].t_us, frames[i].v.seq - frames[i - 1].v.seq - 1);
    }
    const auto loops = r_.of<kilo_rec_loop_t>(KILO_WALK_RECORD_LOOP);
    {
      kr_health& h = count("seconds with a loop pass over 20 ms", 0, "seconds awake");
      static_assert(kilo::PassWatch::kLongUs == 20000);
      const std::vector<Span> asleep = sleeps(r_);  // a pass waits longer then by design
      for (const auto& l : loops) {
        if (at(l.t_us) < kStartUs || std::any_of(asleep.begin(), asleep.end(), [&](const Span& s) { return s.has(l.t_us); })) continue;
        h.of++;
        if (l.v.period_max <= kilo::PassWatch::kLongUs) continue;
        one(&h, l.t_us);
        worst(&h, l.t_us, l.v.period_max / 1000.0);
      }
    }
    {
      int64_t frames = 0;
      for (const Item& i : r_.items()) frames += i.kind == KILO_WALK_RECORD_RX && !(i.flags & Item::kMade);
      kr_health& h = count("link frames damaged", frames, "frames");
      kr_health& l = count("serial line errors", frames, "frames");
      // left out by the board, its line full: an EVENT for each second that had some, its arg how many
      kr_health& d = count("frames the board dropped", frames, "frames");
      for (const auto& e : events_)
        if (e.v.code == KILO_EVENT_TX_DROPPED) one(&d, e.t_us, e.v.arg);
      uint32_t had = 0, line = 0;
      for (const auto& x : loops) {
        const uint32_t e = x.v.decode_errors, b = x.v.line_break, o = x.v.fifo_overruns;
        if (e != UINT32_MAX && e > had) one(&h, x.t_us, e - had), had = e;
        if (b == UINT32_MAX) continue;
        const uint32_t n = b + o + x.v.ring_full + (r_.typed() ? x.v.framing + x.v.parity + x.v.line_other : 0);
        if (n > line) one(&l, x.t_us, n - line), line = n;
      }
    }
    if (r_.reasons()) {  // (an older recording has no CARD: not known, so not counted)
      // what should have been on the card and was not, or late
      const auto card = r_.of<kilo_rec_card_t>(KILO_WALK_RECORD_CARD);
      const int64_t blocks = c_.head.blocks_read + c_.head.blocks_missing;
      const struct {
        const char* what;
        uint8_t event;
      } kinds[] = {{"times the saving fell behind", KILO_CARD_EVENT_BEHIND}, {"card calls that failed", KILO_CARD_EVENT_CALL_FAILED},
                   {"card calls too slow", KILO_CARD_EVENT_CALL_SLOW}, {"blocks lost before they were saved", KILO_CARD_EVENT_BLOCKS_LOST},
                   {"flash results not on the card", KILO_CARD_EVENT_RESULT_LOST}};
      for (const auto& k : kinds) {
        kr_health& h = count(k.what, blocks, "blocks to save");
        bool on = false;  // BEHIND is said again each minute while it lasts
        for (const auto& x : card) {
          if (x.v.event == KILO_CARD_EVENT_SAVING_AGAIN) on = false;
          if (x.v.event != k.event || (k.event == KILO_CARD_EVENT_BEHIND && on)) continue;
          on = true;
          one(&h, x.t_us, k.event == KILO_CARD_EVENT_BLOCKS_LOST ? x.v.count : 1);
          if (k.event == KILO_CARD_EVENT_CALL_SLOW) worst(&h, x.t_us, x.v.took);
          say(h.detail, x.v.why != KILO_CARD_WHY_NONE ? std::string(kilo_card_why_name(x.v.why)) + " " + std::string(r_.text(*x.item, 0))
                                                      : std::string(r_.text(*x.item, 0)));
        }
      }
      // A start that got no further than the map's file: the card said the map was next (which is on the card before
      // the file is touched), and nothing says what came of it. (Not a boot whose estimator's core stopped before the
      // file came: nobody takes the file then, MAP_FILE is not said, and CORE_FAULT is what says how that start went.)
      int64_t next = 0, at = 0;
      for (const auto& x : card)
        if (x.v.event == KILO_CARD_EVENT_MAP_NEXT) next++, at = x.t_us;
      if (next != 0) {
        kr_health& h = count("starts that ended at the map's file", next, "starts");
        bool said = false;
        for (const auto& f : r_.of<kilo_rec_map_file_t>(KILO_WALK_RECORD_MAP_FILE)) said = said || f.t_us >= at;
        for (const auto& f : r_.of<kilo_rec_core_fault_t>(KILO_WALK_RECORD_CORE_FAULT)) said = said || f.v.core == kEstimatorCore;
        if (!said) one(&h, at);
      }
    }
    if (r_.cores()) {
      const auto faults = r_.of<kilo_rec_core_fault_t>(KILO_WALK_RECORD_CORE_FAULT);
      kr_health& h = count("cores of sight that failed", 2, "cores");
      std::string names;
      for (const auto& f : faults) {
        one(&h, f.t_us);
        char where[24];
        snprintf(where, sizeof where, " at 0x%x", (unsigned)f.v.pc);
        names += (names.empty() ? "" : ", ") + std::to_string(f.v.core) + " " + lower(kilo_core_fault_kind_name(f.v.kind)) +
                 (f.v.stage != 0xFF ? std::string(" in ") + kilo_stage_name(f.v.stage) : std::string()) + (f.v.pc != 0 ? where : "");
      }
      say(h.detail, names);
    }
    waited();
    {
      const auto stats = r_.of<kilo_stats_t>(KILO_WALK_RECORD_RX, KILO_MSG_STATS);
      kr_health& h = count("board ticks too long", (int64_t)stats.size(), "STATS");
      uint32_t had = 0;
      for (const auto& s : stats) {
        if (s.v.overruns > had) one(&h, s.t_us, s.v.overruns - had);
        had = s.v.overruns;
        worst(&h, s.t_us, s.v.max_tick_us / 1000.0);
      }
    }
    event_count("board lost the Pi", KILO_EVENT_WATCHDOG);
    if (r_.silences()) {  // (an older recording has no length for it)
      kr_health& h = count("silences past the board's wait", (int64_t)loops.size(), "seconds of the loop");
      std::map<std::string, int> whys;
      for (const auto& s : r_.of<kilo_rec_silence_t>(KILO_WALK_RECORD_SILENCE)) {
        one(&h, s.t_us);
        worst(&h, s.t_us, s.v.ms);
        whys[lower(kilo_silence_why_name(s.v.why)) + (s.v.why == KILO_SILENCE_WHY_PASS ? " in " + std::string(r_.text(*s.item, 0)) : std::string())]++;
      }
      std::string names;
      for (const auto& w : whys) names += (names.empty() ? "" : ", ") + std::to_string(w.second) + " " + w.first;
      say(h.detail, names);
    }
    event_count("joints past their travel", KILO_EVENT_JOINT_TRAVEL);
    event_count("board refused a goal", KILO_EVENT_GOAL_REFUSED);
    event_count("board's low battery", KILO_EVENT_LOW_BATTERY);
    if (const auto off = r_.of<kilo_rec_pack_residual_t>(KILO_WALK_RECORD_PACK_RESIDUAL); r_.expects_pack() || !off.empty()) {
      const auto expected = r_.of<kilo_rec_pack_expected_t>(KILO_WALK_RECORD_PACK_EXPECTED);
      kr_health& h = count("battery readings off the model", 0, "battery readings judged");
      std::map<std::string, int> loads;
      for (size_t i = 0, k = 0; i < off.size(); i++) {
        if (std::any_of(serviced_.begin(), serviced_.end(), [&](const Span& s) { return s.has(off[i].t_us); })) continue;
        while (k + 1 < expected.size() && expected[k + 1].item < off[i].item) k++;  // (the one it is less: just before it)
        h.of++;
        worst(&h, off[i].t_us, off[i].v.off_mv);
        if (abs(off[i].v.off_mv) < KILO_LOOP_CARD_PACK_OFF_MV) continue;
        one(&h, off[i].t_us);
        if (!expected.empty()) loads[lower(kilo_pack_load_name(expected[k].v.load))]++;
      }
      std::string names;
      for (const auto& l : loads) names += (names.empty() ? "" : ", ") + std::to_string(l.second) + " " + l.first;
      say(h.detail, names);
    }
    if (!r_.settles()) {  // (an older recording does not say how the attitude came to be believed)
      event_count("gyro faults", KILO_EVENT_IMU_FAULT);
    } else {
      const auto said = r_.of<kilo_rec_settled_t>(KILO_WALK_RECORD_SETTLED);
      const auto how = [&](size_t i) { return i < said.size() ? (int)said[i].v.how : -1; };
      int64_t starts = 0;  // (one in the wait, or past it, or dead when it was first heard)
      for (size_t i = 0; i < said.size(); i++)
        starts += how(i) == KILO_SETTLED_HOW_WAITS || (how(i) == KILO_SETTLED_HOW_UNSEEN && (i == 0 || how(i - 1) != KILO_SETTLED_HOW_WAITS)) || (i == 0 && how(i) == KILO_SETTLED_HOW_FAULT);
      kr_health& f = count("gyro faults", starts, "starts of the motion sensor");
      kr_health& h = count("attitudes never confirmed", starts, "starts of the motion sensor");
      for (size_t i = 0; i < said.size(); i++) {
        const auto& w = said[i];
        if (how(i) == KILO_SETTLED_HOW_FAULT) {
          one(&f, w.t_us);
          if (i + 1 < said.size()) snprintf(f.detail, sizeof f.detail, "started again %.1f s after the last", (double)(said[i + 1].t_us - w.t_us) / 1e6);
          else say(f.detail, "not started again after the last");
        }
        const bool unseen = how(i) == KILO_SETTLED_HOW_UNSEEN && how(i + 1) != KILO_SETTLED_HOW_PROVEN;
        if (how(i) != KILO_SETTLED_HOW_TAKEN && !unseen) continue;
        one(&h, w.t_us);
        const double off = std::max(abs(w.v.off_pitch), abs(w.v.off_roll)) / 256.0;
        if (off >= h.worst) h.worst = off, h.worst_us = at(w.t_us);
        if (unseen) say(h.detail, "nobody saw how the board's wait ended, and nothing has confirmed it since");
        else snprintf(h.detail, sizeof h.detail, "taken as it was after %.1f s, %u of %u readings failed%s", w.v.waited_ms / 1000.0, (unsigned)w.v.failed, (unsigned)w.v.compared,
                      how(i + 1) == KILO_SETTLED_HOW_PROVEN ? "; confirmed later" : "");
      }
      blind_ways_down(said);
    }
    raw_imu();
    if (const auto starts = r_.of<kilo_rec_start_t>(KILO_WALK_RECORD_START); !starts.empty() && starts.front().v.board_spec != 0) {
      const auto hellos = r_.of<kilo_hello_t>(KILO_WALK_RECORD_RX, KILO_MSG_HELLO);
      kr_health& h = count("boards not built from his mind's spec", (int64_t)hellos.size(), "board greetings");
      for (const auto& x : hellos) {
        if (x.v.proto_major == KILO_PROTO_MAJOR && x.v.proto_minor == KILO_PROTO_MINOR && x.v.board_spec == starts.front().v.board_spec) continue;
        one(&h, x.t_us);
        snprintf(h.detail, sizeof h.detail, "protocol %u.%u, spec %08x, his mind's %08x: not driven", x.v.proto_major, x.v.proto_minor, (unsigned)x.v.board_spec,
                 (unsigned)starts.front().v.board_spec);
      }
    }
    if (r_.reasons()) {  // (an older recording says it in its log's words alone)
      const auto asks = r_.of<kilo_rec_board_ask_t>(KILO_WALK_RECORD_BOARD_ASK);
      kr_health& h = count("board requests not granted", (int64_t)r_.of<kilo_hello_t>(KILO_WALK_RECORD_RX, KILO_MSG_HELLO).size(), "board greetings");
      std::map<std::string, int> kinds;
      for (const auto& a : asks) {
        one(&h, a.t_us);
        kinds[std::string(kilo_msg_name(a.v.msg)) + (a.v.answered ? std::string(" ") + kilo_ack_status_name(a.v.status) : std::string(" no answer"))]++;
      }
      std::string names;
      for (const auto& k : kinds) names += (names.empty() ? "" : ", ") + std::to_string(k.second) + " " + k.first;
      say(h.detail, names);
    }
    {
      const auto power = r_.of<kilo_rec_pi_power_t>(KILO_WALK_RECORD_PI_POWER);
      kr_health& h = count("Pi's supply too low", (int64_t)power.size(), "looks");
      for (const auto& p : power)
        if ((p.v.event == KILO_PI_POWER_EVENT_NOW && (p.v.throttled & 1)) ||
            (p.v.event == KILO_PI_POWER_EVENT_BETWEEN && (p.v.throttled & 0x10000)))
          one(&h, p.t_us);
    }
  }

  // His motion sensor failed and he lay down for it, by the first move since: how long after. Not when somebody held him up
  // meanwhile (what he asked himself was refused).
  void blind_ways_down(const std::vector<At<kilo_rec_settled_t>>& said) {
    kr_health& h = count("blind ways down out of their time", 0, "ways down");
    const auto asks = r_.of<kilo_rec_request_t>(KILO_WALK_RECORD_REQUEST);
    for (size_t i = 0; i < said.size(); i++) {
      if (said[i].v.how != KILO_SETTLED_HOW_FAULT) continue;
      const int64_t from = said[i].t_us, until = i + 1 < said.size() ? said[i + 1].t_us : INT64_MAX;
      const auto p = std::find_if(plays_.begin(), plays_.end(), [&](const Play& x) { return x.begin_us > from && x.begin_us < until; });
      if (p == plays_.end() || p->trick != "be_resting" || p->reason != "DONE") continue;
      if (std::any_of(asks.begin(), asks.end(), [&](const At<kilo_rec_request_t>& a) {
            return a.t_us >= from && a.t_us < p->end_us && a.v.asker == KILO_REQUEST_ASKER_MIND && a.v.what == KILO_REQUEST_WHAT_POSTURE && !a.v.accepted;
          }))
        continue;
      const double s = (double)(p->end_us - from) / 1e6;
      h.of++;
      worst(&h, from, s * 1000);
      if (s < numbers_.loops.readers.sensor_down_s[0] || s > numbers_.loops.readers.sensor_down_s[1]) one(&h, from);
    }
  }

  const ModelNumbers numbers_;
  const Recording& r_;
  const Falls falls_;
  Card c_;
  uint8_t last_cause_ = 0xFF;
  std::vector<At<kilo_telemetry_t>> tel_;
  std::vector<At<kilo_event_t>> events_;
  std::vector<Watched> watch_;
  std::vector<Way> ways_;
  std::vector<At<kilo_rec_key_t>> keys_;
  std::vector<Play> plays_, not_played_;
  std::vector<Walk> walks_;
  std::vector<Span> serviced_;
  std::vector<At<kilo_rec_walk_goal_t>> goals_;
  std::vector<At<kilo_rec_walk_end_t>> ends_;
  int lost_ = 0;  // the watch's records that name a reading that is not here
  const state::Body body_{power::spec_moves()};
};

template <class T>
const void* list(const std::vector<T>& v, int* n) {
  *n = (int)v.size();
  return v.data();
}

}  // namespace

extern "C" {

void* kr_card_of(const void* r, int64_t t0_us) {
  return new Card(Maker(*static_cast<const Recording*>(r), t0_us).make());
}
void kr_card_close(void* c) { delete static_cast<Card*>(c); }
void kr_card_say(const void* c, kr_card* o) { *o = static_cast<const Card*>(c)->head; }

const void* kr_card_list(const void* h, const char* name, int* n) {
  const Card& c = *static_cast<const Card*>(h);
  const std::string_view s = name;
  *n = 0;
  return s == "kr_fell"       ? list(c.fells, n)
         : s == "kr_fall"     ? list(c.falls, n)
         : s == "kr_stop"     ? list(c.stops, n)
         : s == "kr_near"     ? list(c.near, n)
         : s == "kr_surprise" ? list(c.surprises, n)
         : s == "kr_refused"  ? list(c.refused, n)
         : s == "kr_load"     ? list(c.loads, n)
         : s == "kr_probe"    ? list(c.probes, n)
         : s == "kr_health"   ? list(c.health, n)
         : s == "kr_maintenance" ? list(c.maintenance, n)
         : s == "kr_not_limp" ? list(c.not_limp, n)
                              : nullptr;
}

}  // extern "C"
