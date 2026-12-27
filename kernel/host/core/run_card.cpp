// run_card: what mattered in one boot, worst first, from every record of it (kr_card and its lists,
// recording.h). It reads what the board and the mind recorded, never their sentences; mind/kilo/logs/card.py
// lays it out on one screen.
//
//   falls     the board's FELL, or the mind's "down" (POSTURE; STATE in older recordings) with no FELL before it.
//             What comes while he is still down (the reflex tripping again as he is turned) belongs to the same
//             fall, which lasts until the mind has him standing, sitting or resting; a recording without the
//             mind's state: until the gyro has him within kUprightDeg of level for kUprightUs.
//   loads     plays whose servo load, as the model gives it, is more than a servo holds (it lets a move play while
//             that does not last: model.servo.hold_over_s).
//   stopped   plays the watch stopped (at the reading it stopped them on), and walks that ended against the plan.
//   near      moves that finished but came close. The watch stops him when the error it sees coming (`ahead`) is
//             past the room his support gives him, for some readings in a row; the share is the largest error,
//             seen or coming, over that room, where the board cannot take it back by itself. From kNearShare on it
//             is a near miss: in the recordings the plays lie under 0.8 but for the ones that lurched. A play
//             recorded before the watch's readings has no room to hold it against: from kNearDeg off the
//             model on. A walk: when he tipped far enough that a swinging leg was landed at once (PLANNER catches).
//   surprise  the largest measured less modelled of each move, as a share of the same room (a walk: of the tilt
//             that lands a leg at once), so that a small error in a narrow stand outranks a large one in a wide
//             one. What the board takes back by itself comes after what it does not.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <map>
#include "proto/kilo_names.h"
#include "recording.h"
#include "util/pass_watch.h"

using namespace kilo::recording;

namespace {

constexpr double kNearShare = 0.8, kNearDeg = 10.0;
constexpr int32_t kUprightDeg = 45;
constexpr int64_t kUprightUs = 500000;
constexpr int64_t kStartUs = 15000000;     // the loop's first seconds are the start's: the card, the USB scan
constexpr int64_t kSameUs = 500000;        // a refusal told twice (the key, the wish, the request) within this
constexpr int64_t kFellAfterUs = 3000000;  // a fall this soon after a move's end is that move's
constexpr double kA16 = 1 / 16.0;

struct Card {
  kr_card head{};
  std::vector<kr_fall> falls;
  std::vector<kr_off> stops, near, surprises;
  std::vector<kr_refused> refused;
  std::vector<kr_load> loads;
  std::vector<kr_health> health;
};

template <int N>
void say(char (&to)[N], std::string_view s) {
  const size_t n = std::min(s.size(), (size_t)N - 1);
  memcpy(to, s.data(), n);
  to[n] = 0;
}

bool lying(uint8_t state) { return state >= KILO_ESTIMATE_STATE_ON_LEFT_SIDE && state <= KILO_ESTIMATE_STATE_ON_END; }
bool up(uint8_t state) { return state >= KILO_ESTIMATE_STATE_STANDING && state <= KILO_ESTIMATE_STATE_RESTING; }
bool gets_up(const std::string& trick) { return trick == "pop" || trick.find("righting") != std::string::npos; }

// One walk, with its name.
struct Walk {
  Run run;
  std::string name;
};

class Maker {
 public:
  Maker(const Recording& r, int64_t t0) : r_(r) {
    tel_ = r.of<kilo_telemetry_t>(KILO_WALK_RECORD_RX, KILO_MSG_TELEMETRY);
    events_ = r.of<kilo_event_t>(KILO_WALK_RECORD_RX, KILO_MSG_EVENT);
    watch_ = watched(r);
    keys_ = r.of<kilo_rec_key_t>(KILO_WALK_RECORD_KEY);
    for (const Play& p : plays(r))
      if (p.play_us != kNoTime && p.reason != "REFUSED") plays_.push_back(p);
      else not_played_.push_back(p);
    for (const Run& w : runs(r)) {
      if (w.kind != KILO_RUN_KIND_WALK || w.begin_us == kNoTime) continue;
      std::string name = "walk";
      for (const Item& i : r.items())
        if (i.kind == KILO_WALK_RECORD_MARK && i.t_us >= w.begin_us && (w.end_us == kNoTime || i.t_us <= w.end_us)) {
          const MarkLine m = parse_mark(r.chars(i));
          if (m.word != "setup") continue;
          name = std::string(m.get("pattern")) + " " + std::string(m.get("dir"));
          break;
        }
      walks_.push_back({w, name});
    }
    head(t0);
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
    h.battery_low_us = kNoTime;
    for (const auto& t : tel_) {
      const int32_t mv = t.v.batt_mv;
      if (mv == 0) continue;
      if (h.battery_first_mv == 0) h.battery_first_mv = mv;
      h.battery_last_mv = mv;
      if (h.battery_low_mv == 0 || mv < h.battery_low_mv) h.battery_low_mv = mv, h.battery_low_us = at(t.t_us);
    }
    h.telemetry = (int32_t)tel_.size();
    h.events = (int32_t)events_.size();
    h.plays = (int32_t)plays_.size();
    h.walks = (int32_t)walks_.size();
    h.watch_samples = (int32_t)watch_.size();
    h.near_share = kNearShare;
    h.near_deg = kNearDeg;
    h.hold_kgcm = KILO_MODEL_SERVO_HOLD_KGCM;
  }

  // ---- the falls --------------------------------------------------------------------------------------
  struct Moment {
    int64_t t_us;
    uint8_t state, before;
    bool down, upright;
  };

  // The mind's own account of him: POSTURE, else STATE.
  std::vector<Moment> moments() const {
    std::vector<Moment> out;
    for (const auto& p : r_.of<kilo_now_posture_t>(KILO_WALK_RECORD_POSTURE))
      out.push_back({p.t_us, p.v.state, p.v.before, p.v.down != 0, !p.v.down && up(p.v.state)});
    if (out.empty())
      for (const auto& s : r_.of<kilo_rec_state_t>(KILO_WALK_RECORD_STATE))
        out.push_back({s.t_us, s.v.state, s.v.before, lying(s.v.state), up(s.v.state)});
    return out;
  }

  // From the readings: the first moment after t he is within kUprightDeg of level and stays so.
  int64_t level_after(int64_t t) const {
    int64_t since = kNoTime;
    for (const auto& x : tel_) {
      if (x.t_us <= t) continue;
      const bool level = abs(x.v.roll) < kUprightDeg * 16 && abs(x.v.pitch) < kUprightDeg * 16 && x.v.mode != KILO_MODE_FALLEN;
      if (!level) since = kNoTime;
      else if (since == kNoTime) since = x.t_us;
      if (since != kNoTime && x.t_us - since >= kUprightUs) return since;
    }
    return kNoTime;
  }

  uint8_t lies_at(int64_t t) const {
    const kilo_telemetry_t* v = nullptr;
    for (const auto& x : tel_)
      if (x.t_us <= t) v = &x.v;
    if (v == nullptr) return KILO_ESTIMATE_STATE_UNKNOWN;
    if (abs(v->roll) > 135 * 16 || abs(v->pitch) > 135 * 16) return KILO_ESTIMATE_STATE_ON_BACK;
    if (v->roll > kUprightDeg * 16) return KILO_ESTIMATE_STATE_ON_LEFT_SIDE;  // (+: his right side up)
    if (v->roll < -kUprightDeg * 16) return KILO_ESTIMATE_STATE_ON_RIGHT_SIDE;
    return abs(v->pitch) > kUprightDeg * 16 ? KILO_ESTIMATE_STATE_ON_END : KILO_ESTIMATE_STATE_UNKNOWN;
  }

  void what_he_did(int64_t t, kr_fall* f) const {
    f->move_us = f->stop_us = kNoTime;
    f->frame = -1;
    for (const Play& p : plays_) {
      if (p.play_us > t || (p.end_us != kNoTime && t > p.end_us + kFellAfterUs) || gets_up(p.trick)) continue;
      say(f->move, p.trick);
      f->move_us = at(p.play_us);
      f->stop_us = at(p.watch_stop_us);
      for (const auto& w : watch_)
        if (w.t_us >= p.play_us && w.t_us <= t) f->frame = w.frame;
    }
    for (const Walk& w : walks_)
      if (w.run.begin_us <= t && (w.run.end_us == kNoTime || t <= w.run.end_us + kFellAfterUs)) {
        say(f->move, w.name);
        f->move_us = at(w.run.begin_us);
      }
  }

  void falls() {
    const std::vector<Moment> ms = moments();
    c_.head.states = (int32_t)ms.size();
    struct Begin {
      int64_t t;
      int32_t arg;
      bool board;
    };
    std::vector<Begin> begins;
    for (const auto& e : events_)
      if (e.v.code == KILO_EVENT_FELL) begins.push_back({e.t_us, e.v.arg, true});
    for (const Moment& m : ms)
      if (m.down) begins.push_back({m.t_us, 0, false});
    std::stable_sort(begins.begin(), begins.end(), [](const Begin& a, const Begin& b) { return a.t < b.t; });
    int64_t down_till = INT64_MIN;
    for (const Begin& b : begins) {
      if (b.t < down_till) {
        kr_fall& f = c_.falls.back();
        if (b.board && !f.board && at(b.t) - f.t_us < kSameUs * 2) {  // the mind saw him down first
          f.board = 1;
          f.axis = b.arg;
        } else if (b.board) {
          f.more++;
        } else {
          f.mind = 1;
        }
        continue;
      }
      kr_fall f{};
      f.t_us = at(b.t);
      f.board = b.board;
      f.mind = !b.board;
      f.axis = b.arg;
      f.up_us = kNoTime;
      what_he_did(b.t, &f);
      int64_t up_us = kNoTime;
      uint8_t state = KILO_ESTIMATE_STATE_UNKNOWN, lay = KILO_ESTIMATE_STATE_UNKNOWN;
      bool seen = false;
      for (const Moment& m : ms) {
        if (m.t_us <= b.t || up_us != kNoTime) continue;
        seen = true;
        if (lay == KILO_ESTIMATE_STATE_UNKNOWN && lying(m.state)) lay = m.state;
        if (m.upright) up_us = m.t_us, state = m.state;
      }
      if (!seen) up_us = level_after(b.t);
      if (lay == KILO_ESTIMATE_STATE_UNKNOWN) {
        int64_t still = b.t + 1000000;
        for (const auto& e : events_)
          if (e.v.code == KILO_EVENT_LYING && e.t_us >= b.t && (up_us == kNoTime || e.t_us < up_us)) {
            still = e.t_us;
            break;
          }
        lay = lies_at(still);
      }
      if (lay != KILO_ESTIMATE_STATE_UNKNOWN) say(f.lay, kilo_estimate_state_name(lay));
      f.up_us = at(up_us);
      if (state != KILO_ESTIMATE_STATE_UNKNOWN) say(f.up_as, kilo_estimate_state_name(state));
      down_till = up_us == kNoTime ? INT64_MAX : up_us;
      f.last = up_us == kNoTime;
      got_up(b.t, down_till, &f);
      c_.falls.push_back(f);
    }
  }

  // Whether and how he got up between his fall and his standing again.
  void got_up(int64_t from, int64_t to, kr_fall* f) const {
    for (const Play& p : plays_)
      if (gets_up(p.trick) && p.begin_us >= from && p.begin_us <= to) f->tries++, f->over_left = p.mirror;
    if (f->tries == 0) {
      if (to != INT64_MAX) say(f->up_by, "NO MOVE");  // turned by a hand, or by the board's own recovery of old
      return;
    }
    const char* by = "HIMSELF";
    for (const auto& a : r_.of<kilo_now_activity_t>(KILO_WALK_RECORD_ACTIVITY))
      if (a.t_us >= from && a.t_us <= to && a.v.holder == KILO_ACTIVITY_GET_UP && a.v.asker != KILO_REQUEST_ASKER_MIND)
        by = kilo_request_asker_name(a.v.asker);
    for (const auto& k : keys_)
      if (k.t_us >= from && k.t_us <= to && k.v.outcome == KILO_KEY_OUTCOME_DONE && r_.text(*k.item, 0) == "B1") by = "KEY";
    say(f->up_by, by);
  }

  // ---- the plays against the model --------------------------------------------------------------------
  // The measured less the modelled at one watched reading, and the error the watch sees coming.
  struct Look {
    const Watched* w;
    int64_t t_us;
    bool roll;
    double off, ahead, room, measured, model;
    bool takes;
    double share() const { return fabs(off) / room; }
    double coming() const { return std::max(fabs(off), fabs(ahead)) / room; }
  };

  std::vector<Look> looks(const Play& p) const {
    std::vector<Look> out;
    const int64_t end = p.end_us != kNoTime ? p.end_us : INT64_MAX;
    size_t k = 0;
    for (const auto& w : watch_) {
      if (w.t_us < p.play_us || w.t_us > end) continue;
      if (!w.watched || w.own_band) continue;
      while (k + 1 < tel_.size() && tel_[k + 1].t_us <= w.t_us) k++;
      size_t j = k;
      while (j > 0 && k - j < 8 && tel_[j].v.tick != w.tick) j--;
      if (tel_.empty() || tel_[j].v.tick != w.tick) continue;
      const kilo_telemetry_t& t = tel_[j].v;
      const auto add = [&](bool roll, double measured, double model, int axis) {
        const int16_t ahead = w.ahead[axis], room = w.room[axis];
        if (room <= 0) return;
        out.push_back({&w, w.t_us, roll, remainder(measured - model, 360), ahead * kA16, room * kA16, measured, model, w.takes[axis]});
      };
      if (w.predicted[0]) add(true, t.roll * kA16, w.expected[0] * kA16, 0);
      if (w.predicted[1]) add(false, -t.pitch * kA16, -w.expected[1] * kA16, 1);
    }
    return out;
  }

  kr_off row(const std::string& move, int64_t move_us, const Look* l) const {
    kr_off o{};
    say(o.move, move);
    o.move_us = o.t_us = at(move_us);
    o.frame = -1;
    if (l == nullptr) return o;
    o.t_us = at(l->t_us);
    o.frame = l->w->frame;
    o.roll_axis = l->roll;
    o.off_deg = l->off, o.ahead_deg = l->ahead, o.room_deg = l->room, o.share = l->share();
    o.measured_deg = l->measured, o.model_deg = l->model;
    o.board_takes = l->takes;
    return o;
  }

  // A play's row from its verdict alone (no reading of the watch's in the recording).
  kr_off verdict_row(const Play& p) const {
    kr_off o = row(p.trick, p.play_us, nullptr);
    if (!p.has_verdict || !p.verdict.has_worst) return o;
    const auto& v = p.verdict;
    const double dr = (v.roll - v.model_roll) * kA16, dn = (v.nose_up - v.model_nose_up) * kA16;
    o.roll_axis = fabs(remainder(dr, 360)) >= fabs(remainder(dn, 360));
    o.off_deg = remainder(o.roll_axis ? dr : dn, 360);  // (past his back the angle wraps)
    o.measured_deg = (o.roll_axis ? v.roll : v.nose_up) * kA16;
    o.model_deg = (o.roll_axis ? v.model_roll : v.model_nose_up) * kA16;
    o.t_us = o.move_us + (int64_t)v.worst_at_ms * 1000;
    o.frame = v.worst_frame;
    return o;
  }

  void moves() {
    for (const Play& p : plays_) {
      const double worst = p.has_verdict && p.verdict.has_worst ? p.verdict.worst * kA16 : 0;
      if (p.has_verdict && p.verdict.predicted && p.verdict.load / 100.0 > KILO_MODEL_SERVO_HOLD_KGCM) {
        kr_load l{};
        say(l.move, p.trick);
        l.move_us = at(p.play_us);
        l.load_kgcm = p.verdict.load / 100.0, l.over_s = p.verdict.over / 100.0;
        l.joint = p.verdict.load_joint, l.frame = p.verdict.load_frame;
        c_.loads.push_back(l);
      }
      const std::vector<Look> ls = looks(p);
      c_.head.plays_watched += !ls.empty();
      if (ls.empty()) (worst > 0 ? c_.head.plays_verdict : c_.head.plays_bare)++;
      // the largest surprise: what the board cannot take back before what it can
      const Look *big = nullptr, *close = nullptr, *past = nullptr;
      for (const Look& l : ls) {
        if (big == nullptr || (l.takes != big->takes ? !l.takes : l.share() > big->share())) big = &l;
        if (!l.takes && (close == nullptr || l.coming() > close->coming())) close = &l;
        if (l.t_us > p.watch_stop_us) continue;
        if (l.w->action < 0 ? !l.takes && l.w->past && fabs(l.ahead) > l.room  // (a recording that does not say which)
                            : l.w->action == KILO_WATCH_ACTION_STOP && l.roll == (l.w->axis == 0))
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
      if (p.watch_stop_us != kNoTime) {
        kr_off o = past != nullptr ? row(p.trick, p.play_us, past) : v;
        if (past != nullptr) o.share = past->coming();
        o.t_us = at(p.watch_stop_us);
        o.worst_deg = worst;
        say(o.why, p.stop_why);
        c_.stops.push_back(o);
        continue;
      }
      if (p.reason == "FELL" || p.reason == "FAILED") continue;
      if (close != nullptr && close->coming() >= kNearShare) {
        kr_off o = row(p.trick, p.play_us, close);
        o.share = close->coming();
        o.worst_deg = worst;
        for (const Look& l : ls) o.count += !l.takes && l.coming() >= kNearShare;
        c_.near.push_back(o);
      } else if (ls.empty() && worst >= kNearDeg) {
        c_.near.push_back(v);
      }
    }
  }

  void walks() {
    const auto plans = r_.of<kilo_walk_plan_t>(KILO_WALK_RECORD_PLAN);
    const auto counts = r_.of<kilo_walk_planner_t>(KILO_WALK_RECORD_PLANNER);
    const double catch_deg = KILO_LOOP_WALK_CATCH_DEG;
    for (const Walk& w : walks_) {
      const int64_t from = w.run.begin_us, to = w.run.end_us != kNoTime ? w.run.end_us : INT64_MAX;
      std::map<uint16_t, kilo_walk_plan_t> plan;
      for (const auto& p : plans)
        if (p.t_us >= from && p.t_us <= to) plan[(uint16_t)p.v.tick] = p.v;
      kr_off big = row(w.name, from, nullptr);
      big.room_deg = catch_deg;
      big.walk = 1;
      for (const auto& t : tel_) {
        if (t.t_us < from || t.t_us > to) continue;
        const auto p = plan.find(t.v.tick);
        if (p == plan.end()) continue;
        for (const bool roll : {true, false}) {
          const double measured = (roll ? t.v.roll : -t.v.pitch) * kA16, model = (roll ? p->second.roll : -p->second.pitch) * kA16;
          if (fabs(measured - model) <= fabs(big.off_deg)) continue;
          big.off_deg = measured - model, big.measured_deg = measured, big.model_deg = model;
          big.roll_axis = roll;
          big.t_us = at(t.t_us);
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
      bool stopped = false;
      for (const Item& i : r_.items()) {
        if (i.kind != KILO_WALK_RECORD_MARK || i.t_us < from || i.t_us > to) continue;
        const MarkLine m = parse_mark(r_.chars(i));
        if (m.word != "end" || m.get("ok") != "0") continue;
        kr_off o = big;
        o.t_us = at(i.t_us);
        o.share = o.room_deg = 0;
        say(o.why, m.get("reason"));
        c_.stops.push_back(o);
        stopped = true;
      }
      if (caught.count > 0 && !stopped) c_.near.push_back(caught);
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
    c_.refused.push_back(x);
  }

  void refusals() {
    for (const auto& k : keys_) {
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
      c_.head.requests++;
      if (!q.v.accepted && !told(q.t_us))
        refuse(q.t_us, kilo_request_asker_name(q.v.asker), r_.text(*q.item, 0), "REFUSED", kilo_key_reason_name(q.v.reason),
               r_.text(*q.item, 1));
    }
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

  void health() {
    c_.health.reserve(32);
    const int64_t records = c_.head.records;
    {
      kr_health& h = count("records damaged", records, "records");
      h.count = r_.bad_records();
      for (const Block& b : r_.blocks())
        if (!b.read()) one(&h, b.t0_us, b.records);
      if (r_.garbage() > 0) snprintf(h.detail, sizeof h.detail, "%u bytes between blocks", r_.garbage());
    }
    const auto sheds = r_.of<kilo_rec_shed_t>(KILO_WALK_RECORD_SHED);
    for (const bool pictures : {false, true}) {
      kr_health& h = count(pictures ? "pictures not kept" : "records not kept", records, "records");
      std::map<uint8_t, int64_t> last;  // SHED counts since the boot
      for (const auto& s : sheds) {
        if (kept_as_digest(s.v.kind) != pictures) continue;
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
    const auto timings = r_.of<kilo_rec_timing_t>(KILO_WALK_RECORD_TIMING);
    // every run of a camera stage is a TIMING; a control loop's are added up in TIMES, and one over its budget a TIMING too
    int64_t stage_runs = 0;
    const auto times = r_.of<kilo_rec_times_t>(KILO_WALK_RECORD_TIMES);
    for (const auto& t : times) stage_runs += t.v.runs;
    for (const auto& t : timings)
      stage_runs += std::none_of(times.begin(), times.end(), [&](const auto& x) { return x.v.stage == t.v.stage; });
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
        if (frames[i].v.seq > frames[i - 1].v.seq + 1) one(&h, frames[i].t_us, frames[i].v.seq - frames[i - 1].v.seq - 1);
    }
    const auto loops = r_.of<kilo_rec_loop_t>(KILO_WALK_RECORD_LOOP);
    {
      kr_health& h = count("seconds with a loop pass over 20 ms", 0, "seconds awake");
      static_assert(kilo::PassWatch::kLongUs == 20000);
      const std::vector<SleepChange> changes = sleeps(r_);  // asleep, a pass waits longer by design
      size_t k = 0;
      for (const auto& l : loops) {
        while (k < changes.size() && changes[k].t_us <= l.t_us) k++;
        if (at(l.t_us) < kStartUs || (k > 0 && changes[k - 1].asleep)) continue;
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
      uint32_t had = 0, line = 0;
      for (const auto& x : loops) {
        const uint32_t e = x.v.decode_errors, b = x.v.line_break, o = x.v.fifo_overruns;
        if (e != UINT32_MAX && e > had) one(&h, x.t_us, e - had), had = e;
        if (b == UINT32_MAX) continue;
        const uint32_t n = b + o + x.v.ring_full + (r_.typed() ? x.v.framing + x.v.parity + x.v.line_other : 0);
        if (n > line) one(&l, x.t_us, n - line), line = n;
      }
    }
    event_count("board waited for a pose", KILO_EVENT_POSE_UNDERRUN);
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
    event_count("joints past their travel", KILO_EVENT_JOINT_TRAVEL);
    event_count("board refused a goal", KILO_EVENT_GOAL_REFUSED);
    event_count("board's low battery", KILO_EVENT_LOW_BATTERY);
    event_count("gyro faults", KILO_EVENT_IMU_FAULT);
    {
      const auto power = r_.of<kilo_rec_pi_power_t>(KILO_WALK_RECORD_PI_POWER);
      kr_health& h = count("Pi's supply too low", (int64_t)power.size(), "looks");
      for (const auto& p : power)
        if ((p.v.event == KILO_PI_POWER_EVENT_NOW && (p.v.throttled & 1)) ||
            (p.v.event == KILO_PI_POWER_EVENT_BETWEEN && (p.v.throttled & 0x10000)))
          one(&h, p.t_us);
    }
  }

  const Recording& r_;
  Card c_;
  uint8_t last_cause_ = 0xFF;
  std::vector<At<kilo_telemetry_t>> tel_;
  std::vector<At<kilo_event_t>> events_;
  std::vector<Watched> watch_;
  std::vector<At<kilo_rec_key_t>> keys_;
  std::vector<Play> plays_, not_played_;
  std::vector<Walk> walks_;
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
  return s == "kr_fall"       ? list(c.falls, n)
         : s == "kr_stop"     ? list(c.stops, n)
         : s == "kr_near"     ? list(c.near, n)
         : s == "kr_surprise" ? list(c.surprises, n)
         : s == "kr_refused"  ? list(c.refused, n)
         : s == "kr_load"     ? list(c.loads, n)
         : s == "kr_health"   ? list(c.health, n)
                              : nullptr;
}

}  // extern "C"
