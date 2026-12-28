// moves: every recorded play made again and checked again. The planner that makes a move by its name (engine/maker.h) makes
// it from the posture he was in, and its poses are held against the keys that were sent; the one check (engine/check.h)
// is asked of it as it is asked on Kilo, and the ways a stop would take (engine/stops.h). Where the recording has a play's
// FORESEEN, CHECK and STOP_WAYS they are made again from its FORESEE and compared to the byte. What a difference comes of is not
// known here: another design, or another number of the model since.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "asked.h"
#include "behaviour/personality.h"
#include "engine/maker.h"
#include "engine/move_records.h"
#include "recording.h"
#include "state/kilo.h"

using namespace kilo;
using namespace kilo::engine;
using namespace kilo::recording;
using tricks::Keyframe;
using tricks::Trick;

namespace {

template <int N>
void say(char (&to)[N], const char* s) { snprintf(to, N, "%s", s != nullptr ? s : ""); }

// The planners, each big: one set for a recording.
struct Planners {
  Skills skill;
  Rear rear;
  PawWash paw;
  Pee pee;
  Stretch stretch;
  PostureMove posture;
};

// A trick's frames as they play: its loop played out, the joints whole.
std::vector<Keyframe> played(const Trick& t, bool mirror) {
  std::vector<Keyframe> out;
  auto add = [&](int f) {
    Keyframe k = t.frames[f];
    for (int j = 0; j < kJoints; j++) {
      const int16_t a = tricks::trick_angle(t, (uint8_t)f, (uint8_t)j, mirror);
      k.ang[j] = a == (int16_t)KILO_HEAD_NOT_HELD ? tricks::kAngleUnchanged : (int8_t)(a / 16);
    }
    out.push_back(k);
  };
  for (int f = 0; f <= t.loop_end; f++) add(f);
  for (int n = 1; n < t.repeats && t.repeats != tricks::kRepeatForever; n++)
    for (int f = t.loop_start; f <= t.loop_end; f++) add(f);
  for (int f = t.loop_end + 1; f < t.n_frames; f++) add(f);
  return out;
}

// Runs of one pose as one frame, its times in one: a way of a tick into the pose he is in is no way.
std::vector<Keyframe> by_pose(const std::vector<Keyframe>& in, std::vector<int>* ticks) {
  std::vector<Keyframe> out;
  ticks->clear();
  for (const Keyframe& k : in) {
    if (!out.empty() && memcmp(out.back().ang, k.ang, sizeof k.ang) == 0) {
      ticks->back() += k.dur + k.hold;
      continue;
    }
    out.push_back(k);
    ticks->push_back(k.dur + k.hold);
  }
  return out;
}

struct Against {
  int first = -1;
  double most = 0;
  bool times = true;
};
Against against(const std::vector<Keyframe>& made, const std::vector<Keyframe>& sent, bool whole) {
  Against o;
  std::vector<int> tm, ts;
  const std::vector<Keyframe> a = by_pose(made, &tm), b = by_pose(sent, &ts);
  for (size_t i = 0; i < b.size(); i++) {
    double d = i < a.size() ? 0 : 999;
    for (int j = 0; i < a.size() && j < kJoints; j++) {
      const int8_t x = a[i].ang[j], y = b[i].ang[j];
      if (x == tricks::kAngleUnchanged || y == tricks::kAngleUnchanged) d = std::max(d, x == y || j < 3 ? 0.0 : 999.0);
      else d = std::max(d, fabs((double)x - y));
    }
    if (d > 0 && o.first < 0) o.first = (int)i;
    o.most = std::max(o.most, d);
    if (i < a.size() && i + 1 < b.size()) o.times = o.times && abs(tm[i] - ts[i]) <= 1;
  }
  if (whole && a.size() > b.size() && o.first < 0) o.first = (int)b.size(), o.most = 999;
  return o;
}

// The move of this name from `at`, as near the keys sent as what is not recorded of its asking (its tempo, its strokes)
// lets it be. Null: nothing makes it by its name (*made KR_MADE_NOT), or it is not made today (KR_MADE_FAILED).
const Trick* make(Planners* p, const BodyModel& m, const Play& play, uint8_t at, const std::vector<Keyframe>& sent, bool whole, int* made,
                  Against* how) {
  const char* name = play.trick.c_str();
  const Trick* best = nullptr;
  *made = KR_MADE_FAILED;
  auto held = [&](const Trick& t) {
    const Against a = against(played(t, play.mirror), sent, whole);
    const auto worse = [](const Against& x, const Against& y) { return x.most > y.most || (x.most == y.most && !x.times && y.times); };
    if (best != nullptr && !worse(*how, a)) return false;
    *how = a;
    best = &t;
    return a.first < 0 && a.times;
  };
  const real pace = (real)behaviour::kPersonality.alive_trick_speed;
  if (find_skill(name) >= 0) {
    if (p->skill.build(m, name, Use::Laptop, at)) held(p->skill.trick());
  } else if (strcmp(name, kRearName) == 0) {
    if (p->rear.build(m, RearGoal())) held(p->rear.trick());
  } else if (strcmp(name, "wash_face") == 0 || strcmp(name, "pee") == 0) {
    const bool paw = name[0] == 'w';
    double least = 1e9;
    int count = 0;
    real tempo = 1;
    auto build = [&](int n, real v) -> const Trick* {
      if (paw) {
        PawGoal g;
        g.from = at, g.tempo = v, g.strokes = n;
        return p->paw.build(m, g) ? &p->paw.trick() : nullptr;
      }
      PeeGoal g;
      g.from = at, g.tempo = v, g.twitches = n;
      return p->pee.build(m, g) ? &p->pee.trick() : nullptr;
    };
    for (int n = 1; n <= (paw ? kPawStrokesMax : kPeeTwitchesMax); n++)
      for (real v : {(real)1, pace}) {
        const Trick* t = build(n, v);
        if (t == nullptr) continue;
        const Against a = against(played(*t, play.mirror), sent, whole);
        const double bad = a.most + (a.times ? 0 : 0.5);
        if (bad < least) least = bad, count = n, tempo = v;
      }
    if (count != 0) held(*build(count, tempo));
  } else if (strcmp(name, "stretch") == 0) {
    for (real v : {(real)1, pace}) {
      StretchGoal g;
      g.from = at, g.tempo = v;
      if (p->stretch.build(m, g) && held(p->stretch.trick())) break;
    }
  } else {
    uint8_t to = 0;
    for (uint8_t q : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST})
      if (strcmp(posture_move(q), name) == 0) to = q;
    if (to == 0) {
      *made = KR_MADE_NOT;
      return nullptr;
    }
    PostureGoal g;
    g.posture = to;
    if (p->posture.build_from(m, at, g)) held(p->posture.trick());
  }
  if (best != nullptr) *made = how->first < 0 ? KR_MADE_SAME : KR_MADE_OTHER;
  return best;
}

template <class T>
const T* of_run(const std::vector<At<T>>& all, uint32_t run, int64_t lo, int64_t hi) {
  for (const auto& x : all)
    if (x.v.run == run && x.t_us >= lo && x.t_us <= hi) return &x.v;
  return nullptr;
}

}  // namespace

extern "C" int kr_moves(const void* h, kr_move* out, int cap) {
  const Recording& r = *static_cast<const Recording*>(h);
  const auto body = std::make_unique<state::Body>(power::spec_moves());
  const auto planners = std::make_unique<Planners>();
  const auto foresees = r.of<kilo_rec_foresee_t>(KILO_WALK_RECORD_FORESEE);
  const auto seen = r.of<kilo_rec_foreseen_t>(KILO_WALK_RECORD_FORESEEN);
  const auto checks = r.of<kilo_rec_check_t>(KILO_WALK_RECORD_CHECK);
  const auto stopped = r.of<kilo_rec_stop_ways_t>(KILO_WALK_RECORD_STOP_WAYS);
  int n = 0;
  for (const Play& play : plays(r)) {
    if (play.play_us == kNoTime || (play.end_us != kNoTime && (play.reason == "FAILED" || play.reason == "REFUSED"))) continue;
    std::vector<const Item*> tel;
    std::vector<Keyframe> sent;
    std::vector<kr_asked_frame> frames(watch::kMaxSegments);
    kr_asked says{};
    asked_path(r, play, false, &says, frames.data(), (int)frames.size(), &tel, &sent);
    if (says.get_up || sent.empty()) continue;  // (a get-up is made from where he lay, try by try: engine/pop.h)
    if (n++ >= cap) continue;
    kr_move& o = out[n - 1];
    o = {};
    o.t_us = play.play_us;
    say(o.trick, play.trick.c_str());
    o.design = play.design, o.today = tricks::move_design(play.trick.c_str());
    o.start = says.start, o.frames = (int32_t)sent.size();
    o.holds = play.has_verdict ? play.verdict.adapted : 0;
    o.whole = play.reason == "DONE" && play.stop_us == kNoTime;
    o.first_diff = o.tip_frame = o.stop_frame = o.stop_limit_frame = o.again = -1;
    Against how;
    const Trick* t = make(planners.get(), *body, play, (uint8_t)says.start, sent, o.whole != 0, &o.made, &how);
    if (t != nullptr) o.first_diff = how.first, o.most_diff = how.most, o.same_times = how.times;
    // what it is checked as: the move as it is made today; one nothing makes, by the keys that were sent
    Trick keys = {};
    if (t == nullptr) {
      if (sent.size() > tricks::kMaxFrames) continue;
      keys.name = play.trick.c_str();
      keys.legacy = "";
      keys.n_frames = (uint8_t)sent.size();
      keys.frames = sent.data();
      keys.end_posture = (uint8_t)says.start;
      keys.checks = checks_of(keys.name);
      t = &keys;
    }
    const kilo_rec_foresee_t* asked = of_run(foresees, play.run, play.begin_us, play.end_us != kNoTime ? play.end_us : INT64_MAX);
    Foresee a;
    if (asked != nullptr) a = foresee_of(*asked);
    else a.known = posture_moment((uint8_t)says.start, &a.from), a.mirror = t != &keys && play.mirror, a.corners = true;
    a.id = 1;
    a.trick = t;
    const auto p = std::make_unique<Predictor>(), q = std::make_unique<Predictor>();
    CheckAsk c;
    c.trick = t;
    c.speed_q6 = play.speed > 0 ? (uint8_t)play.speed : tricks::kSpeedUnity;
    c.evidence = limits::spec_evidence();
    Checked checked;
    auto run = [&] {
      streams::MovePredict::run(*body, a, p.get());
      streams::MoveCheck::run(*body, c, *p, &checked);
    };
    run();
    StopWays ways;
    ways.begin(*t, c.speed_q6, p->result(), c.evidence, body->probe_step_s);
    while (const Foresee* w = ways.next()) {
      streams::MovePredict::run(*body, *w, q.get());
      ways.took(q->result());
    }
    const StopFound& s = ways.found();
    if (asked != nullptr && t != &keys) {
      const kilo_rec_foreseen_t *x = of_run(seen, play.run, play.begin_us, INT64_MAX);
      const kilo_rec_check_t* y = of_run(checks, play.run, play.begin_us, INT64_MAX);
      const kilo_rec_stop_ways_t* z = of_run(stopped, play.run, play.begin_us, INT64_MAX);
      kilo_rec_foreseen_t f = foreseen_record(play.run, *p);
      if (x != nullptr) f.steps = x->steps, f.passes = x->passes;  // (what it took on Kilo: nothing of a kept one)
      const kilo_rec_check_t g = check_record(play.run, checked);
      const kilo_rec_stop_ways_t w = stop_ways_record(play.run, s);
      const char* d = x == nullptr || memcmp(&f, x, sizeof f) != 0         ? "FORESEEN"
                      : y == nullptr || memcmp(&g, y, sizeof g) != 0       ? "CHECK"
                      : z != nullptr && memcmp(&w, z, sizeof w) != 0       ? "STOP_WAYS"
                                                                           : nullptr;
      o.again = d == nullptr;
      say(o.differs, d);
    }
    if (!a.corners) {  // (what the check finds of it with every model followed: on Kilo this one is made with its own checks)
      a.corners = true;
      a.id++;
      run();
    }
    const Prediction& v = p->result();
    o.refused = checked.refused, o.found = checked.found, o.balance = checked.balance.says, o.load = checked.load.says, o.over = checked.over();
    say(o.margin, checked.margin);
    o.margin_mm = v.margin, o.edge_mm = v.edge, o.load_kgcm = v.load_kgcm;
    if (v.tips) o.tip_frame = v.tip.frame, o.tip_shift = v.tip.model, say(o.tip, point_name(v.tip.point));
    o.ways = s.ways, o.stop_tips = s.tips, o.stop_nominal = s.nominal, o.stop_frame = s.frame, o.stop_landing = s.landing;
    if (s.tips > 0) o.stop_shift = s.tip.model, say(o.stop_tip, point_name(s.tip.point));
    o.stop_limit = s.limit.says, o.stop_limit_frame = s.limit_frame, o.stop_edge_mm = s.edge, o.stop_load_kgcm = s.load_kgcm;
  }
  return n;
}
