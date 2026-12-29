// moves: every recorded play made again and checked again. Where the recording has what was asked of a move's maker (MAKE), the
// stage move_make (engine/make.h) is asked the same; an older one has not, and what was asked beside the name (the tempo,
// the strokes) is found by trying which gives the keys that were sent. Its poses are held against those keys; the one
// check (engine/check.h) is asked of it as it is asked on Kilo, and the ways a stop would take (engine/stops.h). Where
// the recording has a play's FORESEEN, CHECK and STOP_WAYS they are made again from its FORESEE and compared to the byte.
// What a difference comes of is not known here: another design, or another number of the model since.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include "asked.h"
#include "core/numbers.h"
#include "behaviour/alive.h"
#include "behaviour/personality.h"
#include "engine/maker.h"
#include "engine/move_records.h"
#include "engine/posture.h"
#include "learn/held.h"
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

// The makers, each big: one set for a recording.
struct AllMakers {
  TrickMaker trick;
  WayMaker way;
  behaviour::SmallMaker small;
  GetUpMaker get_up;
  uint32_t ids = 0;
  const Making& make(const state::Body& body, MakeAsk a) {
    Making* m = &trick;
    if (a.maker == KILO_MOVE_MAKER_WAY) m = &way;
    if (a.maker == KILO_MOVE_MAKER_SMALL) m = &small;
    if (a.maker == KILO_MOVE_MAKER_GET_UP) m = &get_up;
    a.id = ++ids;
    do streams::MoveMake::run(body, a, m);
    while (m->state() == PlanState::Planning);
    return *m;
  }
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

// What was asked of the makers, and which of it a play was made of: the last MAKE before it whose MADE has the play's own
// keyframes (PLAY_BEGIN's crc).
struct Asks {
  std::vector<At<kilo_rec_make_t>> make;
  std::vector<At<kilo_rec_made_t>> made;
  std::vector<At<kilo_rec_play_begin_t>> begin;
  std::vector<std::string> name;  // of each make
  explicit Asks(const Recording& r)
      : make(r.of<kilo_rec_make_t>(KILO_WALK_RECORD_MAKE)),
        made(r.of<kilo_rec_made_t>(KILO_WALK_RECORD_MADE)),
        begin(r.of<kilo_rec_play_begin_t>(KILO_WALK_RECORD_PLAY_BEGIN)) {
    for (const Item& i : r.items())
      if (i.kind == KILO_WALK_RECORD_MAKE) name.emplace_back(r.text(i, 0));
  }
  const kilo_rec_made_t* made_of(size_t i) const {  // (the ids start again with the mind)
    for (const auto& m : made)
      if (m.t_us >= make[i].t_us && m.v.id == make[i].v.id) return &m.v;
    return nullptr;
  }
  int of(const Play& play) const {
    const kilo_rec_play_begin_t* b = nullptr;
    for (const auto& x : begin)
      if (x.t_us <= play.play_us && x.v.run == play.run) b = &x.v;
    for (size_t i = make.size(); b != nullptr && i-- > 0;) {
      if (make[i].t_us > play.play_us) continue;
      const kilo_rec_made_t* m = made_of(i);
      if (m != nullptr && m->ready && m->crc == b->crc) return (int)i;
    }
    return -1;
  }
};

// The move of a play, as near the keys sent as what is known of its asking lets it be. Null: o->made says why.
const Trick* make(AllMakers* makers, const state::Body& body, const Asks& asks, const Play& play, uint8_t at, const std::vector<Keyframe>& sent,
                  bool whole, kr_move* o, Against* how) {
  if (const int i = asks.of(play); i >= 0) {
    o->asked = 1;
    const Trick* t = makers->make(body, make_of(asks.make[i].v, asks.name[i].c_str())).trick();
    if (t != nullptr) *how = against(played(*t, play.mirror), sent, whole);
    // (a small move has no frames of its own in the recording: stopped, its keys end with the stop's; its CRC says it is the same)
    if (t != nullptr && play.run == 0 && play.stop_us != kNoTime && tricks::trick_crc16(*t) == asks.made_of((size_t)i)->crc) *how = Against();
    o->made = t == nullptr ? KR_MADE_FAILED : how->first < 0 ? KR_MADE_SAME : KR_MADE_OTHER;
    return t;
  }
  MakeAsk a;
  a.name = tricks::move_of(play.trick.c_str()).move;
  a.from = at;
  std::vector<MakeAsk> tries;
  using Kind = TrickMaker::Kind;
  const Kind kind = TrickMaker::kind_of(a.name);
  if (kind == Kind::Skill || kind == Kind::Rear) {
    tries.push_back(a);
  } else if (kind != Kind::None) {
    const int most = kind == Kind::Paw ? body.wash_face.strokes_max : kind == Kind::Pee ? body.pee.twitches_max : 1;
    for (int n = 1; n <= most; n++)
      for (real tempo : {(real)1, (real)behaviour::kPersonality.alive_trick_speed}) a.count = n, a.tempo = tempo, tries.push_back(a);
  } else {
    a.maker = KILO_MOVE_MAKER_WAY;
    for (uint8_t to : {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST})
      if (strcmp(posture_move(to), a.name) == 0) a.to = to, tries.push_back(a);
  }
  if (tries.empty()) {
    const bool small = play.trick == makers->small.sitting().name || play.trick == makers->small.standing().name;
    o->made = small ? KR_MADE_DRAWN : KR_MADE_NOT;
    return nullptr;
  }
  double least = 1e9;
  const MakeAsk* best = nullptr;
  for (const MakeAsk& x : tries) {
    const Trick* t = makers->make(body, x).trick();
    if (t == nullptr) continue;
    const Against g = against(played(*t, play.mirror), sent, whole);
    const double bad = g.most + (g.times ? 0 : 0.5);
    if (bad < least) least = bad, best = &x, *how = g;
  }
  o->made = best == nullptr ? KR_MADE_FAILED : how->first < 0 ? KR_MADE_SAME : KR_MADE_OTHER;
  return best != nullptr ? makers->make(body, *best).trick() : nullptr;  // (the last tried lies where it lay)
}

template <class T>
const T* of_run(const std::vector<At<T>>& all, uint32_t run, int64_t lo, int64_t hi) {
  for (const auto& x : all)
    if (x.v.run == run && x.t_us >= lo && x.t_us <= hi) return &x.v;
  return nullptr;
}

std::unique_ptr<state::Body> body_with(const char* const* names, const double* values, int n, char why[160]) {
  const auto numbers = std::make_unique<ModelNumbers>();
  if (!set_numbers(numbers.get(), names, values, n, *(char(*)[160])why)) return nullptr;
  return std::make_unique<state::Body>(power::spec_moves(), *numbers);
}

}  // namespace

extern "C" int kr_makes(const void* h, kr_make* out, int cap, const char* const* names, const double* values, int n_set, char why[160]) {
  const auto body = body_with(names, values, n_set, why);
  if (body == nullptr) return -1;
  const Recording& r = *static_cast<const Recording*>(h);
  const auto makers = std::make_unique<AllMakers>();
  const Asks asks(r);
  const int n = (int)asks.make.size();
  for (int i = 0; i < n && i < cap; i++) {
    kr_make& o = out[i];
    o = {};
    const kilo_rec_make_t& ask = asks.make[i].v;
    o.t_us = asks.make[i].t_us, o.id = (int32_t)ask.id, o.maker = ask.maker;
    say(o.move, asks.name[i].c_str());
    kilo_rec_made_t now = made_record(ask.id, makers->make(*body, make_of(ask, asks.name[i].c_str())));
    o.steps_now = (int32_t)now.steps;
    o.misses_now = now.ready ? now.misses : 0;
    const kilo_rec_made_t* then = asks.made_of(i);
    if (then == nullptr) continue;
    o.made = 1, o.steps = (int32_t)then->steps, o.passes = then->passes;
    o.misses = then->ready ? then->misses : 0;
    now.steps = then->steps, now.passes = then->passes;  // (what was made ahead took none)
    o.other_design = now.ready && then->ready && now.design != then->design;
    if (o.other_design) continue;
    o.alike = memcmp(&now, then, sizeof now) == 0;
    say(o.differs, o.alike                       ? nullptr
                   : now.ready != then->ready    ? "ready"
                   : now.frames != then->frames  ? "frames"
                   : now.crc != then->crc        ? "crc"
                   : now.misses != then->misses  ? "misses"
                                                 : "other");
  }
  return n;
}

namespace {
// The evidence of a build, as its [limits] had it; else today's.
struct Had {
  std::vector<limits::LoadRow> loads;
  std::vector<limits::BalanceRow> plays;
  limits::Evidence e;
  Had(const kr_evidence* had, const kr_load_row* l, const kr_balance_row* p, const ModelNumbers& n) : e(limits::spec_evidence(n)) {
    if (had == nullptr) return;
    for (int i = 0; i < had->loads; i++) {
      loads.push_back({l[i].move, (uint8_t)l[i].group, (uint8_t)l[i].gave, (uint16_t)l[i].plays, (uint16_t)l[i].first_boot, (uint16_t)l[i].last_boot, {}});
      static_assert(sizeof l[i].past_s / sizeof l[i].past_s[0] == engine::kLoadLevels);
      for (int k = 0; k < engine::kLoadLevels; k++) loads.back().past_cs[k] = (uint16_t)planner::round_i(l[i].past_s[k] * 100);
    }
    for (int i = 0; i < had->plays; i++)
      plays.push_back({p[i].move, (uint8_t)p[i].from, (uint16_t)p[i].design, (uint16_t)p[i].held, (uint16_t)p[i].off, (uint16_t)p[i].fell});
    e.loads = loads.data(), e.n_loads = (uint32_t)loads.size(), e.balance = plays.data(), e.n_balance = (uint32_t)plays.size();
  }
};
}  // namespace

// Whether the posture a stop ends in was then what it is today ([[old_postures]]): the way to another is no other's.
static bool ends_as_then(const learn::BoardPostures& postures, int64_t t_us, uint8_t posture) {
  double pitch = 0, roll = 0;
  planner::real now_pitch = 0, now_roll = 0;
  return !postures.attitude(t_us, posture, &pitch, &roll) || !engine::posture_attitude(posture, &now_pitch, &now_roll) ||
         (pitch == now_pitch && roll == now_roll);
}

// host.walk_format from which CHECK holds all that the check finds today (EDGE the last), and refuses nothing for it: an older one's is of another check.
constexpr uint32_t kExpects = 36;

extern "C" int kr_moves(const void* h, const kr_evidence* had, const kr_load_row* loads, const kr_balance_row* played, kr_move* out, int cap,
                        const char* const* names, const double* values, int n_set, char why[160]) {
  const auto body = body_with(names, values, n_set, why);
  if (body == nullptr) return -1;
  const Recording& r = *static_cast<const Recording*>(h);
  const auto makers = std::make_unique<AllMakers>();
  const Asks asks(r);
  const auto seen = r.of<kilo_rec_foreseen_t>(KILO_WALK_RECORD_FORESEEN);
  const Had evidence(had, loads, played, body->numbers);
  const auto checks = r.of<kilo_rec_check_t>(KILO_WALK_RECORD_CHECK);
  const auto stopped = r.of<kilo_rec_stop_ways_t>(KILO_WALK_RECORD_STOP_WAYS);
  const learn::BoardPostures postures(r);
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
    const Trick* t = make(makers.get(), *body, asks, play, (uint8_t)says.start, sent, o.whole != 0, &o, &how);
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
      keys.nominal_band = nominal_band(keys.name);
      t = &keys;
    }
    Foresee a;
    const bool asked = foreseen_as(r, play, &a);
    if (!asked) a.known = posture_moment((uint8_t)says.start, &a.from), a.mirror = t != &keys && play.mirror, a.corners = true;
    a.id = 1;
    a.trick = t;
    const auto p = std::make_unique<Predictor>(), q = std::make_unique<Predictor>();
    CheckAsk c;
    c.trick = t;
    c.speed_q6 = play.speed > 0 ? (uint8_t)play.speed : tricks::kSpeedUnity;
    if (a.known) c.from = posture_of(a.from);
    c.evidence = evidence.e;
    Checked checked;
    auto run = [&] {
      streams::MovePredict::run(*body, a, p.get());
      streams::MoveCheck::run(*body, c, *p, &checked);
    };
    run();
    StopWays ways;
    ways.begin(*t, c.speed_q6, p->result(), c.evidence, *body);
    while (const Foresee* w = ways.next()) {
      streams::MovePredict::run(*body, *w, q.get());
      ways.took(q->result());
    }
    const StopFound& s = ways.found();
    o.other_design = t != &keys && t->design != 0 && play.design != t->design;
    if (asked && t != &keys && !o.other_design) {
      const kilo_rec_foreseen_t *x = of_run(seen, play.run, play.begin_us, INT64_MAX);
      const kilo_rec_check_t* y = of_run(checks, play.run, play.begin_us, INT64_MAX);
      const kilo_rec_stop_ways_t* z = of_run(stopped, play.run, play.begin_us, INT64_MAX);
      kilo_rec_foreseen_t f = foreseen_record(play.run, *p);
      if (x != nullptr) f.steps = x->steps, f.passes = x->passes;  // (what it took on Kilo: nothing of a kept one)
      const kilo_rec_check_t g = check_record(play.run, checked);
      const kilo_rec_stop_ways_t w = stop_ways_record(play.run, s);
      const char* d = x == nullptr || memcmp(&f, x, sizeof f) != 0         ? "FORESEEN"
                      : y == nullptr || (r.format() >= kExpects && memcmp(&g, y, sizeof g) != 0) ? "CHECK"
                      : r.leaves_at_once() && z != nullptr && ends_as_then(postures, play.play_us, t->end_posture) && memcmp(&w, z, sizeof w) != 0 ? "STOP_WAYS"
                                                                           : nullptr;
      o.again = d == nullptr;
      say(o.differs, d);
    }
    if (!a.corners) {  // (what the check finds of it with every model followed: before host.walk_format 35 some were followed on the nominal alone)
      a.corners = true;
      a.id++;
      run();
    }
    const Prediction& v = p->result();
    o.refused = checked.refused, o.found = checked.found, o.balance = checked.balance.says, o.load = checked.load.says, o.expects = checked.expects;
    o.margin_mm = v.margin, o.edge_mm = v.edge, o.load_kgcm = v.load_kgcm;
    if (v.tips) o.tip_frame = v.tip.frame, o.tip_shift = v.tip.model, say(o.tip, point_name(v.tip.point));
    o.ways = s.ways, o.stop_tips = s.tips, o.stop_nominal = s.nominal, o.stop_frame = s.frame, o.stop_landing = s.landing;
    if (s.tips > 0) o.stop_shift = s.tip.model, say(o.stop_tip, point_name(s.tip.point));
    o.stop_limit = s.limit.says, o.stop_limit_frame = s.limit_frame, o.stop_edge_mm = s.edge, o.stop_load_kgcm = s.load_kgcm;
  }
  return n;
}
