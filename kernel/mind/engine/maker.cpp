#include "engine/maker.h"
#include "engine/posture.h"
#include "engine/work.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace engine {

const char* asker_name(Asker a) {
  switch (a) {
    case Asker::Key: return "a key";
    case Asker::Laptop: return "the laptop";
    case Asker::Behaviour: return "the behaviour";
    case Asker::Idle: return "the idle moves";
  }
  return "?";
}

Maker::Maker(const tricks::TrickPlayer& player, Log* log) : player_(player), log_(log), model_(player.model()) { skills_.set_log(log); }

Checks checks_of(const char* name) {
  if (find_skill(name) >= 0) return Checks::Screen;
  return str_eq(name, kRearName) || str_eq(name, kPopName) ? Checks::Own : Checks::Predictor;
}

int way_down_from(const char* name, const char* const* names, int n) {
  int at = n;
  if (find_skill(name) >= 0) {  // its last row, and what follows
    for (int f = 0; f < n; f++)
      if (is_row(names[f])) at = f;
  } else if (str_eq(name, kRearName)) {
    for (int f = n - 1; f >= 0; f--)
      if (str_eq(names[f], kRearDown)) at = f;
  }
  return at;
}

Maker::Kind Maker::kind_of(const char* name) {
  if (find_skill(name) >= 0) return Kind::Skill;
  if (str_eq(name, kRearName)) return Kind::Rear;
  if (str_eq(name, "wash_face")) return Kind::Paw;
  if (str_eq(name, "pee")) return Kind::Pee;
  if (str_eq(name, "stretch")) return Kind::Stretch;
  return Kind::None;
}

bool Maker::starts_from(const char* name, uint8_t at) {
  switch (kind_of(name)) {
    case Kind::Skill: return at == KILO_POSTURE_STAND || at == KILO_POSTURE_SIT || at == KILO_POSTURE_REST;
    case Kind::Paw:
    case Kind::Pee:
    case Kind::Stretch: return at == KILO_POSTURE_STAND || at == KILO_POSTURE_SIT;
    case Kind::Rear: return at == KILO_POSTURE_STAND;
    case Kind::None: return true;  // (no such move: its ask says so)
  }
  return true;
}

bool Maker::same(const MoveAsk& a, const MoveAsk& b) {
  return str_eq(a.name, b.name) && a.at == b.at && a.tempo == b.tempo && a.count == b.count;
}

const tricks::Trick* Maker::playing() const { return player_.busy() ? player_.trick() : nullptr; }

Maker::Entry* Maker::entry(uint32_t ticket) {
  Entry& e = entries_[ticket % kAskers];
  return ticket != 0 && e.ticket == ticket ? &e : nullptr;
}
const Maker::Entry* Maker::entry(uint32_t ticket) const {
  const Entry& e = entries_[ticket % kAskers];
  return ticket != 0 && e.ticket == ticket ? &e : nullptr;
}

PlanState Maker::state(uint32_t ticket) const {
  const Entry* e = entry(ticket);
  return e != nullptr ? e->state : PlanState::Failed;
}

const char* Maker::why(uint32_t ticket) const {
  const Entry* e = entry(ticket);
  if (e == nullptr) return "let go";
  return e->why != nullptr ? e->why : "";
}

uint8_t Maker::reason(uint32_t ticket) const {
  const Entry* e = entry(ticket);
  return e != nullptr ? e->reason : (uint8_t)KILO_KEY_REASON_HELD;  // (let go: a newer ask has its place)
}

const Made* Maker::ready(uint32_t ticket) const {
  const Entry* e = entry(ticket);
  return e != nullptr && e->state == PlanState::Ready ? &e->made : nullptr;
}

void Maker::release(uint32_t ticket) {
  Entry* e = entry(ticket);
  if (e == nullptr) return;
  if (making_ == (int)(ticket % kAskers)) making_ = -1;
  e->state = PlanState::None;
  e->ticket = 0;
}

void Maker::fail(Entry& e, const char* why, uint8_t reason) {
  e.state = PlanState::Failed;
  e.reason = reason;
  e.why = why;
}

void Maker::fail(Entry& e, const NotMade& why) {
  fail(e, why.words, KILO_KEY_REASON_MODEL);
  if (events_ != nullptr) events_->not_made({why.why, (uint8_t)e.a.at, why.value, e.ticket}, e.a.name, why.where);
}

uint32_t Maker::ask(const MoveAsk& a) {
  const int who = (int)a.who;
  Entry& e = entries_[who];
  if (e.ticket != 0 && (e.state == PlanState::Planning || e.state == PlanState::Ready) && same(e.a, a))
    return e.ticket;  // asked again for the same: it goes on
  if (making_ == who) making_ = -1;
  e.ticket = ++seq_ * kAskers + (uint32_t)who;
  e.a = a;
  e.kind = kind_of(a.name);
  e.why = nullptr;
  e.reason = KILO_KEY_REASON_NONE;
  e.made = Made();
  // an asker before this one with a move being made or made and not yet played: refused; after it: it gives way
  for (int o = 0; o < kAskers; o++) {
    Entry& x = entries_[o];
    bool holds = x.ticket != 0 && (x.state == PlanState::Planning || x.state == PlanState::Ready);
    if (o == who || !holds) continue;
    if (o < who) {
      format(e.why_buf, sizeof e.why_buf, "the planner is %s %s for %s",
             x.state == PlanState::Planning ? "making" : "holding", x.a.name, asker_name((Asker)o));
      fail(e, e.why_buf, KILO_KEY_REASON_HELD);
      return e.ticket;
    }
  }
  // the move's battery, for every asker alike: refused, nothing else changes
  if (e.kind != Kind::None && battery_ != nullptr && !battery_->battery_allows(a.name, e.why_buf, sizeof e.why_buf)) {
    fail(e, e.why_buf, KILO_KEY_REASON_BATTERY);
    return e.ticket;
  }
  for (int o = who + 1; o < kAskers; o++) {
    Entry& x = entries_[o];
    if (x.ticket == 0 || (x.state != PlanState::Planning && x.state != PlanState::Ready)) continue;
    format(x.why_buf, sizeof x.why_buf, "gave way to %s's %s", asker_name(a.who), a.name);
    fail(x, x.why_buf, KILO_KEY_REASON_HELD);
    if (making_ == o) making_ = -1;
  }
  start(e);
  return e.ticket;
}

void Maker::ready(Entry& e, const tricks::Trick& t, real load) {
  e.state = PlanState::Ready;
  e.made.trick = &t;
  e.made.load = load;
}

void Maker::ready_skill(Entry& e) {
  ready(e, skills_.trick(), skills_.made_screen().load);
  e.made.skill = true;
  e.made.screen = skills_.made_screen();
  char lean[16];
  format_fixed(lean, sizeof lean, planner::fixed_i(e.made.screen.worst(), 1), 1);
  format(e.made.what, sizeof e.made.what, "from %s (the model's worst lean %s deg%s)",
         posture_word(skills_.trick().end_posture), lean, e.made.screen.risky ? ", RISKY" : "");
}

void Maker::ready_rear(Entry& e) {
  const tricks::Trick& t = rear_.trick();
  ready(e, t, rear_.load_peak());
  char top[12];
  tricks::fmt_a16(top, planner::round_i(rear_.predicted(rear_.top_frame()) * 16));
  format(e.made.what, sizeof e.made.what, "up to %s deg nose up (the model)", top);
  if (log_ == nullptr) return;
  // the servo loads the model predicts, for the recording to be held against (engine/rest.h worst_load)
  static const char* const kJointWords[] = {"pan", "tilt", "tail", "left front shoulder", "right front shoulder",
                                            "hind shoulders", "hind shoulders", "left front knee", "right front knee",
                                            "hind knees", "hind knees"};
  const Rear& rear = rear_;
  int jn = rear.load_joint();
  logf(*log_, LogLevel::Info,
       "rear_up loads (the model): at most %d.%02d kg cm (%s, in %s); %d ms past %d.%02d on the way up, %d ms down",
       (int)(planner::round_i(rear.load_peak() * 100) / 100), (int)(planner::round_i(rear.load_peak() * 100) % 100),
       jn >= 0 && jn < 11 ? kJointWords[jn] : "?", rear.load_where(), (int)planner::round_i(rear.over_up_s() * 1000),
       (int)(planner::round_i(model_.hold_kgcm * 100) / 100), (int)(planner::round_i(model_.hold_kgcm * 100) % 100),
       (int)planner::round_i(rear.over_down_s() * 1000));
  // the stand on the hind feet and the tail (engine/rear.h), and how near an edge or a fall the model has him
  const RearStand& st = rear.stand();
  logf(*log_, LogLevel::Info,
       "rear_up stand (the model): %d deg nose up, the paws %d mm up (%d stretched), hind shoulders %d.%02d, knees "
       "%d.%02d kg cm, the tail tip carries %d g",
       (int)planner::round_i(st.pitch), (int)planner::round_i(st.paw_mm), (int)planner::round_i(st.reach_mm),
       (int)planner::round_i(st.sh_kgcm * 100) / 100, (int)planner::round_i(st.sh_kgcm * 100) % 100,
       (int)planner::round_i(st.kn_kgcm * 100) / 100, (int)planner::round_i(st.kn_kgcm * 100) % 100,
       (int)planner::round_i(st.tail_g));
  logf(*log_, LogLevel::Info,
       "rear_up margins (the model): nearest an edge %d mm (in %s), the largest topple %d mm (in %s), on a stop %d mm",
       (int)planner::round_i(rear.edge()), rear.edge_where(), (int)planner::round_i(rear.drop()), rear.drop_where(),
       (int)planner::round_i(rear.stop_drop()));
}

StretchGoal Maker::stretch_goal(const MoveAsk& a) const {
  StretchGoal g;
  g.from = a.at == KILO_POSTURE_SIT ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
  g.tempo = a.tempo;
  return g;
}

void Maker::start(Entry& e) {
  const int who = (int)(&e - entries_);
  switch (e.kind) {
    case Kind::None:
      fail(e, NotMade(KILO_NOT_MADE_NO_SUCH_MOVE));
      return;
    case Kind::Skill: {
      Use use = e.a.who == Asker::Laptop ? Use::Laptop : e.a.who == Asker::Key ? Use::Key : Use::Random;
      skills_.keep(player_.trick());  // the last started, playing or ended (its end posture is read after)
      PlanState s = skills_.ask(model_, e.a.name, use, e.a.at);
      if (s == PlanState::Ready) ready_skill(e);
      else if (s == PlanState::Failed) fail(e, skills_.not_made());
      else {
        e.state = PlanState::Planning;
        making_ = who;
      }
      return;
    }
    case Kind::Rear: {
      if (plays(rear_.trick())) return fail(e, NotMade(KILO_NOT_MADE_PLAYING));
      if (rear_.ask(model_, RearGoal()) == PlanState::Failed) return fail(e, rear_.not_made());
      e.state = PlanState::Planning;
      making_ = who;
      return;
    }
    case Kind::Paw: {
      if (plays(paw_.trick())) return fail(e, NotMade(KILO_NOT_MADE_PLAYING));
      PawGoal g;
      g.from = e.a.at == KILO_POSTURE_SIT ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
      g.tempo = e.a.tempo;
      g.strokes = e.a.count;
      if (paw_.build(model_, g)) ready(e, paw_.trick(), 0);
      else fail(e, paw_.not_made());
      return;
    }
    case Kind::Pee: {
      if (plays(pee_.trick())) return fail(e, NotMade(KILO_NOT_MADE_PLAYING));
      PeeGoal g;
      g.from = e.a.at == KILO_POSTURE_SIT ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
      g.tempo = e.a.tempo;
      g.twitches = e.a.count;
      if (pee_.build(model_, g)) ready(e, pee_.trick(), 0);
      else fail(e, pee_.not_made());
      return;
    }
    case Kind::Stretch: {
      if (plays(stretch_.trick())) return fail(e, NotMade(KILO_NOT_MADE_PLAYING));
      PlanState s = stretch_.ask(model_, stretch_goal(e.a));
      if (s == PlanState::Ready) ready(e, stretch_.trick(), 0);
      else if (s == PlanState::Failed) fail(e, stretch_.not_made());
      else {
        e.state = PlanState::Planning;
        making_ = who;
      }
      return;
    }
  }
}

void Maker::step(Entry& e) {
  PlanState s = PlanState::Failed;
  switch (e.kind) {
    case Kind::Skill:
      skills_.keep(player_.trick());  // the last started, playing or ended (its end posture is read after)
      s = skills_.plan(model_, slice_left());
      if (s == PlanState::Ready) ready_skill(e);
      else if (s == PlanState::Failed) fail(e, skills_.not_made());
      break;
    case Kind::Rear:
      s = rear_.plan(model_, slice_left());
      if (s == PlanState::Ready) ready_rear(e);
      else if (s == PlanState::Failed) fail(e, rear_.not_made());
      break;
    case Kind::Stretch:
      s = stretch_.plan(model_, slice_left());
      if (s == PlanState::Planning) break;
      // made (or failed, remembered): asking again sets trick(), never while the stretch before it plays
      if (plays(stretch_.trick())) return;
      s = stretch_.ask(model_, stretch_goal(e.a));
      if (s == PlanState::Ready) ready(e, stretch_.trick(), 0);
      else if (s == PlanState::Failed) fail(e, stretch_.not_made());
      break;
    default:
      fail(e, NotMade(KILO_NOT_MADE_NO_SUCH_MOVE));
      break;
  }
  if (s != PlanState::Planning) making_ = -1;
}

void Maker::warm_stretch(real tempo) {
  warm_ = true;
  warm_goal_ = StretchGoal();
  warm_goal_.tempo = tempo;
}

void Maker::poll() {
  Kind k = making_ >= 0 ? entries_[making_].kind : Kind::None;
  if (making_ >= 0) step(entries_[making_]);
  if (k != Kind::Stretch && warm_) stretch_.warm(model_, warm_goal_, slice_left());
  if (k != Kind::Skill) skills_.screen_all(model_, slice_left());
}

}  // namespace engine
}  // namespace kilo
