#include "engine/maker.h"
#include "engine/posture.h"
#include "engine/work.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/str.h"

namespace kilo {
namespace engine {

const char* asker_name(uint8_t asker) {
  switch (asker) {
    case KILO_REQUEST_ASKER_KEY: return "a key";
    case KILO_REQUEST_ASKER_LAPTOP: return "the laptop";
    case KILO_REQUEST_ASKER_BEHAVIOUR: return "the behaviour";
    case KILO_REQUEST_ASKER_IDLE: return "the idle moves";
    default: return "?";
  }
}
static_assert(KILO_REQUEST_ASKER_KEY < KILO_REQUEST_ASKER_LAPTOP && KILO_REQUEST_ASKER_LAPTOP < KILO_REQUEST_ASKER_BEHAVIOUR &&
                  KILO_REQUEST_ASKER_BEHAVIOUR < KILO_REQUEST_ASKER_IDLE && KILO_REQUEST_ASKER_IDLE == kAskers - 1, "who comes first");

Maker::Maker(const tricks::TrickPlayer& player, Makers& makers, Log* log)
    : player_(player), log_(log), model_(player.model()), makers_(makers), tricks_(log) {}

Checks checks_of(const char* name) {
  if (find_skill(name) >= 0) return Checks::Screen;
  return str_eq(name, kRearName) || str_eq(name, kPopName) ? Checks::Own : Checks::Predictor;
}

const char* asked_as(const char* played) {
  static const char* const kVariants[][2] = {{"paw_wash", "wash_face"}, {"paw_wash_sit", "wash_face"}, {"pee_stand", "pee"},
                                             {"pee_sit", "pee"},        {"stretch_stand", "stretch"},  {"stretch_sit", "stretch"}};
  for (const auto& v : kVariants)
    if (str_eq(v[0], played)) return v[1];
  return played;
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

TrickMaker::Kind TrickMaker::kind_of(const char* name) {
  if (find_skill(name) >= 0) return Kind::Skill;
  if (str_eq(name, kRearName)) return Kind::Rear;
  if (str_eq(name, "wash_face")) return Kind::Paw;
  if (str_eq(name, "pee")) return Kind::Pee;
  if (str_eq(name, "stretch")) return Kind::Stretch;
  return Kind::None;
}

bool Maker::starts_from(const char* name, uint8_t at) {
  switch (TrickMaker::kind_of(name)) {
    case Kind::Skill: return at == KILO_POSTURE_STAND || at == KILO_POSTURE_SIT || at == KILO_POSTURE_REST;
    case Kind::Paw:
    case Kind::Pee:
    case Kind::Stretch: return at == KILO_POSTURE_STAND || at == KILO_POSTURE_SIT;
    case Kind::Rear: return at == KILO_POSTURE_STAND;
    case Kind::None: return true;  // (no such move: its ask says so)
  }
  return true;
}

bool Maker::same(const MakeAsk& a, const MakeAsk& b) {
  return str_eq(a.name, b.name) && a.from.posture == b.from.posture && a.tempo == b.tempo && a.count == b.count;
}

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

uint32_t Maker::ask(const MakeAsk& asked) {
  const int who = asked.asker < kAskers ? asked.asker : kAskers - 1;
  Entry& e = entries_[who];
  MakeAsk a = asked;
  const Kind kind = TrickMaker::kind_of(a.name);
  // (the original's from where he is or its own posture; the others from standing, unless he sits)
  if (kind != Kind::Skill && a.from.posture != KILO_POSTURE_SIT) a.from = Start(KILO_POSTURE_STAND);
  if (e.ticket != 0 && (e.state == PlanState::Planning || e.state == PlanState::Ready) && same(e.a, a))
    return e.ticket;  // asked again for the same: it goes on
  if (making_ == who) making_ = -1;
  e.ticket = ++seq_ * kAskers + (uint32_t)who;
  e.a = a;
  e.kind = kind;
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
             x.state == PlanState::Planning ? "making" : "holding", x.a.name, asker_name((uint8_t)o));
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
    format(x.why_buf, sizeof x.why_buf, "gave way to %s's %s", asker_name(a.asker), a.name);
    fail(x, x.why_buf, KILO_KEY_REASON_HELD);
    if (making_ == o) making_ = -1;
  }
  start(e);
  return e.ticket;
}

void Maker::ready(Entry& e) {
  e.state = PlanState::Ready;
  e.made.trick = tricks_.trick();
  if (e.kind == Kind::Skill) say_skill(e);
  if (e.kind == Kind::Rear) say_rear(e);
}

void Maker::say_skill(Entry& e) {
  e.made.skill = true;
  e.made.screen = skills().made_screen();
  e.made.load = e.made.screen.load;
  char lean[16];
  format_fixed(lean, sizeof lean, planner::fixed_i(e.made.screen.worst(), 1), 1);
  format(e.made.what, sizeof e.made.what, "from %s (the model's worst lean %s deg%s)",
         posture_word(e.made.trick->end_posture), lean, e.made.screen.risky ? ", RISKY" : "");
}

void Maker::say_rear(Entry& e) {
  const Rear& rear = this->rear();
  e.made.load = rear.load_peak();
  char top[12];
  tricks::fmt_a16(top, planner::round_i(rear.predicted(rear.top_frame()) * 16));
  format(e.made.what, sizeof e.made.what, "up to %s deg nose up (the model)", top);
  if (log_ == nullptr) return;
  // the servo loads the model predicts, for the recording to be held against (engine/rest.h worst_load)
  static const char* const kJointWords[] = {"pan", "tilt", "tail", "left front shoulder", "right front shoulder",
                                            "hind shoulders", "hind shoulders", "left front knee", "right front knee",
                                            "hind knees", "hind knees"};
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

// ---- the makers, as the stage has them ------------------------------------------------------------------

const tricks::Trick* TrickMaker::writes(Kind k) const {
  switch (k) {
    case Kind::Rear: return &rear_.trick();
    case Kind::Paw: return &paw_.trick();
    case Kind::Pee: return &pee_.trick();
    case Kind::Stretch: return &stretch_.trick();
    default: return nullptr;  // (the skills keep two)
  }
}

namespace {
StretchGoal stretch_goal(const MakeAsk& a) {
  StretchGoal g;
  g.from = a.from;
  g.tempo = a.tempo;
  return g;
}
}  // namespace

PlanState TrickMaker::begin(const state::Body& m, const MakeAsk& a) {
  kind_ = kind_of(a.name);
  switch (kind_) {
    case Kind::Skill: {
      const Use use = a.asker == KILO_REQUEST_ASKER_LAPTOP ? Use::Laptop : a.asker == KILO_REQUEST_ASKER_KEY ? Use::Key : Use::Random;
      skills_.keep(a.last);  // the last started, playing or ended (its end posture is read after)
      return said(skills_.ask(m, a.name, use, a.from), skills_);
    }
    case Kind::Rear: return said(rear_.ask(m, RearGoal()), rear_);
    case Kind::Paw: {
      PawGoal g;
      g.from = a.from;
      g.tempo = a.tempo;
      g.strokes = a.count;
      return paw_.build(m, g) ? made(paw_.trick()) : failed(paw_.not_made());
    }
    case Kind::Pee: {
      PeeGoal g;
      g.from = a.from;
      g.tempo = a.tempo;
      g.twitches = a.count;
      return pee_.build(m, g) ? made(pee_.trick()) : failed(pee_.not_made());
    }
    case Kind::Stretch: return said(stretch_.ask(m, stretch_goal(a)), stretch_);
    case Kind::None: break;
  }
  return failed(NotMade(KILO_NOT_MADE_NO_SUCH_MOVE));
}

PlanState TrickMaker::plan(const state::Body& m, const MakeAsk& a) {
  switch (kind_) {
    case Kind::Skill:
      skills_.keep(a.last);
      return said(skills_.plan(m, a.steps), skills_);
    case Kind::Rear: return said(rear_.plan(m, a.steps), rear_);
    case Kind::Stretch:
      if (stretch_.plan(m, a.steps) == PlanState::Planning) return PlanState::Planning;
      // made (or failed, remembered): asking again sets trick(), never while the stretch before it plays
      if (a.plays && a.last == &stretch_.trick()) return PlanState::Planning;
      return said(stretch_.ask(m, stretch_goal(a)), stretch_);
    default: return state();
  }
}

bool TrickMaker::stretch_ahead(const state::Body& m) const { return warm_ && !stretch_.warmed(m, warm_goal_); }
bool TrickMaker::ahead(const state::Body& m) const { return stretch_ahead(m) || !skills_.all_screened(); }

// (Not beside a making of the same engine: it would be the same memory.)
void TrickMaker::plan_ahead(const state::Body& m, uint32_t steps) {
  Budget b(steps);
  const bool making = state() == PlanState::Planning;
  if (stretch_ahead(m) && !(making && kind_ == Kind::Stretch)) stretch_.warm(m, warm_goal_, b.remaining());
  if (!(making && kind_ == Kind::Skill)) skills_.screen_all(m, b.remaining());
}

// ---- who gets which move made ------------------------------------------------------------------------------

void Maker::start(Entry& e) {
  if (player_.busy() && player_.trick() == tricks_.writes(e.kind)) {
    format(e.why_buf, sizeof e.why_buf, "the %s before it plays now", e.a.name);
    return fail(e, e.why_buf);
  }
  step(e, true);
}

// The move of e asked for, or a slice more of it.
void Maker::step(Entry& e, bool begin) {
  e.a.last = player_.trick();
  e.a.plays = player_.busy();
  const PlanState s = begin ? makers_.begin(&e.a, &tricks_) : makers_.go_on(&e.a, &tricks_, slice_left());
  making_ = -1;
  if (s == PlanState::Ready) return ready(e);
  if (s != PlanState::Planning) return fail(e, tricks_.why());
  e.state = PlanState::Planning;
  making_ = (int)(&e - entries_);
}

void Maker::poll() {
  if (making_ >= 0) step(entries_[making_], false);
  makers_.ahead(&tricks_, slice_left());
}

}  // namespace engine
}  // namespace kilo
