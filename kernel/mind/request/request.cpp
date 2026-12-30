#include "request/request.h"
#include "engine/move_records.h"
#include "engine/posture.h"
#include "behaviour/alive.h"
#include "intent/intent.h"
#include "measure/measure.h"
#include "proto/kilo_names.h"
#include "proto/kilo_streams.h"
#include "remote/client.h"
#include "state/kilo.h"
#include "util/fmt.h"
#include "util/str.h"

namespace kilo {
namespace request {

Request Request::play(Asker who, const tricks::Trick& t, bool mirror, uint8_t speed_q6) {
  Request r;
  r.who = who;
  r.what = What::Play;
  r.trick = &t;
  r.mirror = mirror;
  r.speed_q6 = speed_q6;
  return r;
}

Request Request::walking(Asker who, const engine::WalkGoal& g) {
  Request r;
  r.who = who;
  r.what = What::Walk;
  r.walk = g;
  return r;
}

Request Request::goal(Asker who, uint8_t posture, Check check, uint8_t flags, uint8_t ticks) {
  Request r;
  r.who = who;
  r.what = What::Posture;
  r.check = check;
  r.posture = posture;
  r.flags = flags;
  r.ticks = ticks;
  return r;
}

Request Request::making(Asker who, const engine::MakeAsk& a) {
  Request r;
  r.who = who;
  r.what = What::Make;
  r.make = a;
  r.make.asker = (uint8_t)who;
  return r;
}

Request Request::small_move(Asker who, const tricks::Trick& t) {
  Request r = play(who, t);
  r.small = true;
  return r;
}

Request Request::measuring(Asker who) {
  Request r;
  r.who = who;
  r.what = What::Measure;
  return r;
}

Request Request::looking(Asker who, bool on) {
  Request r;
  r.who = who;
  r.what = What::Sight;
  r.on = on;
  return r;
}

Request Request::seeing(Asker who, bool on) {
  Request r = looking(who, on);
  r.what = What::SightUse;
  return r;
}

Request Request::head(Asker who, double pan_deg, double tilt_deg, double dps) {
  Request r;
  r.who = who;
  r.what = What::Head;
  r.pan = pan_deg, r.tilt = tilt_deg, r.dps = dps;
  return r;
}

Requests::Requests(SerialLink& link, engine::Walker& walker, tricks::TrickPlayer& player, const state::Reading& reading,
                   state::Want& want, state::Owner& owner, stream::Runner& loop, Log& log)
    : link_(link), player_(player), log_(log), walker_(walker), makers_(loop), maker_(player, makers_, &log), reading_(reading), want_(want), owner_(owner),
      loop_(loop) {
  want_.set_heard(this);
  maker_.set_battery(this);
  player_.set_ends(this);
  walker_.set_ends(this);
}

// ---- who has the body ---------------------------------------------------------------------------------

state::Turn Requests::turn(uint8_t event, const Request& r, const char* name) const {
  const bool posture = r.what == What::Posture, asked = event == KILO_TURN_EVENT_ASKED;
  state::Turn t;
  t.r.event = event;
  t.r.what = (uint8_t)r.what;
  t.r.asker = (uint8_t)r.who;
  t.r.check = (uint8_t)r.check;
  t.r.posture = posture ? r.posture : state::kNoPosture;
  t.r.flags = (uint8_t)((posture && r.get_up ? KILO_TURN_FLAGS_GET_UP : 0) | (r.by_hand ? KILO_TURN_FLAGS_BY_HAND : 0) | (r.small ? KILO_TURN_FLAGS_SMALL : 0) |
                        (asked && calib() ? KILO_TURN_FLAGS_CALIB : 0) |
                        (asked && r.who == Asker::Startle && alive_ != nullptr && alive_->trick_asked() ? KILO_TURN_FLAGS_PROMISED : 0));
  t.name = name;
  return t;
}

void Requests::tell(const state::Turn& t) {
  if (events_ != nullptr && t.r.event != KILO_TURN_EVENT_WISH) events_->turn(t.r, t.name);
  loop_.run<streams::Arbiter>(++turns_, 0, &owner_, t, reading_, want_.now());
}

state::Ruling Requests::ruled(const Request& r) {
  if (r.what == What::Make) return {};  // working a move out moves nothing
  tell(turn(KILO_TURN_EVENT_ASKED, r, name_of(r)));
  return owner_.ruling();
}

void Requests::given(const Request& r, const char* name, bool no_grant, uint32_t play) {
  state::Turn t = turn(KILO_TURN_EVENT_GIVEN, r, name);
  if (no_grant) t.r.flags |= KILO_TURN_FLAGS_NO_GRANT;
  t.r.id = play;
  tell(t);
}

void Requests::wish_changed() {
  state::Turn t;
  t.r.event = KILO_TURN_EVENT_WISH;
  t.name = want_.name();
  tell(t);
}

namespace {
state::Turn told(uint8_t event, uint8_t what, bool on, uint8_t asker = state::kNobody) {
  state::Turn t;
  t.r.event = event;
  t.r.what = what;
  t.r.asker = asker;
  t.r.flags = on ? KILO_TURN_FLAGS_ON : 0;
  return t;
}
state::Turn over(uint8_t what, uint32_t id) {
  state::Turn t = told(KILO_TURN_EVENT_OVER, what, false);
  t.r.id = id;
  return t;
}
}  // namespace

const char* Requests::self_get_up_held() const {
  Request r = Request::goal(Asker::Mind, KILO_POSTURE_STAND, Check::Planned);
  r.get_up = true;
  const state::Ruling by = owner_.judge(turn(KILO_TURN_EVENT_ASKED, r, ""), reading_);
  return by.reason == KILO_KEY_REASON_LEFT_LYING ? nullptr : by.why;  // (that one is asked for, and refused, once a spell)
}

state::Ruling Requests::self_lie_down_held() const {
  return owner_.mode_refusal(turn(KILO_TURN_EVENT_ASKED, Request::goal(Asker::Mind, KILO_POSTURE_REST, Check::Planned), "").r);
}

void Requests::take(const char* why) {
  switch (owner_.grant() != 0 ? owner_.mover() : (uint8_t)KILO_ACTIVITY_IDLE) {
    case KILO_ACTIVITY_WALK: walker_.abort(); break;  // the stream under him ends, so none restarts it
    case KILO_ACTIVITY_GET_UP:
    case KILO_ACTIVITY_POSTURE_MOVE:
      if (intent_ != nullptr) intent_->cancel(why);
      break;
    case KILO_ACTIVITY_MEASURE:
      if (owner_.leaving()) release(owner_.grant(), KILO_KEY_REASON_NONE, "");
      else if (measure_ != nullptr) measure_->stop(why);
      break;
    default: break;
  }
}

void Requests::released(uint8_t asker, uint32_t id, uint8_t reason, const char* name, const char* why) {
  if (events_ != nullptr)
    events_->request(asker, KILO_REQUEST_WHAT_RELEASE, true, reason, KILO_REQUEST_CHECK_PLANNED, 255, id, name,
                     why != nullptr ? why : "");
  note();
}

void Requests::release(uint32_t grant, uint8_t reason, const char* why) {
  if (!owner_.holds(grant)) return;  // somebody has taken him since
  const uint8_t asker = owner_.asker(), what = owner_.mover();
  char name[24];
  format(name, sizeof name, "%s", owner_.mover_name());
  tell(over(what, grant));
  released(asker, grant, reason, name, why);
}

void Requests::release_posture(uint8_t reason, const char* why) {
  if (owner_.posing()) release(owner_.grant(), reason, why);
}

void Requests::walk_ended(uint8_t reason, const char* why) {
  if (owner_.walking()) release(owner_.grant(), reason, why);
}

void Requests::play_ended(const tricks::PlayResult& r, uint8_t end_posture) {
  const uint8_t asker = owner_.play_asker();
  const bool ours = owner_.plays(r.play);
  // done or stopped it left him in its end posture: what was asked, for the posture
  const bool there = r.state == tricks::PlayState::Done && (r.reason == tricks::kDone || r.reason == tricks::kStopped);
  if (asking_ != nullptr)
    asking_->play_ended(there, there ? end_posture : state::kNoPosture, ours ? asker : state::kNobody);
  // (a move that had the head has let go of it: with no look in force it goes to the posture's own, at the rate of his looks)
  if (there) head_rest(end_posture);
  if (!ours) return;
  char name[24];
  format(name, sizeof name, "%s", owner_.play_name());
  tell(over(owner_.small_move() ? KILO_ACTIVITY_IDLE_MOVE : KILO_ACTIVITY_TRICK, r.play));
  if (owner_.grant() != 0) {  // a step of a posture move: he is still the move's
    note();
    return;
  }
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* why = "";
  if (r.state != tricks::PlayState::Done) {
    reason = KILO_KEY_REASON_OTHER;
    why = r.error;
  } else if (r.reason != tricks::kDone) {
    reason = r.reason == tricks::kFell                         ? KILO_KEY_REASON_FALLEN
             : r.reason != tricks::kStopped                    ? KILO_KEY_REASON_BOARD
             : r.off_balance                                   ? KILO_KEY_REASON_MODEL
             : r.stop_cause == KILO_STOP_CAUSE_REPLACED        ? KILO_KEY_REASON_REPLACED
             : r.stop_cause == KILO_STOP_CAUSE_NO_SENSOR       ? KILO_KEY_REASON_NO_SENSOR
                                                               : KILO_KEY_REASON_STOPPED;
    why = r.guard != nullptr ? r.guard : tricks::done_reason_name(r.reason);
  }
  released(asker, r.play, reason, name, why);
}

void Requests::leaving(uint32_t grant) {
  if (owner_.holds(grant)) tell(told(KILO_TURN_EVENT_LEAVING, 0, true));
}

void Requests::posture_still(bool still) {
  if (!owner_.posing()) return;
  if (owner_.settling() != still) tell(told(KILO_TURN_EVENT_STEP, 0, still));
  note();
}

void Requests::mode(uint8_t what, bool on, uint8_t asker) {
  if (owner_.on(what) == on) return;
  const bool was = owner_.laptop();
  tell(told(KILO_TURN_EVENT_MODE, what, on, asker));
  if (!was && owner_.laptop() && (owner_.measuring() || (owner_.posing() && owner_.asker() != KILO_REQUEST_ASKER_LAPTOP)))
    take("a laptop client took the body");
  if (!was && owner_.laptop() && owner_.walking() && owner_.asker() != KILO_REQUEST_ASKER_LAPTOP)
    walker_.halt(KILO_KEY_REASON_REPLACED);  // no key could stop it
  note();
}

void Requests::board(bool connected) {
  if (reading_.count != board_count_ || connected != board_connected_) {
    board_count_ = reading_.count;
    board_connected_ = connected;
    const uint16_t was = owner_.flags();
    const state::Turn t = told(KILO_TURN_EVENT_BOARD, 0, connected);
    loop_.run<streams::Arbiter>(++turns_, 0, &owner_, t, reading_, want_.now());
    if (owner_.flags() != was && events_ != nullptr) events_->turn(t.r, "");
  }
  note();
}

void Requests::note() {
  if (events_ == nullptr) return;
  const kilo_now_activity_t a = owner_.now();
  const char* name = owner_.name();
  if (noted_once_ && a.holder == noted_.holder && a.asker == noted_.asker && a.flags == noted_.flags &&
      str_eq(name, noted_name_))
    return;
  noted_once_ = true;
  noted_ = a;
  format(noted_name_, sizeof noted_name_, "%s", name);
  events_->activity(a, noted_name_);
}

// ---- the requests -------------------------------------------------------------------------------------

uint16_t Requests::move_min_mv(const char* move, uint16_t* plays) const {
  if (moves_ == nullptr) {
    if (plays != nullptr) *plays = 0;
    return 0;
  }
  return power::move_min_mv(*moves_, battery_ != nullptr ? battery_->marks().empty_mv : 0, move, tricks::move_design(move), plays);
}

bool Requests::battery_allows(const char* move, char* why, uint32_t n) {
  if (battery_ == nullptr) return true;  // nothing to judge by (a rig without a mind)
  const BodyState& b = link_.state();
  if (b.has_telemetry && battery_->usb()) return true;  // on USB power
  uint16_t mv = 0;
  bool at_rest = false;
  battery_->judge_mv(&mv, &at_rest);
  uint16_t plays = 0;
  uint16_t need = move_min_mv(move, &plays);
  if (b.has_telemetry && mv >= need) return true;
  power::battery_refusal(why, n, mv, at_rest, need, plays);
  if (events_ != nullptr) {
    events_->pack_refused({mv, at_rest, need, plays}, move);
    events_->move_refused(move, why);
  }
  return false;
}

bool Requests::battery_low_for(const char* move) {
  return link_.state().has_telemetry && !battery_allows(move, battery_why_, sizeof battery_why_);
}

Answer Requests::refuse(uint8_t reason, const char* why) {
  Answer a;
  a.reason = reason;
  a.detail = why != nullptr ? why : "";
  return a;
}

// No move plays on an attitude that is not to be believed (cross/settle.h): the watch could not hold him to the model.
Answer Requests::unbelieved(bool lying_down) const {
  Answer a;
  a.accepted = !reading_.any() || reading_.settled || (reading_.failed() && lying_down);
  if (a.accepted) return a;
  a.reason = reading_.failed() ? KILO_KEY_REASON_NO_SENSOR : KILO_KEY_REASON_BOARD;
  a.detail = reading_.failed() ? "his motion sensor has failed: he can only lie down" : "which way up he is is not known yet: his board has just started";
  return a;
}

Answer Requests::start_play(const Request& r) {
  const bool lying_down = r.who == Asker::Intent && r.trick != nullptr && r.trick->end_posture == KILO_POSTURE_REST;
  if (const Answer no = unbelieved(lying_down); !no.accepted) return no;
  const char* why = nullptr;
  state::Moment from;
  const bool known = asking_ != nullptr && state::moment_now(asking_->now(), reading_, sent_, &from);
  uint32_t play = r.trick != nullptr ? player_.start(*r.trick, known ? &from : nullptr, r.mirror, r.speed_q6, &why) : 0;
  if (play == 0) return refuse(KILO_KEY_REASON_OTHER, r.trick == nullptr ? "no trick" : why);
  given(r, r.trick->name, false, play);
  if (r.who != Asker::Intent) take("a trick started");
  if (asking_ != nullptr) asking_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  a.id = play;
  return a;
}

Answer Requests::start_walk(const Request& r) {
  const char* name = r.walk.gait != nullptr ? r.walk.gait->name : "walk";
  if (const Answer no = unbelieved(false); !no.accepted && (reading_.failed() || !owner_.walking())) return no;
  if (!owner_.walking() && battery_low_for(name)) return refuse(KILO_KEY_REASON_BATTERY, battery_why_);
  const char* why = walker_.start(r.walk);
  if (why != nullptr) return refuse(KILO_KEY_REASON_WALK, why);
  if (!owner_.walking()) take("a walk started");
  given(r, name);
  if (asking_ != nullptr) asking_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  a.id = owner_.grant();
  return a;
}

Answer Requests::latch(const Request& r) {
  if (link_.state().proto_ok == 0) return refuse(KILO_KEY_REASON_NO_BODY, "protocol mismatch: refusing to drive");
  // (the board's own change, REST and the steps of a move of the mind's apart, needs an attitude as a play does)
  if (r.check == Check::Unchecked && r.posture != KILO_POSTURE_REST && r.who != Asker::Intent && r.who != Asker::Measure && reading_.failed())
    return unbelieved(false);
  // the board's own change takes the legs from whatever had them
  if (r.who != Asker::Intent && r.who != Asker::Measure) take("another posture was asked for");
  if (!send_posture(link_, r.posture, r.ticks, r.flags)) return refuse(KILO_KEY_REASON_OTHER, "the link refused SET_POSTURE");
  unchecked_ += r.check == Check::Unchecked;
  if (r.check == Check::Unchecked || r.check == Check::Judged) follow_board(r);
  given(r, name_of(r), true);
  // an intent's own goal: who asked the intent
  if (asking_ != nullptr) asking_->asked_by(r.who == Asker::Intent ? owner_.asker() : (uint8_t)r.who);
  Answer a;
  a.accepted = true;
  return a;
}

// (From where the posture asked before has him: where nothing says, limp or after a fall, nothing can be followed.)
void Requests::follow_board(const Request& r) {
  board_ask_.id++;
  board_ask_.trick = &board_trick_;
  board_posture_ = r.posture;
  board_on_ = asking_ != nullptr && !reading_.limp() && state::moment_now(asking_->now(), reading_, sent_, &board_ask_.from) &&
              engine::board_change(body(), r.posture, r.ticks, &board_frame_, &board_trick_);
  board_ask_.known = board_on_;
}

void Requests::foresee_board() {
  if (!board_on_ || engine::slice_left() == 0) return;
  board_ask_.steps = engine::slice_left();
  loop_.run<streams::MovePredict>(board_ask_.id, 0, &board_predictor_, board_ask_);
  if (board_predictor_.state() == engine::PlanState::Planning) return;
  board_on_ = false;
  engine::CheckAsk ask;
  ask.trick = &board_trick_;
  ask.evidence = player_.evidence();
  engine::Checked found;
  loop_.run<streams::MoveCheck>(board_ask_.id, 0, &found, ask, board_predictor_);
  if (events_ != nullptr)
    events_->foreseen(kilo_posture_name(board_posture_), engine::foresee_record(0, board_ask_, tricks::kSpeedUnity, false),
                      engine::foreseen_record(0, board_predictor_), engine::check_record(0, found));
}

Answer Requests::start_measure(const Request& r) {
  take("the self-measurement started");
  given(r, name_of(r));
  Answer a;
  a.accepted = true;
  a.id = owner_.grant();
  return a;
}

Answer Requests::start_make(const Request& r) {
  Answer a;
  a.id = maker_.ask(r.make);
  if (maker_.state(a.id) != engine::PlanState::Failed) {
    a.accepted = true;
    return a;
  }
  a.reason = maker_.reason(a.id);
  a.detail = maker_.why(a.id);
  return a;
}

const char* Requests::name_of(const Request& r) const {
  switch (r.what) {
    case What::Play: return r.trick != nullptr ? r.trick->name : "";
    case What::Walk: return r.walk.gait != nullptr ? r.walk.gait->name : "";
    case What::Posture: return kilo_posture_name(r.posture);
    case What::Make: return r.make.name;
    case What::Measure: return "measure";
    case What::Sight: return r.on ? "session on" : "session off";
    case What::SightUse: return r.on ? "sight on" : "sight off";
    case What::Head: return "look";
    case What::Release: break;
  }
  return "";
}

void Requests::record(const Request& r, const Answer& a, const char* name) {
  asked_[(int)r.who]++;
  if (!a.accepted) refused_[(int)r.who]++;
  last_ = a;
  if (events_ == nullptr) return;
  events_->request((uint8_t)r.who, (uint8_t)r.what, a.accepted, a.accepted ? (uint8_t)KILO_KEY_REASON_NONE : a.reason,
                   (uint8_t)r.check, r.what == What::Posture ? r.posture : (uint8_t)255, a.id, name, a.detail);
}

Answer Requests::look(const Request& r) {
  // No picture is recorded of him lying there: not in maintenance, not limp, not asleep.
  if (r.on && owner_.maintenance()) return refuse(KILO_KEY_REASON_MAINTENANCE, "in maintenance no picture is recorded");
  if (r.on && owner_.limp()) return refuse(KILO_KEY_REASON_LIMP, "he is limp: no picture is recorded");
  if (r.on && owner_.asleep()) return refuse(KILO_KEY_REASON_ASLEEP, "he is asleep: no picture is recorded");
  Answer a = refuse(KILO_KEY_REASON_OTHER, "nothing looks at pictures");
  if (look_ != nullptr) a.reason = look_(look_ctx_, r.on, r.what == What::Sight, &a.detail);
  if (look_ == nullptr || a.reason != KILO_KEY_REASON_NONE) return a;
  a = Answer();
  a.accepted = true;
  return a;
}

// A look moves his head and nothing else: no grant, and nobody's move is stopped for it. Who holds him by a mode keeps
// his head too. While a move of his own plays, its keys have the head: the board holds the look until the move is over
// (wire.toml SET_HEAD), so whoever needs the head now waits for that end (behaviour/explore.h does). Every SET_HEAD the
// mind sends is asked here, at the rate of his looks (head_rate()) unless the asker names a slower one (a measuring sweep).
Answer Requests::head(const Request& r) {
  if (owner_.maintenance()) return refuse(KILO_KEY_REASON_MAINTENANCE, state::Owner::words(KILO_ACTIVITY_MAINTENANCE));
  if (owner_.linkless()) return refuse(KILO_KEY_REASON_HELD, state::Owner::words(owner_.holder()));
  if (owner_.laptop() && r.who != Asker::Laptop) return refuse(KILO_KEY_REASON_LAPTOP, state::Owner::words(KILO_ACTIVITY_LAPTOP));
  if (!client_look(link_, r.pan, r.tilt, r.dps > 0 ? r.dps : head_rate())) return refuse(KILO_KEY_REASON_OTHER, "the link refused SET_HEAD");
  head_asked_ = true, head_by_ = r.who;
  Answer a;
  a.accepted = true;
  return a;
}

void Requests::head_rest(uint8_t posture) {
  if (head_asked_ || owner_.maintenance() || owner_.linkless() || owner_.laptop()) return;
  const int row = engine::posture_row(posture);
  if (row < 0) return;
  client_look(link_, engine::kPostureRows[row].ang[engine::kPan], engine::kPostureRows[row].ang[engine::kTilt], head_rate());
}

void Requests::head_release(Asker who) {
  if (!head_asked_ || head_by_ != who) return;
  head_asked_ = false;
  // (where he is, or is on his way to: what was last asked of his body, else what the estimate has him in)
  const uint8_t asked = asking_ != nullptr ? asking_->now().posture : state::kNoPosture;
  head_rest(asked != state::kNoPosture ? asked : sensed_ != nullptr ? sensed_->where() : (uint8_t)KILO_POSTURE_STAND);
}

namespace {
constexpr const char* kBoardHasHim = "his board lays him down on a low battery or a lost link, and he fell";
}  // namespace

Answer Requests::ask(const Request& r) {
  Answer a;
  const state::Ruling by = r.what == What::Sight || r.what == What::SightUse || r.what == What::Head ? state::Ruling() : ruled(r);
  if (by.why != nullptr) a = refuse(by.reason, by.why);
  else if (board_has_him() && (r.what == What::Play || r.what == What::Walk)) a = refuse(KILO_KEY_REASON_BOARD, kBoardHasHim);
  else switch (r.what) {
    case What::Play: a = start_play(r); break;
    case What::Walk: a = start_walk(r); break;
    case What::Posture: a = latch(r); break;
    case What::Make: a = start_make(r); break;
    case What::Measure: a = start_measure(r); break;
    case What::Sight:
    case What::SightUse: a = look(r); break;
    case What::Head: a = head(r); break;
    case What::Release: a = refuse(KILO_KEY_REASON_OTHER, "not something to ask for"); break;
  }
  record(r, a, name_of(r));
  note();
  return a;
}

Answer Requests::change_coming(const Request& r) {
  Answer a;
  if (owner_.coming(KILO_WANT_KIND_WALK)) {
    given(r, name_of(r), true);
    a.accepted = true;
    a.detail = "the walk on its way, changed";
  } else {
    a = refuse(KILO_KEY_REASON_WALK, "no walk is on its way");
  }
  record(r, a, name_of(r));
  return a;
}

const char* Requests::down_refusal() {
  if (sensed_ == nullptr) return nullptr;
  const char* words = sensed_->down_words();
  if (words == nullptr) return nullptr;
  format(down_why_, sizeof down_why_, "%s: only the get-up moves him from there", words);
  return down_why_;
}

Answer Requests::pose(const Request& r, intent::State goal, int8_t balance, const char* words, double tempo, bool get_up) {
  const char* why = nullptr;
  // (the get-up asks for its own, each try: intent.cpp; lying down is never refused; where he is already, nothing moves)
  const char* move = get_up || goal == intent::State::Resting || (sensed_ != nullptr && sensed_->is() == goal) ? nullptr : engine::posture_move(intent::posture_of(goal));
  if (move != nullptr && battery_low_for(move)) return refuse(KILO_KEY_REASON_BATTERY, battery_why_);
  if (!intent_->be(goal, balance, words, &why, (planner::real)tempo, get_up)) return refuse(KILO_KEY_REASON_OTHER, why);
  if (!owner_.posing()) take("a posture was asked for");
  given(r, intent::state_name(goal));
  Answer a;
  a.accepted = true;
  a.id = owner_.grant();
  return a;
}

Answer Requests::be(Asker who, intent::State goal, int8_t balance, const char* words, double tempo) {
  Request r = Request::goal(who, intent::posture_of(goal), Check::Planned, balance == 1 ? KILO_POSTURE_FLAGS_BALANCE : 0);
  Answer a;
  const state::Ruling by = ruled(r);
  const char* down = down_refusal();
  if (by.why != nullptr) a = refuse(by.reason, by.why);
  else if (intent_ == nullptr) a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  else if (down != nullptr) a = refuse(KILO_KEY_REASON_FALLEN, down);
  else if (reading_.failed() && (goal != intent::State::Resting || reading_.limp())) a = unbelieved(false);  // (settling, it waits for him to come to rest)
  else a = pose(r, goal, balance, words, tempo, false);
  // (the head goes there by itself, at the rate of his looks, unless a look is in force: the move does not drive it)
  if (a.accepted) head_rest(r.posture);
  record(r, a, name_of(r));
  note();
  return a;
}

Answer Requests::get_up(Asker who, const char* words, bool by_hand) {
  Request r = Request::goal(who, KILO_POSTURE_STAND, Check::Planned);
  r.get_up = true;
  r.by_hand = by_hand;
  Answer a;
  intent::State st = sensed_ != nullptr ? sensed_->is() : intent::State::Unknown;
  intent::State from = st == intent::State::Moving && sensed_ != nullptr ? sensed_->estimator.resting() : st;
  if (intent_ == nullptr) {
    a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  } else if (sensed_ == nullptr || !sensed_->down() || !intent::get_up_from(from)) {
    format(down_why_, sizeof down_why_, "he is %s: the get-up is only from a side or his back", intent::state_name(st));
    a = refuse(KILO_KEY_REASON_NOT_DOWN, down_why_);
  } else if (const state::Ruling by = ruled(r); by.why != nullptr) {
    a = refuse(by.reason, by.why);
  } else if (reading_.failed()) {
    a = unbelieved(false);
  } else if (board_has_him()) {
    a = refuse(KILO_KEY_REASON_BOARD, kBoardHasHim);
  } else {
    a = pose(r, intent::State::Standing, -1, words, 1, true);
  }
  record(r, a, name_of(r));
  note();
  return a;
}

Answer Requests::posture(Asker who, const char* name, int8_t balance, const char* words, double tempo) {
  intent::State goal = str_eq(name, "stand") || str_eq(name, "balance") ? intent::State::Standing
                       : str_eq(name, "sit")                            ? intent::State::Sitting
                       : str_eq(name, "rest")                           ? intent::State::Resting
                                                                        : intent::State::Unknown;
  if (goal != intent::State::Unknown) {
    if (str_eq(name, "balance") && balance < 0) balance = 1;
    // a trick playing (not an intent's move): the posture waits for its end, as a SET_POSTURE goal always
    // has (the player holds it back), then goes the same way (poll()); one of the alive layer's small moves
    // is stopped for it at once (back to its posture over a few ticks)
    if (alive_ != nullptr && owner_.small_move()) alive_->stop();
    if (owner_.playing() && !owner_.posing()) {
      deferred_ = {true, false, who, goal, balance, tempo};
      format(deferred_words_, sizeof deferred_words_, "%s", words != nullptr ? words : "");
      Request r = Request::goal(who, intent::posture_of(goal), Check::Planned,
                                balance == 1 ? KILO_POSTURE_FLAGS_BALANCE : 0);
      Answer a;
      a.accepted = true;
      a.detail = "once the trick playing has ended";
      given(r, name_of(r), true);
      record(r, a, name_of(r));
      return a;
    }
    deferred_.on = false;
    return be(who, goal, balance, words, tempo);
  }
  // the board's own state: its own transition, unchecked (LIMP: nothing pushes)
  int code = posture_code(name);
  bool flag = balance == 1;
  Request r = Request::goal(who, code < 0 ? (uint8_t)255 : (uint8_t)code,
                            code == KILO_POSTURE_LIMP ? Check::Limp : Check::Unchecked,
                            flag ? KILO_POSTURE_FLAGS_BALANCE : 0);
  if (code < 0) {
    Answer a = refuse(KILO_KEY_REASON_OTHER, "no such posture");
    record(r, a, name);
    return a;
  }
  const char* down = code != KILO_POSTURE_LIMP ? down_refusal() : nullptr;
  if (down != nullptr) {  // the board's own change from the floor: round the get-up
    Answer a = refuse(KILO_KEY_REASON_FALLEN, down);
    record(r, a, name);
    return a;
  }
  return ask(r);
}

Answer Requests::startle(const char* tree, bool sitting) {
  const Request r = sitting ? Request::goal(Asker::Startle, KILO_POSTURE_SIT, Check::Planned)
                            : Request::goal(Asker::Startle, KILO_POSTURE_STAND, Check::Planned, KILO_POSTURE_FLAGS_BALANCE);
  const state::Ruling by = tree != nullptr ? state::Ruling{KILO_KEY_REASON_HELD, tree} : ruled(r);
  if (by.why != nullptr) {
    const Answer a = refuse(by.reason, by.why);
    record(r, a, name_of(r));
    return a;
  }
  // sitting already: the lean back he has (over one of his small moves too); on his way there or in a trick, the sit
  if (sitting && (owner_.small_move() || (!owner_.playing() && sensed_ != nullptr && sensed_->where() == KILO_POSTURE_SIT)) &&
      lean_back(Asker::Startle)) {
    Answer a;
    a.accepted = true;
    return a;  // (its play is recorded as it is asked)
  }
  if (owner_.trick() && !owner_.posing()) stop_play(tricks::TrickPlayer::kTrickStopTicks, KILO_STOP_CAUSE_REPLACED);
  return posture(Asker::Startle, sitting ? "sit" : "stand", sitting ? -1 : 1, "startled");
}

bool Requests::lean_back(Asker who) {
  if (alive_ == nullptr) return false;
  if (!owner_.small_move()) return alive_->flinch(who);
  stop_play();
  deferred_ = {true, true, who, intent::State::Unknown, -1, 1.0};
  return true;
}

void Requests::poll() {
  if (deferred_.on && !owner_.playing()) {  // a posture asked while a trick played: now
    deferred_.on = false;
    if (deferred_.lean) alive_->flinch(deferred_.who);
    else be(deferred_.who, deferred_.goal, deferred_.balance, deferred_words_, deferred_.tempo);
  }
  note();
}

void Requests::what_plays(char* out, uint32_t n, uint64_t now) const {
  if (owner_.playing())
    format(out, n, "playing %s (%u ms in)", owner_.play_name(),
           player_.played_at_us() != 0 && now > player_.played_at_us()
               ? (unsigned)((now - player_.played_at_us()) / 1000u)
               : 0u);
  else if (owner_.walking())
    format(out, n, "walking");
  else if (owner_.posing() && !owner_.settling())
    format(out, n, "a posture move");
  else
    format(out, n, "at rest");
}

void Requests::halt_walk(uint8_t reason) { walker_.halt(reason); }

void Requests::abort_walk(const char* why, bool asked) { walker_.abort(why, asked); }

void Requests::stop_play(int transition_ticks, uint8_t cause) { player_.stop(transition_ticks, cause); }

void Requests::cancel_intent(const char* why, uint8_t reason, uint8_t cause) {
  if (owner_.posing()) intent_->cancel(why, reason, cause);
}

void Requests::cancel_play() { player_.cancel(); }

}  // namespace request
}  // namespace kilo
