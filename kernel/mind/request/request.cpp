#include "request/request.h"
#include "behaviour/alive.h"
#include "intent/intent.h"
#include "measure/measure.h"
#include "proto/kilo_names.h"
#include "remote/client.h"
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

Request Request::making(Asker who, const engine::MoveAsk& a) {
  Request r;
  r.who = who;
  r.what = What::Make;
  r.make = a;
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

Requests::Requests(SerialLink& link, engine::Walker& walker, tricks::TrickPlayer& player, state::Owner& owner, Log& log)
    : link_(link), player_(player), log_(log), walker_(walker), maker_(player, &log), owner_(owner) {
  maker_.set_battery(this);
  player_.set_ends(this);
  walker_.set_ends(this);
}

// ---- who has the body ---------------------------------------------------------------------------------

namespace {
// Who gives way to whom: equal or higher takes the body, lower waits for it to be free.
int rank(uint8_t asker) {
  switch (asker) {
    case KILO_REQUEST_ASKER_IDLE:
    case KILO_REQUEST_ASKER_SLEEP: return 0;
    case KILO_REQUEST_ASKER_BEHAVIOUR:
    case KILO_REQUEST_ASKER_STARTLE:
    case KILO_REQUEST_ASKER_MIND: return 1;
    default: return 2;  // a person (a key, the laptop, the self-measurement he asked for) and the guard
  }
}

// It lays him down and no more: what goes in maintenance, and while he is frozen.
bool settles(const Request& r) {
  if (r.what != What::Posture || r.get_up) return false;
  return r.posture == KILO_POSTURE_LIMP || (r.posture == KILO_POSTURE_REST && state::Owner::person((uint8_t)r.who));
}
}  // namespace

const char* Requests::refusal(const Request& r, uint8_t* reason) const {
  const state::Owner& o = owner_;
  if (r.what == What::Make) return nullptr;  // working a move out moves nothing
  // a step of the move that has him
  if (r.who == Asker::Intent && o.posing()) return nullptr;
  if (r.who == Asker::Measure && r.what == What::Posture && o.measuring()) return nullptr;
  *reason = KILO_KEY_REASON_HELD;
  if (r.who == Asker::Intent || (r.who == Asker::Measure && r.what == What::Posture)) return "it has the body no more";
  if (o.linkless()) return state::Owner::words(o.has(KILO_ACTIVITY_FLAGS_FLASH) ? KILO_ACTIVITY_FLASH : KILO_ACTIVITY_UPDATE);
  if ((o.maintenance() || (o.frozen() && !state::Owner::person((uint8_t)r.who))) && !settles(r)) {
    *reason = o.maintenance() ? KILO_KEY_REASON_MAINTENANCE : KILO_KEY_REASON_FROZEN;
    return state::Owner::words(o.maintenance() ? KILO_ACTIVITY_MAINTENANCE : KILO_ACTIVITY_FROZEN);
  }
  if (o.laptop() && r.who != Asker::Laptop && !o.maintenance()) {  // (maintenance lays him down whoever has him)
    *reason = KILO_KEY_REASON_LAPTOP;
    return state::Owner::words(KILO_ACTIVITY_LAPTOP);
  }
  if (r.who == Asker::Startle) {
    if (o.asleep()) return state::Owner::words(KILO_ACTIVITY_ASLEEP);
    if (o.want_.pending() || state::Owner::person(o.asker()) || (alive_ != nullptr && alive_->trick_asked()))
      return "what a person asked for";
  }
  const BodyState& b = link_.state();
  const int mode = b.has_telemetry ? b.telemetry.mode : -1;
  if (r.what == What::Play || r.what == What::Walk) {
    if (mode == KILO_MODE_LIMP) return "the servos are off: a posture first";
    if (calib()) return "he holds the calibration pose: a posture first";
  }
  // the board's own change (REST, where he lies in LIMP and before a restart, apart): not from there either
  if (r.what == What::Posture && r.check == Check::Unchecked && r.posture != KILO_POSTURE_REST) {
    if (mode == KILO_MODE_LIMP) return "the servos are off: stand, sit or rest first";
    if (calib() && r.posture != KILO_POSTURE_CALIB) return "he holds the calibration pose: stand first";
  }
  const bool get_up = r.what == What::Posture && r.get_up;
  if (o.playing() && (r.what != What::Posture || get_up)) return "a trick is still playing: stop it first";
  if (o.mover() == KILO_ACTIVITY_IDLE)
    return get_up && r.who == Asker::Mind && o.want_.pending() ? "a wish on its way (it asks the get-up itself)" : nullptr;
  if (o.measuring()) return o.body_.leaving ? nullptr : "the self-measurement is running";
  if (get_up && r.who == Asker::Mind) return state::Owner::words(o.mover());
  // where he is on his way to already: the same wish
  if (r.what == What::Posture && r.check == Check::Planned && o.posing_to(r.posture)) return nullptr;
  if (rank((uint8_t)r.who) < rank(o.asker())) return state::Owner::words(o.mover());
  return nullptr;
}

const char* Requests::self_get_up_held() const {
  Request r = Request::goal(Asker::Mind, KILO_POSTURE_STAND, Check::Planned);
  r.get_up = true;
  uint8_t reason = 0;
  return refusal(r, &reason);
}

uint32_t Requests::grant(uint8_t what, uint8_t asker, const char* name, uint8_t posture) {
  state::Owner::Body& b = owner_.body_;
  b = state::Owner::Body();
  b.id = ++grants_;
  b.what = what;
  b.asker = asker;
  b.posture = posture;
  format(b.name, sizeof b.name, "%s", name != nullptr ? name : "");
  return b.id;
}

void Requests::take(const char* why) {
  switch (owner_.body_.id != 0 ? owner_.body_.what : (uint8_t)KILO_ACTIVITY_IDLE) {
    case KILO_ACTIVITY_WALK: walker_.abort(); break;  // the stream under him ends, so none restarts it
    case KILO_ACTIVITY_GET_UP:
    case KILO_ACTIVITY_POSTURE_MOVE:
      if (intent_ != nullptr) intent_->cancel(why);
      break;
    case KILO_ACTIVITY_MEASURE:
      if (owner_.body_.leaving) release(owner_.body_.id, KILO_KEY_REASON_NONE, "");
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
  const state::Owner::Body was = owner_.body_;
  owner_.body_ = state::Owner::Body();
  released(was.asker, was.id, reason, was.name, why);
}

void Requests::release_posture(uint8_t reason, const char* why) {
  if (owner_.posing()) release(owner_.body_.id, reason, why);
}

void Requests::walk_ended(uint8_t reason, const char* why) {
  if (owner_.walking()) release(owner_.body_.id, reason, why);
}

void Requests::play_ended(const tricks::PlayResult& r, uint8_t end_posture) {
  const state::Owner::Play was = owner_.play_;
  const bool ours = owner_.plays(r.play);
  // done or stopped it left him in its end posture: what was asked, for the posture
  const bool there = r.state == tricks::PlayState::Done && (r.reason == tricks::kDone || r.reason == tricks::kStopped);
  if (asking_ != nullptr)
    asking_->play_ended(there, there ? end_posture : state::kNoPosture, ours ? was.asker : state::kNobody);
  if (!ours) return;
  owner_.play_ = state::Owner::Play();
  if (owner_.body_.id != 0) {  // a step of a posture move: he is still the move's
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
                                                               : KILO_KEY_REASON_STOPPED;
    why = r.guard != nullptr ? r.guard : tricks::done_reason_name(r.reason);
  }
  released(was.asker, was.id, reason, was.name, why);
}

void Requests::leaving(uint32_t grant) {
  if (owner_.holds(grant)) owner_.body_.leaving = true;
}

void Requests::posture_still(bool still) {
  if (!owner_.posing()) return;
  owner_.body_.still = still;
  note();
}

void Requests::mode(uint8_t what, bool on, uint8_t asker) {
  const uint8_t bit = what == KILO_ACTIVITY_FLASH       ? state::Owner::kFlash
                      : what == KILO_ACTIVITY_UPDATE    ? state::Owner::kUpdate
                      : what == KILO_ACTIVITY_LAPTOP    ? state::Owner::kLaptop
                      : what == KILO_ACTIVITY_FROZEN    ? state::Owner::kFrozen
                      : what == KILO_ACTIVITY_BEHAVIOUR ? state::Owner::kBehaviour
                      : what == KILO_ACTIVITY_MAINTENANCE ? state::Owner::kMaintenance
                                                        : state::Owner::kAsleep;
  if (((owner_.modes_ & bit) != 0) == on) return;
  const bool was = owner_.laptop();
  owner_.modes_ = (uint8_t)(on ? owner_.modes_ | bit : owner_.modes_ & ~bit);
  if (bit == state::Owner::kMaintenance && !on) owner_.modes_ |= state::Owner::kLeftLying;
  if (bit == state::Owner::kBehaviour && on && state::Owner::person(asker)) owner_.modes_ &= (uint8_t)~state::Owner::kLeftLying;
  if (!was && owner_.laptop() && (owner_.measuring() || (owner_.posing() && owner_.asker() != KILO_REQUEST_ASKER_LAPTOP)))
    take("a laptop client took the body");
  if (!was && owner_.laptop() && owner_.walking() && owner_.asker() != KILO_REQUEST_ASKER_LAPTOP)
    walker_.halt(KILO_KEY_REASON_REPLACED);  // no key could stop it
  note();
}

void Requests::board(bool connected) {
  const BodyState& b = link_.state();
  const uint8_t mode = b.telemetry.mode;
  const uint16_t t = b.telemetry.flags;
  uint16_t f = 0;
  if (b.has_telemetry && state::Owner::board_moves(mode)) f |= KILO_ACTIVITY_FLAGS_BOARD;
  if (!b.has_telemetry || !connected || mode == KILO_MODE_LIMP || !(t & KILO_TELEMETRY_FLAGS_SERVOS_POWERED))
    f |= KILO_ACTIVITY_FLAGS_LIMP;
  if (b.has_telemetry && ((t & KILO_TELEMETRY_FLAGS_STREAM) || mode == KILO_MODE_STREAM)) f |= KILO_ACTIVITY_FLAGS_STREAM;
  owner_.board_ = f;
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
  if (events_ != nullptr) events_->move_refused(move, why);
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

Answer Requests::start_play(const Request& r) {
  const char* why = nullptr;
  uint32_t play = r.trick != nullptr ? player_.start(*r.trick, r.mirror, r.speed_q6, &why) : 0;
  if (play == 0) return refuse(KILO_KEY_REASON_OTHER, r.trick == nullptr ? "no trick" : why);
  owner_.play_ = state::Owner::Play();
  owner_.play_.id = play;
  owner_.play_.asker = (uint8_t)r.who;
  owner_.play_.small = r.small;
  format(owner_.play_.name, sizeof owner_.play_.name, "%s", r.trick->name);
  if (r.who != Asker::Intent) take("a trick started");
  if (asking_ != nullptr) asking_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  a.id = play;
  return a;
}

Answer Requests::start_walk(const Request& r) {
  const char* name = r.walk.gait != nullptr ? r.walk.gait->name : "walk";
  if (!owner_.walking() && battery_low_for(name)) return refuse(KILO_KEY_REASON_BATTERY, battery_why_);
  const char* why = walker_.start(r.walk);
  if (why != nullptr) return refuse(KILO_KEY_REASON_WALK, why);
  if (owner_.walking()) {  // the same walk, changed: whoever changed it answers for it now
    owner_.body_.asker = (uint8_t)r.who;
    format(owner_.body_.name, sizeof owner_.body_.name, "%s", name);
  } else {
    take("a walk started");
    grant(KILO_ACTIVITY_WALK, (uint8_t)r.who, name);
  }
  if (asking_ != nullptr) asking_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  a.id = owner_.body_.id;
  return a;
}

Answer Requests::latch(const Request& r) {
  if (link_.state().proto_ok == 0) return refuse(KILO_KEY_REASON_NO_BODY, "protocol mismatch: refusing to drive");
  // the board's own change takes the legs from whatever had them
  if (r.who != Asker::Intent && r.who != Asker::Measure) take("another posture was asked for");
  if (!send_posture(link_, r.posture, r.ticks, r.flags)) return refuse(KILO_KEY_REASON_OTHER, "the link refused SET_POSTURE");
  if (r.check == Check::Unchecked) unchecked_++;
  // an intent's own goal: who asked the intent
  if (asking_ != nullptr) asking_->asked_by(r.who == Asker::Intent ? owner_.asker() : (uint8_t)r.who);
  Answer a;
  a.accepted = true;
  return a;
}

Answer Requests::start_measure(const Request& r) {
  take("the self-measurement started");
  Answer a;
  a.accepted = true;
  a.id = grant(KILO_ACTIVITY_MEASURE, (uint8_t)r.who, "measure");
  return a;
}

Answer Requests::start_make(const Request& r) {
  Answer a;
  a.id = maker_.ask(r.make);
  if (maker_.state(a.id) != engine::PlanState::Failed) {
    a.accepted = true;
    return a;
  }
  a.reason = maker_.battery_refused(a.id) ? (uint8_t)KILO_KEY_REASON_BATTERY : (uint8_t)KILO_KEY_REASON_MODEL;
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
    case What::Release: break;
  }
  return "";
}

void Requests::record(const Request& r, const Answer& a, const char* name) {
  asked_[(int)r.who]++;
  if (!a.accepted) refused_[(int)r.who]++;
  last_ = a;
  if (a.accepted && state::Owner::person((uint8_t)r.who) && r.what != What::Make && !settles(r))
    owner_.modes_ &= (uint8_t)~state::Owner::kLeftLying;  // a person moves him
  if (events_ == nullptr) return;
  events_->request((uint8_t)r.who, (uint8_t)r.what, a.accepted, a.accepted ? (uint8_t)KILO_KEY_REASON_NONE : a.reason,
                   (uint8_t)r.check, r.what == What::Posture ? r.posture : (uint8_t)255, a.id, name, a.detail);
}

Answer Requests::ask(const Request& r) {
  Answer a;
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* held = refusal(r, &reason);
  if (held != nullptr) a = refuse(reason, held);
  else switch (r.what) {
    case What::Play: a = start_play(r); break;
    case What::Walk: a = start_walk(r); break;
    case What::Posture: a = latch(r); break;
    case What::Make: a = start_make(r); break;
    case What::Measure: a = start_measure(r); break;
    case What::Release: a = refuse(KILO_KEY_REASON_OTHER, "not something to ask for"); break;
  }
  record(r, a, name_of(r));
  note();
  return a;
}

Answer Requests::change_coming(const Request& r) {
  Answer a;
  if (owner_.want_.pending() && owner_.want_.kind() == KILO_WANT_KIND_WALK) {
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
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* why = refusal(r, &reason);
  if (why != nullptr) return refuse(reason, why);
  // (the get-up asks for its own, each try: intent.cpp; lying down is never refused; where he is already, nothing moves)
  const char* move = get_up || goal == intent::State::Resting || (sensed_ != nullptr && sensed_->is() == goal) ? nullptr : engine::posture_move(intent::posture_of(goal));
  if (move != nullptr && battery_low_for(move)) return refuse(KILO_KEY_REASON_BATTERY, battery_why_);
  if (!intent_->be(goal, balance, words, &why, (planner::real)tempo, get_up)) return refuse(KILO_KEY_REASON_OTHER, why);
  const uint8_t posture = intent::posture_of(goal);
  if (owner_.posing()) {  // the same move, going there now
    if (get_up) owner_.body_.what = KILO_ACTIVITY_GET_UP;
    owner_.body_.posture = posture;
    format(owner_.body_.name, sizeof owner_.body_.name, "%s", intent::state_name(goal));
    if (rank((uint8_t)r.who) >= rank(owner_.body_.asker)) owner_.body_.asker = (uint8_t)r.who;
  } else {
    take("a posture was asked for");
    grant(get_up ? KILO_ACTIVITY_GET_UP : KILO_ACTIVITY_POSTURE_MOVE, (uint8_t)r.who, intent::state_name(goal), posture);
    owner_.body_.still = true;  // it settles first
  }
  Answer a;
  a.accepted = true;
  a.id = owner_.body_.id;
  return a;
}

Answer Requests::be(Asker who, intent::State goal, int8_t balance, const char* words, double tempo) {
  Request r = Request::goal(who, intent::posture_of(goal), Check::Planned, balance == 1 ? KILO_POSTURE_FLAGS_BALANCE : 0);
  Answer a;
  uint8_t reason = KILO_KEY_REASON_NONE;
  const char* held = refusal(r, &reason);
  const char* down = down_refusal();
  if (held != nullptr) a = refuse(reason, held);
  else if (intent_ == nullptr) a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  else if (down != nullptr) a = refuse(KILO_KEY_REASON_FALLEN, down);
  else a = pose(r, goal, balance, words, tempo, false);
  record(r, a, name_of(r));
  note();
  return a;
}

Answer Requests::get_up(Asker who, const char* words) {
  Request r = Request::goal(who, KILO_POSTURE_STAND, Check::Planned);
  r.get_up = true;
  Answer a;
  intent::State st = sensed_ != nullptr ? sensed_->is() : intent::State::Unknown;
  intent::State from = st == intent::State::Moving && sensed_ != nullptr ? sensed_->estimator.resting() : st;
  if (intent_ == nullptr) {
    a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  } else if (sensed_ == nullptr || !sensed_->down() || !intent::get_up_from(from)) {
    format(down_why_, sizeof down_why_, "he is %s: the get-up is only from a side or his back", intent::state_name(st));
    a = refuse(KILO_KEY_REASON_OTHER, down_why_);
  } else if (who == Asker::Mind && owner_.left_lying()) {
    a = refuse(KILO_KEY_REASON_LEFT_LYING, "nobody has moved him yet: only a person gets him up");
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
  uint8_t reason = KILO_KEY_REASON_HELD;
  const char* held = tree != nullptr ? tree : refusal(r, &reason);
  if (held != nullptr) {
    const Answer a = refuse(reason, held);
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
    format(out, n, "playing %s (%u ms in)", owner_.play_.name,
           player_.played_at_us() != 0 && now > player_.played_at_us()
               ? (unsigned)((now - player_.played_at_us()) / 1000u)
               : 0u);
  else if (owner_.walking())
    format(out, n, "walking");
  else if (owner_.posing() && !owner_.body_.still)
    format(out, n, "a posture move");
  else
    format(out, n, "at rest");
}

void Requests::halt_walk() { walker_.halt(); }

void Requests::abort_walk(const char* why, bool asked) { walker_.abort(why, asked); }

void Requests::stop_play(int transition_ticks, uint8_t cause) { player_.stop(transition_ticks, cause); }

void Requests::cancel_intent(const char* why) {
  if (owner_.posing()) intent_->cancel(why, KILO_KEY_REASON_STOPPED);
}

void Requests::cancel_play() { player_.cancel(); }

}  // namespace request
}  // namespace kilo
