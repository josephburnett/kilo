#include "request/request.h"
#include "behaviour/alive.h"
#include "intent/intent.h"
#include "proto/kilo_names.h"
#include "remote/client.h"
#include "util/fmt.h"
#include "util/str.h"

namespace kilo {
namespace request {

const char* asker_name(Asker a) {
  switch (a) {
    case Asker::Key: return "key";
    case Asker::Laptop: return "laptop";
    case Asker::Behaviour: return "behaviour";
    case Asker::Idle: return "idle";
    case Asker::Intent: return "intent";
    case Asker::Guard: return "guard";
    case Asker::Sleep: return "sleep";
    case Asker::Measure: return "measure";
    case Asker::Mind: return "mind";
  }
  return "?";
}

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

Request Request::goal(Asker who, uint8_t posture, Check check, uint8_t flags, uint8_t ticks, bool end_walk) {
  Request r;
  r.who = who;
  r.what = What::Posture;
  r.check = check;
  r.posture = posture;
  r.flags = flags;
  r.ticks = ticks;
  r.end_walk = end_walk;
  return r;
}

Request Request::making(Asker who, const engine::MoveAsk& a) {
  Request r;
  r.who = who;
  r.what = What::Make;
  r.make = a;
  return r;
}

Requests::Requests(SerialLink& link, engine::Walker& walker, tricks::TrickPlayer& player, Log& log)
    : link_(link), player_(player), log_(log), walker_(walker), maker_(player, &log) {
  maker_.set_battery(this);
}

uint16_t Requests::move_min_mv(const char* move, uint16_t* plays) const {
  if (moves_ == nullptr) {
    if (plays != nullptr) *plays = 0;
    return KILO_BATTERY_EMPTY_MV;
  }
  return power::move_min_mv(*moves_, move, tricks::move_design(move), plays);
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
  play_asker_ = r.who;
  if (posture_ != nullptr) posture_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  a.id = play;
  return a;
}

Answer Requests::start_walk(const Request& r) {
  const char* why = walker_.start(r.walk);
  if (why != nullptr) return refuse(KILO_KEY_REASON_WALK, why);
  walk_asker_ = r.who;
  if (posture_ != nullptr) posture_->asked_by((uint8_t)r.who);
  Answer a;
  a.accepted = true;
  return a;
}

Answer Requests::latch(const Request& r) {
  if (link_.state().proto_ok == 0) return refuse(KILO_KEY_REASON_NO_BODY, "protocol mismatch: refusing to drive");
  // a posture takes the legs from the stream: end it first, so no POSE restarts the stream under it
  if (r.end_walk && walker_.active()) walker_.abort();
  if (!send_posture(link_, r.posture, r.ticks, r.flags)) return refuse(KILO_KEY_REASON_OTHER, "the link refused SET_POSTURE");
  if (r.check == Check::Unchecked) unchecked_++;
  // an intent's own goal: who asked the intent
  if (posture_ != nullptr) posture_->asked_by((uint8_t)(r.who == Asker::Intent ? intent_asker_ : r.who));
  Answer a;
  a.accepted = true;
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

Answer Requests::ask(const Request& r) {
  Answer a;
  switch (r.what) {
    case What::Play: a = start_play(r); break;
    case What::Walk: a = start_walk(r); break;
    case What::Posture: a = latch(r); break;
    case What::Make: a = start_make(r); break;
  }
  record(r, a, name_of(r));
  return a;
}

const char* Requests::down_refusal() {
  if (posture_ == nullptr) return nullptr;
  const char* words = posture_->down_words();
  if (words == nullptr) return nullptr;
  format(down_why_, sizeof down_why_, "%s: the get-up first (B1, or by himself once he lies still)", words);
  return down_why_;
}

Answer Requests::be(Asker who, intent::State goal, int8_t balance, const char* words, double tempo) {
  Request r = Request::goal(who, intent::posture_of(goal), Check::Planned, balance == 1 ? KILO_POSTURE_FLAGS_BALANCE : 0);
  Answer a;
  const char* why = nullptr;
  const char* down = down_refusal();
  if (intent_ == nullptr) a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  else if (down != nullptr) a = refuse(KILO_KEY_REASON_FALLEN, down);
  else if (!intent_->be(goal, balance, words, &why, (planner::real)tempo)) a = refuse(KILO_KEY_REASON_OTHER, why);
  else {
    a.accepted = true;
    laptop_intent_ = who == Asker::Laptop;
    intent_asker_ = who;
  }
  record(r, a, name_of(r));
  return a;
}

Answer Requests::get_up(Asker who, const char* words) {
  Request r = Request::goal(who, KILO_POSTURE_STAND, Check::Planned);
  Answer a;
  const char* why = nullptr;
  intent::State st = posture_ != nullptr ? posture_->is() : intent::State::Unknown;
  intent::State from = st == intent::State::Moving && posture_ != nullptr ? posture_->estimator().resting() : st;
  if (intent_ == nullptr) {
    a = refuse(KILO_KEY_REASON_OTHER, "no posture intents");
  } else if (posture_ == nullptr || !posture_->down() || !intent::get_up_from(from)) {
    format(down_why_, sizeof down_why_, "he is %s: the get-up is only from a side or his back", intent::state_name(st));
    a = refuse(KILO_KEY_REASON_OTHER, down_why_);
  } else if (!intent_->be(intent::State::Standing, -1, words, &why, 1, true)) {
    a = refuse(KILO_KEY_REASON_OTHER, why);
  } else {
    a.accepted = true;
    laptop_intent_ = who == Asker::Laptop;
    intent_asker_ = who;
  }
  record(r, a, name_of(r));
  return a;
}

Answer Requests::posture(Asker who, const char* name, int8_t balance, const char* words, double tempo) {
  intent::State goal = str_eq(name, "stand") || str_eq(name, "balance") ? intent::State::Standing
                       : str_eq(name, "sit")                            ? intent::State::Sitting
                       : str_eq(name, "rest")                           ? intent::State::Resting
                                                                        : intent::State::Unknown;
  if (goal != intent::State::Unknown) {
    if (str_eq(name, "balance") && balance < 0) balance = 1;
    // down: a key's or the laptop's stand is the get-up; every other posture is refused (be())
    if (goal == intent::State::Standing && (who == Asker::Key || who == Asker::Laptop) && down_refusal() != nullptr)
      return get_up(who, words);
    // a trick playing (not an intent's move): the posture waits for its end, as a SET_POSTURE goal always
    // has (the player holds it back), then goes the same way (poll()); one of the alive layer's small moves
    // is stopped for it at once (back to its posture over a few ticks)
    if (alive_ != nullptr && alive_->move_playing()) alive_->stop();
    if (player_.busy() && (intent_ == nullptr || !intent_->active())) {
      deferred_ = {true, who, goal, balance, tempo};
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
  if (intent_ != nullptr) intent_->cancel("another posture was asked for");
  int code = posture_code(name);
  bool flag = balance == 1;
  Request r = Request::goal(who, code < 0 ? (uint8_t)255 : (uint8_t)code,
                            code == KILO_POSTURE_LIMP ? Check::Limp : Check::Unchecked,
                            flag ? KILO_POSTURE_FLAGS_BALANCE : 0, 0, true);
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

void Requests::poll(bool laptop, bool measuring) {
  {
    // A trick that ended (or was stopped) left the body in its end posture: what was asked, for the posture.
    const tricks::PlayResult& pr = player_.result();
    if (pr.play != ended_play_ && (pr.state == tricks::PlayState::Done || pr.state == tricks::PlayState::Failed)) {
      ended_play_ = pr.play;
      bool ended = pr.state == tricks::PlayState::Done && (pr.reason == tricks::kDone || pr.reason == tricks::kStopped) &&
                   player_.trick() != nullptr;
      if (posture_ != nullptr)
        posture_->play_ended(ended, ended ? player_.trick()->end_posture : state::kNoPosture, (uint8_t)play_asker_);
    }
  }
  if (intent_ != nullptr && intent_->active()) {
    // someone else took the body: the intent is dropped (a move under way is stopped)
    if (laptop && !laptop_intent_) intent_->cancel("a laptop client took the body");
    else if (measuring) intent_->cancel("the self-measurement started");
    else if (walker_.active()) intent_->cancel("a walk started");
    else if (player_.busy() && player_.result().play != intent_->known_play()) intent_->cancel("a trick started");
  }
  if (deferred_.on && !player_.busy()) {  // a posture asked while a trick played: now
    deferred_.on = false;
    be(deferred_.who, deferred_.goal, deferred_.balance, deferred_words_, deferred_.tempo);
  }
}

void Requests::what_plays(char* out, uint32_t n, uint64_t now) const {
  if (player_.busy() && player_.trick() != nullptr)
    format(out, n, "playing %s (%u ms in)", player_.trick()->name,
           player_.played_at_us() != 0 && now > player_.played_at_us()
               ? (unsigned)((now - player_.played_at_us()) / 1000u)
               : 0u);
  else if (walker_.active())
    format(out, n, "walking");
  else if (intent_ != nullptr && intent_->moving())
    format(out, n, "a posture move");
  else
    format(out, n, "at rest");
}

void Requests::halt_walk() { walker_.halt(); }

void Requests::abort_walk(const char* why, bool asked) { walker_.abort(why, asked); }

void Requests::stop_play(int transition_ticks) { player_.stop(transition_ticks); }

void Requests::cancel_play() { player_.cancel(); }

}  // namespace request
}  // namespace kilo
