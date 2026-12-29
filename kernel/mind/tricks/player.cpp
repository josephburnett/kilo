#include "tricks/player.h"
#include "engine/posture.h"
#include "link/consts.h"
#include "link/names.h"
#include "proto/kilo_names.h"
#include "request/goal.h"
#include "tricks/path.h"
#include "util/fmt.h"
#include "util/log.h"

namespace kilo {
namespace tricks {

namespace {

constexpr int kLookahead = KILO_POSE_LOOKAHEAD_TICKS;
constexpr int64_t kTickUs = KILO_TICK_MS * 1000;

// He starts from the same joints: the prediction is the same (the attitude he reads is not in it).
bool same_joints(const state::Moment& a, const state::Moment& b) {
  for (uint32_t k = 0; k < KILO_JOINT_COUNT; k++)
    if (a.joint[k] != b.joint[k]) return false;
  return true;
}

}  // namespace

const char* done_reason_name(uint8_t reason) {
  switch (reason) {
    case kDone:
      return "DONE";
    case kStopped:
      return "STOPPED";
    case kPreempted:
      return "PREEMPTED";
    case kFell:
      return "FELL";
    default:
      return "?";
  }
}

void TrickPlayer::on_telemetry(const state::Reading& r, const BodyClock& board) {
  board_ = &board;
  reading_ = r;
  if (unread_n_ == kUnread) {
    for (int i = 1; i < kUnread; i++) unread_[i - 1] = unread_[i];
    unread_n_--;
  }
  unread_[unread_n_++] = {board.tick(), r.t};
  if (step_ == Step::Playing && r.t.mode == KILO_MODE_STREAM) stream_seen_ = true;
}

void TrickPlayer::on_event(const kilo_event_t& e) {
  if (step_ != Step::Playing) return;
  uint64_t now = clock_.now_us();
  if (e.code == KILO_EVENT_FELL) {
    ended(kFell, now);
  } else if (e.code == KILO_EVENT_STREAM_STOPPED) {
    ended(kPreempted, now);
  } else if (e.code == KILO_EVENT_GOAL_REFUSED && ((uint16_t)e.arg >> 8) == KILO_MSG_POSE) {
    result_.board_refused = (uint8_t)(e.arg & 0xFF);
    format(error_, sizeof error_, "the body refused POSE: %s", ack_status_name(result_.board_refused));
    fail(error_);
  }
}

uint32_t TrickPlayer::start(const Trick& trick, const state::Moment* from, bool mirror, uint8_t speed_q6, const char** why) {
  const char* no = nullptr;
  if (step_ != Step::Idle) no = "a trick is still playing: stop it first";
  else if (speed_q6 < kSpeedMin) no = "speed outside 0.25..3.98";
  else no = trick_problem(trick);
  if (no != nullptr) {
    if (why != nullptr) *why = no;
    return 0;
  }
  trick_ = &trick;
  mirror_ = mirror;
  speed_ = speed_q6;
  step_ = Step::Starting;
  step_at_ = clock_.now_us();
  played_at_ = 0;
  seq_ = KeySeq(trick, speed_q6);
  have_key_ = seq_.next(&key_);
  all_sent_ = !have_key_;
  sent_ = 0;
  ring_n_ = 0;
  stream_seen_ = false;
  previous_ = result_;  // (the recorder may see the new play before it saw how this one ended)
  result_ = {};
  result_.state = PlayState::Running;
  result_.play = ++plays_;
  result_.trick_id = trick_id_for(trick);
  uint32_t ticks = 0;
  result_.has_expected = total_ticks(trick, speed_q6, &ticks);
  result_.expected_ticks = ticks;
  // the prediction: from where he is, mirrored as it plays; a get-up from lying (FALL_OK) is made with its own
  // (engine/pop.h)
  predicting_ = false;
  ask_ = engine::Foresee();
  ask_.id = result_.play;
  ask_.trick = &trick;
  ask_.mirror = mirror;
  ask_.known = from != nullptr;
  if (from != nullptr) ask_.from = *from;
  ask_.corners = trick.checks == Checks::Predictor;
  if (trick.flags & kTrickFallOk) {
    engine::Prediction own = *trick.own;
    if (mirror) engine::mirrored(*trick.own, &own);
    predictor_.hold(own);
  } else {
    uint16_t crc = trick_crc16(trick);
    bool hit = false;
    for (int i = 0; i < kCacheSize && !hit; i++) {
      const Cached& c = cache_[i];
      if (c.trick == &trick && c.crc == crc && c.mirror == mirror && c.known == ask_.known && same_joints(c.from, ask_.from) &&
          c.p.n == trick.n_frames) {
        predictor_.hold(c.p);
        hit = true;
      }
    }
    // (a move checked otherwise, the rear-up or one of the original's: the nominal model alone)
    predicting_ = !hit;
  }
  stops_.drop();
  leaving_ = false;
  holding_ = false;
  hold_at_ = held_us_ = 0;
  watch_.end();
  gate_ = 0;
  shift_ = 0;
  wait_from_ = -1;
  last_frame_ = 0;
  gate_wait_.reset();
  have_to_go_ = false;
  seen_gate_telemetry_ = reading_.count;
  return result_.play;
}

// The next key is held back while the gate before its frame is closed. A gate opens when its condition
// holds (kGateRollPast: as soon as it did, even before its frame's pose was reached), when he stalled, or
// max_ticks after its frame's last key; the keys after it then move by the wait.
bool TrickPlayer::gate_blocks(const TrickKey& k, int64_t cur) {
  const Trick& t = *trick_;
  if (gate_ >= t.n_gates || t.gates == nullptr || k.frame <= t.gates[gate_].frame) return false;
  const TrickGate& g = t.gates[gate_];
  if (cur >= last_sent_ && wait_from_ < 0) wait_from_ = cur;
  uint8_t how = gate_wait_.how(g, still_, wait_from_ < 0 ? -1 : cur - wait_from_);
  if (how == kGateNotYet) return true;
  int64_t late = cur > last_sent_ ? cur - last_sent_ : 0;
  shift_ += late;
  result_.gate_how[gate_] = how;
  result_.gate_wait_ms[gate_] = (uint16_t)(late * KILO_TICK_MS);
  gate_++;
  wait_from_ = -1;
  gate_wait_.reset();
  return false;
}

// Every new TELEMETRY while a trick with gates plays: the roll still to go, and the next gate's condition
// once its frame's move has begun.
void TrickPlayer::gate_feed(const kilo_telemetry_t& tm) {
  const Trick& t = *trick_;
  int32_t to_go = roll_to_go_a16(tm.roll, mirror_);
  if (!have_to_go_) {
    result_.to_go_start_a16 = result_.to_go_best_a16 = to_go;
    have_to_go_ = true;
  } else if (to_go < result_.to_go_best_a16) {
    result_.to_go_best_a16 = to_go;
  }
  if (gate_ >= t.n_gates || last_frame_ < t.gates[gate_].frame) return;
  gate_wait_.feed(t.gates[gate_], tm, mirror_, still_);
}

void TrickPlayer::stop(int transition_ticks, uint8_t cause) {
  if (step_ == Step::Starting) {  // nothing sent: it ends here, stopped (not a failure)
    result_.stop_cause = cause;
    reason_ = kStopped;
    result_.elapsed_ms = 0;
    finish();
    return;
  }
  if (step_ != Step::Playing || leaving_) return;
  result_.stop_cause = cause;
  leave(transition_ticks == kTrickStopTicks ? stop_ticks() : (uint32_t)transition_ticks, clock_.now_us());
}

// Out of what plays (engine/way_out.h). Until the first tick that can still be changed the keys play on as they were sent;
// from where they have him then the way out goes, and the keys the body holds for later are replaced by it. A get-up
// (FALL_OK: he is down, no posture to predict) or an end posture with no joints: the posture at once, the board's own change.
void TrickPlayer::leave(uint32_t ticks, uint64_t now) {
  const int64_t cur = body_tick_now(now);
  int64_t at = board_ != nullptr ? board_->open_tick(now, model_.feed) : -1;
  release(cur);
  if (!(trick_->flags & kTrickFallOk) && at >= 0 && sent_ != 0) {
    // the last key he has reached by then and the first after it, and every one the body holds for later
    Sent before = {base_, ask_.from, 0, 0};
    const Sent* next = nullptr;
    bool known = ask_.known;
    int32_t queued[kRing];
    int n = 0;
    for (uint32_t i = ring_n_ > kRing ? ring_n_ - kRing : 0; i < ring_n_; i++) {
      const Sent& s = ring_[i % kRing];
      if (s.tick <= at) before = s, known = true;
      else if (next == nullptr) next = &s;
    }
    // (from where he began is not known: the first key is played out)
    if (!known) before = *next, at = next->tick, next = nullptr;
    for (uint32_t i = ring_n_ > kRing ? ring_n_ - kRing : 0; i < ring_n_; i++)
      if (ring_[i % kRing].tick > at) queued[n++] = (int32_t)(ring_[i % kRing].tick - at);
    state::Moment from = before.m;
    if (next != nullptr) {
      const planner::real u = (planner::real)(at - before.tick) / (planner::real)(next->tick - before.tick);
      from = state::between(before.m, next->m, planner::round_i(((next->flags & KILO_POSE_FLAGS_EASE) ? eased(u) : u) * 1024));
    }
    const uint8_t frame = next != nullptr && before.tick != at ? next->frame : before.frame;
    if (engine::way_out(*trick_, speed_, prediction(), frame, from, ticks > (uint32_t)kLookahead ? ticks : (uint32_t)kLookahead, &out_)) {
      if (out_.landing())
        for (uint8_t f = 0; f < out_.n; f++) out_.at[f] = key_moment((uint8_t)(out_.first + f));
      way_n_ = engine::way_keys(out_, queued, n, way_);
      way_i_ = 0;
      way_at_ = at;
      queued_to_ = last_sent_;
      last_sent_ = cur;
      leaving_ = true;
      have_key_ = all_sent_ = false;
      // from here he is compared with the way out, not with the move he left
      const int64_t us = (at - base_) * kTickUs - (int64_t)held_us_;
      way_out_path(*trick_, out_, prediction(), us > 0 ? (uint32_t)us : 0, &watch_.path());
      watch_.follow(false);
      send_way(cur);
      return;
    }
  }
  watch_.end();
  end_posture((uint8_t)ticks);
  ended(kStopped, now);
}

// The way's keys due: each once the one before it is within the look-ahead, and at once those before a key of the move the
// body still holds, as many as it has room for (one more pushes that key out).
void TrickPlayer::send_way(int64_t cur) {
  int ahead = 0;
  for (int i = 0; i < way_i_; i++) ahead += way_at_ + way_[i].at > cur;
  for (; way_i_ < way_n_; way_i_++, ahead++) {
    const engine::WayKey& k = way_[way_i_];
    const int64_t tick = way_at_ + k.at;
    if (last_sent_ > cur + kLookahead && !(tick <= queued_to_ && ahead + 1 < (int)KILO_POSE_DEPTH)) return;
    const uint8_t flags = (uint8_t)((k.eased ? KILO_POSE_FLAGS_EASE : 0) | (way_i_ + 1 == way_n_ ? KILO_POSE_FLAGS_LAST : 0));
    if (!send_moment(k.m, tick, flags, out_.frame)) return;  // (the line is full: the next pass)
  }
  all_sent_ = true;
}

void TrickPlayer::fail(const char* why) {
  watch_.end();
  if (step_ == Step::Playing) end_posture(0);  // the body holds the last key: its end posture
  link_.hold_goal(KILO_MSG_SET_POSTURE, false);
  own_goal_ = false;
  step_ = Step::Idle;
  result_.state = PlayState::Failed;
  if (why != error_) format(error_, sizeof error_, "%s", why);
  result_.error = error_;
  if (ends_ != nullptr && trick_ != nullptr) ends_->play_ended(result_, trick_->end_posture);
}

int64_t TrickPlayer::body_tick_now(uint64_t now) const {
  double t = 0;
  if (board_ == nullptr || !board_->now(now, &t)) return -1;
  return (int64_t)t;
}

// The end posture as the latched SET_POSTURE goal (the body ends the stream
// with it); 0 ticks = XFADE_TICKS. A posture someone asked for while it
// played (held back meanwhile) goes instead: the body takes that one.
void TrickPlayer::end_posture(uint8_t ticks) {
  if (link_.goal(KILO_MSG_SET_POSTURE) == nullptr) {
    own_goal_ = request::send_posture(link_, trick_->end_posture,
                                      ticks != 0 ? ticks : model_.xfade_ticks, posture_flags_);
  }
  link_.hold_goal(KILO_MSG_SET_POSTURE, false);
}

void TrickPlayer::ended(uint8_t reason, uint64_t now) {
  reason_ = reason;
  result_.elapsed_ms = played_at_ != 0 && now > played_at_ ? (uint32_t)((now - played_at_) / 1000u) : 0;
  if (reason == kDone || reason == kStopped) {
    step_ = Step::Ending;  // wait for the body to leave the stream, then clear the goal
    step_at_ = now;
    return;
  }
  finish();
}

void TrickPlayer::finish() {
  if (step_ == Step::Ending && own_goal_) link_.clear_goal(KILO_MSG_SET_POSTURE);
  own_goal_ = false;
  link_.hold_goal(KILO_MSG_SET_POSTURE, false);
  step_ = Step::Idle;
  result_.state = PlayState::Done;
  result_.reason = reason_;
  watch_.end();
  if (played_at_ != 0) result_.worst = watch_.worst();
  if (ends_ != nullptr) ends_->play_ended(result_, trick_->end_posture);
}

// The prediction, a slice a pass; once there the one check (engine/check.h). True when the play may go on.
bool TrickPlayer::predict_step(uint64_t now) {
  if (predicting_) {
    ask_.steps = engine::slice_left();
    runner_.run<streams::MovePredict>(result_.play, 0, &predictor_, ask_);
    const engine::PlanState s = predictor_.state();
    if (s == engine::PlanState::Planning) return false;
    predicting_ = false;
    step_at_ = now;  // the wait for the body counts from here
    if (s == engine::PlanState::Ready) {
      Cached& c = cache_[cache_next_];
      cache_next_ = (uint8_t)((cache_next_ + 1) % kCacheSize);
      c.trick = trick_;
      c.crc = trick_crc16(*trick_);
      c.mirror = mirror_;
      c.known = ask_.known;
      c.from = ask_.from;
      c.p = predictor_.result();
    }
  }
  result_.predicted = prediction().n == trick_->n_frames;
  engine::CheckAsk ask;
  ask.trick = trick_;
  ask.speed_q6 = speed_;
  if (ask_.known) ask.from = engine::posture_of(ask_.from);
  ask.evidence = evidence_;
  runner_.run<streams::MoveCheck>(result_.play, 0, &result_.check, ask, predictor_);
  return say_check();
}

// What the check found, into the play's result. True when it may play.
bool TrickPlayer::say_check() {
  static const char* const kGroup[] = {"front shoulders", "hind shoulders", "front knees", "hind knees"};
  const engine::Checked& c = result_.check;
  const limits::Verdict& v = c.load;
  result_.load_kgcm = prediction().load_kgcm;
  result_.over_s = prediction().over_s;
  result_.load_joint = (int8_t)prediction().load_joint;
  result_.load_frame = (uint8_t)prediction().load_frame;
  result_.margin_mm = prediction().margin;
  char asked[120] = "";
  if (v.says != KILO_LIMIT_SAYS_NONE) {
    const int level = planner::round_i(v.kgcm * 100), s = planner::round_i(v.asks_s * 100);
    format(asked, sizeof asked, ": the %s past %d.%02d for %d.%02d s, %u plays held as much, %u gave way", kGroup[v.group],
           level / 100, level % 100, s / 100, s % 100, (unsigned)v.held, (unsigned)v.gave);
  }
  switch (c.refused) {
    case KILO_MOVE_CHECK_NONE:
      // the moves that turn him faster than the board's balance follows: recorded, played as planned
      if (!(trick_->flags & kTrickFallOk)) result_.fast = too_fast(model_, *trick_, speed_, prediction());
      return true;
    case KILO_MOVE_CHECK_NO_PREDICTION: format(error_, sizeof error_, "refused: no prediction from the model"); break;
    case KILO_MOVE_CHECK_FALLS:
      format(error_, sizeof error_, "refused: he fell or lost his balance in %u of %u from here on this body (%u) with this design (%u)", (unsigned)c.limit.gave,
             (unsigned)(c.limit.gave + c.limit.held), (unsigned)KILO_BODY, (unsigned)move_design(trick_->name));
      break;
    case KILO_MOVE_CHECK_TIPS:
      format(error_, sizeof error_, "refused: the model says he tips over: %s", prediction().why != nullptr ? prediction().why : "?");
      break;
    case KILO_MOVE_CHECK_UNTRIED:
      format(error_, sizeof error_, "refused: untested, beyond what he has been shown to hold%s", asked);
      break;
    default: format(error_, sizeof error_, "refused: it gave way before%s", asked); break;
  }
  fail(error_);
  return false;
}

// Where a stop would take him, worked out while the move plays (engine/stops.h), in what the pass has left.
void TrickPlayer::foresee_stops() {
  while (engine::slice_left() > 0) {
    const engine::Foresee* way = stops_.next();
    if (way == nullptr) return;
    engine::Foresee ask = *way;
    ask.id = (result_.play << 8) + way->id;
    ask.steps = engine::slice_left();
    runner_.run<streams::MovePredict>(ask.id, 0, &stop_predictor_, ask);
    if (stop_predictor_.state() == engine::PlanState::Planning) return;
    stops_.took(stop_predictor_.result());
  }
}

// The trick starts on the body's next tick; frame 0's key at its dur from
// there, but never closer than the look-ahead (a key must reach the body
// before its tick).
bool TrickPlayer::begin(uint64_t now) {
  int64_t cur = body_tick_now(now);
  if (cur < 0) return false;
  base_ = cur;
  played_at_ = now;
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  posture_flags_ = g != nullptr ? g->payload[3] : 0;
  link_.clear_goal(KILO_MSG_SET_POSTURE);  // a refresh would end the stream: postures wait for its end
  link_.hold_goal(KILO_MSG_SET_POSTURE, true);
  own_goal_ = false;
  epoch_ = link_.state().epoch;
  unread_n_ = 0;
  step_ = Step::Playing;
  play_path(*trick_, speed_, prediction(), &watch_.path());
  watch_.follow(true);
  stops_.begin(*trick_, speed_, prediction(), evidence_, model_);
  return true;
}

uint64_t TrickPlayer::since_base(uint64_t now) const {
  double tick = 0;
  return board_ != nullptr && board_->now(now, &tick) && tick > (double)base_ ? (uint64_t)((tick - (double)base_) * kTickUs) : 0;
}

// The watch's clock at `at` (us since the play's first tick): the play's, less the holds; while one lasts it runs on to
// the last key sent, where the body stops, and waits there.
uint32_t TrickPlayer::watch_clock(uint64_t at) const {
  uint64_t t = at > held_us_ ? at - held_us_ : 0;
  if (holding_) {
    int64_t k = last_sent_ - base_ - shift_;
    uint64_t key_us = k > 0 ? (uint64_t)k * (uint64_t)kTickUs : 0;
    if (t > key_us) t = key_us;
  }
  return (uint32_t)t;
}

// A hold is over: the keys after it go out that much later, the watch's clock with them.
void TrickPlayer::release(int64_t cur) {
  if (!holding_) return;
  int64_t late = cur > last_sent_ ? cur - last_sent_ : 0;
  shift_ += late;
  held_us_ += (uint64_t)late * (uint64_t)kTickUs;
  holding_ = false;
}

// A reading is of its tick, as the keys are: when the mind read it says nothing of him.
void TrickPlayer::watch_reading(const kilo_telemetry_t& t, int64_t tick, uint64_t now, int64_t cur) {
  const uint64_t play = tick > base_ ? (uint64_t)(tick - base_) * kTickUs : 0;
  watch::At at;
  at.tick = t.tick;
  at.ms = watch_clock(play) / 1000u;
  at.held_ms = (uint16_t)(play / 1000u - at.ms);
  at.keys_left = have_key_;
  if (!watch_.read(at, t)) return;
  switch (watch_.judged().action) {
    case KILO_WATCH_ACTION_HOLD:
      holding_ = true;
      hold_at_ = play;
      result_.adapted++;
      return;
    case KILO_WATCH_ACTION_GO_ON: {
      release(cur);
      uint32_t ms = (uint32_t)((play - hold_at_) / 1000u);
      result_.adapt_ms += ms;
      return;
    }
    case KILO_WATCH_ACTION_STOP:
      result_.guard = watch::say(watch_, guard_, sizeof guard_);
      result_.off_balance = true;
      leave(stop_ticks(), now);
      return;
    default:
      return;
  }
}

bool TrickPlayer::send_moment(const state::Moment& m, int64_t tick, uint8_t flags, uint8_t frame) {
  const kilo_pose_t k = state::pose_key(m, (uint8_t)epoch_, (uint16_t)(tick & 0xFFFF), flags);
  if (!link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&k, sizeof k)) return false;
  Sent& s = ring_[ring_n_++ % kRing];
  s = {tick, m, k.flags, frame};
  s.m.at[state::kPitch] = k.pitch;
  s.m.at[state::kRoll] = k.roll;
  last_sent_ = tick;
  sent_++;
  return true;
}

// The moment the model has him in at a frame's key: its joints, the attitude (the board's reference and the zero of its
// error), what he stands on (what the board balances through).
state::Moment TrickPlayer::key_moment(uint8_t f) const {
  const Trick& t = *trick_;
  state::Moment m = prediction().at[f];
  if (t.flags & kTrickFallOk) {
    const int p = m.at[state::kPitch], r = m.at[state::kRoll];
    // lying: past what POSE carries it says none (0, 0), and the watch holds the readings to the model's
    if (p < KILO_POSE_PITCH_MIN || p > KILO_POSE_PITCH_MAX || r < KILO_POSE_ROLL_MIN || r > KILO_POSE_ROLL_MAX)
      m.at[state::kPitch] = m.at[state::kRoll] = 0;
  } else if (t.own != nullptr) {  // a skill's own (engine/skill.h)
    m.at[state::kPitch] = t.own->at[f].at[state::kPitch];
    m.at[state::kRoll] = (int16_t)(mirror_ ? -t.own->at[f].at[state::kRoll] : t.own->at[f].at[state::kRoll]);
  }
  return m;
}

bool TrickPlayer::send_key(const TrickKey& k, bool last) {
  // (a key closer than the look-ahead could arrive after its tick: it waits, and so do the ones after it)
  int64_t tick = base_ + shift_ + (int64_t)k.at;
  if (tick < base_ + kLookahead) tick = base_ + kLookahead;
  if (sent_ != 0 && tick <= last_sent_) tick = last_sent_ + 1;
  uint8_t flags = k.ease == kCosine ? KILO_POSE_FLAGS_EASE : 0;
  if (last) flags |= KILO_POSE_FLAGS_LAST;
  if (trick_->flags & kTrickFallOk) flags |= KILO_POSE_FLAGS_FALL_OK;
  if (!send_moment(key_moment(k.frame), tick, flags, k.frame)) return false;
  last_frame_ = k.frame;
  if (k.frame > result_.reached) result_.reached = k.frame;
  return true;
}

void TrickPlayer::poll() {
  uint64_t now = clock_.now_us();
  switch (step_) {
    case Step::Idle:
      return;
    case Step::Starting:
      if (!predict_step(now)) return;
      if (!link_.connected()) return fail("no link to the body");
      if (link_.contact() && link_.state().epoch != kNoEpoch && begin(now)) break;
      if (now - step_at_ > ms_to_us(model_.feed.play_start_ms)) fail("the body was not heard (no contact, epoch or TELEMETRY)");
      return;
    case Step::Ending: {
      bool left = reading_.any() && reading_.heard_us > step_at_ && reading_.t.mode != KILO_MODE_STREAM;
      if (left || now - step_at_ > ms_to_us(model_.feed.play_end_ms) || !link_.connected()) finish();
      return;
    }
    case Step::Playing:
      break;
  }
  if (!link_.connected()) return fail("no link to the body");
  if (link_.state().epoch != epoch_) return ended(kPreempted, now);  // the body moved on (a reflex, a reboot)
  // The keys due: each once the one before it is within the look-ahead.
  int64_t cur = body_tick_now(now);
  if (trick_->n_gates > 0 && reading_.count != seen_gate_telemetry_) {
    seen_gate_telemetry_ = reading_.count;
    gate_feed(reading_.t);
  }
  if (leaving_) send_way(cur);
  while (have_key_ && (sent_ == 0 || last_sent_ <= cur + kLookahead)) {
    if (holding_) break;
    if (sent_ != 0 && gate_blocks(key_, cur)) break;
    const TrickKey k = key_;
    have_key_ = seq_.next(&key_);
    if (!send_key(k, !have_key_)) return fail("POSE could not be sent");
    all_sent_ = !have_key_;
  }
  if (const int came = unread_n_; came != 0) {
    unread_n_ = 0;
    const bool left = stopped();
    for (int i = 0; i < came && step_ == Step::Playing && stopped() == left; i++)
      watch_reading(unread_[i].t, unread_[i].tick, now, cur);
    if (step_ != Step::Playing || stopped() != left) return;  // the watch stopped it
    // Someone else's goal or a reflex took the joints without an event seen.
    if (!result_.off_balance && !stopping() && stream_seen_ && reading_.t.mode != KILO_MODE_STREAM) return ended(kPreempted, now);
  }
  // The end: the body's own tick has reached the last key.
  if (all_sent_ && board_->tick() >= last_sent_) {
    end_posture(0);
    return ended(leaving_ ? kStopped : kDone, now);
  }
  if (now > played_at_ && (all_sent_ ? board_->tick() < last_sent_ : leaving_) &&
      now - played_at_ > (uint64_t)((last_sent_ - base_) * kTickUs) + ms_to_us(model_.feed.play_late_ms)) {
    format(error_, sizeof error_, "the body did not reach the last key within %u ms", (unsigned)model_.feed.play_late_ms);
    fail(error_);
  }
}

}  // namespace tricks
}  // namespace kilo
