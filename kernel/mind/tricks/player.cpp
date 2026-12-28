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

void TrickPlayer::on_telemetry(const kilo_telemetry_t& t) {
  body_.add(t.tick, link_.state().telemetry_at_us);
  if (step_ == Step::Playing && t.mode == KILO_MODE_STREAM) stream_seen_ = true;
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
    logf(log_, LogLevel::Warn, "trick %s: %s", trick.name, no);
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
  pred_ = engine::Prediction();
  predicting_ = false;
  from_known_ = from != nullptr;
  from_ = from != nullptr ? *from : state::Moment();
  if (trick.flags & kTrickFallOk) {
    if (mirror) engine::mirrored(*trick.own, &pred_);
    else pred_ = *trick.own;
  } else {
    uint16_t crc = trick_crc16(trick);
    bool hit = false;
    for (int i = 0; i < kCacheSize && !hit; i++) {
      const Cached& c = cache_[i];
      if (c.trick == &trick && c.crc == crc && c.mirror == mirror && c.known == from_known_ && same_joints(c.from, from_) &&
          c.p.n == trick.n_frames) {
        pred_ = c.p;
        hit = true;
      }
    }
    // (a move checked otherwise, the rear-up or one of the original's: the nominal model alone)
    if (!hit)
      predicting_ = predictor_.ask(model_, trick, mirror, from_known_ ? &from_ : nullptr, trick.checks == Checks::Predictor) ==
                    engine::PlanState::Planning;
  }
  landing_ = false;
  stopping_ = false;
  holding_ = false;
  hold_at_ = held_us_ = 0;
  watch_.end();
  gate_ = 0;
  shift_ = 0;
  wait_from_ = -1;
  last_frame_ = 0;
  gate_wait_.reset();
  have_to_go_ = false;
  seen_gate_telemetry_ = link_.state().telemetry_count;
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
  logf(log_, LogLevel::Info, "trick %s: gate %u (%s) %s after %u ms", t.name, (unsigned)gate_,
       g.kind == kGateStill ? "still" : "past his side", gate_how_name(how), (unsigned)(late * KILO_TICK_MS));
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

// A stop while a frame with a landing plays (Trick.land_to): the keys go on from the landing frame (its
// move from the pose last sent), to the trick's end; true if so.
bool TrickPlayer::land() {
  const Trick& t = *trick_;
  if (t.land_to == nullptr || landing_ || sent_ == 0) return false;
  uint8_t to = t.land_to[last_frame_];
  if (to == kNoLanding || to >= t.n_frames) return false;
  landing_ = true;
  land_from_ = last_frame_;
  land_to_ = to;
  int64_t cur = body_tick_now(clock_.now_us());
  release(cur);
  cancel_queued(cur);
  seq_.seek(to, (uint32_t)(last_sent_ - base_ - shift_));
  have_key_ = seq_.next(&key_);
  all_sent_ = !have_key_;
  // from here he is compared with the way down, not with the move he left
  landing_path(t, speed_, pred_, to, (uint32_t)((last_sent_ - base_ - shift_) * kTickUs), &watch_.path());
  watch_.follow(false);
  const char* from = t.frame_names != nullptr ? t.frame_names[last_frame_] : "";
  const char* name = t.frame_names != nullptr ? t.frame_names[to] : "";
  logf(log_, LogLevel::Info, "trick %s: landing: from %s the planned way down, from %s", t.name, from, name);
  return true;
}

void TrickPlayer::stop(int transition_ticks, uint8_t cause) {
  if (step_ == Step::Starting) {  // nothing sent: it ends here, stopped (not a failure)
    result_.stop_cause = cause;
    reason_ = kStopped;
    result_.elapsed_ms = 0;
    finish();
    return;
  }
  if (step_ != Step::Playing || stopping_) return;
  result_.stop_cause = cause;
  if (land()) return;
  uint8_t t = transition_ticks == kTrickStopTicks ? stop_ticks() : (uint8_t)transition_ticks;
  stop_stream(t, clock_.now_us());
}

// A stop or a landing: the keys the body has queued but not reached yet (at most the look-ahead) would
// still play (the rear-up went on to 43 deg nose up after its roll guard fired). Each is sent
// again for its tick as the pose the body is at now (on its way from the last key reached to the next: a
// key for a queued tick replaces it), so the body holds where it is until the way back or down begins.
void TrickPlayer::cancel_queued(int64_t cur) {
  if (cur < 0 || ring_n_ == 0) return;
  uint32_t n = ring_n_ < kRing ? ring_n_ : kRing;
  // the last key reached (or, none yet, the posture he started from at the play's start) and the next one
  const Sent* reached = nullptr;
  const Sent* next = nullptr;
  for (uint32_t i = 0; i < n; i++) {
    const Sent& s = ring_[(ring_n_ - 1 - i) % kRing];
    if (s.tick <= cur) {
      reached = &s;
      break;
    }
    next = &s;
  }
  if (next == nullptr) return;  // nothing queued
  Sent start = {};
  if (reached == nullptr) {
    if (!from_known_) return;
    start = {base_, next->m, next->flags};
    for (uint32_t k = 3; k < KILO_JOINT_COUNT; k++) start.m.joint[k] = from_.joint[k];
    reached = &start;
  }
  // where the body is now on its way from the one to the other (straight: near enough for a hold)
  int64_t span = next->tick - reached->tick;
  int32_t f = span > 0 ? (int32_t)((cur - reached->tick) * 1024 / span) : 1024;
  f = f < 0 ? 0 : f > 1024 ? 1024 : f;
  const state::Moment hold = state::between(reached->m, next->m, f);
  const uint8_t flags = (uint8_t)(reached->flags & ~KILO_POSE_FLAGS_EASE);
  uint32_t cancelled = 0;
  for (uint32_t i = 0; i < n; i++) {
    Sent& s = ring_[(ring_n_ - 1 - i) % kRing];
    if (s.tick <= cur) break;
    const kilo_pose_t k = state::pose_key(hold, (uint8_t)epoch_, (uint16_t)(s.tick & 0xFFFF), flags);
    if (link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&k, sizeof k)) {
      s.m = hold;
      s.flags = flags;
      cancelled++;
    }
  }
  if (cancelled != 0)
    logf(log_, LogLevel::Info, "trick %s: %u key%s queued on the body replaced by where it is", trick_->name,
         (unsigned)cancelled, cancelled == 1 ? "" : "s");
}

// The way back from a stop: one last key, the end posture's joints with the attitude the model predicts
// there (engine::posture_attitude: the board's reference all the way, so its error is still the model's),
// reached over `ticks` from where the queued keys leave him (at most the look-ahead, 60 ms, still to play);
// the end posture is latched once the body is there, as at the end of a trick. A get-up (FALL_OK: he is
// down, no posture to predict) or an end posture with no joints: the posture at once, the board's own change.
void TrickPlayer::stop_stream(uint8_t ticks, uint64_t now) {
  state::Moment back;
  int64_t cur = body_tick_now(now);
  cancel_queued(cur);
  if (!(trick_->flags & kTrickFallOk) && cur >= 0 && engine::posture_moment(trick_->end_posture, &back)) {
    int64_t tick = cur + (ticks > kLookahead ? ticks : kLookahead);
    if (tick <= last_sent_) tick = last_sent_ + (ticks > 0 ? ticks : 1);
    if (send_moment(back, tick, KILO_POSE_FLAGS_EASE)) {
      have_key_ = false;
      all_sent_ = true;
      stopping_ = true;
      way_back_path(back, (uint32_t)(tick - cur), last_frame_, watch_clock(now) / 1000u * 1000u, &watch_.path());
      watch_.follow(false);
      holding_ = false;
      logf(log_, LogLevel::Info, "trick %s: stopping: back to %s over %u ticks (the model: pitch %d, roll %d tenths)",
           trick_->name, engine::posture_word(trick_->end_posture), (unsigned)(tick - cur),
           back.at[state::kPitch] * 10 / 16, back.at[state::kRoll] * 10 / 16);
      return;
    }
  }
  watch_.end();
  end_posture(ticks);
  ended(kStopped, now);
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
  logf(log_, LogLevel::Warn, "trick %s: %s", trick_ != nullptr ? trick_->name : "?", error_);
  if (ends_ != nullptr && trick_ != nullptr) ends_->play_ended(result_, trick_->end_posture);
}

int64_t TrickPlayer::body_tick_now(uint64_t now) const {
  double t = 0;
  if (!body_.now(now, &t)) return -1;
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
  char off[128] = "";
  if (result_.worst.any) {
    const watch::Worst& w = result_.worst;
    char a[12];
    format(off, sizeof off, ";%s off the model at most %s deg at %u.%02u s (%s)", result_.off_balance ? " OFF BALANCE," : "",
           fmt_a16(a, w.off), (unsigned)(w.us / 1000000u), (unsigned)(w.us / 10000u % 100u),
           w.axis == watch::kRoll ? "roll" : "pitch");
  }
  if (result_.adapted != 0) {
    uint32_t n = 0;
    while (off[n] != 0) n++;
    format(off + n, sizeof off - n, "; adapted %u time%s (%u ms held)", (unsigned)result_.adapted,
           result_.adapted == 1 ? "" : "s", (unsigned)result_.adapt_ms);
  }
  logf(log_, result_.off_balance ? LogLevel::Warn : LogLevel::Info, "trick %s: %s after %u ms (expected %u ticks, %u keys)%s",
       trick_->name, done_reason_name(reason_), (unsigned)result_.elapsed_ms, (unsigned)result_.expected_ticks,
       (unsigned)sent_, off);
  if (ends_ != nullptr) ends_->play_ended(result_, trick_->end_posture);
}

// The prediction, a slice a pass; once there: a trick the model says tips him is refused. True when the
// play may go on.
bool TrickPlayer::predict_step(uint64_t now) {
  if (predicting_) {
    engine::PlanState s = predictor_.plan(engine::slice_left());
    if (s == engine::PlanState::Planning) return false;
    predicting_ = false;
    step_at_ = now;  // the wait for the body counts from here
    if (s == engine::PlanState::Ready) {
      pred_ = predictor_.result();
      Cached& c = cache_[cache_next_];
      cache_next_ = (uint8_t)((cache_next_ + 1) % kCacheSize);
      c.trick = trick_;
      c.crc = trick_crc16(*trick_);
      c.mirror = mirror_;
      c.known = from_known_;
      c.from = from_;
      c.p = pred_;
    }
  }
  result_.predicted = pred_.n == trick_->n_frames;
  // every move is planned on the model: one it gives no prediction of (no attitude, no support, no verdict)
  // does not play; the get-up (FALL_OK) brings its own (engine/pop.h)
  if (!result_.predicted && !(trick_->flags & kTrickFallOk)) {
    result_.refused = KILO_MOVE_CHECK_NO_PREDICTION;
    format(error_, sizeof error_, "refused: no prediction from the model");
    fail(error_);
    return false;
  }
  return balance_check() && load_check();
}

// His balance in it: what its recorded plays show (limits/limits.h), and for a move whose maker did not check its
// attitudes itself, the predictor's tips. A named move that has not played yet on this body with this design is a
// probe, unless the model says he tips with the weight where it has it; one that has been shown to hold plays.
bool TrickPlayer::balance_check() {
  if (trick_->flags & kTrickFallOk) return true;  // he lies
  const uint16_t design = move_design(trick_->name);
  const bool tips = pred_.tips && trick_->checks == Checks::Predictor;
  const limits::Verdict v = limits::balance(evidence_, trick_->name, design, tips, pred_.tip.model > 0);
  if (v.refuses()) {
    result_.refused = KILO_MOVE_CHECK_FALLS;
    result_.limit = v;
    format(error_, sizeof error_, "refused: he fell %u of %u on this body (%u) with this design (%u)", (unsigned)v.gave,
           (unsigned)(v.gave + v.held), (unsigned)KILO_BODY, (unsigned)design);
  } else if (tips && v.says == KILO_LIMIT_SAYS_NONE) {
    result_.refused = KILO_MOVE_CHECK_TIPS;
    format(error_, sizeof error_, "refused: the model says he tips over: %s", pred_.why != nullptr ? pred_.why : "?");
  } else {
    if (v.says == KILO_LIMIT_SAYS_PROBE) result_.limit = v;
    return true;
  }
  fail(error_);
  return false;
}

// The servo load the model gives the move (engine/predict.h, a get-up its own) against what his servos have been shown
// to carry. True when it may play: a get-up always does (nothing is safer than to try; what it asked is recorded).
bool TrickPlayer::load_check() {
  static const char* const kJoint[] = {"pan", "tilt", "tail", "lf shoulder", "rf shoulder", "rb shoulder",
                                       "lb shoulder", "lf knee", "rf knee", "rb knee", "lb knee"};
  static const char* const kGroup[] = {"front shoulders", "hind shoulders", "front knees", "hind knees"};
  static const char* const kSays[] = {"nothing a limit is about", "held before", "a probe", "untried", "gave way before"};
  const int j = pred_.load_joint;
  const char* joint = j >= 0 && j < (int)KILO_JOINT_COUNT ? kJoint[j] : "?";
  result_.load_kgcm = pred_.load_kgcm;
  result_.over_s = pred_.over_s;
  result_.load_joint = (int8_t)j;
  result_.load_frame = (uint8_t)pred_.load_frame;
  result_.margin_mm = pred_.margin;
  engine::ServoLoad asks;
  asks.add(pred_.load, (engine::real)kSpeedUnity / speed_);  // (slower holds longer)
  const limits::Verdict v = limits::load(evidence_, asks, model_.probe_step_s);
  if (v.says >= result_.limit.says) result_.limit = v;  // (a probe on both counts: the load says how far)
  const int load = planner::round_i(pred_.load_kgcm * 100), level = planner::round_i(v.kgcm * 100);
  const int s = planner::round_i(v.asks_s * 100);
  char asked[120] = "";
  if (v.says != KILO_LIMIT_SAYS_NONE)
    format(asked, sizeof asked, ": the %s past %d.%02d for %d.%02d s, %u plays held as much, %u gave way", kGroup[v.group],
           level / 100, level % 100, s / 100, s % 100, (unsigned)v.held, (unsigned)v.gave);
  logf(log_, LogLevel::Info, "trick %s: servo load: at most %d.%02d kg cm (the %s, frame %d), %s%s", trick_->name,
       load / 100, load % 100, joint, pred_.load_frame, kSays[v.says], asked);
  if (v.refuses() && !(trick_->flags & kTrickFallOk)) {
    const bool untried = v.says == KILO_LIMIT_SAYS_UNTRIED;
    result_.refused = untried ? KILO_MOVE_CHECK_UNTRIED : KILO_MOVE_CHECK_SERVO_LOAD;
    format(error_, sizeof error_, "refused: %s%s", untried ? "untested, beyond what he has been shown to hold" : "it gave way before",
           asked);
    fail(error_);
    return false;
  }
  // the moves that turn him faster than the board's balance follows: recorded, played as planned
  if (!(trick_->flags & kTrickFallOk)) result_.fast = too_fast(model_, *trick_, speed_, pred_);
  return true;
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
  seen_telemetry_ = link_.state().telemetry_count;
  step_ = Step::Playing;
  play_path(*trick_, speed_, pred_, &watch_.path());
  watch_.follow(true);
  char design[16] = "";
  if (trick_->design != 0) format(design, sizeof design, ", design %u", (unsigned)trick_->design);
  logf(log_, LogLevel::Info, "trick %s: playing (id %u, speed %u/64%s%s), from body tick %u", trick_->name,
       result_.trick_id, speed_, mirror_ ? ", mirrored" : "", design, (unsigned)(base_ & 0xFFFF));
  return true;
}

// The watch's clock at `at` (us since the play): the play's, less the holds; while one lasts it runs on to the last
// key sent, where the body stops, and waits there.
uint32_t TrickPlayer::watch_clock(uint64_t now) const {
  uint64_t at = now > played_at_ ? now - played_at_ : 0;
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

void TrickPlayer::watch_reading(uint64_t now, int64_t cur) {
  const BodyState& st = link_.state();
  uint64_t play = st.telemetry_at_us > played_at_ ? st.telemetry_at_us - played_at_ : 0;
  watch::At at;
  at.tick = st.telemetry.tick;
  at.ms = watch_clock(st.telemetry_at_us) / 1000u;
  at.held_ms = (uint16_t)(play / 1000u - at.ms);
  at.keys_left = have_key_;
  if (!watch_.read(at, st.telemetry)) return;
  char a[12];
  switch (watch_.judged().action) {
    case KILO_WATCH_ACTION_HOLD:
      holding_ = true;
      hold_at_ = play;
      result_.adapted++;
      logf(log_, LogLevel::Warn, "trick %s: ADAPT: holding at %u.%02u s in frame %u: waiting for him to settle",
           trick_->name, (unsigned)(play / 1000000u), (unsigned)(play / 10000u % 100u), (unsigned)last_frame_);
      return;
    case KILO_WATCH_ACTION_GO_ON: {
      release(cur);
      uint32_t ms = (uint32_t)((play - hold_at_) / 1000u);
      result_.adapt_ms += ms;
      logf(log_, LogLevel::Info, "trick %s: ADAPT: going on after %u ms (off the model: roll %s)", trick_->name,
           (unsigned)ms, fmt_a16(a, watch_.off().off[watch::kRoll]));
      return;
    }
    case KILO_WATCH_ACTION_STOP:
      result_.guard = watch::say(watch_, guard_, sizeof guard_);
      result_.off_balance = true;
      logf(log_, LogLevel::Warn, "trick %s: %s: stopping", trick_->name, guard_);
      if (!land()) stop_stream(stop_ticks(), now);
      return;
    default:
      return;
  }
}

bool TrickPlayer::send_moment(const state::Moment& m, int64_t tick, uint8_t flags) {
  const kilo_pose_t k = state::pose_key(m, (uint8_t)epoch_, (uint16_t)(tick & 0xFFFF), flags);
  if (!link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&k, sizeof k)) return false;
  Sent& s = ring_[ring_n_++ % kRing];
  s = {tick, m, k.flags};
  s.m.at[state::kPitch] = k.pitch;
  s.m.at[state::kRoll] = k.roll;
  last_sent_ = tick;
  sent_++;
  return true;
}

bool TrickPlayer::send_key(const TrickKey& k) {
  const Trick& t = *trick_;
  // (a key closer than the look-ahead could arrive after its tick: it waits, and so do the ones after it)
  int64_t tick = base_ + shift_ + (int64_t)k.at;
  if (tick < base_ + kLookahead) tick = base_ + kLookahead;
  if (sent_ != 0 && tick <= last_sent_) tick = last_sent_ + 1;
  // the moment the model has him in at this key: its joints, the attitude (the board's reference and the zero of its
  // error), what he stands on (what the board balances through)
  state::Moment m = pred_.at[k.frame];
  uint8_t flags = k.ease == kCosine ? KILO_POSE_FLAGS_EASE : 0;
  if (t.flags & kTrickFallOk) {
    flags |= KILO_POSE_FLAGS_FALL_OK;
    const int p = m.at[state::kPitch], r = m.at[state::kRoll];
    // lying: past what POSE carries it says none (0, 0), and the watch holds the readings to the model's
    if (p < KILO_POSE_PITCH_MIN || p > KILO_POSE_PITCH_MAX || r < KILO_POSE_ROLL_MIN || r > KILO_POSE_ROLL_MAX)
      m.at[state::kPitch] = m.at[state::kRoll] = 0;
  } else if (t.own != nullptr) {  // a skill's own (engine/skill.h)
    m.at[state::kPitch] = t.own->at[k.frame].at[state::kPitch];
    m.at[state::kRoll] = (int16_t)(mirror_ ? -t.own->at[k.frame].at[state::kRoll] : t.own->at[k.frame].at[state::kRoll]);
  }
  if (!send_moment(m, tick, flags)) return false;
  last_frame_ = k.frame;
  if (!landing_ && !stopping_ && k.frame > result_.reached) result_.reached = k.frame;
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
      if (now - step_at_ > kStartWaitUs) fail("the body was not heard (no contact, epoch or TELEMETRY)");
      return;
    case Step::Ending: {
      const BodyState& st = link_.state();
      bool left = st.has_telemetry && st.telemetry_at_us > step_at_ && st.telemetry.mode != KILO_MODE_STREAM;
      if (left || now - step_at_ > kEndWaitUs || !link_.connected()) finish();
      return;
    }
    case Step::Playing:
      break;
  }
  if (!link_.connected()) return fail("no link to the body");
  const BodyState& st = link_.state();
  if (st.epoch != epoch_) return ended(kPreempted, now);  // the body moved on (a reflex, a reboot)
  // The keys due: each once the one before it is within the look-ahead.
  int64_t cur = body_tick_now(now);
  if (trick_->n_gates > 0 && st.telemetry_count != seen_gate_telemetry_) {
    seen_gate_telemetry_ = st.telemetry_count;
    if (st.has_telemetry) gate_feed(st.telemetry);
  }
  while (have_key_ && (sent_ == 0 || last_sent_ <= cur + kLookahead)) {
    if (holding_) break;
    if (sent_ != 0 && gate_blocks(key_, cur)) break;
    if (!send_key(key_)) return fail("POSE could not be sent");
    have_key_ = seq_.next(&key_);
    all_sent_ = !have_key_;
  }
  if (st.telemetry_count != seen_telemetry_) {
    seen_telemetry_ = st.telemetry_count;
    bool stopping = stopped();
    watch_reading(now, cur);
    if (step_ != Step::Playing || stopped() != stopping) return;  // the watch stopped it
    // Someone else's goal or a reflex took the joints without an event seen.
    if (!result_.off_balance && !stopping_ && stream_seen_ && st.telemetry.mode != KILO_MODE_STREAM) return ended(kPreempted, now);
  }
  // The end: the body's own tick has reached the last key.
  if (all_sent_ && body_.tick() >= last_sent_) {
    end_posture(0);
    return ended(landing_ || stopping_ ? kStopped : kDone, now);
  }
  if (all_sent_ && now > played_at_ && body_.tick() < last_sent_ &&
      now - played_at_ > (uint64_t)((last_sent_ - base_) * kTickUs) + kDoneMarginUs) {
    format(error_, sizeof error_, "the body did not reach the last key within %u ms", (unsigned)(kDoneMarginUs / 1000u));
    fail(error_);
  }
}

}  // namespace tricks
}  // namespace kilo
