#include "tricks/player.h"
#include "engine/posture.h"
#include "link/consts.h"
#include "link/names.h"
#include "proto/kilo_names.h"
#include "request/goal.h"
#include "util/fmt.h"
#include "util/log.h"

namespace kilo {
namespace tricks {

namespace {

constexpr int kLookahead = KILO_POSE_LOOKAHEAD_TICKS;
constexpr int64_t kTickUs = KILO_TICK_MS * 1000;

// POSE's pitch and roll ranges
int16_t clamp_pitch(int v) {
  return (int16_t)(v < KILO_POSE_PITCH_MIN ? KILO_POSE_PITCH_MIN : v > KILO_POSE_PITCH_MAX ? KILO_POSE_PITCH_MAX : v);
}
int16_t clamp_roll(int v) {
  return (int16_t)(v < KILO_POSE_ROLL_MIN ? KILO_POSE_ROLL_MIN : v > KILO_POSE_ROLL_MAX ? KILO_POSE_ROLL_MAX : v);
}

const planner::BodyModel& default_model() {
  static const planner::BodyModel m;
  return m;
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
    format(error_, sizeof error_, "the body refused POSE: %s", ack_status_name((uint8_t)(e.arg & 0xFF)));
    fail(error_);
  }
}

uint32_t TrickPlayer::start(const Trick& trick, bool mirror, uint8_t speed_q6, const char** why) {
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
  // the prediction: from the posture he holds (the latched goal's; STANCE is STAND's legs), mirrored as it
  // plays; a get-up from lying (FALL_OK) is made with its own (engine/pop.h: its path and its load)
  pred_ = engine::Prediction();
  if (trick.load != nullptr) {
    pred_.load_kgcm = trick.load->kgcm;
    pred_.load_joint = trick.load->joint;
    pred_.load_frame = trick.load->frame;
    pred_.over_s = trick.load->over_s;
  }
  predicting_ = false;
  from_posture_ = 0;
  if (!(trick.flags & kTrickFallOk)) {
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    uint8_t p = g != nullptr ? g->payload[1] : 0;
    if (p == KILO_POSTURE_STANCE) p = KILO_POSTURE_STAND;
    engine::Joints from;
    bool have_from = (p == KILO_POSTURE_STAND || p == KILO_POSTURE_SIT || p == KILO_POSTURE_REST) &&
                     engine::posture_joints(p, &from);
    from_posture_ = have_from ? p : 0;
    uint16_t crc = trick_crc16(trick);
    bool hit = false;
    for (int i = 0; i < kCacheSize && !hit; i++) {
      const Cached& c = cache_[i];
      if (c.trick == &trick && c.crc == crc && c.mirror == mirror && c.from == from_posture_ && c.p.n == trick.n_frames) {
        pred_ = c.p;
        hit = true;
      }
    }
    if (!hit) {
      const planner::BodyModel& m = model_ != nullptr ? *model_ : default_model();
      // a move with its own path (the rear-up, planned on the same model with its own checks): the nominal
      // model's roll only
      bool corners = trick.track_a16 == nullptr;
      predicting_ =
          predictor_.ask(m, trick, mirror, have_from ? &from : nullptr, corners) == engine::PlanState::Planning;
    }
  }
  landing_ = false;
  stopping_ = false;
  adapt_hold_ = false;
  adapt_at_ = held_us_ = 0;
  adapt_n_ = 0;
  track_n_ = 0;
  gate_ = 0;
  shift_ = 0;
  wait_from_ = -1;
  last_frame_ = 0;
  met_ = stalled_ = false;
  still_n_ = 0;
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
  uint8_t how = kGateNotYet;
  bool waited = wait_from_ >= 0;
  if (g.kind == kGateRollPast && met_) how = kGateMet;
  else if (g.kind == kGateRollPast && stalled_ && waited) how = kGateStalled;
  else if (g.kind == kGateStill && waited && still_n_ >= kGateStillSamples) how = kGateMet;
  else if (waited && cur - wait_from_ >= (int64_t)g.max_ticks) how = kGateTimedOut;
  if (how == kGateNotYet) return true;
  int64_t late = cur > last_sent_ ? cur - last_sent_ : 0;
  shift_ += late;
  result_.gate_how[gate_] = how;
  result_.gate_wait_ms[gate_] = (uint16_t)(late * KILO_TICK_MS);
  logf(log_, LogLevel::Info, "trick %s: gate %u (%s) %s after %u ms", t.name, (unsigned)gate_,
       g.kind == kGateStill ? "still" : "past his side", gate_how_name(how), (unsigned)(late * KILO_TICK_MS));
  gate_++;
  wait_from_ = -1;
  met_ = stalled_ = false;
  still_n_ = 0;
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
  const TrickGate& g = t.gates[gate_];
  int32_t rate = mirror_ ? -(int32_t)tm.rate_roll : (int32_t)tm.rate_roll;  // + toward upright through the side
  if (g.kind == kGateStill) {
    bool still = tm.rate_pitch > -kGateStillA16 && tm.rate_pitch < kGateStillA16 && tm.rate_roll > -kGateStillA16 &&
                 tm.rate_roll < kGateStillA16 && tm.rate_yaw > -kGateStillA16 && tm.rate_yaw < kGateStillA16;
    still_n_ = still ? (uint8_t)(still_n_ < 250 ? still_n_ + 1 : 250) : 0;
    return;
  }
  // kGateRollPast: where he will be lead_ms from now, on the half of the turn that ends upright through the side
  int32_t ahead = to_go - rate * (int32_t)g.lead_ms / 1000;
  if (to_go <= 180 * 16 && (ahead <= g.past_a16 || to_go <= g.past_a16)) met_ = true;
  bool slow = rate > -kGateStillA16 && rate < kGateStillA16;
  still_n_ = slow ? (uint8_t)(still_n_ < 250 ? still_n_ + 1 : 250) : 0;
  if (still_n_ >= kGateStillSamples && !met_) stalled_ = true;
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
  cancel_queued(body_tick_now(clock_.now_us()));
  seq_.seek(to, (uint32_t)(last_sent_ - base_ - shift_));
  have_key_ = seq_.next(&key_);
  all_sent_ = !have_key_;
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
  engine::Joints j;
  if (reached == nullptr) {
    if (from_posture_ == 0 || !engine::posture_joints(from_posture_, &j)) return;
    start = {base_, next->m};
    for (uint8_t l = 0; l < 4; l++) {
      start.m.leg[2 * l] = (int16_t)planner::round_i(j.a[3 + l] * 16);
      start.m.leg[2 * l + 1] = (int16_t)planner::round_i(j.a[7 + l] * 16);
    }
    reached = &start;
  }
  // where the body is now on its way from the one to the other (straight: near enough for a hold)
  int64_t span = next->tick - reached->tick;
  int32_t f = span > 0 ? (int32_t)((cur - reached->tick) * 1024 / span) : 1024;
  f = f < 0 ? 0 : f > 1024 ? 1024 : f;
  kilo_pose_t hold = reached->m;
  for (int i = 0; i < 8; i++) hold.leg[i] = (int16_t)(reached->m.leg[i] + (next->m.leg[i] - reached->m.leg[i]) * f / 1024);
  for (int i = 0; i < 3; i++)
    if (reached->m.head[i] != (int16_t)KILO_HEAD_NOT_HELD && next->m.head[i] != (int16_t)KILO_HEAD_NOT_HELD)
      hold.head[i] = (int16_t)(reached->m.head[i] + (next->m.head[i] - reached->m.head[i]) * f / 1024);
  hold.pitch = (int16_t)(reached->m.pitch + (next->m.pitch - reached->m.pitch) * f / 1024);
  hold.roll = (int16_t)(reached->m.roll + (next->m.roll - reached->m.roll) * f / 1024);
  hold.flags = (uint8_t)(hold.flags & ~KILO_POSE_FLAGS_EASE);
  uint32_t cancelled = 0;
  for (uint32_t i = 0; i < n; i++) {
    Sent& s = ring_[(ring_n_ - 1 - i) % kRing];
    if (s.tick <= cur) break;
    kilo_pose_t m = hold;
    m.tick = (uint16_t)(s.tick & 0xFFFF);
    if (link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&m, sizeof m)) {
      s.m = m;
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
  engine::Joints j;
  planner::real pitch = 0, roll = 0;
  int64_t cur = body_tick_now(now);
  cancel_queued(cur);
  bool keyed = !(trick_->flags & kTrickFallOk) && cur >= 0 && engine::posture_joints(trick_->end_posture, &j) &&
               engine::posture_attitude(trick_->end_posture, &pitch, &roll);
  if (keyed) {
    kilo_pose_t m = {};
    int64_t tick = cur + (ticks > kLookahead ? ticks : kLookahead);
    if (tick <= last_sent_) tick = last_sent_ + (ticks > 0 ? ticks : 1);
    m.epoch = (uint8_t)epoch_;
    m.tick = (uint16_t)(tick & 0xFFFF);
    m.flags = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB |
              KILO_POSE_FLAGS_EASE;
    for (uint8_t l = 0; l < 4; l++) {
      m.leg[2 * l] = (int16_t)planner::round_i(j.a[3 + l] * 16);
      m.leg[2 * l + 1] = (int16_t)planner::round_i(j.a[7 + l] * 16);
    }
    for (uint8_t k = 0; k < 3; k++) m.head[k] = (int16_t)planner::round_i(j.a[k] * 16);
    m.pitch = clamp_pitch(planner::round_i(pitch * 16));
    m.roll = clamp_roll(planner::round_i(roll * 16));
    // the end posture (STAND, SIT: on the four feet by the model, mind/tests/test_one_model.py): the board
    // balances through what both ends of the way there have on the floor
    m.support = (uint8_t)(KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF | KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB);
    keyed = link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&m, sizeof m);
    if (keyed) {
      last_sent_ = tick;
      sent_++;
      have_key_ = false;
      all_sent_ = true;
      stopping_ = true;
      logf(log_, LogLevel::Info, "trick %s: stopping: back to %s over %u ticks (the model: pitch %d, roll %d tenths)",
           trick_->name, engine::posture_word(trick_->end_posture), (unsigned)(tick - cur),
           planner::round_i(pitch * 10), planner::round_i(roll * 10));
      return;
    }
  }
  end_posture(ticks);
  ended(kStopped, now);
}

void TrickPlayer::fail(const char* why) {
  if (step_ == Step::Playing) end_posture(0);  // the body holds the last key: its end posture
  link_.hold_goal(KILO_MSG_SET_POSTURE, false);
  own_goal_ = false;
  step_ = Step::Idle;
  result_.state = PlayState::Failed;
  if (why != error_) format(error_, sizeof error_, "%s", why);
  result_.error = error_;
  logf(log_, LogLevel::Warn, "trick %s: %s", trick_ != nullptr ? trick_->name : "?", error_);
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
                                      ticks != 0 ? ticks : (uint8_t)KILO_PARAM_XFADE_TICKS_DEFAULT, posture_flags_);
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
  result_.has_worst = watch_.worst(&result_.worst);
  char off[176] = "";
  if (result_.has_worst) {
    const GuardWatch::Worst& w = result_.worst;
    char a[12], b[12], c[12], d[12], e[12];
    format(off, sizeof off, ";%s off the model at most %s deg at %u.%02u s (roll %s/%s, nose up %s/%s)",
           result_.off_balance ? " OFF BALANCE," : "", fmt_a16(a, w.d), (unsigned)(w.at_ms / 1000u),
           (unsigned)(w.at_ms / 10u % 100u), fmt_a16(b, w.roll), fmt_a16(c, w.roll_model), fmt_a16(d, w.nose),
           fmt_a16(e, w.nose_model));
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
      c.from = from_posture_;
      c.p = pred_;
    }
  }
  result_.predicted = pred_.n == trick_->n_frames;
  // every move is planned on the model: one it gives no prediction of (no attitude, no support, no verdict)
  // does not play; the get-up (FALL_OK) brings its own (engine/pop.h)
  if (!result_.predicted && !(trick_->flags & kTrickFallOk)) {
    result_.refused = true;
    format(error_, sizeof error_, "refused: no prediction from the model");
    fail(error_);
    return false;
  }
  if (result_.predicted && pred_.tips && trick_->track_a16 == nullptr) {
    result_.refused = true;
    format(error_, sizeof error_, "refused: the model says he tips over: %s", pred_.why != nullptr ? pred_.why : "?");
    fail(error_);
    return false;
  }
  return result_.predicted || trick_->load != nullptr ? load_check() : true;
}

// The servo load the model predicts (engine/predict.h): logged at every start; past [model.servo] hold_kgcm a
// warning; past it for longer than hold_over_s (the model's servo gives way) the move is refused, but for a
// move planned on the same model with its own path (the rear-up: Trick.track_a16, engine/rear.h, whose search
// keeps to hold_over_s) and for a kTrickLoadWarn trick (the original's tricks, engine/skill.h): those play
// with the OVERLOAD warning saying so (PlayResult.overload, the session's overload=). True when it may play.
bool TrickPlayer::load_check() {
  const planner::BodyModel& m = model_ != nullptr ? *model_ : default_model();
  static const char* const kJoint[] = {"pan", "tilt", "tail", "lf shoulder", "rf shoulder", "rb shoulder",
                                       "lb shoulder", "lf knee", "rf knee", "rb knee", "lb knee"};
  int j = pred_.load_joint;
  if (mirror_ && j >= 3) j = (j - 3) % 2 == 0 ? j + 1 : j - 1;  // the other side's servo of the same kind
  const char* joint = j >= 0 && j < (int)KILO_JOINT_COUNT ? kJoint[j] : "?";
  result_.load_kgcm = pred_.load_kgcm;
  result_.over_s = pred_.over_s;
  result_.load_joint = (int8_t)j;
  result_.load_frame = (uint8_t)pred_.load_frame;
  result_.margin_mm = pred_.margin;
  int load = planner::round_i(pred_.load_kgcm * 100), hold = planner::round_i(m.hold_kgcm * 100);
  int over = planner::round_i(pred_.over_s * 100), most = planner::round_i(m.hold_over_s * 100);
  bool own = trick_->track_a16 != nullptr && trick_->track_roll_a16 == nullptr;  // the rear-up's own path
  bool warn = (trick_->flags & kTrickLoadWarn) != 0;
  if (pred_.over_s > m.hold_over_s && !own && !warn) {
    result_.refused = true;
    format(error_, sizeof error_,
           "refused: the model says a servo gives way: the %s holds %d.%02d kg cm, past %d.%02d for %d.%02d s (it holds "
           "%d.%02d s)",
           joint, load / 100, load % 100, hold / 100, hold % 100, over / 100, over % 100, most / 100, most % 100);
    fail(error_);
    return false;
  }
  if (pred_.over_s > m.hold_over_s && (warn || own)) {
    result_.overload = true;
    logf(log_, LogLevel::Warn,
         "trick %s: OVERLOAD: the model says a servo gives way: the %s holds %d.%02d kg cm, past %d.%02d for %d.%02d s "
         "(it holds %d.%02d s): playing it anyway, for the data",
         trick_->name, joint, load / 100, load % 100, hold / 100, hold % 100, over / 100, over % 100, most / 100,
         most % 100);
  }
  logf(log_, pred_.load_kgcm > m.hold_kgcm ? LogLevel::Warn : LogLevel::Info,
       "trick %s: servo load: at most %d.%02d kg cm (the %s, frame %d)%s; past %d.%02d for %d.%02d s", trick_->name,
       load / 100, load % 100, joint, pred_.load_frame, pred_.load_kgcm > m.hold_kgcm ? ": MORE THAN A SERVO HOLDS" : "",
       hold / 100, hold % 100, over / 100, over % 100);
  // the moves that turn him faster than the board's balance follows: named, played as planned
  char fast[200];
  int nf = result_.predicted ? too_fast(*trick_, speed_, pred_.pitch, pred_.roll, fast, sizeof fast) : 0;
  if (nf > 0)
    logf(log_, LogLevel::Info, "trick %s: faster than the balance follows (%d deg/s): %s", trick_->name,
         (int)(KILO_BALANCE_SLEW_DEG_PER_TICK * 1000 / KILO_TICK_MS), fast);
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
  if (trick_->track_roll_a16 != nullptr) {  // a skill's own roll path (engine/skill.h), mirrored as it plays
    for (uint8_t f = 0; f < trick_->n_frames && f < kMaxFrames; f++)
      own_roll_[f] = mirror_ ? (int16_t)-trick_->track_roll_a16[f] : trick_->track_roll_a16[f];
    Rooms rm;
    rm.support = pred_.support;
    rm.deg = pred_.room;
    watch_.reset(*trick_, speed_, pred_.pitch, own_roll_, result_.predicted ? pred_.wide : nullptr, nullptr,
                 result_.predicted ? &rm : nullptr);
  } else if (result_.predicted) {
    Knots k;
    k.u = pred_.knot_u;
    k.pitch = pred_.knot_pitch;
    k.roll = pred_.knot_roll;
    Rooms rm;
    rm.support = pred_.support;
    rm.deg = pred_.room;
    watch_.reset(*trick_, speed_, pred_.pitch, pred_.roll, pred_.wide, &k, &rm);
  } else {
    watch_.reset(*trick_, speed_);
  }
  char design[16] = "";
  if (trick_->design != 0) format(design, sizeof design, ", design %u", (unsigned)trick_->design);
  logf(log_, LogLevel::Info, "trick %s: playing (id %u, speed %u/64%s%s), from body tick %u", trick_->name,
       result_.trick_id, speed_, mirror_ ? ", mirrored" : "", design, (unsigned)(base_ & 0xFFFF));
  return true;
}

// The error stream (the watch's last reading against the model's path) adapts the move: holds it while the
// error grows inside the band, until it settles (player.h). at: us since the play; cur: the body's tick.
void TrickPlayer::adapt(uint64_t at, int64_t cur) {
  int16_t off = 0, band = 0;
  bool own = trick_->track_a16 != nullptr && trick_->track_roll_a16 == nullptr;  // the rear-up's own path
  bool watched = watch_.last_off(&off, &band) && result_.predicted && !(trick_->flags & kTrickFallOk) && !own &&
                 !landing_ && !stopping_ && band > 0;
  if (!watched) {
    adapt_n_ = 0;
    return;
  }
  char a[12], b[12];
  if (!adapt_hold_) {
    bool growing = (int32_t)off * 100 > (int32_t)band * kAdaptStartPct;
    adapt_n_ = growing ? (uint8_t)(adapt_n_ + 1) : (uint8_t)0;
    if (adapt_n_ < kAdaptOver || result_.adapted >= kAdaptMaxHolds || !have_key_) return;
    adapt_hold_ = true;
    adapt_at_ = at;
    adapt_n_ = 0;
    result_.adapted++;
    logf(log_, LogLevel::Warn, "trick %s: ADAPT: holding at %u.%02u s in frame %u: off the model %s deg (band %s): "
         "waiting for it to settle", trick_->name, (unsigned)(at / 1000000u), (unsigned)(at / 10000u % 100u),
         (unsigned)last_frame_, fmt_a16(a, off), fmt_a16(b, band));
    return;
  }
  bool settled = (int32_t)off * 100 <= (int32_t)band * kAdaptSettlePct;
  adapt_n_ = settled ? (uint8_t)(adapt_n_ + 1) : (uint8_t)0;
  bool timeout = at - adapt_at_ >= kAdaptMaxUs;
  if (adapt_n_ < kAdaptSettle && !timeout) return;
  // go on: the keys after the hold that much later, the watch's clock with them
  int64_t late = cur > last_sent_ ? cur - last_sent_ : 0;
  shift_ += late;
  held_us_ += (uint64_t)late * (uint64_t)kTickUs;
  adapt_hold_ = false;
  adapt_n_ = 0;
  uint32_t ms = (uint32_t)((at - adapt_at_) / 1000u);
  result_.adapt_ms += ms;
  logf(log_, LogLevel::Info, "trick %s: ADAPT: %s after %u ms (off the model %s deg): going on", trick_->name,
       settled ? "settled" : "not settled", (unsigned)ms, fmt_a16(a, off));
}

// A trick the model predicts the path of (Trick.track_a16): every kTrackLogEvery TELEMETRY a line with the
// nose up and roll measured against the model's, so that one recording shows where a move left the path.
void TrickPlayer::track_log(uint64_t at_us, const kilo_telemetry_t& tm) {
  const Trick& t = *trick_;
  if (t.track_a16 == nullptr || (track_n_++ % kTrackLogEvery) != 0) return;
  int16_t pred = 0;
  uint8_t fr = 0;
  if (!watch_.last_predicted(&pred, &fr)) return;
  char a[12], b[12], c[12], d[12];
  const char* name = t.frame_names != nullptr ? t.frame_names[fr] : "";
  if (t.track_roll_a16 != nullptr) {  // (engine/skill.h) the roll's prediction too: the frame's, at its end
    char e[12];
    int16_t r = t.track_roll_a16[fr];
    logf(log_, LogLevel::Info, "trick %s: %u.%02u s %s: nose up %s (model %s), roll %s (model %s)", t.name,
         (unsigned)(at_us / 1000000u), (unsigned)(at_us / 10000u % 100u), name, fmt_a16(a, -tm.pitch), fmt_a16(b, pred),
         fmt_a16(c, tm.roll), fmt_a16(e, mirror_ ? -r : r));
    return;
  }
  logf(log_, LogLevel::Info, "trick %s: %u.%02u s %s: nose up %s (model %s), roll %s, nose rising %s deg/s", t.name,
       (unsigned)(at_us / 1000000u), (unsigned)(at_us / 10000u % 100u), name, fmt_a16(a, -tm.pitch), fmt_a16(b, pred),
       fmt_a16(c, tm.roll), fmt_a16(d, -tm.rate_pitch));
}

bool TrickPlayer::send_key(const TrickKey& k) {
  const Trick& t = *trick_;
  kilo_pose_t m = {};
  // (a key closer than the look-ahead could arrive after its tick: it waits, and so do the ones after it)
  int64_t tick = base_ + shift_ + (int64_t)k.at;
  if (tick < base_ + kLookahead) tick = base_ + kLookahead;
  if (sent_ != 0 && tick <= last_sent_) tick = last_sent_ + 1;
  m.epoch = (uint8_t)epoch_;
  m.tick = (uint16_t)(tick & 0xFFFF);
  m.flags = KILO_POSE_FLAGS_JOINT_LF | KILO_POSE_FLAGS_JOINT_RF | KILO_POSE_FLAGS_JOINT_RB | KILO_POSE_FLAGS_JOINT_LB;
  if (t.flags & kTrickFallOk) m.flags |= KILO_POSE_FLAGS_FALL_OK;
  if (k.ease == kCosine) m.flags |= KILO_POSE_FLAGS_EASE;
  for (uint8_t l = 0; l < 4; l++) {
    m.leg[2 * l] = trick_angle(t, k.frame, (uint8_t)(3 + l), mirror_);
    m.leg[2 * l + 1] = trick_angle(t, k.frame, (uint8_t)(7 + l), mirror_);
  }
  for (uint8_t j = 0; j < 3; j++) {
    bool driven = (t.joint_mask >> kCanonical[j]) & 1u;
    m.head[j] = driven ? trick_angle(t, k.frame, j, mirror_) : (int16_t)KILO_HEAD_NOT_HELD;
  }
  // the attitude the model predicts at this key (the board's reference and the zero of its error): a move's
  // own path where it has one (the rear-up's nose up with the legs' give; a skill's pitch and roll,
  // engine/skill.h; the get-up's), else the predictor's (every move but the get-up has one: predict_step)
  bool fall_ok = (t.flags & kTrickFallOk) != 0;
  if (t.track_a16 != nullptr && t.track_roll_a16 != nullptr) {
    int p = -t.track_a16[k.frame], r = mirror_ ? -t.track_roll_a16[k.frame] : t.track_roll_a16[k.frame];
    if ((t.flags & kTrickFallOk) &&
        (p < KILO_POSE_PITCH_MIN || p > KILO_POSE_PITCH_MAX || r < KILO_POSE_ROLL_MIN || r > KILO_POSE_ROLL_MAX)) {
      p = r = 0;  // lying (the get-up): past what POSE carries (pitch +-90, roll +-30 deg); the board's "no
                  // reference", and the watch holds the readings to the model's in the mind
    }
    m.pitch = clamp_pitch(p);
    m.roll = clamp_roll(r);
  } else if (!fall_ok) {
    m.pitch = clamp_pitch(t.track_a16 != nullptr ? -t.track_a16[k.frame] : pred_.pitch[k.frame]);
    m.roll = clamp_roll(pred_.roll[k.frame]);
  }  // (a get-up without its own path: 0, 0, the board's "no reference")
  // what he stands on at this key, by the model: the board balances through it (all four feet in joint
  // space, the hind legs' roll on the hind feet, held on three). The predictor's; the get-up's own (mirrored
  // with it), which says where nothing that can push is on the floor (engine/rest.h kNothingPushes)
  m.support = fall_ok ? (mirror_ ? engine::mirror_support(t.track_support[k.frame]) : t.track_support[k.frame])
                      : pred_.support[k.frame];
  if (!link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&m, sizeof m)) return false;
  ring_[ring_n_ % kRing] = {tick, m};
  ring_n_++;
  last_sent_ = tick;
  last_frame_ = k.frame;
  if (!landing_ && !stopping_ && k.frame > result_.reached) result_.reached = k.frame;
  sent_++;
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
    if (adapt_hold_) break;  // the error stream holds the move (adapt())
    if (sent_ != 0 && gate_blocks(key_, cur)) break;
    if (!send_key(key_)) return fail("POSE could not be sent");
    have_key_ = seq_.next(&key_);
    all_sent_ = !have_key_;
  }
  // The watch, on every new TELEMETRY.
  if (!watch_.fired() && !stopping_ && st.telemetry_count != seen_telemetry_) {
    seen_telemetry_ = st.telemetry_count;
    uint64_t at = st.telemetry_at_us > played_at_ ? st.telemetry_at_us - played_at_ : 0;
    // the watch's clock: the play's, less the holds (held still while one lasts)
    // (holding: it runs on to the last key sent, where the body stops, and waits there)
    uint64_t wat = at > held_us_ ? at - held_us_ : 0;
    if (adapt_hold_) {
      int64_t k = last_sent_ - base_ - shift_;
      uint64_t key_us = k > 0 ? (uint64_t)k * (uint64_t)kTickUs : 0;
      if (wat > key_us) wat = key_us;
    }
    const char* why = watch_.feed(wat, st.telemetry.pitch, st.telemetry.roll);
    if (watch_.has_sample()) {  // the flight recorder takes it (record/recorder.h WATCH)
      watch_n_++;
      watch_tick_ = st.telemetry.tick;
    }
    track_log(wat, st.telemetry);
    if (why == nullptr) adapt(at, cur);
    if (why != nullptr) {
      result_.guard = why;
      result_.off_balance = watch_.off_path();
      logf(log_, LogLevel::Warn, "trick %s: %s: stopping", trick_->name, why);
      if (land()) return;
      return stop_stream(stop_ticks(), now);
    }
    // Someone else's goal or a reflex took the joints without an event seen.
    if (stream_seen_ && st.telemetry.mode != KILO_MODE_STREAM) return ended(kPreempted, now);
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
