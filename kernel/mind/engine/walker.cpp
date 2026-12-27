#include "engine/walker.h"
#include "engine/rest.h"
#include "link/names.h"
#include "request/goal.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"

namespace kilo {
namespace engine {

using planner::fixed_i;
using planner::m_cos;
using planner::m_inf;
using planner::m_sin;
using planner::radians;
using planner::round_i;

// ---- the body clock -------------------------------------------------------------------

void BodyClock::reset() {
  head_ = n_ = 0;
  has_raw_ = false;
  max_ = 0;
  below_ = 0;
  tick_ = 0;
  resets_ = 0;
}

int64_t BodyClock::add(uint16_t raw_tick, uint64_t rx_us) {
  if (!has_raw_) {
    tick_ = raw_tick;
  } else {
    uint16_t d = (uint16_t)(raw_tick - raw_);
    if (d >= 0x8000) {  // backwards: a restart (the stream ends on the reboot anyway)
      head_ = n_ = 0;
      below_ = 0;
      tick_ = raw_tick;
    } else {
      tick_ += d;
    }
  }
  has_raw_ = true;
  raw_ = raw_tick;
  int64_t off = tick_ * (int64_t)kTickUs - (int64_t)rx_us;
  bool full = n_ == kClockWindow;
  int64_t dropped = full ? offs_[head_] : 0;
  if (full) {
    offs_[head_] = off;
    head_ = (head_ + 1) % kClockWindow;
  } else {
    offs_[(head_ + n_) % kClockWindow] = off;
    n_++;
  }
  if (full && dropped >= max_) {
    max_ = offs_[0];
    for (int i = 1; i < n_; i++) max_ = offs_[i] > max_ ? offs_[i] : max_;
  } else if (off > max_ || n_ == 1) {
    max_ = off;
  }
  if (off < max_ - kClockBehindUs) {
    if (++below_ >= kClockResetFrames) {  // the body's tick fell back: start again from these
      int64_t recent[kClockResetFrames];
      for (int i = 0; i < kClockResetFrames; i++)
        recent[i] = offs_[(head_ + n_ - kClockResetFrames + i) % kClockWindow];
      head_ = 0;
      n_ = kClockResetFrames;
      max_ = recent[0];
      for (int i = 0; i < kClockResetFrames; i++) {
        offs_[i] = recent[i];
        max_ = recent[i] > max_ ? recent[i] : max_;
      }
      below_ = 0;
      resets_++;
    }
  } else {
    below_ = 0;
  }
  return tick_;
}

bool BodyClock::now(uint64_t t_us, double* tick) const {
  if (n_ == 0) return false;
  *tick = ((double)t_us + (double)max_) / (double)kTickUs;
  return true;
}

void pack_pose(uint8_t epoch, const TickPlan& tp, const BodyModel& m, kilo_pose_t* out) {
  out->epoch = epoch;
  out->tick = (uint16_t)(tp.tick & 0xFFFF);
  out->flags = 0;  // four feet
  for (int i = 0; i < kLegs; i++) {
    out->leg[2 * i] = tp.xq[i];  // quarter mm
    out->leg[2 * i + 1] = tp.zq[i];
  }
  for (int k = 0; k < 3; k++) out->head[k] = KILO_HEAD_NOT_HELD;  // the head and tail: IDLE's (STANCE: STAND's)
  // what TELEMETRY should read: the plan's attitude as the sensor reads it (the model's imu_*_deg level)
  int p = round_i(to_a16(tp.pitch + m.imu_pitch_deg)), r = round_i(to_a16(tp.roll + m.imu_roll_deg));
  out->pitch = (int16_t)(p < -480 ? -480 : p > 480 ? 480 : p);
  out->roll = (int16_t)(r < -480 ? -480 : r > 480 ? 480 : r);
  out->support = tp.support;
}

// ---- the walker -----------------------------------------------------------------------

Walker::Walker(SerialLink& link, Clock& clock, Log& log, const BodyModel& model, const perception::Stillness& still,
               watch::Watch& watch, const SolverConfig& config)
    : link_(link), clock_(clock), log_(log), still_(still), watch_(watch), solver_(model, config) {
  for (int g = 0; g < kGaits; g++)
    for (int mo = 0; mo < 2; mo++) learned_[g][mo] = model_own_dps(model, g, (Motion)mo);
}

static int gait_index(const Gait& g) {
  for (int i = 0; i < kGaits; i++)
    if (&kGaitTable[i] == &g) return i;
  return 0;
}

real Walker::learned_own(const Gait& g, Motion mo) const {
  int k = gait_index(g) * 2 + (int)mo;
  if (phase_ == WalkPhase::Streaming && k == hold_key_) return hold_.learned();
  return learned_[k / 2][k % 2];
}

real Walker::straight_trim(const Gait& g, real speed_mm_s) const {
  return trim_for(learned_own(g, Motion::Straight), straight_gain_dps(solver_.model(), g, speed_mm_s));
}

// The hold has the own turn of the gait the solver walks now and of its motion (straight, turning in place;
// a gait change under way keeps the old one until the new gait starts: through home, no hold meanwhile).
// A walk's first: start(); a change within the walk keeps the heading turned so far.
void Walker::hold_key() {
  int k = gait_index(solver_.gait()) * 2 + (int)motion_of(solver_.direction());
  if (k == hold_key_) return;
  if (hold_key_ >= 0) {
    learned_[hold_key_ / 2][hold_key_ % 2] = hold_.learned();
    hold_.relearn(learned_[k / 2][k % 2]);
  } else {
    hold_.start(learned_[k / 2][k % 2]);
  }
  hold_key_ = k;
}

void Walker::on_telemetry(const kilo_telemetry_t& t) {
  uint64_t rx = link_.state().telemetry_at_us;
  seen_[(seen_head_ + seen_n_) % kClockWindow] = {t.tick, rx};
  if (seen_n_ < kClockWindow) seen_n_++;
  else seen_head_ = (seen_head_ + 1) % kClockWindow;
  if (phase_ != WalkPhase::Streaming) {  // still between walks: the gyro's offset
    bias_.add(from_a16((real)t.rate_yaw), still_.still(perception::Still::Level) && t.mode == KILO_MODE_IDLE);
    return;
  }
  if (tel_n_ == kQueue) {  // a wake very late: the oldest goes (BodyState.history keeps the newest too)
    tel_head_ = (tel_head_ + 1) % kQueue;
    tel_n_--;
    stats_.dropped_rx++;
  }
  tel_q_[(tel_head_ + tel_n_++) % kQueue] = {t, rx};
}

void Walker::on_event(const kilo_event_t& e) {
  if (phase_ != WalkPhase::Streaming) return;
  if (ev_n_ == kQueue) {
    ev_head_ = (ev_head_ + 1) % kQueue;
    ev_n_--;
    stats_.dropped_rx++;
  }
  ev_q_[(ev_head_ + ev_n_++) % kQueue] = e;
}

const char* Walker::check_can_walk() const {
  const BodyState& st = link_.state();
  if (st.proto_ok == 0) return "protocol mismatch: refusing to drive";
  if (st.epoch == kNoEpoch || !st.alive(clock_.now_us(), KILO_BODY_LOST_MS * 1000u))
    return "no telemetry from the body";
  uint8_t mode = st.telemetry.mode;
  if (mode == KILO_MODE_FALLEN) return "Kilo is down: the fall reflex holds the joints";
  return nullptr;
}

const char* Walker::start(const WalkGoal& goal) {
  uint64_t now = clock_.now_us();
  if (phase_ == WalkPhase::Streaming && !solver_.stopping()) {
    update(goal);
    mark(WalkMark::Change);
    return nullptr;
  }
  if (phase_ == WalkPhase::SetStream || phase_ == WalkPhase::Stance) {  // not streaming yet: walk this instead
    goal_ = goal;
    mark(WalkMark::Change);
    return nullptr;
  }
  if (phase_ == WalkPhase::Streaming) {  // a planned stop under way: after it (or after kQueueWaitUs)
    queued_ = true;
    queued_goal_ = goal;
    queued_at_ = now;
    mark(WalkMark::Queued);
    return nullptr;
  }
  const char* err = check_can_walk();
  if (err != nullptr) return err;
  begin_setup(goal, now);
  return nullptr;
}

void Walker::update(const WalkGoal& goal) {
  solver_.set_gait(*goal.gait);
  solver_.set_direction(goal.direction);
  solver_.set_steer(goal.steer);
  solver_.set_cadence(goal.cadence);
  if (goal.speed_mm_s >= 0) solver_.set_speed(goal.speed_mm_s);
  goal_ = goal;
}

void Walker::stop() {
  queued_ = false;
  if (phase_ == WalkPhase::Streaming) {
    bool was = solver_.stopping();
    solver_.stop();
    if (!was) mark(WalkMark::Stop);
  } else if (phase_ != WalkPhase::Idle) {  // not streaming yet: no walk at all
    end("stopped before the stream started", true);
    teardown(false);
  }
}

void Walker::halt() {
  queued_ = false;
  if (phase_ == WalkPhase::Streaming) {
    if (solver_.halting() || solver_.done() || handover_) return;
    replanned_ = replan_from_now();
    solver_.halt();
    mark(WalkMark::Stop);
  } else if (phase_ != WalkPhase::Idle) {  // not streaming yet: no walk at all
    end("stopped before the stream started", true);
    teardown(false);
  }
}

// The solver put back to the first tick the body has not played yet (its
// tick + kReplanAheadTicks: the POSE for the next one may be on the wire), so
// the next wake solves and sends those ticks again. Returns how many.
uint32_t Walker::replan_from_now() {
  double body;
  if (!clock_est_.now(clock_.now_us(), &body)) return 0;
  int64_t cur = (int64_t)body;
  if ((double)cur > body) cur--;
  int64_t from = cur + kReplanAheadTicks;
  if (from < 0 || from >= (int64_t)solver_.tick()) return 0;
  Snap& s = snaps_[(uint32_t)from % (uint32_t)kSnaps];
  if (!s.used || s.tick != (uint32_t)from) return 0;
  uint32_t n = solver_.tick() - (uint32_t)from;
  solver_ = s.p;
  return n;
}

void Walker::abort(const char* why, bool asked) {
  queued_ = false;
  if (phase_ == WalkPhase::Idle) return;
  bool streamed = phase_ == WalkPhase::Streaming;
  end(why, asked);
  teardown(streamed);
}

void Walker::begin_setup(const WalkGoal& goal, uint64_t now) {
  goal_ = goal;
  ended_ = nullptr;
  ok_ = false;
  if (!restore_divs_) telem_div_before_ = divs_[0];  // else the previous walk's rate is still to be put back
  restore_divs_ = false;
  balance_changed_ = false;
  stream_req_sent_ = false;
  phase_ = WalkPhase::SetStream;
  phase_at_ = now;
  mark(WalkMark::Setup);
  setup_step(now);
}

void Walker::posture_stance(bool balance) {
  request::send_posture(link_, KILO_POSTURE_STANCE, 0, balance ? KILO_POSTURE_FLAGS_BALANCE : 0);
}

void Walker::setup_step(uint64_t now) {
  if (phase_ == WalkPhase::SetStream) {
    const Request& r = link_.req();
    if (!stream_req_sent_) {
      kilo_set_stream_t s = {1, divs_[1], divs_[2]};
      if (link_.request(KILO_MSG_SET_STREAM, (const uint8_t*)&s, sizeof s)) {
        stream_req_sent_ = true;
        stream_req_seq_ = link_.req().seq;
      } else if (now - phase_at_ > kSetStreamWaitUs) {  // the request slot stayed busy, or no link
        end("SET_STREAM could not be sent", false);
        teardown(false);
      }
      return;
    }
    if (r.type != KILO_MSG_SET_STREAM || r.seq != stream_req_seq_ || r.state == RequestState::Waiting) return;
    if (r.state != RequestState::Done || r.status != KILO_ACK_STATUS_OK) {
      format(why_, sizeof why_, "SET_STREAM %s",
             r.state == RequestState::Done ? ack_status_name(r.status) : "timed out");
      end(why_, false);
      teardown(false);
      return;
    }
    divs_[0] = 1;
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    if (g != nullptr)  // the posture's balance flag, carried through the walk and its end
      posture_balance_ = (g->payload[3] & KILO_POSTURE_FLAGS_BALANCE) != 0;
    if (!goal_.balance) {
      g = link_.goal(KILO_MSG_SET_BALANCE);
      restore_balance_ = g != nullptr;
      if (g != nullptr) mem_copy(balance_before_, g->payload, sizeof balance_before_);
      kilo_set_balance_t b = solver_.model().balance.goal(false);
      link_.set_goal(KILO_MSG_SET_BALANCE, (const uint8_t*)&b, sizeof b);
      balance_changed_ = true;
    }
    // STANCE, also when the body still holds a stream that ended
    // without the planned stop: the posture ends that.
    posture_stance(goal_.balance && posture_balance_);
    phase_ = WalkPhase::Stance;
    phase_at_ = now;
    return;
  }
  if (phase_ == WalkPhase::Stance && now - phase_at_ >= kStanceWaitUs) {
    link_.clear_goal(KILO_MSG_SET_POSTURE);  // a refresh would end the stream
    if (!begin_stream(now)) {
      end("no telemetry from the body", false);
      teardown(false);
    }
  }
}

bool Walker::begin_stream(uint64_t now) {
  clock_est_.reset();
  for (int i = 0; i < seen_n_; i++) {
    const Seen& s = seen_[(seen_head_ + i) % kClockWindow];
    clock_est_.add(s.tick, s.rx_us);
  }
  double now_tick;
  if (!clock_est_.now(now, &now_tick)) return false;
  int64_t first = (int64_t)now_tick;
  if ((double)first > now_tick) first--;
  tracker_.reset();
  solver_.start(*goal_.gait, goal_.direction, goal_.speed_mm_s, (uint32_t)(first + kLookahead), -1, goal_.steer,
                goal_.cadence);
  hold_key_ = -1;
  hold_key();
  has_yaw_tick_ = false;
  bound_logged_ = false;
  const BodyState& st = link_.state();
  epoch_ = st.epoch;
  reboots_ = st.reboots;
  tel_head_ = tel_n_ = ev_head_ = ev_n_ = 0;
  stats_ = {};
  odo_.reset();
  gait_seen_ = has_last_tel_ = handover_ = started_ = stalled_ = false;
  for (Pred& p : pred_) p.used = false;
  for (Snap& s : snaps_) s.used = false;
  replanned_ = 0;
  phase_ = WalkPhase::Streaming;
  next_wake_ = now;
  watch_from_ = first;
  follow();
  char v[16];
  format_fixed(v, sizeof v, fixed_i(solver_.timing().speed_mm_s, 1), 1);
  logf(log_, LogLevel::Info, "walk %s %s at %s mm/s", goal_.gait->name, direction_name(goal_.direction), v);
  // the servo load it starts from (the model's, four feet at the gait's height): logged; past what a servo
  // holds a warning (walks are known to work on the floor: never refused for it)
  {
    const BodyModel& m = solver_.model();
    WorstLoad w = stance_load(m, m.stance_height(goal_.gait->body_h_256));
    int l = round_i(w.kgcm * 100), h = round_i(m.hold_kgcm * 100);
    logf(log_, w.kgcm > m.hold_kgcm ? LogLevel::Warn : LogLevel::Info,
         "walk %s: servo load standing %d.%02d kg cm (joint %d; a servo holds %d.%02d)%s", goal_.gait->name, l / 100,
         l % 100, w.joint, h / 100, h % 100, w.kgcm > m.hold_kgcm ? ": MORE THAN A SERVO HOLDS" : "");
  }
  mark(WalkMark::Stream);
  return true;
}

void Walker::end(const char* why, bool ok) {
  if (ended_ != nullptr) return;
  format(ended_buf_, sizeof ended_buf_, "%s", why);
  ended_ = ended_buf_;
  ok_ = ok;
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "walk ended: %s (sent %u skipped %u underruns %u)", ended_,
       (unsigned)stats_.sent, (unsigned)stats_.skipped, (unsigned)stats_.underruns);
  // The walk's summary (kept in the RAM log: Info): what the solver and the
  // error tracker made of it. A walk that ended in its setup has none.
  if (phase_ == WalkPhase::Streaming) {
    if (hold_key_ >= 0) learned_[hold_key_ / 2][hold_key_ % 2] = hold_.learned();  // the next walk starts there
    log_status(LogLevel::Info);
  }
  mark(WalkMark::End);
}

void Walker::teardown(bool streamed) {
  if (streamed && handover_) {
    const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
    if (g != nullptr && g->payload[1] == KILO_POSTURE_STANCE) link_.clear_goal(KILO_MSG_SET_POSTURE);
  }
  restore_divs_ = true;  // JOINTS / IMU_RAW go on once a second (kRecordStreamDiv)
  send_stream_divs_step();
  if (balance_changed_) {
    balance_changed_ = false;
    if (restore_balance_) link_.set_goal(KILO_MSG_SET_BALANCE, balance_before_, sizeof balance_before_);
    else link_.clear_goal(KILO_MSG_SET_BALANCE);
    restore_balance_ = false;
  }
  phase_ = WalkPhase::Idle;
  if (watch_.path().move == KILO_WATCH_MOVE_WALK) watch_.end();
}

void Walker::send_stream_divs_step() {
  if (!restore_divs_ || !link_.connected()) return;
  kilo_set_stream_t s = {telem_div_before_, divs_[1], divs_[2]};
  if (link_.request(KILO_MSG_SET_STREAM, (const uint8_t*)&s, sizeof s)) {
    restore_divs_ = false;
    divs_[0] = telem_div_before_;
  }
}

// ---- the odometry ---------------------------------------------------------------------

void Odometer::reset() {
  head_ = n_ = 0;
  pushed_ = travel_ = x_ = y_ = 0;
  ticks_ = 0;
}

void Odometer::add(const TickPlan& tp, real ground_frac, real heading_deg) {
  // a tick solved again (the quick stop): what was counted from it on is taken back
  while (n_ > 0) {
    const Step& last = ring_[(head_ + kRing - 1) % kRing];
    if (last.tick < tp.tick) break;
    pushed_ -= last.push;
    travel_ -= last.travel;
    x_ -= last.dx;
    y_ -= last.dy;
    ticks_--;
    head_ = (head_ + kRing - 1) % kRing;
    n_--;
  }
  Step st = {};
  st.tick = tp.tick;
  st.support = tp.support;
  for (int leg = 0; leg < kLegs; leg++) st.xq[leg] = tp.xq[leg];
  if (n_ > 0) {
    const Step& prev = ring_[(head_ + kRing - 1) % kRing];
    if (prev.tick + 1 == tp.tick) {
      int k = 0;
      real d = 0;
      for (int leg = 0; leg < kLegs; leg++)
        if (prev.support & tp.support & (1u << leg)) {
          d += (real)(prev.xq[leg] - tp.xq[leg]) / 4;
          k++;
        }
      if (k > 0) st.push = d / (real)k;
      st.travel = st.push * ground_frac;
      real h = radians(heading_deg);
      st.dx = st.travel * m_cos(h);
      st.dy = st.travel * m_sin(h);
      pushed_ += st.push;
      travel_ += st.travel;
      x_ += st.dx;
      y_ += st.dy;
      ticks_++;
    }
  }
  ring_[head_] = st;
  head_ = (head_ + 1) % kRing;
  if (n_ < kRing) n_++;
}

// ---- the stream -----------------------------------------------------------------------

// The walk as the watch compares it: one way, whose attitude is the plan's for each reading's tick. The plan has
// the pitch of the feet's plane; the rock of the two-foot phases is not in it, so the roll is not predicted.
void Walker::follow() {
  watch::Path& p = watch_.path();
  p = watch::Path();
  p.move = KILO_WATCH_MOVE_WALK;
  p.predicted[watch::kPitch] = true;
  p.n = 1;
  p.seg[0] = watch::Segment();
  watch_.follow(true);
}

void Walker::watch_reading(const kilo_telemetry_t& m, int64_t tick) {
  // the servos show a key their dead time after its tick
  const uint32_t dead = watch::servo_dead_us(solver_.model());
  uint16_t of = (uint16_t)(m.tick - dead / (KILO_TICK_MS * 1000u));
  const Pred& p = pred_[of % kPred];
  watch::Path& path = watch_.path();
  if (!p.used || p.tick != of || path.move != KILO_WATCH_MOVE_WALK || tick < watch_from_) return;
  path.seg[0].at[watch::kPitch] = (int16_t)round_i(to_a16(p.att.pitch + solver_.model().imu_pitch_deg));
  watch::At at;
  at.tick = m.tick;
  at.us = at.play_us = (uint32_t)(tick - watch_from_) * KILO_TICK_MS * 1000u;
  watch_.read(at, m.roll, m.pitch);
}

void Walker::ingest() {
  for (; ev_n_ > 0; ev_head_ = (ev_head_ + 1) % kQueue, ev_n_--) {
    const kilo_event_t& e = ev_q_[ev_head_];
    if (e.code == KILO_EVENT_STREAM_STOPPED) {
      if (handover_) end("stopped", true);
      else if (e.arg == 1) end("the body settled after a POSE underrun (the stream was late)", false);
      else end("the body stopped the stream (a posture or an epoch bump took the legs)", false);
    } else if (e.code == KILO_EVENT_POSE_UNDERRUN) {
      stats_.underruns++;
    } else if (e.code == KILO_EVENT_GOAL_REFUSED) {
      uint16_t a = (uint16_t)e.arg;
      if ((a >> 8) == KILO_MSG_POSE) {
        format(why_, sizeof why_, "the body refused POSE: %s", ack_status_name((uint8_t)(a & 0xFF)));
        end(why_, false);
      }
    } else if (e.code == KILO_EVENT_FELL) {
      end("Kilo fell", false);
    }
  }
  for (; tel_n_ > 0; tel_head_ = (tel_head_ + 1) % kQueue, tel_n_--) {
    const Tel& q = tel_q_[tel_head_];
    const kilo_telemetry_t& m = q.t;
    int64_t tick = clock_est_.add(m.tick, q.rx_us);
    has_last_tel_ = true;
    last_mode_ = m.mode;
    if (m.mode == KILO_MODE_STREAM) {
      gait_seen_ = true;
      const Pred& p = pred_[m.tick % kPred];
      const Attitude* ref = p.used && p.tick == m.tick ? &p.att : nullptr;
      Attitude e = tracker_.add(tick, m.pitch, m.roll, m.ref_pitch, m.ref_roll, m.corr_pitch, m.corr_roll, ref);
      solver_.observe(e.pitch, e.roll);
      watch_reading(m, tick);
      // the heading: this reading's yaw rate less the gyro's offset, over the ticks since the last
      int64_t dk = has_yaw_tick_ ? tick - yaw_tick_ : 1;
      if (dk > 0) {
        if (dk > kLostTicksMax) dk = kLostTicksMax;  // readings lost
        hold_.add(from_a16((real)m.rate_yaw) - bias_.bias(), (real)dk * kTickS);
      }
      has_yaw_tick_ = true;
      yaw_tick_ = tick;
    } else if (gait_seen_ && !handover_ && ended_ == nullptr) {
      format(why_, sizeof why_, "the body left the stream (mode %s)", mode_name(m.mode));
      end(why_, false);
    }
  }
}

// One 20 ms step of the stream (Stream.wake). False once it is over.
bool Walker::wake(uint64_t now) {
  if (ended_ != nullptr) return false;
  ingest();
  if (ended_ != nullptr) return false;
  const BodyState& st = link_.state();
  if (st.reboots != reboots_) {
    end("the body rebooted", false);
    return false;
  }
  if (st.epoch != epoch_) {
    format(why_, sizeof why_, "the body's epoch changed (%d -> %d)", epoch_, st.epoch);
    end(why_, false);
    return false;
  }
  if (handover_) {
    if (gait_seen_ && has_last_tel_ && last_mode_ != KILO_MODE_STREAM) {
      end("stopped", true);
      return false;
    }
    if (now - handover_at_ > kHandoverTimeoutUs) {
      end("stopped (no STREAM_STOPPED seen after the STANCE posture)", true);
      return false;
    }
    return true;
  }
  if (!link_.mind_alive()) {
    if (!stalled_) {
      stalled_ = true;
      stalled_since_ = now;
    } else if (now - stalled_since_ > kMindStallUs) {
      end("the mind's main loop stalled", false);
      return false;
    }
    return true;  // nothing goes out while the mind looks dead: the body holds, then settles
  }
  stalled_ = false;
  double body;
  if (!clock_est_.now(now, &body)) return true;
  int64_t cur = (int64_t)body;
  if ((double)cur > body) cur--;
  if (!started_) {
    started_ = true;
    started_at_ = now;
  } else if (!gait_seen_ && now - started_at_ > kEnterTimeoutUs) {
    end("the body did not start the stream", false);
    return false;
  }
  // the heading hold's trim for the ticks planned now
  hold_key();
  hold_.apply(solver_);
  if (hold_.at_bound() && !bound_logged_) {
    bound_logged_ = true;
    char t[16], own[16];
    format_fixed(t, sizeof t, fixed_i(hold_.trim(), 2), 2);
    format_fixed(own, sizeof own, fixed_i(hold_.learned(), 1), 1);
    logf(log_, LogLevel::Warn,
         "walk heading: the trim is at its bound (%s) %s: he turns more than the hold corrects (own %s deg/s)", t,
         hold_.motion() == Motion::Turn ? "turning" : "walking straight", own);
  }
  int64_t target = cur + kLookahead;
  uint32_t behind = 0;
  while ((int64_t)solver_.tick() <= target && !solver_.done()) {
    if (!solver_.halting()) {  // the solver before this tick, for a quick stop that comes later (halt())
      Snap& s = snaps_[solver_.tick() % (uint32_t)kSnaps];
      s.used = true;
      s.tick = solver_.tick();
      s.p = solver_;
    }
    const TickPlan& tp = solver_.next();
    odo_.add(tp, solver_.model().ground_frac[gait_index(solver_.gait())], hold_.heading());
    if ((int64_t)tp.tick <= cur) {
      stats_.skipped++;
      if (obs_ != nullptr) obs_->on_walk_tick(*this, tp, false);
      continue;
    }
    behind++;
    kilo_pose_t f;
    pack_pose((uint8_t)epoch_, tp, solver_.model(), &f);
    bool sent = link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&f, sizeof f);
    if (sent) {
      stats_.sent++;
      Pred& p = pred_[f.tick % kPred];
      p = {true, f.tick, {tp.pitch, tp.roll}};
    }
    if (obs_ != nullptr) obs_->on_walk_tick(*this, tp, sent);
  }
  if (behind > stats_.max_behind) stats_.max_behind = behind;
  if (solver_.done() && !handover_) {
    // every solved tick is out; the STANCE posture ends the stream after them
    handover_ = true;
    handover_at_ = now;
    posture_stance(posture_balance_);
  }
  return true;
}

void Walker::poll() {
  uint64_t now = clock_.now_us();
  send_stream_divs_step();
  switch (phase_) {
    case WalkPhase::Idle:
      break;
    case WalkPhase::SetStream:
    case WalkPhase::Stance:
      setup_step(now);
      break;
    case WalkPhase::Streaming:
      if (queued_ && now - queued_at_ > kQueueWaitUs) end("aborted (a new walk waited for its stop)", false);
      if (now >= next_wake_) {
        bool on = wake(now);
        next_wake_ += kTickUs;
        uint64_t after = clock_.now_us();
        if (next_wake_ + kLateWakeUs < after) next_wake_ = after;  // far behind: no burst of wakes
        if (!on) teardown(true);
      }
      break;
  }
  if (phase_ == WalkPhase::Idle && queued_) {
    queued_ = false;
    const char* err = check_can_walk();
    if (err != nullptr) logf(log_, LogLevel::Warn, "walk: the queued walk cannot start: %s", err);
    else begin_setup(queued_goal_, now);
  }
}

static void fixed(char* buf, size_t cap, real v, int decimals) { format_fixed(buf, cap, fixed_i(v, decimals), decimals); }

void Walker::log_status(LogLevel level) const {
  const Solver& p = solver_;
  Timing tm = p.timing();
  char speed[16], stride[16], margin[16], off_p[16], off_r[16], spike[16];
  fixed(speed, sizeof speed, tm.speed_mm_s, 1);
  fixed(stride, sizeof stride, tm.stride_mm, 1);
  if (p.stats().min_margin < m_inf()) fixed(margin, sizeof margin, p.stats().min_margin, 1);
  else format(margin, sizeof margin, "-");
  // One log line holds 159 characters: the counters of "walk ended" are not repeated here.
  logf(log_, level,
       "walk %s %s %s mm/s stride %s mm period %d ms%s%s: max behind %u holds %u catches %u waits %u "
       "min margin %s mm",
       p.gait().name, direction_name(p.direction()), speed, stride, (int)round_i(tm.period_ms),
       p.stopping() ? " stopping" : "", p.changing() ? " changing" : "", (unsigned)stats_.max_behind,
       (unsigned)p.stats().holds, (unsigned)p.stats().catches, (unsigned)p.stats().waits, margin);
  ErrorEstimate e;
  if (tracker_.estimate(&e)) {
    fixed(off_p, sizeof off_p, e.offset_pitch_deg, 2);
    fixed(off_r, sizeof off_r, e.offset_roll_deg, 2);
    fixed(spike, sizeof spike, e.spike_deg, 2);
    char lag[16];
    if (e.has_lag) format(lag, sizeof lag, "%d ms", (int)e.lag_ms);
    else format(lag, sizeof lag, "-");
    logf(log_, level, "walk error: %u samples offset pitch %s roll %s deg, lag %s, spike %s deg", (unsigned)e.samples,
         off_p, off_r, lag, spike);
  }
  // The heading (engine/heading.h): how far he turned, the turn once the hold had settled against the
  // plan's, the trim and its learned part (the gait's own turn: [model.travel] *_yaw_dps walking straight,
  // *_turn_yaw_dps turning in place), the gyro's offset.
  const HeadingHold& h = hold_;
  char turned[16], rate[16], plan[16], trim[16], learned[16], model[16], bias[16];
  fixed(turned, sizeof turned, h.heading(), 1);
  real r, rp;
  if (h.settled_rate(&r, &rp)) {
    fixed(rate, sizeof rate, r, 2);
    fixed(plan, sizeof plan, rp, 2);
  } else {
    format(rate, sizeof rate, "-");
    format(plan, sizeof plan, "-");
  }
  fixed(trim, sizeof trim, h.trim(), 2);
  fixed(learned, sizeof learned, h.learned(), 2);
  int k = hold_key_ >= 0 ? hold_key_ : 0;
  fixed(model, sizeof model, model_own_dps(solver_.model(), k / 2, (Motion)(k % 2)), 2);
  fixed(bias, sizeof bias, bias_.bias(), 2);
  logf(log_, level,
       "walk heading: %s %s turned %s deg, held %d s at %s deg/s (plan %s); trim %s, own %s (model %s); "
       "gyro offset %s%s",
       kGaitTable[k / 2].name, k % 2 ? "turning" : "straight", turned, (int)round_i(h.held_s()), rate, plan, trim,
       learned, model, bias, bias_.known() ? "" : " (not known)");
  // The odometry: the feet's push, and what the model's ground fraction makes of it (an estimate).
  const Odometer& o = odo_;
  real secs = (real)o.ticks() * kTickS;
  char pushed[16], frac[16], went[16], v[16], x[16], y[16];
  fixed(pushed, sizeof pushed, o.pushed_mm(), 0);
  fixed(frac, sizeof frac, solver_.model().ground_frac[gait_index(solver_.gait())], 2);
  fixed(went, sizeof went, o.travel_mm(), 0);
  fixed(v, sizeof v, secs > 0 ? o.travel_mm() / secs : 0, 1);
  fixed(x, sizeof x, o.x_mm(), 0);
  fixed(y, sizeof y, o.y_mm(), 0);
  logf(log_, level, "walk odometry: feet pushed %s mm in %d s, x %s (model) = went %s mm, %s mm/s; at %s ahead %s left",
       pushed, (int)round_i(secs), frac, went, v, x, y);
}

}  // namespace engine
}  // namespace kilo
