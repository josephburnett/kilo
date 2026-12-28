#include "measure/measure.h"
#include "link/names.h"
#include "util/fmt.h"
#include "util/log.h"
#include "util/mem.h"
#include "util/str.h"

namespace kilo {
namespace measure {

namespace {

real deg(int16_t a16) { return (real)a16 / (real)16; }
real rabs(real v) { return v < 0 ? -v : v; }

// "1.23" (two decimals)
// In a record's hundredths.
int16_t hundredths(real v) { return (int16_t)planner::round_i(v * 100); }
void fixed2(char* buf, uint32_t cap, real v) { format_fixed(buf, cap, planner::fixed_i(v, 2), 2); }

int16_t a16(real d) {
  int v = planner::round_i(to_a16(d));
  return (int16_t)(v < -480 ? -480 : v > 480 ? 480 : v);  // POSE's +-30 deg
}

}  // namespace

Measure::Measure(SerialLink& link, request::Requests& requests, Clock& clock, Log& log,
                 const planner::BodyModel& model, const perception::Stillness& still)
    : link_(link), req_(requests), clock_(clock), log_(log), model_(model), still_(still), script_(model) {
  for (Planned& p : ring_) p.tick = -1;
}

void Measure::on_telemetry(const state::Reading& r, const BodyClock& board) {
  board_ = &board;
  reading_ = r;
  const kilo_telemetry_t& t = r.t;
  if (phase_ != Phase::Streaming && phase_ != Phase::Finish) return;
  if (t.mode == KILO_MODE_STREAM) {
    gait_seen_ = true;
  } else if (gait_seen_ && abort_why_ == nullptr) {
    format(abort_buf_, sizeof abort_buf_, "the body left the stream (mode %s)", mode_name(t.mode));
    abort_why_ = abort_buf_;
    abort_reason_ = t.mode == KILO_MODE_FALLEN ? KILO_MEASURE_END_FELL : KILO_MEASURE_END_LEFT_STREAM;
    return;
  }
  if (t.mode == KILO_MODE_STREAM) watch(t, board.tick());
}

void Measure::on_event(const kilo_event_t& e) {
  if (phase_ != Phase::Streaming && phase_ != Phase::Finish) return;
  if (abort_why_ != nullptr) return;
  if (e.code == KILO_EVENT_FELL) {
    abort_why_ = "Kilo fell (the body's fall reflex)";
    abort_reason_ = KILO_MEASURE_END_FELL;
  } else if (e.code == KILO_EVENT_STREAM_STOPPED && gait_seen_) {
    abort_why_ = e.arg == 1 ? "the body settled after a POSE underrun (the stream was late)"
                            : "the body stopped the stream (a posture or an epoch bump took the legs)";
    abort_reason_ = e.arg == 1 ? KILO_MEASURE_END_UNDERRUN : KILO_MEASURE_END_LEFT_STREAM;
  } else if (e.code == KILO_EVENT_GOAL_REFUSED && ((uint16_t)e.arg >> 8) == KILO_MSG_POSE) {
    format(abort_buf_, sizeof abort_buf_, "the body refused POSE: %s", ack_status_name((uint8_t)(e.arg & 0xFF)));
    abort_why_ = abort_buf_;
    abort_reason_ = KILO_MEASURE_END_POSE_REFUSED;
  }
}

// One TELEMETRY in mode STREAM at body tick `tick`: the safety limits, the settle hold's average, the tip.
void Measure::watch(const kilo_telemetry_t& t, int64_t tick) {
  int64_t ts = tick - tick0_;
  if (ts < 0 || abort_why_ != nullptr) return;
  real p = deg(t.pitch), r = deg(t.roll);
  if (rabs(p) > model_.measure.stop_tilt_deg || rabs(r) > model_.measure.stop_tilt_deg) {
    char a[16], b[16];
    fixed2(a, sizeof a, p);
    fixed2(b, sizeof b, r);
    format(abort_buf_, sizeof abort_buf_, "tilted past %d deg (pitch %s roll %s)", (int)model_.measure.stop_tilt_deg, a, b);
    abort_why_ = abort_buf_;
    abort_reason_ = KILO_MEASURE_END_TILTED;
    return;
  }
  const Planned& pl = ring_[ts % kRing];
  if (pl.tick != ts) return;
  real ep = p - deg(pl.pitch_a16), er = r - deg(pl.roll_a16);
  if (!have_offset_ && ts >= 25) {  // half a second into the level hold: the IMU's offset, roughly
    have_offset_ = true;
    off_p_ = ep;
    off_r_ = er;
  }
  if (have_offset_ && (rabs(ep - off_p_) > model_.measure.stop_off_deg || rabs(er - off_r_) > model_.measure.stop_off_deg)) {
    char a[16], b[16];
    fixed2(a, sizeof a, ep - off_p_);
    fixed2(b, sizeof b, er - off_r_);
    format(abort_buf_, sizeof abort_buf_, "%d deg off the model's prediction (pitch %s roll %s)", (int)model_.measure.stop_off_deg,
           a, b);
    abort_why_ = abort_buf_;
    abort_reason_ = KILO_MEASURE_END_OFF_MODEL;
    return;
  }
  if (pl.step < 0 || pl.step >= script_.steps()) return;
  const Step& st = script_.at(pl.step);
  const Experiment& ex = kExperimentTable[st.exp];
  if (ex.lifted < 0) return;
  if (str_eq(st.phase, "settle")) {  // the first baseline: all four feet down, before the lift
    if (base_exp_ != st.exp) {
      base_exp_ = st.exp;
      base_n_ = 0;
      base_p_ = base_r_ = 0;
      lift_n_ = 0;
      lift_p_ = lift_r_ = 0;
      base_marked_ = tip_fired_ = false;
      for (Rel& q : rel_) q.tick = -1;
    }
    base_p_ = (base_p_ * (real)base_n_ + p) / (real)(base_n_ + 1);
    base_r_ = (base_r_ * (real)base_n_ + r) / (real)(base_n_ + 1);
    base_n_++;
    return;
  }
  if (base_exp_ != st.exp || base_n_ == 0 || tip_fired_) return;
  bool lifted = str_eq(st.phase, "lifted");
  if (!lifted && !str_eq(st.phase, "sweep")) return;
  real up = deg(ex.tip_pitch_a16), ur = deg(ex.tip_roll_a16);
  real T = planner::m_sqrt(up * up + ur * ur);
  real proj = ((p - base_p_) * up + (r - base_r_) * ur) / T;
  const char* how = nullptr;
  real rel = 0;
  if (lifted) {
    if (proj >= model_.measure.tip_up_share * T) {  // tipped as the foot came up
      how = "up";
      rel = proj;
    } else if (pl.into >= (int)st.ticks - model_.measure.tip_base_ticks) {  // the second baseline: the lifted hold's end
      lift_p_ = (lift_p_ * (real)lift_n_ + p) / (real)(lift_n_ + 1);
      lift_r_ = (lift_r_ * (real)lift_n_ + r) / (real)(lift_n_ + 1);
      lift_n_++;
    }
  } else {
    if (lift_n_ == 0) return;  // no TELEMETRY in the lifted hold's end: no baseline, no tip
    if (!base_marked_) {
      base_marked_ = true;
      const kilo_rec_measure_base_t r = {0, hundredths(base_p_), hundredths(base_r_), hundredths(lift_p_), hundredths(lift_r_),
                                         (uint16_t)lift_n_};
      if (obs_ != nullptr) obs_->measure_base(r, ex.name);
    }
    real base = ((lift_p_ - base_p_) * up + (lift_r_ - base_r_) * ur) / T;
    rel = proj - base;
    rel_[ts % kRel] = {ts, rel};
    // what it was tip_jump_ticks ago (the baseline before the sweep's first tick; a TELEMETRY lost: the one before)
    int64_t first = ts - pl.into;
    bool have = false;
    real old = 0;
    for (int back = model_.measure.tip_jump_ticks; back < model_.measure.tip_jump_ticks + 5 && !have; back++) {
      int64_t k = ts - back;
      if (k < first) {
        have = true;
      } else if (rel_[k % kRel].tick == k) {
        old = rel_[k % kRel].v;
        have = true;
      }
    }
    if (have && rel >= model_.measure.tip_rise_deg && rel - old >= model_.measure.tip_jump_deg) how = "tip";
  }
  if (how == nullptr) return;
  tip_fired_ = true;
  if (script_.done() || script_.step().exp != st.exp) return;
  int x = script_.x_at((uint32_t)ts);
  if (!script_.tip((uint32_t)ts)) return;
  tips_++;
  const kilo_rec_measure_tip_t rec = {0, (uint32_t)ts, (int16_t)x, hundredths(rel)};
  if (obs_ != nullptr) obs_->measure_tip(rec, ex.name, st.phase, how);
}

request::Answer Measure::refuse(uint8_t reason, const char* why) const {
  request::Answer a;
  a.reason = reason;
  a.detail = why;
  return a;
}

request::Answer Measure::start(const power::Battery& battery) {
  if (active()) return refuse(KILO_KEY_REASON_HELD, "already measuring");
  const BodyState& st = link_.state();
  uint64_t now = clock_.now_us();
  if (st.proto_ok == 0) return refuse(KILO_KEY_REASON_NO_BODY, "protocol mismatch: refusing to drive");
  if (!reading_.any() || st.epoch == kNoEpoch || !st.alive(now, KILO_BODY_LOST_MS * 1000u))
    return refuse(KILO_KEY_REASON_NO_BODY, "no telemetry from the body");
  const kilo_telemetry_t& t = reading_.t;
  if (battery.usb()) return refuse(KILO_KEY_REASON_USB_POWER, "on USB power (no battery)");
  uint16_t mv = 0;
  bool at_rest = false;
  battery.judge_mv(&mv, &at_rest);
  const uint16_t need = battery.marks().measure_min_mv;
  if (mv < need) {
    format(why_, sizeof why_, "battery %u mV%s (needs %u)", (unsigned)mv, at_rest ? " at rest" : "", (unsigned)need);
    return refuse(KILO_KEY_REASON_BATTERY, why_);
  }
  if (t.mode != KILO_MODE_IDLE) {
    format(why_, sizeof why_, "not standing still (mode %s): B6 first", mode_name(t.mode));
    return refuse(KILO_KEY_REASON_NOT_STANDING, why_);
  }
  const Goal* g = link_.goal(KILO_MSG_SET_POSTURE);
  uint8_t posture = g != nullptr && g->len >= 2 ? g->payload[1] : 0xFF;
  if (posture != KILO_POSTURE_STAND && posture != KILO_POSTURE_STANCE) return refuse(KILO_KEY_REASON_NOT_STANDING, "not standing: B6 first");
  // level and still: the last TELEMETRY, and how much the last second's moved
  real p = deg(t.pitch), r = deg(t.roll);
  const auto& n = still_.numbers();
  const perception::Moved m = still_.moved(now, (uint64_t)n.window_ms * 1000u);
  const bool known = m.readings >= (uint32_t)n.window_min_readings;
  const real moved = deg(m.a16);
  if (rabs(p) > model_.measure.level_max_deg || rabs(r) > model_.measure.level_max_deg || moved > (real)n.measure_moved_deg || !known) {
    char a[16], b[16], c[16];
    fixed2(a, sizeof a, p);
    fixed2(b, sizeof b, r);
    fixed2(c, sizeof c, moved);
    format(why_, sizeof why_, "not level and still (pitch %s roll %s, moved %s deg in 1 s; wants %d and %d)", a, b, c,
           (int)model_.measure.level_max_deg, (int)n.measure_moved_deg);
    return refuse(KILO_KEY_REASON_NOT_LEVEL, why_);
  }
  request::Answer body = req_.ask(request::Request::measuring(request::Asker::Measure));
  if (!body.accepted) return body;
  grant_ = body.id;
  // go
  script_.reset();
  for (Planned& pl : ring_) pl.tick = -1;
  ended_ = nullptr;
  ok_ = false;
  abort_why_ = nullptr;
  sent_ = late_ = tips_ = 0;
  have_offset_ = false;
  base_exp_ = -1;
  base_n_ = 0;
  lift_n_ = 0;
  base_marked_ = tip_fired_ = false;
  for (Rel& q : rel_) q.tick = -1;
  last_mark_step_ = -1;
  gait_seen_ = stalled_ = false;
  prev_support_ = 0xF;
  balance_changed_ = restore_balance_ = false;
  req_sent_ = false;
  restore_divs_ = false;
  epoch_ = st.epoch;
  reboots_ = st.reboots;
  runs_++;
  phase_ = Phase::SetStream;
  phase_at_ = now;
  logf(log_, LogLevel::Info, "measure: starting (%u ticks at most, %u s; battery %u mV)", (unsigned)script_.max_ticks(),
       (unsigned)((script_.max_ticks() * KILO_TICK_MS + 999u) / 1000u), (unsigned)mv);
  return body;
}

void Measure::send_stance() {
  req_.ask(request::Request::goal(request::Asker::Measure, KILO_POSTURE_STANCE, request::Check::Unchecked));
}

void Measure::stop(const char* why) {
  if (!active() || phase_ == Phase::Ending) return;
  format(why_, sizeof why_, "stopped by %s", why);
  finish(KILO_MEASURE_END_STOPPED, why_);
}

void Measure::begin_stream(uint64_t now) {
  double body;
  if (board_ == nullptr || !board_->now(now, &body)) {
    finish(KILO_MEASURE_END_NO_TELEMETRY, "no telemetry from the body");
    return;
  }
  int64_t cur = (int64_t)body;
  if ((double)cur > body) cur--;
  tick0_ = cur + engine::kLookahead;
  planned_ = tick0_;
  last_tick_ = tick0_ - 1;
  phase_ = Phase::Streaming;
  phase_at_ = now;
  stream_at_ = now;
  next_wake_ = now;
  const int home = home_z(model_);
  real xs[4] = {0, 0, 0, 0}, zs[4] = {(real)home, (real)home, (real)home, (real)home};
  const planner::V3 c = model_.com(xs, zs);
  kilo_rec_measure_begin_t b = {};
  b.script = kScriptVersion;
  b.tick0 = (uint16_t)tick0_;
  b.steps = (uint16_t)script_.steps();
  b.max_ticks = script_.max_ticks();
  b.home_z = home, b.lift = model_.measure.lift_mm, b.ticks_per_mm = model_.measure.ticks_per_mm;
  b.tip_rise = (uint16_t)hundredths(model_.measure.tip_rise_deg), b.tip_jump = (uint16_t)hundredths(model_.measure.tip_jump_deg);
  b.tip_jump_ticks = model_.measure.tip_jump_ticks, b.tip_base_ticks = model_.measure.tip_base_ticks;
  b.tip_up_pct = (uint8_t)planner::round_i(model_.measure.tip_up_share * 100), b.tip_extra = model_.measure.tip_extra_mm;
  b.battery_mv = reading_.t.batt_mv;
  b.com_x = hundredths(c.x), b.com_y = hundredths(c.y), b.com_z = hundredths(c.z);
  b.mass = (uint16_t)planner::round_i(model_.total_g() * 100);
  b.servo_lag = (uint16_t)planner::round_i(model_.servo_lag_ms), b.servo_tau = (uint16_t)planner::round_i(model_.servo_tau_ms);
  if (obs_ != nullptr) obs_->measure_begin(b);
  logf(log_, LogLevel::Info, "measure: streaming from body tick %u", (unsigned)(tick0_ & 0xFFFF));
}

void Measure::wake(uint64_t now) {
  const BodyState& st = link_.state();
  if (abort_why_ != nullptr) {
    finish(abort_reason_, abort_why_);
    return;
  }
  if (st.reboots != reboots_) {
    finish(KILO_MEASURE_END_BODY_RESTARTED, "the body rebooted");
    return;
  }
  if (st.epoch != epoch_) {
    format(abort_buf_, sizeof abort_buf_, "the body's epoch changed (%d -> %d)", epoch_, st.epoch);
    finish(KILO_MEASURE_END_BODY_RESTARTED, abort_buf_);
    return;
  }
  if (!link_.mind_alive()) {  // nothing goes out while the mind looks dead: the body holds, then settles
    if (!stalled_) {
      stalled_ = true;
      stalled_since_ = now;
    } else if (now - stalled_since_ > ms_to_us(model_.feed.mind_stall_ms)) {
      finish(KILO_MEASURE_END_MIND_STALLED, "the mind's main loop stalled");
    }
    return;
  }
  stalled_ = false;
  if (!gait_seen_ && now - stream_at_ > ms_to_us(model_.feed.enter_ms)) {
    finish(KILO_MEASURE_END_NOT_STARTED, "the body did not start the stream");
    return;
  }
  double body;
  if (!board_->now(now, &body)) return;
  int64_t cur = (int64_t)body;
  if ((double)cur > body) cur--;
  if (phase_ == Phase::Finish) {
    if (cur >= last_tick_ + 2) finish(KILO_MEASURE_END_DONE, "done");
    return;
  }
  int64_t target = cur + engine::kLookahead;
  while (planned_ <= target) {
    Pose pose;
    bool first = false;
    int step = script_.step_index();
    if (!script_.next(&pose, &first)) {
      phase_ = Phase::Finish;
      return;
    }
    step = script_.step_index();
    uint32_t ts = (uint32_t)(planned_ - tick0_);
    real xs[4], zs[4];
    for (int k = 0; k < 4; k++) {
      xs[k] = pose.x[k];
      zs[k] = pose.z[k];
    }
    uint8_t sup = 0xF;
    planner::Attitude a = rigid_rest(model_, xs, zs, prev_support_, &sup);
    prev_support_ = sup;
    Planned& pl = ring_[ts % kRing];
    pl = {(int64_t)ts, (int16_t)step, (int16_t)script_.into(), a16(a.pitch), a16(a.roll)};
    if (first && step != last_mark_step_) {
      last_mark_step_ = step;
      const Step& s = script_.step();
      const kilo_rec_measure_step_t r = {0, (uint16_t)step, ts, (uint16_t)planned_};
      if (obs_ != nullptr) obs_->measure_step(r, kExperimentTable[s.exp].name, s.phase);
    }
    if (planned_ <= cur) {  // already past: not sent
      late_++;
    } else {
      kilo_pose_t f = {};
      f.epoch = (uint8_t)epoch_;
      f.tick = (uint16_t)(planned_ & 0xFFFF);
      f.flags = script_.last() ? KILO_POSE_FLAGS_LAST : 0;  // four feet
      for (int k = 0; k < 4; k++) {
        f.leg[2 * k] = (int16_t)(pose.x[k] * 4);  // whole mm, in q2
        f.leg[2 * k + 1] = (int16_t)(pose.z[k] * 4);
      }
      for (int k = 0; k < 3; k++)  // the script's head and tail, or the posture's (STANCE: STAND's)
        f.head[k] = pose.has_head ? (int16_t)(pose.head[k] * 16) : (int16_t)KILO_HEAD_NOT_HELD;
      f.pitch = pl.pitch_a16;
      f.roll = pl.roll_a16;
      f.support = sup;
      if (link_.send_stream(KILO_MSG_POSE, (const uint8_t*)&f, sizeof f)) sent_++;
    }
    last_tick_ = planned_;
    planned_++;
  }
}

// The run's end, whatever ended it: STAND, the goals put back, then Ending until the body has left mode STREAM.
void Measure::finish(uint8_t reason, const char* why) {
  const bool ok = reason == KILO_MEASURE_END_DONE;
  if (phase_ == Phase::Idle || phase_ == Phase::Ending) return;
  bool streamed = phase_ == Phase::Streaming || phase_ == Phase::Finish;
  req_.ask(request::Request::goal(request::Asker::Measure, KILO_POSTURE_STAND, request::Check::Unchecked));
  if (balance_changed_) {
    balance_changed_ = false;
    if (restore_balance_) link_.set_goal(KILO_MSG_SET_BALANCE, balance_before_, sizeof balance_before_);
    else link_.clear_goal(KILO_MSG_SET_BALANCE);
  }
  restore_divs_ = req_sent_ || phase_ != Phase::SetStream;
  restore_at_ = clock_.now_us();
  format(ended_buf_, sizeof ended_buf_, "%s", why);
  ended_ = ended_buf_;
  ok_ = ok;
  const uint32_t played = streamed ? script_.tick() : 0;
  const kilo_rec_measure_end_t e = {0, reason, (uint8_t)(streamed ? 1 : 0), played, sent_, late_, (uint8_t)tips_, reading_.t.batt_mv};
  logf(log_, ok ? LogLevel::Info : LogLevel::Warn, "measure: %s (%u ticks, %u s, %u tips)", why, (unsigned)played,
       (unsigned)((played * KILO_TICK_MS + 500u) / 1000u), (unsigned)tips_);
  if (obs_ != nullptr) obs_->measure_end(e, why);
  ended_as_ = ok                                    ? KILO_KEY_REASON_NONE
              : reason == KILO_MEASURE_END_STOPPED ? KILO_KEY_REASON_STOPPED
              : reason == KILO_MEASURE_END_FELL    ? KILO_KEY_REASON_FALLEN
                                                   : KILO_KEY_REASON_OTHER;
  phase_ = Phase::Ending;
  phase_at_ = clock_.now_us();
  req_.leaving(grant_);  // standing: whoever asks next may have him
}

void Measure::ending(uint64_t now) {
  if (restore_divs_ && link_.connected()) {
    kilo_set_stream_t s = {KILO_TELEMETRY_DEFAULT_DIV, (uint8_t)model_.feed.joints_div, (uint8_t)model_.feed.imu_raw_div};
    if (link_.request(KILO_MSG_SET_STREAM, (const uint8_t*)&s, sizeof s) || now - restore_at_ > 1000000u)
      restore_divs_ = false;
  }
  bool left = !reading_.any() || reading_.t.mode != KILO_MODE_STREAM;
  if ((left && !restore_divs_) || now - phase_at_ > ms_to_us(model_.feed.measure_end_ms)) {
    phase_ = Phase::Idle;
    req_.release(grant_, ended_as_, ended_);
  }
}

void Measure::poll() {
  uint64_t now = clock_.now_us();
  switch (phase_) {
    case Phase::Idle:
      return;
    case Phase::SetStream: {
      if (!req_sent_) {
        kilo_set_stream_t s = {1, (uint8_t)model_.feed.joints_div, (uint8_t)model_.feed.imu_raw_div};
        if (link_.request(KILO_MSG_SET_STREAM, (const uint8_t*)&s, sizeof s)) {
          req_sent_ = true;
          req_seq_ = link_.req().seq;
        } else if (now - phase_at_ > ms_to_us(model_.feed.stream_rate_ms)) {
          finish(KILO_MEASURE_END_NOT_STARTED, "SET_STREAM could not be sent");
        }
        return;
      }
      const Request& r = link_.req();
      if (r.type != KILO_MSG_SET_STREAM || r.seq != req_seq_ || r.state == RequestState::Waiting) return;
      if (r.state != RequestState::Done || r.status != KILO_ACK_STATUS_OK) {
        format(abort_buf_, sizeof abort_buf_, "SET_STREAM %s",
               r.state == RequestState::Done ? ack_status_name(r.status) : "timed out");
        finish(KILO_MEASURE_END_NOT_STARTED, abort_buf_);
        return;
      }
      const Goal* g = link_.goal(KILO_MSG_SET_BALANCE);
      restore_balance_ = g != nullptr;
      if (g != nullptr) mem_copy(balance_before_, g->payload, sizeof balance_before_);
      kilo_set_balance_t b = model_.balance.goal(false);
      link_.set_goal(KILO_MSG_SET_BALANCE, (const uint8_t*)&b, sizeof b);
      balance_changed_ = true;
      link_.clear_goal(KILO_MSG_SET_HEAD);  // the head as the posture has it (a held head moves the mass)
      send_stance();
      phase_ = Phase::Stance;
      phase_at_ = now;
      return;
    }
    case Phase::Stance:
      if (now - phase_at_ < ms_to_us(model_.feed.stance_ms)) return;
      link_.clear_goal(KILO_MSG_SET_POSTURE);  // a refresh would end the stream
      begin_stream(now);
      return;
    case Phase::Streaming:
    case Phase::Finish:
      if (now < next_wake_) return;
      wake(now);
      next_wake_ += kTickUs;
      if (next_wake_ + ticks_to_us((uint64_t)model_.feed.late_wakes) < clock_.now_us()) next_wake_ = clock_.now_us();  // far behind: no burst
      return;
    case Phase::Ending:
      ending(now);
      return;
  }
}

}  // namespace measure
}  // namespace kilo
