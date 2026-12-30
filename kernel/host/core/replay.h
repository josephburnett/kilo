// replay: a recording run through the stages, the same code that ran on Kilo (protocol/streams.toml: state_estimate
// and battery_now of the control loop, the watch's three, self_motion of sight), with the model's numbers as they are or others. It takes
// the recording's records one by one, in their order: the TELEMETRY, EVENTs and HELLOs received, and PRIOR, which
// lies after the TELEMETRY it was first told with and before the next frame received or sent; so a TELEMETRY is run
// once the next of them has come, or at finish(). Of the frames sent those state/pose.h Sent takes count. A POSTURE or a PACK_STATE record lies after what it was made of; of a
// PACK_STATE's making only the time is taken, for the pack at rest's window moves on with it; of a POSTURE only what
// was asked, in a recording from before PRIOR (its head and its lying are not told then).
// The watch (play_expect, play_residual, play_judge) runs at each EXPECTED, on what it ran on: the path of the last
// PATH and its WAYs, the reading of its tick, and its clock: watched().
// A walk's stages (gyro_offset, walk_plan, walk_sway, walk_lean, walk_hold) run where Kilo ran them: the offset at each
// reading between walks, the lean and the hold at the LEAN and the HEADING of a reading, the plan and the sway
// at each PLAN, from the walk's WALK_ASK on; a tick planned again (the quick stop) from the solver before it: walked().
// A recording from before WALK_ASK has none of them here; its walks are gone over from their PLAN and POSE
// (record/plays.h watched()).
// The pack against the model (power/draw.h) runs with every TELEMETRY after the battery, on who has the body (light
// sleep); the posture asked is PRIOR's, before PRIOR the last SET_POSTURE sent.
// The loop of touch and what he sees (perception/touch.h, percepts.h) run after the estimate, as in the mind: felt(). The moves
// of his own that the mind said are OWN_MOVE's; a recording from before it has them of its postures and looks.
// The arbiter runs at each TURN and each WANT, on the last reading: owner(). A recording from before TURN has its turns
// made of what else it says (turns.h).
// The checks of his sources against each other (cross/checks.h) run on the frames as they come: board_clock, settle and tilt_check
// at each TELEMETRY, landing at each IMU_RAW, joints_check at each JOINTS, sight_check at each MOTION, on the one before it, as sight's worker
// does; so they need no picture. checked() says which ran. When the pictures came: FRAME.
// The reduced pictures are put together from their parts (a recording with their bytes: kilo.private rebuild) and
// each run against the one before it: moved().
// The whole pictures (HALF, the working picture itself; RAW, a whole frame, through half first) go through points, follow
// and tracks_check as sight's worker runs them, each on the tracks the one before left: tracked(). Between two that are
// not one after the other the camera's turn is not asked for (the gyro's samples are not kept that long), so the tracks
// are looked for where they were.
// Where he is and the map (map/) are worked out by their own worker, which this tells of the body as the mind does: mapped.h.
#ifndef KILO_HOST_CORE_REPLAY_H
#define KILO_HOST_CORE_REPLAY_H
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <memory>
#include <vector>
#include "cross/checks.h"
#include "cross/landing.h"
#include "cross/settle.h"
#include "engine/walk_records.h"
#include "perception/percepts.h"
#include "perception/touch.h"
#include "power/battery.h"
#include "power/draw.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"
#include "stream/worker.h"
#include "mapped.h"
#include "turns.h"
#include "watch/records.h"

namespace kilo {

class Replay {
 public:
  explicit Replay(const ModelNumbers& n = ModelNumbers(), const power::MoveTable& moves = power::spec_moves())
      : body_(moves, n), sensed_(body_, body_.numbers), battery_(body_.numbers, body_.battery), hold_(body_) {}

  // A worker of sight (stream/worker.h) is told what the recording heard of the body and said to it, as the mind tells its own; the
  // caller hands it its pictures and runs its step().
  void tells(stream::Worker* w) { workers_.push_back(w); }
  // A record (kind: enum walk_record; data: its payload). True: the stages ran, on reading().
  bool feed(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    moved_ = tracked_ = false;
    felt_ = false;
    checked_ = {};
    check(kind, t_us, data, n);
    told_owner_ = ruled_ = false;
    walked_ = {};
    if (turn(kind, data, n)) return false;
    const bool ran = take(kind, t_us, data, n);
    if (kind == KILO_WALK_RECORD_RX && n >= 2 && data[0] == KILO_MSG_IMU_RAW && clock_.heard_us != 0) {  // (on what he is by the reading before it)
      streams::Landing::run(body_, samples_, sensed_, &landing_);
      if (landing_.due) checked_.landing = &landing_;
    }
    if (!turns_) {
      state::Turn t[Turns::kMost];
      const int k = old_.of(kind, data, n, owner_, sensed_.down(), t);
      for (int i = 0; i < k; i++) tell(t[i]);
    }
    return ran;
  }
  // The last TELEMETRY's turn, with nothing after it.
  bool finish() {
    if (!waiting_) return false;
    waiting_ = false;
    reading_ = next_;
    said_.at_us = reading_.at_us;
    streams::StateEstimate::run(body_, reading_, prior_, sent_, &sensed_);
    streams::TouchExpect::run(body_, reading_, sensed_, own_move_, percepts_, &touch_expected_);
    streams::TouchResidual::run(body_, reading_, sensed_, touch_expected_, &touch_residual_);
    streams::Percepts::run(body_, reading_, sensed_, touch_expected_, touch_residual_, &percepts_);
    felt_ = true;
    streams::BatteryNow::run(body_, reading_, said_, &battery_);
    state::Prior asked = prior_;
    if (!told_) asked.asked = goal_;
    const power::PackExpected before = pack_expected_;
    const power::PackResidual off = pack_residual_;
    streams::PackExpect::run(body_, reading_, owner_, asked, sent_, sensed_, before, off, &pack_expected_);
    streams::PackResidual::run(body_, reading_, pack_expected_, &pack_residual_);
    load_ = power::load_of(reading_, owner_, asked, sent_, sensed_);
    if (!walking_) {
      const engine::GyroBias before = offset_;
      streams::GyroOffset::run(body_, reading_, sensed_, before, &offset_);
    }
    return true;
  }

  const state::Body& body() const { return body_; }
  const state::Reading& reading() const { return reading_; }
  const state::Prior& prior() const { return prior_; }  // what the mind told the estimate with it
  const state::Sensed& sensed() const { return sensed_; }
  // Who has the body, as the arbiter has it; told(): the last record fed told it something; ruled(): what was asked in
  // it, owner().ruling() says of it.
  const state::Owner& owner() const { return owner_; }
  bool told() const { return told_owner_; }
  bool ruled() const { return ruled_; }
  bool turns() const { return turns_; }
  const power::Battery& battery() const { return battery_; }
  const engine::GyroBias& offset() const { return offset_; }  // the gyro's, learned between walks
  uint8_t load() const { return load_; }  // power/draw.h load_of at reading(), on USB power too
  const power::PackExpected& pack_expected() const { return pack_expected_; }
  const power::PackResidual& pack_residual() const { return pack_residual_; }
  // The loop of touch, and what he saw: true when it ran with the last record fed, on reading().
  bool felt() const { return felt_; }
  const perception::Percepts& percepts() const { return percepts_; }
  const perception::TouchExpected& touch_expected() const { return touch_expected_; }
  const perception::TouchResidual& touch_residual() const { return touch_residual_; }

  // The checks that ran on the last record fed; null: that one did not, or had nothing to say.
  struct Checked {
    const cross::BoardClock* clock = nullptr;  // (at each TELEMETRY; its record() when `due`)
    const cross::Settle* settle = nullptr;
    const cross::Tilt* tilt = nullptr;
    const cross::Landing* landing = nullptr;
    const cross::JointsOff* joints = nullptr;
    const cross::Sight* sight = nullptr;
  };
  const Checked& checked() const { return checked_; }
  const cross::Samples& samples() const { return samples_; }
  const state::Sent& sent() const { return sent_; }

  // How the picture moved, when the last record fed made one whole that has one before it; else null.
  const vision::SelfMotionResult* moved() const { return moved_ ? &motion_ : nullptr; }
  // The tracks, when the last record fed made a working picture or a raw one whole; else null. pointed(), tracks_off(): its.
  const vision::Followed* tracked() const { return tracked_ ? front_->followed.get() : nullptr; }
  const vision::Points& pointed() const { return front_->points; }
  const vision::Light& lit() const { return front_->light; }
  const vision::TracksOff& tracks_off() const { return front_->off; }

  // What the watch's stages made of the reading of the last record fed, an EXPECTED; null: it was none, or its path
  // or its reading is not in the recording. As their records.
  struct Watched {
    kilo_rec_expected_t e;
    kilo_rec_residual_t r;
    kilo_rec_judged_t j;
  };
  const Watched* watched() const { return watched_ ? &saw_ : nullptr; }
  // What a walk's stages made at the last record fed, as their records, each where that record is one it says: the lean
  // (LEAN), the hold (HEADING), the plan and the sway of a tick (PLAN; its `sent` as recorded), the gyro's offset
  // (GYRO_OFFSET, whose reading may be one of those before).
  struct Walked {
    bool lean = false, heading = false, tick = false, offset = false;
    kilo_rec_lean_t l;
    kilo_rec_heading_t h;
    kilo_walk_plan_t p;
    kilo_rec_sway_t s;
    kilo_rec_gyro_offset_t o;
  };
  const Walked& walked() const { return walked_; }

 private:
  void tell(const state::Turn& t) {
    streams::Arbiter::run(body_, t, waiting_ ? next_ : reading_, want_, &owner_);
    told_owner_ = true;
    ruled_ = ruled_ || t.r.event == KILO_TURN_EVENT_ASKED;
  }
  // The arbiter's inputs; true: the record was one.
  bool turn(uint8_t kind, const uint8_t* data, uint32_t n) {
    state::Turn t;
    char name[24];
    if (kind == KILO_WALK_RECORD_START) {
      kilo_rec_start_t s;
      record_as(data, n, &s, &name);
      turns_ = turns_ || s.walk_format >= 20;
    }
    if (kind == KILO_WALK_RECORD_TURN) {
      turns_ = true;
      t.name = record_as(data, n, &t.r, &name);
    } else if (kind == KILO_WALK_RECORD_WANT) {
      char grid[24];
      record_as(data, n, &want_, &grid);
      const uint32_t at = (uint32_t)(sizeof want_ + strlen(grid) + 1);  // the name comes after the grid
      snprintf(name, sizeof name, "%.*s", (int)(n > at ? strnlen((const char*)data + at, n - at) : 0), (const char*)data + at);
      t.name = name;
    } else {
      return false;
    }
    tell(t);
    return true;
  }


  void check(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    if (kind == KILO_WALK_RECORD_FRAME && n >= sizeof(kilo_rec_frame_t)) {
      kilo_rec_frame_t f;
      memcpy(&f, data, sizeof f);
      frames_[f.seq % kFrames] = {f.seq, (uint64_t)f.t_us_hi << 32 | f.t_us_lo};
      return;
    }
    if (kind == KILO_WALK_RECORD_MOTION && n >= sizeof(kilo_rec_motion_t)) {
      const vision::SelfMotionResult before = seen_;
      memcpy(&seen_.motion, data, sizeof seen_.motion);
      const Frame &a = frames_[seen_.motion.seq % kFrames], &b = frames_[seen_.motion.before % kFrames];
      seen_.t_us = a.seq == seen_.motion.seq ? a.t_us : 0;
      seen_.before_us = b.seq == seen_.motion.before ? b.t_us : 0;
      if (before.t_us == 0) return;
      streams::SightCheck::run(body_, before, samples_, sent_, &sight_);
      if (sight_.any) checked_.sight = &sight_;
      return;
    }
    if (kind != KILO_WALK_RECORD_RX || n < 2) return;
    const uint8_t type = data[0];
    data += 2;  // type, seq
    n -= 2;
    if (type == KILO_MSG_HELLO && n > offsetof(kilo_hello_t, proto_minor)) board_.hello(data[offsetof(kilo_hello_t, proto_minor)]);
    if (type == KILO_MSG_STATS && n >= offsetof(kilo_stats_t, uptime_s) + 4) memcpy(&board_.up_s, data + offsetof(kilo_stats_t, uptime_s), 4);
    if (type == KILO_MSG_TELEMETRY && n != 0) {
      state::Reading r;
      r.heard_us = t_us;
      r.count = (waiting_ ? next_ : reading_).count + 1;
      memcpy(&r.t, data, n < sizeof r.t ? n : sizeof r.t);
      streams::BoardClock::run(body_, r, &clock_);
      cross::time_reading(clock_, &r);
      streams::Settle::run(body_, r, samples_, clock_, board_, &settle_);
      r.settled = settle_.settled;
      if (settle_.due) checked_.settle = &settle_;
      timed_ = {r.at_us, r.settled};
      checked_.clock = &clock_;
      const cross::Sample s = cross::sample_of(r.t, clock_.clock.tick(), clock_.taken_us);
      samples_.add(s);
      for (stream::Worker* w : workers_) w->heard(s, &r);
      streams::TiltCheck::run(body_, r, samples_, clock_, &tilt_);
      if (tilt_.any()) checked_.tilt = &tilt_;
    } else if (type == KILO_MSG_IMU_RAW && clock_.heard_us != 0) {
      cross::Sample s[KILO_IMU_SAMPLES_MAX];
      const int k = cross::samples_of(body_.numbers, data, n, clock_, s);
      for (int i = 0; i < k; i++) {
        samples_.add(s[i]);
        for (stream::Worker* w : workers_) w->heard(s[i]);
      }
    } else if (type == KILO_MSG_JOINTS && n == sizeof(kilo_joints_t)) {
      cross::Joints j;
      memcpy(&j.m, data, sizeof j.m);
      streams::JointsCheck::run(body_, j, waiting_ ? next_ : reading_, sent_, &joints_);
      if (joints_.any) checked_.joints = &joints_;
    }
  }

  // The watch's inputs; true: the record was one.
  bool watch_record(uint8_t kind, const uint8_t* data, uint32_t n) {
    if (kind == KILO_WALK_RECORD_PATH && n >= sizeof(kilo_rec_path_t)) {
      kilo_rec_path_t p;
      memcpy(&p, data, sizeof p);
      watch::begin_path(p, &path_);
      ways_ = p.n;
      expected_ = watch::Expected();
      residual_ = watch::Residual();
      if (p.flags & KILO_PATH_FLAGS_FRESH) judged_ = watch::Judged();
      return true;
    }
    if (kind == KILO_WALK_RECORD_WAY && n >= sizeof(kilo_rec_way_t)) {
      kilo_rec_way_t w;
      memcpy(&w, data, sizeof w);
      watch::add_way(w, &path_);
      return true;
    }
    if (kind != KILO_WALK_RECORD_EXPECTED || n < sizeof(kilo_rec_expected_t)) return false;
    kilo_rec_expected_t e;
    memcpy(&e, data, sizeof e);
    const state::Reading* of = reading_of(e.tick);
    if (path_.n == 0 || path_.n != ways_ || path_.move != e.move || of == nullptr) return true;
    const state::Reading& reading = *of;
    if (path_.move == KILO_WATCH_MOVE_WALK) {
      const engine::Sway* sway = sway_of(e.tick);
      if (sway == nullptr) return true;
      engine::walk_on(*sway, &path_);
    }
    const watch::At at = watch::at_of(e);
    const watch::Expected e0 = expected_;
    const watch::Residual r0 = residual_;
    const watch::Judged j0 = judged_;
    streams::PlayExpect::run(body_, path_, at, reading, e0, &expected_);
    if (!expected_.any) return true;
    streams::PlayResidual::run(body_, at, reading, expected_, r0, &residual_);
    streams::PlayJudge::run(body_, path_, at, reading, expected_, residual_, j0, &judged_);
    saw_ = {watch::expected_record(path_, at, expected_), watch::residual_record(at, residual_), watch::judged_record(at, judged_)};
    watched_ = true;
    return true;
  }

  // The reading of a tick: of the last ones (two may come before the first is gone over).
  const state::Reading* reading_of(uint16_t tick) const {
    for (uint32_t k = 0; k < kReadings && k < heard_; k++) {
      const state::Reading& r = readings_[(heard_ - 1 - k) % kReadings];
      if (r.t.tick == tick) return &r;
    }
    return nullptr;
  }
  // (as engine/walker.cpp sway_of())
  const engine::Sway* sway_of(uint16_t tick) const {
    for (int back = 0; back <= (int)KILO_POSE_LOOKAHEAD_TICKS; back++) {
      const engine::Sway& s = sways_[(uint16_t)(tick - back) % kSways];
      if (s.any && (uint16_t)s.tick == (uint16_t)(tick - back)) return &s;
    }
    return nullptr;
  }
  // The solver and the sway put back to before a tick planned already. False: too long ago.
  bool back_to(uint32_t tick) {
    if (tick == solver_.tick()) return true;
    const Before& b = before_[tick % kSways];
    if (!b.any || b.solver.tick() != tick) return false;
    solver_ = b.solver;
    sway_ = b.sway;
    return true;
  }

  // The records of a walk's stages; true: it was one.
  bool walk_record(uint8_t kind, const uint8_t* data, uint32_t n) {
    if (kind == KILO_WALK_RECORD_WALK_ASK && n >= sizeof(kilo_rec_walk_ask_t)) {
      kilo_rec_walk_ask_t r;
      memcpy(&r, data, sizeof r);
      asked_ = engine::asked_of(r);
      if (r.flags & KILO_WALK_ASK_FLAGS_BEGINS) {
        solver_ = engine::Solver(body_);
        solver_.start(asked_, r.tick);
        sway_ = engine::Sway();
        lean_ = engine::Lean();
        hold_.start();
        for (auto& s : sways_) s.any = false;
        for (auto& b : before_) b.any = false;
        walking_ = true;
      }
      if (walking_ && !back_to(r.tick)) walking_ = false;
      if (walking_) solver_.ask(asked_);
      return true;
    }
    if (kind == KILO_WALK_RECORD_WALK_END) walking_ = false;
    if (kind == KILO_WALK_RECORD_GYRO_OFFSET && n >= sizeof(kilo_rec_gyro_offset_t)) {
      finish();
      walked_.o = engine::gyro_offset_record(reading_.t.tick, offset_);
      return walked_.offset = true;
    }
    if (!walking_) return false;
    if (kind == KILO_WALK_RECORD_LEAN && n >= sizeof(kilo_rec_lean_t)) {
      kilo_rec_lean_t r;
      memcpy(&r, data, sizeof r);
      // its reading: the oldest not leaned yet whose sway is of the tick it names (each reading has one LEAN, in order)
      for (uint32_t k = heard_ > kReadings ? heard_ - kReadings : 0; k < heard_; k++) {
        const state::Reading& reading = readings_[k % kReadings];
        const engine::Sway* sway = reading.count > leaned_ ? sway_of(reading.t.tick) : nullptr;
        if (sway == nullptr || (uint16_t)sway->tick != r.tick) continue;
        const engine::Lean before = lean_;
        streams::WalkLean::run(body_, reading, *sway, before, &lean_);
        leaned_ = reading.count;
        break;
      }
      walked_.l = engine::lean_record(lean_);
      return walked_.lean = true;
    }
    if (kind == KILO_WALK_RECORD_HEADING && n >= sizeof(kilo_rec_heading_t)) {
      kilo_rec_heading_t r;
      memcpy(&r, data, sizeof r);
      const state::Reading* reading = reading_of(r.tick);
      if (reading == nullptr) return true;
      const engine::Sway* sway = sway_of(r.tick);
      const engine::HeadingHold before = hold_;
      streams::WalkHold::run(body_, *reading, offset_, solver_, sway != nullptr ? *sway : sway_, before, &hold_);
      walked_.h = engine::heading_record(hold_);
      return walked_.heading = true;
    }
    if (kind == KILO_WALK_RECORD_PLAN && n >= sizeof(kilo_walk_plan_t)) {
      kilo_walk_plan_t r;
      memcpy(&r, data, sizeof r);
      if (r.tick != solver_.tick()) return true;
      Before& b = before_[r.tick % kSways];
      b.any = true;
      b.solver = solver_;
      b.sway = sway_;
      streams::WalkPlan::run(body_, asked_, hold_, lean_, b.sway, b.solver, &solver_);
      streams::WalkSway::run(body_, solver_, b.sway, &sway_);
      if (r.sent) sways_[r.tick % kSways] = sway_;
      walked_.p = engine::plan_record(solver_.last(), r.sent != 0);
      walked_.s = engine::sway_record(sway_);
      return walked_.tick = true;
    }
    return false;
  }

  // What a record is to the other stages; true: they ran.
  bool take(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    if (kind == KILO_WALK_RECORD_REDUCED) {
      picture(data, n);
      return false;
    }
    if (kind == KILO_WALK_RECORD_HALF || kind == KILO_WALK_RECORD_RAW) {
      whole_picture(kind, data, n);
      return false;
    }
    if (kind == KILO_WALK_RECORD_EXPOSURE && n >= sizeof(kilo_rec_exposure_t)) {
      kilo_rec_exposure_t e;
      memcpy(&e, data, sizeof e);
      exposed_.lines_q4 = e.lines, exposed_.gain_q4 = e.gain, exposed_.line_ns = e.line_ns;
      return false;
    }
    if (kind == KILO_WALK_RECORD_EXPOSURE_SET && n >= sizeof(kilo_rec_exposure_set_t)) {  // (the rest of the registers as read back)
      kilo_rec_exposure_set_t e;
      memcpy(&e, data, sizeof e);
      if (e.frame_lines != 0) exposed_.frame_lines = e.frame_lines, exposed_.by_hand = e.by_hand;
      return false;
    }
    if (kind == KILO_WALK_RECORD_OFF_FEET && n >= sizeof(kilo_rec_off_feet_t)) {  // (the mind's word, told on as it told it)
      off_feet_.by = data[0];
      if (off_feet_.moves()) off_feet_.count++;
      for (stream::Worker* w : workers_) w->told(off_feet_);
      return false;
    }
    if (kind == KILO_WALK_RECORD_ACT && n >= sizeof(kilo_rec_act_t)) {  // (the exploring mode begins: told on as the mind told it)
      kilo_rec_act_t a;
      memcpy(&a, data, sizeof a);
      if (a.event == KILO_ACT_EVENT_MODE_ON) {
        off_feet_.began++;
        for (stream::Worker* w : workers_) w->told(off_feet_);
      }
    }
    watched_ = false;
    if (walk_record(kind, data, n) || watch_record(kind, data, n)) return false;
    if (kind == KILO_WALK_RECORD_OWN_MOVE && n >= sizeof(uint32_t)) {
      const bool ran = finish();  // (said after the reading before it)
      kilo_rec_own_move_t m = {};  // (a recording from before it said what moves: his body)
      memcpy(&m, data, n < sizeof m ? n : sizeof m);
      own_moves_ = true;
      own_move_.comes((double)t_us / 1e6, m.for_ms / 1000.0, m.what);
      return ran;
    }
    if (kind == KILO_WALK_RECORD_TOUCH_EXPECTED || kind == KILO_WALK_RECORD_TOUCH_RESIDUAL || kind == KILO_WALK_RECORD_PERCEPT) return finish();
    if (kind == KILO_WALK_RECORD_PRIOR && n >= sizeof prior_) {
      memcpy(&prior_, data, sizeof prior_);
      told_ = true;
      return false;
    }
    if (kind == KILO_WALK_RECORD_STILL || kind == KILO_WALK_RECORD_RANGE || kind == KILO_WALK_RECORD_APPROACH ||
        kind == KILO_WALK_RECORD_POSTURE_ERROR || kind == KILO_WALK_RECORD_BOARD_DOWN || kind == KILO_WALK_RECORD_PACK_EXPECTED)
      return finish();
    if (kind == KILO_WALK_RECORD_POSTURE) {
      const bool ran = finish();
      if (!told_ && n == sizeof(kilo_now_posture_t)) {  // (no PRIOR yet: the posture asked, as it was recorded)
        kilo_now_posture_t p;
        memcpy(&p, data, sizeof p);
        prior_.asked = p.asked;
      }
      return ran;
    }
    if (kind == KILO_WALK_RECORD_PACK_STATE || kind == KILO_WALK_RECORD_BATTERY) {  // (BATTERY: before PACK_STATE)
      const bool ran = finish();
      said_.at_us = t_us;
      streams::BatteryNow::run(body_, reading_, said_, &battery_);
      return ran || reading_.count != 0;
    }
    if (kind == KILO_WALK_RECORD_TX && n >= 2) {
      if (data[0] == KILO_MSG_HELLO_REQ) hello_asked_ = true;
      if (data[0] == KILO_MSG_SET_POSTURE && n >= 2 + sizeof(kilo_set_posture_t)) {
        kilo_set_posture_t p;
        memcpy(&p, data + 2, sizeof p);
        goal_ = (uint8_t)intent::cmd_of_posture(p.posture);
      }
      if (!state::Sent::takes(data[0])) return false;
      const bool ran = told_ && finish();  // (no PRIOR yet: what was asked may still come)
      if (!own_moves_) moves_by(data[0], t_us, data + 2, n - 2);
      sent_.on_sent(t_us, data[0], data + 2, (uint8_t)(n - 2), waiting_ ? next_ : reading_);
      for (stream::Worker* w : workers_) w->said(t_us, data[0], data + 2, (uint8_t)(n - 2), waiting_ ? next_ : reading_);
      return ran;
    }
    if (kind != KILO_WALK_RECORD_RX || n < 2) return false;
    const bool ran = finish();
    const uint8_t type = data[0];
    data += 2;  // type, seq
    n -= 2;
    said_.at_us = t_us;
    if (type == KILO_MSG_TELEMETRY && n != 0) {
      next_.at_us = timed_.at_us, next_.heard_us = t_us, next_.settled = timed_.settled;  // (check() has it first)
      next_.count = reading_.count + 1;
      next_.t = {};  // (what an older board did not send reads as 0)
      memcpy(&next_.t, data, n < sizeof next_.t ? n : sizeof next_.t);
      waiting_ = true;
      readings_[heard_++ % kReadings] = next_;
      sent_.on_reading(next_);
    } else if (type == KILO_MSG_EVENT && n == sizeof(kilo_event_t)) {
      kilo_event_t e;
      memcpy(&e, data, sizeof e);
      if (e.code == KILO_EVENT_LOW_BATTERY && e.arg >= KILO_BATTERY_LEVEL_CRITICAL) said_.critical = true;
    } else if (type == KILO_MSG_HELLO) {  // one nobody asked for: the board started again
      if (had_hello_ && !hello_asked_) {
        said_.critical = false;
        said_.started_at = reading_.count;
      }
      had_hello_ = true;
      hello_asked_ = false;
    }
    return ran;
  }
  // In a recording from before OWN_MOVE: the postures and the looks its mind said the same of, by their frames. (Its tricks'
  // are a stream, which says itself that the board moves him.)
  void moves_by(uint8_t type, uint64_t t_us, const uint8_t* data, uint32_t n) {
    const auto& touches = body_.numbers.loops.percepts;
    if (type == KILO_MSG_SET_POSTURE && n >= sizeof(kilo_set_posture_t)) {
      if (postured_[0] == data[1] && postured_[1] == data[3]) return;  // (refreshed)
      postured_[0] = data[1], postured_[1] = data[3];
      own_move_.comes((double)t_us / 1e6, touches.posture_move_s);
    } else if (type == KILO_MSG_SET_HEAD && n >= sizeof(kilo_set_head_t)) {
      kilo_set_head_t h;
      memcpy(&h, data, sizeof h);
      if (looked_[0] == h.pan && looked_[1] == h.tilt) return;
      looked_[0] = h.pan, looked_[1] = h.tilt;
      own_move_.comes((double)t_us / 1e6, touches.look_move_s, KILO_OWN_MOVE_HEAD);
    }
  }
  void picture(const uint8_t* data, uint32_t n) {
    kilo_rec_picture_t h;
    if (n < sizeof h) return;
    memcpy(&h, data, sizeof h);
    n -= sizeof h;
    vision::Reduced& p = pictures_[newest_ ^ 1];
    if (h.offset == 0) got_ = 0;
    if (h.flags != 0 || h.bytes > sizeof p.px || (uint32_t)h.width * h.height != h.bytes || h.offset != got_ || n > h.bytes - got_)
      return;  // its bytes are not here, or a part is missing
    memcpy(p.px + got_, data + sizeof h, n);
    got_ += n;
    if (got_ != h.bytes) return;
    p.seq = h.seq;
    p.width = h.width;
    p.height = h.height;
    p.t_us = frames_[h.seq % kFrames].seq == h.seq ? frames_[h.seq % kFrames].t_us : 0;
    newest_ ^= 1;
    if (whole_++ == 0) return;
    streams::SelfMotion::run(body_, p, pictures_[newest_ ^ 1], work_, &motion_);
    moved_ = true;
  }

  // A part of a working picture or of a raw one; whole: through the front half of sight.
  void whole_picture(uint8_t kind, const uint8_t* data, uint32_t n) {
    kilo_rec_picture_t h;
    if (n < sizeof h) return;
    memcpy(&h, data, sizeof h);
    n -= sizeof h;
    if (front_ == nullptr) front_ = std::make_unique<Front>();
    Front& s = *front_;
    const bool raw = kind == KILO_WALK_RECORD_RAW;
    // (the parts of a raw picture and of the working ones lie between each other: each kind is put together by itself)
    uint8_t* to = raw ? s.packed.data : s.half;
    uint32_t& got = s.got[raw];
    if (h.offset == 0) got = 0;
    if (h.flags != 0 || h.bytes > (raw ? sizeof s.packed.data : sizeof s.half) || h.offset != got || n > h.bytes - got)
      return;  // its bytes are not here, or a part is missing
    memcpy(to + got, data + sizeof h, n);
    got += n;
    if (got != h.bytes) return;
    got = 0;
    if (s.followed->t_us != 0 && h.seq <= s.followed->seq) return;  // (a frame he kept both ways: once; an older one that came whole later: not)
    const uint64_t t_us = frames_[h.seq % kFrames].seq == h.seq ? frames_[h.seq % kFrames].t_us : 0;
    if (raw) {
      if ((uint32_t)h.width * h.height / 4u * 5u != h.bytes || h.width > camera::kWidth || h.height > camera::kHeight) return;
      s.px.resize((size_t)h.width * h.height);
      camera::unpack(s.packed.data, h.bytes, s.px.data());
      camera::Frame f;
      f.pixels = s.px.data(), f.stride = h.width, f.width = h.width, f.height = h.height, f.seq = h.seq, f.t_us = t_us;
      streams::Half::run(body_, f, &s.working);
    } else {
      if ((uint32_t)h.width * h.height != h.bytes) return;
      memcpy(s.working.px, s.half, h.bytes);
      s.working.seq = h.seq, s.working.t_us = t_us, s.working.width = h.width, s.working.height = h.height;
    }
    const vision::SelfMotionResult none = {};
    const vision::SelfMotionResult& m = motion_.motion.seq == h.seq ? motion_ : none;
    streams::Light::run(body_, s.working, *s.before, samples_, sent_, exposed_, &s.light);
    streams::Points::run(body_, s.working, *s.followed, samples_, sent_, s.light, s.points_work, &s.points);
    *s.before = s.working;
    streams::Follow::run(body_, s.working, s.points, m, samples_, waiting_ ? next_ : reading_, sent_, s.follow_work, s.followed.get());
    streams::TracksCheck::run(body_, *s.followed, m, &s.off);
    tracked_ = true;
  }

  state::Body body_;
  std::vector<stream::Worker*> workers_;
  state::Owner owner_;
  kilo_now_want_t want_ = {};
  Turns old_;
  bool turns_ = false, told_owner_ = false, ruled_ = false;  // turns_: the recording has TURNs
  state::Sensed sensed_;
  power::Battery battery_;
  power::PackExpected pack_expected_;
  power::PackResidual pack_residual_;
  uint8_t load_ = KILO_PACK_LOAD_LIMP;
  uint8_t goal_ = KILO_ESTIMATE_CMD_NONE;  // the last SET_POSTURE's, as PRIOR has it
  perception::OwnMove own_move_;
  bool own_moves_ = false;  // the recording says them (OWN_MOVE)
  state::OffFeet off_feet_;
  uint8_t postured_[2] = {0xFF, 0xFF};
  int16_t looked_[2] = {KILO_HEAD_NOT_HELD, KILO_HEAD_NOT_HELD};
  perception::TouchExpected touch_expected_;
  perception::TouchResidual touch_residual_;
  perception::Percepts percepts_;
  bool felt_ = false;
  state::Reading reading_, next_;
  state::Prior prior_ = {};
  state::Sent sent_;
  power::BoardSaid said_;
  bool waiting_ = false, told_ = false, had_hello_ = false, hello_asked_ = false;
  watch::Path path_;
  uint8_t ways_ = 0;  // the path's when it is whole
  watch::Expected expected_;
  watch::Residual residual_;
  watch::Judged judged_;
  static constexpr uint32_t kReadings = 32, kSways = 64;  // (as many as the walker keeps, powers of two)
  state::Reading readings_[kReadings];
  uint32_t heard_ = 0;
  bool walking_ = false;  // its WALK_ASK is known
  engine::Asked asked_;
  engine::Solver solver_;
  engine::Sway sway_, sways_[kSways];
  engine::Lean lean_;
  uint32_t leaned_ = 0;  // the last reading it was made of
  engine::GyroBias offset_;
  engine::HeadingHold hold_;
  struct Before {
    bool any = false;
    engine::Solver solver;
    engine::Sway sway;
  } before_[kSways];
  Walked walked_;
  bool watched_ = false;
  Watched saw_ = {};
  vision::Reduced pictures_[2] = {};
  uint32_t newest_ = 0, got_ = 0, whole_ = 0;
  bool moved_ = false, tracked_ = false;
  // The front half of sight: large, and only a recording with whole pictures needs it.
  struct Front {
    vision::Packed packed = {};
    std::vector<uint16_t> px;
    vision::Working working = {};
    uint8_t half[sizeof(vision::Working::px)] = {};
    uint32_t got[2] = {};  // of a working picture, of a raw one
    vision::Points points = {};
    vision::Light light;
    std::unique_ptr<vision::Working> before = std::make_unique<vision::Working>();  // the working picture before, for the light's noise
    std::unique_ptr<vision::Followed> followed = std::make_unique<vision::Followed>();
    vision::TracksOff off;
    vision::PointsWork points_work;
    vision::FollowWork follow_work;
  };
  std::unique_ptr<Front> front_;
  camera::Exposure exposed_;
  vision::SelfMotionWork work_;
  vision::SelfMotionResult motion_ = {};
  Checked checked_;
  cross::BoardProto board_;
  cross::BoardClock clock_;
  cross::Settle settle_;
  struct {
    uint64_t at_us;
    bool settled;
  } timed_ = {};  // the TELEMETRY being fed
  cross::Samples samples_;
  cross::Tilt tilt_;
  cross::Landing landing_;
  cross::JointsOff joints_;
  cross::Sight sight_;
  struct Frame {
    uint32_t seq = 0;
    uint64_t t_us = 0;
  };
  static constexpr uint32_t kFrames = 64;
  Frame frames_[kFrames];
  vision::SelfMotionResult seen_ = {};  // the last MOTION recorded
};

}  // namespace kilo

// The library's handle of one (core.h kc_replay_*).
struct kc_replay {
  explicit kc_replay(const kilo::ModelNumbers& n) : run(n) {}
  kilo::Replay run;
  std::unique_ptr<kilo::Mapped> mapped;  // the estimator of where he is, when asked for (kc_replay_maps)
};

#endif
