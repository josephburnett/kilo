// replay: a recording run through the stages, the same code that ran on Kilo (protocol/streams.toml: state_estimate
// and battery_now of the control loop, the watch's three, self_motion of sight), with the model's numbers as they are or others. It takes
// the recording's records one by one, in their order: the TELEMETRY, EVENTs and HELLOs received, and PRIOR, which
// lies after the TELEMETRY it was first told with and before the next frame received or sent; so a TELEMETRY is run
// once the next of them has come, or at finish(). Of the frames sent POSE and SET_HEAD count (state/pose.h Sent). A POSTURE or a PACK_STATE record lies after what it was made of; of a
// PACK_STATE's making only the time is taken, for the pack at rest's window moves on with it; of a POSTURE only what
// was asked, in a recording from before PRIOR (its head and its lying are not told then).
// The watch (play_expect, play_residual, play_judge) runs at each EXPECTED, on what it ran on: the path of the last
// PATH and its WAYs (a walk's attitude: PLAN's), the reading of its tick, and its clock: watched().
// The pack against the model (power/draw.h) runs with every TELEMETRY after the battery, on who has the body (light
// sleep); the posture asked is PRIOR's, before PRIOR the last SET_POSTURE sent.
// The detectors of touch and of what is near (perception/percepts.h) run after the estimate, as in the mind: felt().
// When they stand down for his own moves no record says, so a move of his may give an event Kilo did not have.
// The arbiter runs at each TURN and each WANT, on the last reading: owner(). A recording from before TURN has its turns
// made of what else it says (turns.h).
// The checks of his sources against each other (cross/checks.h) run on the frames as they come: board_clock and tilt_check
// at each TELEMETRY, joints_check at each JOINTS, sight_check at each MOTION, on the one before it, as sight's worker
// does; so they need no picture. checked() says which ran. When the pictures came: FRAME.
// The reduced pictures are put together from their parts (a recording with their bytes: kilo.pictures rebuild) and
// each run against the one before it: moved().
#ifndef KILO_HOST_CORE_REPLAY_H
#define KILO_HOST_CORE_REPLAY_H
#include <stdio.h>
#include <string.h>
#include "cross/checks.h"
#include "perception/percepts.h"
#include "power/battery.h"
#include "power/draw.h"
#include "proto/kilo_streams.h"
#include "state/kilo.h"
#include "turns.h"
#include "watch/records.h"

namespace kilo {

class Replay {
 public:
  explicit Replay(const ModelNumbers& n = ModelNumbers(), const power::MoveTable& moves = power::spec_moves())
      : body_(moves, n), sensed_(body_, body_.numbers), battery_(body_.numbers, body_.battery) {}

  // A record (kind: enum walk_record; data: its payload). True: the stages ran, on reading().
  bool feed(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    moved_ = false;
    felt_ = nullptr;
    checked_ = {};
    check(kind, t_us, data, n);
    told_owner_ = ruled_ = false;
    if (turn(kind, data, n)) return false;
    const bool ran = take(kind, t_us, data, n);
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
    felt_ = &percepts_.update(reading_.t, (double)reading_.at_us / 1e6, sensed_.range, sensed_.approach, sensed_.still);
    streams::BatteryNow::run(body_, reading_, said_, &battery_);
    state::Prior asked = prior_;
    if (!told_) asked.asked = goal_;
    const power::PackExpected before = pack_expected_;
    const power::PackResidual off = pack_residual_;
    streams::PackExpect::run(body_, reading_, owner_, asked, sent_, sensed_, before, off, &pack_expected_);
    streams::PackResidual::run(body_, reading_, pack_expected_, &pack_residual_);
    load_ = power::load_of(reading_, owner_, asked, sent_, sensed_);
    return true;
  }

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
  uint8_t load() const { return load_; }  // power/draw.h load_of at reading(), on USB power too
  const power::PackExpected& pack_expected() const { return pack_expected_; }
  const power::PackResidual& pack_residual() const { return pack_residual_; }
  // The events the detectors made of the reading the stages ran on with the last record fed; null: they did not run.
  const perception::PerceptEvents* felt() const { return felt_; }

  // The checks that ran on the last record fed; null: that one did not, or had nothing to say.
  struct Checked {
    const cross::BoardClock* clock = nullptr;  // (at each TELEMETRY; its record() when `due`)
    const cross::Tilt* tilt = nullptr;
    const cross::JointsOff* joints = nullptr;
    const cross::Sight* sight = nullptr;
  };
  const Checked& checked() const { return checked_; }
  const cross::Samples& samples() const { return samples_; }
  const state::Sent& sent() const { return sent_; }

  // How the picture moved, when the last record fed made one whole that has one before it; else null.
  const vision::SelfMotionResult* moved() const { return moved_ ? &motion_ : nullptr; }

  // What the watch's stages made of the reading of the last record fed, an EXPECTED; null: it was none, or its path
  // or its reading is not in the recording. As their records.
  struct Watched {
    kilo_rec_expected_t e;
    kilo_rec_residual_t r;
    kilo_rec_judged_t j;
  };
  const Watched* watched() const { return watched_ ? &saw_ : nullptr; }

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
    if (type == KILO_MSG_TELEMETRY && n != 0) {
      state::Reading r;
      r.at_us = t_us;
      r.count = (waiting_ ? next_ : reading_).count + 1;
      memcpy(&r.t, data, n < sizeof r.t ? n : sizeof r.t);
      streams::BoardClock::run(body_, r, &clock_);
      checked_.clock = &clock_;
      samples_.add(cross::sample_of(r.t, clock_.clock.tick(), clock_.taken_us));
      streams::TiltCheck::run(body_, r, samples_, clock_, &tilt_);
      if (tilt_.any()) checked_.tilt = &tilt_;
    } else if (type == KILO_MSG_IMU_RAW && n == sizeof(kilo_imu_raw_t) && clock_.at_us != 0) {
      kilo_imu_raw_t m;
      memcpy(&m, data, sizeof m);
      const int64_t tick = clock_.tick_of(m.tick);
      samples_.add(cross::sample_of(body_.numbers, m, tick, clock_.taken_of(tick)));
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
    if (kind == KILO_WALK_RECORD_PLAN && n >= sizeof(kilo_walk_plan_t)) {
      kilo_walk_plan_t p;
      memcpy(&p, data, sizeof p);
      if (p.sent) plan_[p.tick % kPlan] = {true, (uint16_t)p.tick, p.pitch};
      return true;
    }
    if (kind != KILO_WALK_RECORD_EXPECTED || n < sizeof(kilo_rec_expected_t)) return false;
    kilo_rec_expected_t e;
    memcpy(&e, data, sizeof e);
    const state::Reading& reading = waiting_ ? next_ : reading_;
    if (path_.n == 0 || path_.n != ways_ || path_.move != e.move || reading.count == 0 || reading.t.tick != e.tick) return true;
    if (path_.move == KILO_WATCH_MOVE_WALK) {
      const uint16_t of = watch::plan_tick(body_, e.tick);
      const Plan& p = plan_[of % kPlan];
      if (!p.any || p.tick != of) return true;
      path_.seg[0].at[watch::kPitch] = watch::walk_pitch(body_, p.pitch);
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

  // What a record is to the other stages; true: they ran.
  bool take(uint8_t kind, uint64_t t_us, const uint8_t* data, uint32_t n) {
    if (kind == KILO_WALK_RECORD_REDUCED) {
      picture(data, n);
      return false;
    }
    watched_ = false;
    if (watch_record(kind, data, n)) return false;
    if (kind == KILO_WALK_RECORD_PRIOR && n >= sizeof prior_) {
      memcpy(&prior_, data, sizeof prior_);
      told_ = true;
      return false;
    }
    if (kind == KILO_WALK_RECORD_STILL || kind == KILO_WALK_RECORD_RANGE || kind == KILO_WALK_RECORD_APPROACH ||
        kind == KILO_WALK_RECORD_POSTURE_ERROR || kind == KILO_WALK_RECORD_PACK_EXPECTED)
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
      if (data[0] != KILO_MSG_POSE && data[0] != KILO_MSG_SET_HEAD) return false;
      const bool ran = told_ && finish();  // (no PRIOR yet: what was asked may still come)
      sent_.on_sent(t_us, data[0], data + 2, (uint8_t)(n - 2), waiting_ ? next_.t : reading_.t);
      return ran;
    }
    if (kind != KILO_WALK_RECORD_RX || n < 2) return false;
    const bool ran = finish();
    const uint8_t type = data[0];
    data += 2;  // type, seq
    n -= 2;
    said_.at_us = t_us;
    if (type == KILO_MSG_TELEMETRY && n != 0) {
      next_.at_us = t_us;
      next_.count = reading_.count + 1;
      next_.t = {};  // (what an older board did not send reads as 0)
      memcpy(&next_.t, data, n < sizeof next_.t ? n : sizeof next_.t);
      waiting_ = true;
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

  state::Body body_;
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
  perception::Percepts percepts_{body_.numbers.loops.percepts};
  const perception::PerceptEvents* felt_ = nullptr;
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
  struct Plan {
    bool any = false;
    uint16_t tick = 0;
    int16_t pitch = 0;
  };
  static constexpr uint32_t kPlan = 64;  // (as many as the walker keeps, a power of two)
  Plan plan_[kPlan];
  bool watched_ = false;
  Watched saw_ = {};
  vision::Reduced pictures_[2] = {};
  uint32_t newest_ = 0, got_ = 0, whole_ = 0;
  bool moved_ = false;
  vision::SelfMotionWork work_;
  vision::SelfMotionResult motion_ = {};
  Checked checked_;
  cross::BoardClock clock_;
  cross::Samples samples_;
  cross::Tilt tilt_;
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
};

#endif
