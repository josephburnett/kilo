#include "engine/skill.h"
#include "util/fmt.h"
#include "util/str.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::kPi;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::round_i;

namespace {

constexpr Servos kServos = Servos::Reseated;  // the servos as the posture moves take them
constexpr int kSlots = 16;
constexpr int kRowBytes = kSlots + 4;  // 16 angles, speed, delay, trigger axis, trigger angle
const int8_t kLimits[kSlots][2] = KILO_JOINT_LIMITS_INIT;
constexpr real kWatchRollDeg = 15;     // the roll guard: this much past the most the model predicts

// Arduino's round(): half away from zero, of a / b (b > 0).
int round_div(int a, int b) { return a >= 0 ? (2 * a + b) / (2 * b) : -((-2 * a + b) / (2 * b)); }

int clamp_slot(int j, int v) { return v < kLimits[j][0] ? kLimits[j][0] : v > kLimits[j][1] ? kLimits[j][1] : v; }

// The original's row `r` as 16 slot angles (times the angle ratio), and its speed and delay.
void row_slots(const int8_t* d, int r, int* a, int* speed, int* delay) {
  int period = d[0], ratio = d[3];
  const int8_t* row = period < 0 ? d + 7 + r * kRowBytes : d + 4 + r * kSlots;
  for (int j = 0; j < kSlots; j++) a[j] = row[j] * ratio;
  *speed = period < 0 ? row[kSlots] : 0;
  *delay = period < 0 ? row[kSlots + 1] : 0;
}

// The ticks the board's safety slew (SLEW_MAX_A16 a tick, every joint) needs for a move whose largest joint
// change in Kilo's joints is `change` degrees: along a cosine ease its steepest tick is pi/2 times its mean;
// a jump (speed 0) goes at the slew itself.
int slew_ticks(real change, bool cosine) {
  real per_tick = (real)KILO_PARAM_SLEW_MAX_A16_DEFAULT / 16;
  real t = change / per_tick * (cosine ? kPi / 2 : (real)1);
  int n = (int)t;
  if ((real)n < t - (real)1e-4) n++;
  return n < 1 ? 1 : n;
}

// The original firmware's transform() for a move whose largest change is max_diff degrees (its 16 slots) at
// `speed`: round(max_diff / (speed / 4)) + 1 passes of kLegacyStepUs, at kPacePct of its speed, in ticks; never
// quicker than the board's slew lets the largest change of Kilo's own joints go (`change`); a jump for
// speed <= 0, as long as the slew takes it.
int move_ticks(int max_diff, int speed, real change) {
  int t;
  if (speed <= 0) {
    t = slew_ticks(change, false);
  } else {
    int passes = round_div(4 * max_diff, speed) + 1;
    t = round_div(passes * kLegacyStepUs * 100, KILO_TICK_MS * 1000 * kPacePct);
    int slew = slew_ticks(change, true);
    if (t < slew) t = slew;
  }
  return t < 1 ? 1 : t > 255 ? 255 : t;
}
int hold_ticks(int delay) {
  int t = round_div((delay < 0 ? -delay : delay) * kLegacyDelayMs * 100, KILO_TICK_MS * kPacePct);
  return t > 255 ? 255 : t;
}

// The largest change of Kilo's joints between two rows (clamped slots).
real joint_change(const int* a, const int* b) {
  int m = 0;
  for (int k = 0; k < kJoints; k++) {
    int s = tricks::kCanonical[k];
    int d = clamp_slot(s, a[s]) - clamp_slot(s, b[s]);
    if (d < 0) d = -d;
    if (d > m) m = d;
  }
  return (real)m;
}

int max_diff(const int* a, const int* b) {
  int m = 0;
  for (int j = 0; j < kSlots; j++) {
    int d = a[j] - b[j];
    if (d < 0) d = -d;
    if (d > m) m = d;
  }
  return m;
}

// The posture's joints as the original's 16 slots (the unused ones as the original's posture tables have
// them hardly matter: they enter only the largest change, as in the original).
void posture_slots(uint8_t posture, int* a) {
  Joints j;
  posture_joints(posture, &j);
  for (int s = 0; s < kSlots; s++) a[s] = 0;
  for (int k = 0; k < kJoints; k++) a[tricks::kCanonical[k]] = round_i(j.a[k]);
}

Joints joints_of_slots(const int* a, int* clamped) {
  Joints j;
  for (int k = 0; k < kJoints; k++) {
    int s = tricks::kCanonical[k];
    int v = clamp_slot(s, a[s]);
    if (v != a[s] && clamped != nullptr) (*clamped)++;
    j.a[k] = (real)v;
  }
  return j;
}

real leg_distance(const Joints& a, const Joints& b) {
  real d = 0;
  for (int k = 3; k < kJoints; k++) d = m_max(d, m_fabs(a.a[k] - b.a[k]));
  return d;
}

// How far a pose is from the nearer of STAND and SIT, by the legs.
real posture_distance(const Joints& j) {
  Joints stand, sit;
  posture_joints(KILO_POSTURE_STAND, &stand);
  posture_joints(KILO_POSTURE_SIT, &sit);
  real a = leg_distance(j, stand), b = leg_distance(j, sit);
  return a < b ? a : b;
}

const char* const kRowNames[kSkillRows] = {
    "r0",  "r1",  "r2",  "r3",  "r4",  "r5",  "r6",  "r7",  "r8",  "r9",  "r10",
    "r11", "r12", "r13", "r14", "r15", "r16", "r17", "r18", "r19", "r20", "r21",
    "r22", "r23", "r24", "r25", "r26", "r27", "r28", "r29", "r30", "r31"};

}  // namespace

void original_row(const SkillInfo& s, int row, Joints* j) {
  int a[kSlots], speed, delay;
  row_slots(s.data, row, a, &speed, &delay);
  for (int k = 0; k < kJoints; k++) j->a[k] = (real)a[tricks::kCanonical[k]];
}

bool convert(const SkillInfo& s, Converted* c) {
  *c = Converted();
  const int8_t* d = s.data;
  int period = d[0];
  if (period > 1 || period == 0) return false;  // a gait
  c->exp_roll = d[1];
  c->exp_pitch = d[2];
  int a[kSlots], speed, delay;
  row_slots(d, 0, a, &speed, &delay);
  // the posture it starts from and comes back to: STAND or SIT, the nearer by the legs
  Joints first = joints_of_slots(a, nullptr), stand, sit;
  posture_joints(KILO_POSTURE_STAND, &stand);
  posture_joints(KILO_POSTURE_SIT, &sit);
  c->from = leg_distance(first, sit) < leg_distance(first, stand) ? KILO_POSTURE_SIT : KILO_POSTURE_STAND;
  int cur[kSlots];
  posture_slots(c->from, cur);
  if (period == 1) {  // a posture: reached, held, left
    c->posture = true;
    c->rows = 1;
    c->pose[0] = joints_of_slots(a, &c->clamped);
    c->dur[0] = (uint8_t)move_ticks(max_diff(cur, a), 8, joint_change(cur, a));
    c->hold[0] = (uint8_t)kSkillPostureHold;
    c->ease[0] = tricks::kCosine;
    return true;
  }
  // a behaviour: the rows in the order the original's perform() played them, a finite loop written out
  int n = -period;
  int ls = (uint8_t)d[4], le = (uint8_t)d[5], cycles = (uint8_t)d[6];
  int order[kSkillRows];
  int m = 0;
  bool fits = true;
  int repeat = cycles < 2 || cycles >= 129 ? 0 : cycles - 1;
  for (int r = 0; r < n;) {
    if (m == kSkillRows) {
      fits = false;
      break;
    }
    order[m++] = r;
    if (repeat > 0 && r != 0 && r == le) {
      repeat--;
      r = ls;
      continue;
    }
    r++;
  }
  if (!fits) {  // too many to write out: the rows once, the loop kept (the player repeats it)
    if (n > kSkillRows) return false;
    m = n;
    for (int r = 0; r < n; r++) order[r] = r;
    c->loop_start = (uint8_t)ls;
    c->loop_end = (uint8_t)le;
    c->repeats = (uint8_t)(cycles >= 129 ? 1 : cycles);  // (none of Nybble's loops for ever)
  }
  int clamped_cur[kSlots];
  for (int j = 0; j < kSlots; j++) clamped_cur[j] = clamp_slot(j, cur[j]);
  for (int i = 0; i < m; i++) {
    row_slots(d, order[i], a, &speed, &delay);
    c->pose[i] = joints_of_slots(a, &c->clamped);
    c->dur[i] = (uint8_t)move_ticks(max_diff(clamped_cur, a), speed, joint_change(clamped_cur, a));
    c->hold[i] = (uint8_t)hold_ticks(delay);
    c->ease[i] = speed <= 0 ? tricks::kStep : tricks::kCosine;
    for (int j = 0; j < kSlots; j++) clamped_cur[j] = clamp_slot(j, a[j]);
  }
  c->rows = m;
  if (!fits && c->repeats > 1) {
    // the loop's first row is entered again from its last: its move no quicker than that one takes
    int b[kSlots], last[kSlots], sp, de;
    row_slots(d, le, last, &sp, &de);
    for (int j = 0; j < kSlots; j++) last[j] = clamp_slot(j, last[j]);
    row_slots(d, ls, b, &sp, &de);
    int again = move_ticks(max_diff(last, b), sp, joint_change(last, b));
    if (again > c->dur[ls]) c->dur[ls] = (uint8_t)again;
  }
  return true;
}

// ---- PathFollow -------------------------------------------------------------------------------

void PathFollow::begin(const Joints& from, const Joints* at, int n) {
  from_ = from;
  at_ = at;
  n_ = n;
  i_ = 0;
  si_ = sn_ = 0;
  started_ = false;
  al_ = Along();
}

bool PathFollow::step(const BodyModel& m, const Budget& b) {
  if (!started_) {
    cur_ = rest(m, kServos, from_);
    start_ = cur_;  // (how he was set down in the posture is not the trick's: not in along())
    started_ = true;
  }
  while (i_ < n_) {
    if (!b.left()) return false;
    const Joints& a = i_ == 0 ? from_ : at_[i_ - 1];
    if (sn_ == 0) {
      sn_ = follow_samples(m, kServos, a, at_[i_]);
      si_ = 1;
    }
    follow_sample(m, kServos, a, at_[i_], si_, sn_, &cur_, &al_);
    if (++si_ <= sn_) continue;
    ends_[i_] = cur_;
    sn_ = 0;
    i_++;
  }
  return true;
}

// ---- Straight ---------------------------------------------------------------------------------

void Straight::begin(const Joints& a, const Joints& b, const Rest* at) {
  a_ = a;
  b_ = b;
  have_at_ = at != nullptr;
  if (have_at_) cur_ = *at;
  i_ = -1;
  n_ = 0;
  margin_ = 0;
}

bool Straight::step(const BodyModel& m, const Budget& bud) {
  while (i_ < n_) {
    if (!bud.left()) return false;
    if (i_ < 0) {
      if (!have_at_) cur_ = rest(m, kServos, a_);
      margin_ = support_margin(m, kServos, a_, cur_);
      n_ = follow_samples(m, kServos, a_, b_);
      i_ = 1;
      continue;
    }
    Along al;
    follow_sample(m, kServos, a_, b_, i_, n_, &cur_, &al);
    Joints j;
    real u = (real)i_ / (real)n_;
    for (int k = 0; k < kJoints; k++) j.a[k] = a_.a[k] + (b_.a[k] - a_.a[k]) * u;
    margin_ = m_min(margin_, support_margin(m, kServos, j, cur_));
    if ((al.contacts & ~kMayCarry) != 0 || al.drop > kDropMaxMm) margin_ = (real)-1e9;
    i_++;
  }
  return true;
}

// ---- Skills ---------------------------------------------------------------------------------

// Risky: he would leave his feet, knees, haunches, belly and tail, roll, nose over or tip. A servo past what it
// holds is not (the player warns and plays it: tricks::kTrickLoadWarn).
void Skills::judge(Screen* s, const BodyModel& m) {
  (void)m;
  s->risky = true;
  if ((s->contacts & ~kMayCarry) != 0) s->why = "something but his feet, knees, haunches, belly or tail on the floor";
  else if (s->roll_most > kRiskRollDeg) s->why = "on his side";
  else if (s->nose_up_lo < -kRiskNoseDownDeg) s->why = "on his nose";
  else if (s->nose_up_hi > kRiskNoseUpDeg) s->why = "over backward";
  else if (s->drop > kRiskDropMm) s->why = "tips over on the way";
  else {
    s->risky = false;
    s->why = "";
  }
}

namespace {
void fill_screen(Screen* s, const PathFollow& p, uint8_t from, uint32_t ticks) {
  const Along& al = p.along();
  s->load = al.load_hi;
  s->over_s = al.over_frac() * (real)ticks * (real)KILO_TICK_MS / 1000;
  s->start_pitch = p.start().pitch;
  s->nose_up_lo = al.pitch_lo;
  s->nose_up_hi = al.pitch_hi;
  s->roll_most = al.roll_max;
  s->margin = al.margin;
  s->drop = al.drop;
  s->contacts = al.contacts;
  s->back_margin = 1e9f;
  s->stop_margin = 1e9f;
  s->from = from;
  s->done = true;
}
}  // namespace

bool Skills::screen_all(const BodyModel& m, uint32_t steps) {
  Budget b(steps);
  while (si_ < kSkillCount) {
    if (!b.left()) return false;
    if (!screen_busy_) {
      Converted c;
      if (!convert(kSkills[si_], &c)) {
        screens_[si_].done = true;
        screens_[si_].risky = true;
        screens_[si_].why = "not a skill this plays";
        si_++;
        continue;
      }
      Joints base;
      posture_joints(c.from, &base);
      for (int i = 0; i < c.rows; i++) screen_at_[i] = c.pose[i];
      screen_at_[c.rows] = base;  // and back
      screens_[si_].from = c.from;
      screen_path_.begin(base, screen_at_, c.rows + 1);
      screen_busy_ = true;
    }
    if (!screen_path_.step(m, b)) return false;
    uint32_t ticks = 0;
    Converted c;
    if (convert(kSkills[si_], &c))
      for (int i = 0; i < c.rows; i++) ticks += (uint32_t)c.dur[i] + c.hold[i];
    fill_screen(&screens_[si_], screen_path_, screens_[si_].from, ticks);
    judge(&screens_[si_], m);
    screen_busy_ = false;
    si_++;
  }
  return true;
}

PlanState Skills::fail(const char* why) {
  why_ = why;
  return state_ = PlanState::Failed;
}

void Skills::add(const char* label, const Joints& j, uint8_t dur, uint8_t hold, uint8_t ease) {
  label_[n_] = label;
  tricks::Keyframe& f = frames_[n_];
  f.dur = dur < 1 ? 1 : dur;
  f.hold = hold;
  f.flags = ease;
  for (int k = 0; k < kJoints; k++) f.ang[k] = (int8_t)clamp((real)round_i(j.a[k]), -127, 127);
  poses_[n_] = j;
  n_++;
}

PlanState Skills::ask(const BodyModel& m, const char* name, Use use, uint8_t at) {
  int i = find_skill(name);
  if (i < 0) {
    want_ = -1;
    return fail("no such skill");
  }
  if (state_ == PlanState::Planning && i == want_ && at == want_at_) {
    use_ = use;
    return state_;
  }
  why_ = nullptr;
  use_ = use;
  for (int k = 0; k < 2; k++) {
    if (made_[k].skill != i || made_[k].at != at) continue;
    cur_ = k;  // made before: the same again
    if (use != Use::Laptop && made_[k].screen.risky) {
      format(why_buf_, sizeof why_buf_, "risky by the model (%s): only from the laptop", made_[k].screen.why);
      return fail(why_buf_);
    }
    return state_ = PlanState::Ready;
  }
  if (use != Use::Laptop && screened(i) && screens_[i].risky) {
    format(why_buf_, sizeof why_buf_, "risky by the model (%s): only from the laptop", screens_[i].why);
    return fail(why_buf_);
  }
  if (!convert(kSkills[i], &c_)) return fail("not a skill this plays");
  want_ = i;
  want_at_ = at;
  home_ = at == KILO_POSTURE_STAND || at == KILO_POSTURE_SIT || at == KILO_POSTURE_REST ? at : c_.from;
  posture_joints(home_, &base_);
  n_ = 0;
  pg_ = PostureGoal();
  pg_.posture = home_;
  step_ = Step::In;
  posture_.ask_to(m, base_, c_.pose[0], pg_);
  return state_ = PlanState::Planning;
}

PlanState Skills::plan(const BodyModel& m, uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  for (;;) {
    if (step_ == Step::Path) {
      if (!path_.step(m, b)) return state_;
      step_ = Step::Land;
      lf_ = 0;
      lphase_ = 0;
      ltraced_ = false;
      back_margin_ = stop_margin_ = 1e9f;
      continue;
    }
    if (step_ == Step::Land) {
      if (!land_step(m, b)) return state_;
      finish(m);
      return state_;
    }
    if (step_ == Step::Trim && !trim_asked_) {
      // the last row, when it is a way back to a posture (nearer STAND or SIT by the legs than the row before
      // it; not in a loop kept, not the only row): the straight move into it, in the model
      bool can = last_ >= 1 && !(c_.repeats > 1 && last_ <= c_.loop_end) &&
                 posture_distance(c_.pose[last_]) < posture_distance(c_.pose[last_ - 1]);
      if (!can) {
        go_out(m);
        continue;
      }
      if (!trim_traced_) {
        // (from the row before as he rests there coming from his posture: the trick's path is not followed yet)
        Rest home = rest(m, kServos, base_);
        Rest at = rest(m, kServos, poses_[row0_ + last_ - 1], &home);
        trace_.begin(poses_[row0_ + last_ - 1], poses_[row0_ + last_], &at);
        trim_traced_ = true;
      }
      if (!trace_.step(m, b)) return state_;
      trim_traced_ = false;
      trim_margin_ = trace_.margin();
      if (trim_margin_ >= kPostureMarginMm) {
        go_out(m);
        continue;
      }
      trim_asked_ = true;
      posture_.ask_to(m, c_.pose[last_ - 1], base_, pg_);
      continue;
    }
    PlanState ps = posture_.plan(m, b.remaining());
    if (ps == PlanState::Planning) return state_;
    if (step_ == Step::Trim) {
      trim_asked_ = false;
      if (ps != PlanState::Ready) {
        go_out(m);
        continue;
      }
      if (log_ != nullptr && !(trim_logged_ >> want_ & 1u)) {
        trim_logged_ |= 1u << want_;
        int was = (int)round_i(m_max(trim_margin_, 0) * 10), keep = (int)round_i(kPostureMarginMm * 10);
        int way = (int)round_i(posture_.margin() * 10);
        logf(*log_, LogLevel::Info,
             "skill %s: its row %s, the original's way back, keeps %d.%d mm in the model (the posture margin %d.%d): "
             "the engine's way back from %s keeps %d.%d, played that way",
             kSkills[want_].name, kRowNames[last_], was / 10, was % 10, keep / 10, keep % 10, kRowNames[last_ - 1],
             way / 10, way % 10);
      }
      n_--;  // the row left out
      last_--;
      trimmed_++;
      continue;
    }
    if (step_ == Step::In) {
      if (ps == PlanState::Ready) {  // the posture move's way to the first row, then the row (a tick: it is there)
        const tricks::Trick& t = posture_.trick();
        for (int i = 0; i < t.n_frames && n_ < tricks::kMaxFrames - 1; i++) {
          Joints j;
          for (int k = 0; k < kJoints; k++) j.a[k] = (real)t.frames[i].ang[k];
          add("in", j, t.frames[i].dur, t.frames[i].hold, t.frames[i].flags);
        }
      }
      // no way within the posture margin: the straight line, the original's own move to its first row
      row0_ = n_;
      bool in_made = n_ > 0;
      reach_cuts_ = 0;
      reach_worst_ = 0;
      reach_joint_ = -1;
      for (int r = 0; r < c_.rows; r++) {
        if (n_ >= tricks::kMaxFrames - 1) return fail("too many frames");
        uint8_t dur = c_.dur[r];
        if (r == 0 && in_made) dur = c_.loop_start == 0 && c_.repeats > 1 ? c_.dur[0] : 1;
        Joints j = c_.pose[r];
        for (int k = 3; k < kJoints; k++) {  // the legs: each as far as its servo goes
          real reach = applied(m, kServos, k, j.a[k]);
          real cut = m_fabs(reach - j.a[k]);
          if (cut > kTravelSlackDeg) {
            reach_cuts_++;
            if (cut > reach_worst_) {
              reach_worst_ = cut;
              reach_joint_ = k;
            }
            j.a[k] = reach;
          }
        }
        if (n_ > 0) {  // as made (the way in's end, the legs cut to their reach): no quicker than the slew
          real most = 0;
          for (int k = 0; k < kJoints; k++) most = m_max(most, m_fabs(j.a[k] - poses_[n_ - 1].a[k]));
          int slew = slew_ticks(most, c_.ease[r] == tricks::kCosine);
          if (dur < slew) dur = (uint8_t)(slew > 255 ? 255 : slew);
        }
        add(kRowNames[r], j, dur, c_.hold[r], c_.ease[r]);
      }
      if (reach_cuts_ > 0 && log_ != nullptr && !(reach_logged_ >> want_ & 1u)) {
        reach_logged_ |= 1u << want_;
        logf(*log_, LogLevel::Info,
             "skill %s: %d angle%s of its rows past what the joint reaches, clamped there (the most: canonical joint "
             "%d, %d tenths of a degree)",
             kSkills[want_].name, reach_cuts_, reach_cuts_ == 1 ? "" : "s", reach_joint_,
             round_i(reach_worst_ * 10));
      }
      row_end_ = n_;
      last_ = c_.rows - 1;
      trimmed_ = 0;
      trim_traced_ = trim_asked_ = false;
      step_ = Step::Trim;
      continue;
    }
    // Step::Out: back to the posture
    back_planned_ = ps == PlanState::Ready;
    if (ps == PlanState::Ready) {
      const tricks::Trick& t = posture_.trick();
      if (n_ + t.n_frames > tricks::kMaxFrames) return fail("too many frames");
      for (int i = 0; i < t.n_frames; i++) {
        Joints j;
        for (int k = 0; k < kJoints; k++) j.a[k] = (real)t.frames[i].ang[k];
        add("back", j, t.frames[i].dur, t.frames[i].hold, t.frames[i].flags);
      }
    } else {  // the straight line at the posture pace
      if (n_ >= tricks::kMaxFrames) return fail("too many frames");
      real span = leg_distance(poses_[n_ - 1], base_);
      for (int k = 0; k < 3; k++) span = m_max(span, m_fabs(poses_[n_ - 1].a[k] - base_.a[k]));
      real ticks = m_max((real)kStageMinTicks, span / kRateDegPerTick);
      add("back", base_, (uint8_t)clamp((real)round_i(ticks), 1, 255), (uint8_t)kEndHoldTicks, tricks::kCosine);
    }
    path_.begin(base_, poses_, n_);
    step_ = Step::Path;
  }
}

void Skills::go_out(const BodyModel& m) {
  row_end_ = n_;
  step_ = Step::Out;
  posture_.ask_to(m, c_.pose[last_], base_, pg_);
}

// The landings, a frame at a time (the moves traced in the model as the way back's are): a stop while row
// frame f plays goes on from the last row (the planned way back's start) when the straight move from f
// there keeps more margin than the straight line from f to the posture (the player's stop without a
// landing); from the last row on the way back goes on. And the way back's margin: the planned way's, or,
// where none kept the posture margin, its straight line's, traced.
bool Skills::land_step(const BodyModel& m, const Budget& b) {
  int last = row_end_ - 1;
  while (lf_ < n_) {
    int f = lf_;
    if (f < row0_ || f >= last) {
      land_[f] = f < row0_ ? tricks::kNoLanding : (uint8_t)f;
      lf_++;
      continue;
    }
    int same = -1;  // a row played before at the same pose (a loop written out): its answer
    for (int g = row0_; g < f && same < 0; g++) {
      bool eq = true;
      for (int k = 0; k < kJoints && eq; k++) eq = poses_[g].a[k] == poses_[f].a[k];
      if (eq) same = g;
    }
    if (same >= 0) {
      land_[f] = land_[same];
      lmargin_[f] = lmargin_[same];
      lf_++;
      continue;
    }
    if (!ltraced_) {
      trace_.begin(poses_[f], lphase_ == 0 ? poses_[last] : base_, &path_.end(f));
      ltraced_ = true;
    }
    if (!trace_.step(m, b)) return false;
    ltraced_ = false;
    if (lphase_ == 0) {
      lm_to_row_ = trace_.margin();
      if (lm_to_row_ < kPostureMarginMm) {  // (keeping the posture margin there, the straight line need not be seen)
        lphase_ = 1;
        continue;
      }
      lm_straight_ = -1e9f;
    } else {
      lm_straight_ = trace_.margin();
    }
    lphase_ = 0;
    bool to_row = lm_to_row_ > lm_straight_;
    land_[f] = to_row ? (uint8_t)last : tricks::kNoLanding;
    lmargin_[f] = to_row ? lm_to_row_ : lm_straight_;
    lf_++;
  }
  for (int f = row0_; f < last; f++) stop_margin_ = m_min(stop_margin_, lmargin_[f]);
  if (back_planned_) {
    back_margin_ = posture_.margin();
    return true;
  }
  // no planned way back: the straight line from the last row (the trick's "back" frame)
  if (!ltraced_) {
    trace_.begin(poses_[last], base_, &path_.end(last));
    ltraced_ = true;
  }
  if (!trace_.step(m, b)) return false;
  ltraced_ = false;
  back_margin_ = trace_.margin();
  return true;
}

void Skills::watch(tricks::Trick* t, const Screen& s) {
  // no band of its own: the player watches its pitch and roll paths (track_a16, track_roll_a16) with the
  // watch's band (tricks/model.h kWatchBandA16, plus the predictor's widening), OFF BALANCE after kWatchOver
  // readings, and stops it (tricks/player.h)
  t->track_band_a16 = 0;
  t->roll_max_a16 = (int16_t)round_i((s.roll_most + kWatchRollDeg) * 16);
}

void Skills::finish(const BodyModel& m) {
  Screen s;
  uint32_t ticks = 0;
  for (int i = 0; i < n_; i++) ticks += (uint32_t)frames_[i].dur + frames_[i].hold;
  fill_screen(&s, path_, home_, ticks);
  s.back_margin = back_margin_;
  s.stop_margin = stop_margin_;
  judge(&s, m);
  if (log_ != nullptr && back_margin_ < kPostureMarginMm && !(thin_logged_ >> want_ & 1u)) {
    thin_logged_ |= 1u << want_;
    int mm = (int)round_i(m_max(back_margin_, 0) * 10), keep = (int)round_i(kPostureMarginMm * 10);
    logf(*log_, LogLevel::Info,
         "skill %s: its way back to %s keeps %d.%d mm in the model, less than a posture move keeps (%d.%d): no planned "
         "way does; the straight line, as the original",
         kSkills[want_].name, posture_word(home_), mm / 10, mm % 10, keep / 10, keep % 10);
  }
  // the place it goes: not the one the player plays; else not the one made last (kept for the same again)
  int w = &made_[cur_].trick == keep_ ? 1 - cur_ : &made_[1 - cur_].trick == keep_ ? cur_ : 1 - cur_;
  Made& o = made_[w];
  o.skill = -1;
  for (int i = 0; i < n_; i++) {
    o.frames[i] = frames_[i];
    o.land[i] = land_[i];
    const Rest& r = path_.end(i);
    o.track[i] = (int16_t)clamp((real)round_i(-telemetry_pitch(m, r) * 16), -32000, 32000);
    o.track_roll[i] = (int16_t)clamp((real)round_i(telemetry_roll(m, r) * 16), -32000, 32000);
  }
  for (int i = 0; i < n_; i++) o.names[i] = label_[i];
  tricks::Trick t = {};
  t.name = kSkills[want_].name;
  t.design = tricks::move_design(t.name);
  t.legacy = kSkills[want_].token;
  t.n_frames = (uint8_t)n_;
  t.loop_start = c_.repeats > 1 ? (uint8_t)(c_.loop_start + row0_) : 0;
  t.loop_end = c_.repeats > 1 ? (uint8_t)(c_.loop_end + row0_) : 0;
  t.repeats = c_.repeats > 1 ? c_.repeats : 0;
  t.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) t.joint_mask = (uint16_t)(t.joint_mask | (1u << tricks::kCanonical[k]));
  t.flags = tricks::kTrickLoadWarn;  // past what a servo holds: played with a warning
  t.end_posture = home_;
  t.exp_roll = (int8_t)clamp((real)round_i((real)o.track_roll[n_ - 1] / 16), -127, 127);
  t.exp_pitch = (int8_t)clamp((real)round_i((real)-o.track[n_ - 1] / 16), -127, 127);
  t.frames = o.frames;
  t.stop_ticks = (uint8_t)kStopTicks;
  t.track_a16 = o.track;
  t.track_roll_a16 = o.track_roll;
  t.frame_names = o.names;
  t.watch_from = 0;
  t.watch_until = 0;
  t.land_to = o.land;
  watch(&t, s);
  const char* p = tricks::trick_problem(t);
  if (p != nullptr) {
    fail(p);
    return;
  }
  o.trick = t;
  o.skill = want_;
  o.at = want_at_;
  o.screen = s;
  cur_ = w;
  screens_[want_] = s;  // the prediction as made is the skill's screen from now on
  if (use_ != Use::Laptop && s.risky) {
    format(why_buf_, sizeof why_buf_, "risky by the model (%s): only from the laptop", s.why);
    fail(why_buf_);
    return;
  }
  state_ = PlanState::Ready;
}

bool Skills::build(const BodyModel& m, const char* name, Use use, uint8_t at) {
  if (ask(m, name, use, at) == PlanState::Planning) plan(m, kAllSteps);
  return state_ == PlanState::Ready;
}

}  // namespace engine
}  // namespace kilo
