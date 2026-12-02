#include "engine/posture.h"
#include "util/fmt.h"

namespace kilo {
namespace engine {

using planner::clamp;
using planner::m_fabs;
using planner::m_max;
using planner::m_min;
using planner::round_i;

namespace {

// The four leg groups (canonical joints); the head and tail go with the first stage.
constexpr int kGroups = 4;
const int kGroup[kGroups][2] = {{3, 4}, {7, 8}, {5, 6}, {9, 10}};
const char* const kGroupName[kGroups] = {"front shoulders", "front knees", "hind shoulders", "hind knees"};
// A way to stage a move: each group's stage 0..kWayStages-1, as the code sum of stage(g) x 3^g (0: all at
// once). Only codes whose used stages are 0, 1, .. in order count (the others are the same ways again).
constexpr int kWayStages = 3;
constexpr int kWays = 81;
// Kilo's servos as he is since 2026-11-19: the right hind shoulder re-seated (what the recordings of SIT
// since then show: level, where the EEPROM's zero would roll him 5 degrees onto his right hind foot).
constexpr Servos kServos = Servos::Reseated;
// The postures a way may go through, in the order they are tried.
const uint8_t kVia[3] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};

int stage_of(int code, int g) {
  for (int i = 0; i < g; i++) code /= 3;
  return code % 3;
}

// A code whose stages are 0, or 0 and 1, or 0, 1 and 2 (none skipped).
bool canonical(int code) {
  unsigned used = 0;
  for (int g = 0; g < kGroups; g++) used |= 1u << stage_of(code, g);
  return used == 1u || used == 3u || used == 7u;
}

bool same(const Joints& a, const Joints& b) {
  for (int k = 0; k < kJoints; k++)
    if (a.a[k] != b.a[k]) return false;
  return true;
}

// The joints after each stage of moving from a to b staged as `way`.
int stages(const Joints& a, const Joints& b, int way, Joints* out) {
  Joints cur = a;
  for (int k = 0; k < 3; k++) cur.a[k] = b.a[k];
  int n = 0;
  for (int st = 0; st < kWayStages; st++) {
    bool any = false;
    for (int g = 0; g < kGroups; g++)
      if (stage_of(way, g) == st) {
        any = true;
        for (int i = 0; i < 2; i++) cur.a[kGroup[g][i]] = b.a[kGroup[g][i]];
      }
    if (any) out[n++] = cur;
  }
  return n;
}

int span_ticks(const Joints& a, const Joints& b, real tempo, real rate) {
  real span = 0;
  for (int k = 0; k < kJoints; k++) span = m_max(span, m_fabs(b.a[k] - a.a[k]));
  real t = m_max((real)kStageMinTicks, span / m_max(rate, (real)0.5));
  int n = round_i(t / tempo);
  return n < 1 ? 1 : n > 255 ? 255 : n;
}

void way_text(int way, char* buf, size_t n) {
  if (way == 0) {
    format(buf, n, "all at once");
    return;
  }
  size_t at = 0;
  buf[0] = 0;
  for (int st = 0; st < kWayStages; st++) {
    bool first = true;
    for (int g = 0; g < kGroups; g++)
      if (stage_of(way, g) == st && at + 1 < n) {
        at += format(buf + at, n - at, "%s%s", first ? (at ? ", then " : "") : "+", kGroupName[g]);
        first = false;
      }
  }
}

}  // namespace

const char* posture_word(uint8_t posture) {
  return posture == KILO_POSTURE_SIT ? "sit" : posture == KILO_POSTURE_REST ? "rest"
                                           : posture == KILO_POSTURE_STAND ? "stand" : "?";
}

namespace {
struct PostureRow {
  int8_t ang[kJoints];
  int16_t roll, pitch;  // a16
};
const PostureRow kPostureRows[KILO_POSTURE_ROWS] = KILO_POSTURE_TABLE_INIT;
int posture_row(uint8_t posture) {
  switch (posture) {
    case KILO_POSTURE_REST:
      return KILO_POSTURE_ROW_REST;
    case KILO_POSTURE_SIT:
      return KILO_POSTURE_ROW_SIT;
    case KILO_POSTURE_STAND:
      return KILO_POSTURE_ROW_STAND;
    case KILO_POSTURE_CALIB:
    case KILO_POSTURE_ZERO:
      return KILO_POSTURE_ROW_CALIB;
    default:
      return -1;
  }
}
}  // namespace

bool posture_joints(uint8_t posture, Joints* j) {
  int r = posture_row(posture);
  if (r < 0) return false;
  for (int k = 0; k < kJoints; k++) j->a[k] = (real)kPostureRows[r].ang[k];
  return true;
}

bool posture_attitude(uint8_t posture, real* pitch, real* roll) {
  if (posture == KILO_POSTURE_STANCE) {
    *pitch = (real)KILO_POSTURE_STANCE_PITCH_A16 / 16;
    *roll = (real)KILO_POSTURE_STANCE_ROLL_A16 / 16;
    return true;
  }
  int r = posture_row(posture);
  if (r < 0) return false;
  *pitch = (real)kPostureRows[r].pitch / 16;
  *roll = (real)kPostureRows[r].roll / 16;
  return true;
}

bool posture_frame(uint8_t posture, int dur, tricks::Keyframe* f) {
  int r = posture_row(posture);
  if (r < 0) return false;
  *f = {};
  f->dur = (uint8_t)(dur < 1 ? 1 : dur > 255 ? 255 : dur);
  f->hold = 0;
  f->flags = tricks::kCosine;
  for (int k = 0; k < kJoints; k++) f->ang[k] = kPostureRows[r].ang[k];
  return true;
}

// ---- Trace: a way through the rest finder, a sample at a time --------------------------------

void Trace::begin(const Joints& from, const Joints* at, int n, real cut, uint32_t allowed) {
  from_ = from;
  prev_ = from;
  at_ = at;
  n_ = n;
  i_ = -1;
  k_ = ns_ = 0;
  al_ = Along();
  cut_ = cut;
  allowed_ = allowed;
  margin_ = 0;
  done_ = lost_ = false;
}

bool Trace::step(const BodyModel& m, const Budget& b) {
  while (!done_) {
    if (!b.left()) return false;
    if (i_ < 0) {
      cur_ = rest(m, kServos, from_);
      cur_.drop = 0;  // (he is there already: the topples from level that find his rest are not his)
      al_.add(cur_);
      i_ = 0;
    } else {
      if (ns_ == 0) ns_ = follow_samples(m, kServos, prev_, at_[i_]);
      follow_sample(m, kServos, prev_, at_[i_], ++k_, ns_, &cur_, &al_);
      if (k_ == ns_) {
        if (i_ == mark_) marked_ = cur_;
        prev_ = at_[i_++];
        k_ = ns_ = 0;
      }
    }
    if ((al_.contacts & ~allowed_) != 0 || al_.drop > kDropMaxMm) {
      margin_ = -1e9f;
      done_ = true;
    } else if (al_.margin < cut_) {
      margin_ = al_.margin;
      lost_ = done_ = true;
    } else if (i_ >= n_) {
      margin_ = al_.margin;
      done_ = true;
    }
  }
  return true;
}

// ---- WaySearch: the best way, a slice at a time ------------------------------------------------
//
// Straight there: every staging (canonical code) followed through the rest finder; the one whose least margin
// is largest, each stage it adds keeping kTieMm more, is the best (all at once, code 0, is followed first and
// in full: its margin is the body's own way's). When it does not keep kPostureMarginMm, each other posture is
// tried as a way through (the best straight to it, then the best straight on from it, followed as one), and
// taken when it keeps kTieMm more. A candidate is dropped as soon as its margin so far is below what it would
// need to win: the same choice as following every one to its end.

bool WaySearch::is_for(const Joints& from, const Joints& to) const {
  return job_ != Job::Idle && same(from, from_) && same(to, to_);
}

void WaySearch::begin(const Joints& from, uint8_t to_posture, const Joints& to) {
  from_ = from;
  to_ = to;
  to_posture_ = to_posture;
  steps_ = 0;
  via_ = 0;
  vi_ = 0;
  job_ = Job::Direct;
  seg_begin(from, to);
}

void WaySearch::seg_begin(const Joints& a, const Joints& b) {
  seg_a_ = a;
  seg_b_ = b;
  w_ = 0;
  judging_ = false;
  seg_best_ = Plan();
  seg_score_ = -1e18f;
  seg_direct_ = 0;
}

bool WaySearch::seg_run(const BodyModel& m, const Budget& b) {
  for (;;) {
    if (!judging_) {
      while (w_ < kWays && !canonical(w_)) w_++;
      if (w_ >= kWays) return true;
      cand_ = Plan();
      cand_.n = stages(seg_a_, seg_b_, w_, cand_.at);
      cand_.way[0] = (uint8_t)w_;
      // to win, its margin less kTieMm a stage past the first must beat the best so far
      real cut = w_ == 0 ? (real)-1e18f : seg_score_ + kTieMm * (real)(cand_.n - 1);
      trace_.begin(seg_a_, cand_.at, cand_.n, cut);
      judging_ = true;
    }
    if (!trace_.step(m, b)) return false;
    judging_ = false;
    if (!trace_.lost()) {
      cand_.margin = trace_.margin();
      if (w_ == 0) seg_direct_ = cand_.margin;
      real score = cand_.margin - kTieMm * (real)(cand_.n - 1);
      if (score > seg_score_) {
        seg_best_ = cand_;
        seg_score_ = score;
      }
    }
    w_++;
  }
}

// The next posture to go through (none left: done).
void WaySearch::next_via() {
  for (; vi_ < 3; vi_++) {
    uint8_t v = kVia[vi_];
    if (v == to_posture_ || !posture_joints(v, &mid_)) continue;
    job_ = Job::Seg0;
    seg_begin(from_, mid_);
    return;
  }
  finish();
}

bool WaySearch::run(const BodyModel& m, const Budget& b) {
  uint32_t before = work().rest_steps;
  while (busy()) {
    if (job_ == Job::Whole) {
      if (!trace_.step(m, b)) break;
      if (!trace_.lost() && trace_.margin() > best_.margin + kTieMm) {
        best_ = whole_;
        best_.margin = trace_.margin();
        via_ = kVia[vi_];
      }
      vi_++;
      next_via();
      continue;
    }
    if (!seg_run(m, b)) break;
    switch (job_) {
      case Job::Direct:
        best_ = direct_best_ = seg_best_;
        way_.direct = seg_direct_;
        if (best_.margin >= kPostureMarginMm) {
          finish();
        } else {
          vi_ = 0;
          next_via();
        }
        break;
      case Job::Seg0:
        p0_ = seg_best_;
        job_ = Job::Seg1;
        if (same(mid_, from_)) {
          seg_best_ = direct_best_;  // on from where he is: the straight way, worked out already
          continue;
        }
        seg_begin(mid_, to_);
        break;
      case Job::Seg1: {
        const Plan& p1 = seg_best_;
        if (p0_.n + p1.n > kMaxStages) {
          vi_++;
          next_via();
          break;
        }
        whole_ = Plan();
        for (int i = 0; i < p0_.n; i++) whole_.at[whole_.n++] = p0_.at[i];
        for (int i = 0; i < p1.n; i++) whole_.at[whole_.n++] = p1.at[i];
        whole_.way[0] = p0_.way[0];
        whole_.way[1] = p1.way[0];
        // the whole way, the orientation carried through; it must keep kTieMm more than the best
        trace_.begin(from_, whole_.at, whole_.n, best_.margin + kTieMm);
        job_ = Job::Whole;
        break;
      }
      default:
        break;
    }
  }
  steps_ += work().rest_steps - before;
  return done();
}

void WaySearch::finish() {
  way_.n = best_.n;
  for (int i = 0; i < best_.n; i++) way_.at[i] = best_.at[i];
  way_.margin = best_.margin;
  way_.via = via_;
  char a[84], b[84];
  way_text(best_.way[0], a, sizeof a);
  if (via_ != 0) {
    way_text(best_.way[1], b, sizeof b);
    format(way_.text, sizeof way_.text, "%s; %s; %s", a, posture_word(via_), b);
  } else {
    format(way_.text, sizeof way_.text, "%s", a);
  }
  job_ = Job::Done;
}

// ---- PostureMove ------------------------------------------------------------------------------

const PostureWay* PostureMove::kept(const Joints& from, const Joints& to) {
  for (Kept& k : kept_)
    if (k.valid && same(k.from, from) && same(k.to, to)) {
      k.used = ++uses_;
      return &k.way;
    }
  return nullptr;
}

void PostureMove::keep(const WaySearch& s) {
  if (kept(s.from(), s.to()) != nullptr) return;
  Kept* slot = &kept_[0];
  for (Kept& k : kept_) {
    if (!k.valid) {
      slot = &k;
      break;
    }
    if (k.used < slot->used) slot = &k;
  }
  slot->from = s.from();
  slot->to = s.to();
  slot->way = s.way();
  slot->used = ++uses_;
  slot->valid = true;
}

PlanState PostureMove::start(const BodyModel& m, const Joints& from, uint8_t to_posture, const Joints& to,
                             const PostureGoal& g) {
  why_ = nullptr;
  from_ = from;
  to_ = to;
  to_posture_ = to_posture;
  goal_ = g;
  plan_steps_ = 0;
  if (kept(from, to) != nullptr) return ready(m);
  if (!search_.is_for(from, to)) search_.begin(from, to_posture, to);  // (warm() may be on it already)
  state_ = PlanState::Planning;
  return state_;
}

PlanState PostureMove::ready(const BodyModel& m) {
  way_ = *kept(from_, to_);
  state_ = timed(m, from_, to_, goal_) ? PlanState::Ready : PlanState::Failed;
  return state_;
}

PlanState PostureMove::ask(const BodyModel& m, const Joints& from, const PostureGoal& g) {
  Joints to;
  if (!posture_joints(g.posture, &to)) {
    why_ = "not a posture to move to";
    return state_ = PlanState::Failed;
  }
  return start(m, from, g.posture, to, g);
}

PlanState PostureMove::ask_from(const BodyModel& m, uint8_t from, const PostureGoal& g) {
  Joints fj;
  if (!posture_joints(from, &fj)) {
    why_ = "not a posture to move from";
    return state_ = PlanState::Failed;
  }
  return ask(m, fj, g);
}

PlanState PostureMove::ask_to(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g) {
  return start(m, from, g.posture, to, g);
}

PlanState PostureMove::plan(const BodyModel& m, uint32_t steps) {
  if (state_ != PlanState::Planning) return state_;
  Budget b(steps);
  uint32_t before = search_.steps();
  bool done = search_.run(m, b);
  plan_steps_ += search_.steps() - before;
  if (!done) return state_;
  keep(search_);
  return ready(m);
}

bool PostureMove::warm(const BodyModel& m, uint32_t steps) {
  if (state_ == PlanState::Planning) return false;  // the search is the move asked for's
  // the likeliest first: up from where he wakes, down again, sitting and back, lying from sitting and back
  static const uint8_t kPairs[6][2] = {{KILO_POSTURE_REST, KILO_POSTURE_STAND}, {KILO_POSTURE_STAND, KILO_POSTURE_REST},
                                       {KILO_POSTURE_STAND, KILO_POSTURE_SIT},  {KILO_POSTURE_SIT, KILO_POSTURE_STAND},
                                       {KILO_POSTURE_SIT, KILO_POSTURE_REST},   {KILO_POSTURE_REST, KILO_POSTURE_SIT}};
  Budget b(steps);
  for (const auto& p : kPairs) {
    Joints from, to;
    posture_joints(p[0], &from);
    posture_joints(p[1], &to);
    bool have = false;
    for (const Kept& k : kept_) have = have || (k.valid && same(k.from, from) && same(k.to, to));
    if (have) continue;
    if (!search_.is_for(from, to) || search_.done()) search_.begin(from, p[1], to);
    if (!search_.run(m, b)) return false;
    keep(search_);
  }
  return true;
}

bool PostureMove::build(const BodyModel& m, const Joints& from, const PostureGoal& g) {
  return ask(m, from, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

bool PostureMove::build_from(const BodyModel& m, uint8_t from, const PostureGoal& g) {
  return ask_from(m, from, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

bool PostureMove::build_to(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g) {
  return ask_to(m, from, to, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

// The trick of way_ from `from` at the goal's tempo: each stage along the cosine ease, kStageHoldTicks
// apart, the last held kEndHoldTicks.
bool PostureMove::timed(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g) {
  if (way_.margin < kPostureMarginMm || way_.n == 0) {
    why_ = "no way there keeps the weight inside what carries him";
    return false;
  }
  real tempo = clamp(g.tempo, kPostureTempoMin, kPostureTempoMax);
  Joints prev = from;
  for (int i = 0; i < way_.n; i++) {
    tricks::Keyframe& f = frames_[i];
    f.dur = (uint8_t)span_ticks(prev, way_.at[i], tempo, g.rate);
    int hold = i == way_.n - 1 ? kEndHoldTicks : kStageHoldTicks;
    f.hold = (uint8_t)m_max((real)1, (real)round_i((real)hold / tempo));
    f.flags = tricks::kCosine;
    for (int k = 0; k < kJoints; k++) f.ang[k] = (int8_t)clamp((real)round_i(way_.at[i].a[k]), -127, 127);
    prev = way_.at[i];
  }
  Rest end = rest(m, kServos, to);
  trick_ = {};
  trick_.name = g.posture == KILO_POSTURE_SIT ? "be_sitting" : g.posture == KILO_POSTURE_REST ? "be_resting"
                                                                                               : "be_standing";
  trick_.legacy = "";
  trick_.n_frames = (uint8_t)way_.n;
  trick_.loop_start = 0;
  trick_.loop_end = 0;
  trick_.repeats = 0;
  trick_.joint_mask = 0;
  for (int k = 0; k < kJoints; k++) trick_.joint_mask = (uint16_t)(trick_.joint_mask | (1u << tricks::kCanonical[k]));
  trick_.flags = 0;
  trick_.end_posture = g.posture;
  trick_.exp_roll = (int8_t)clamp((real)round_i(telemetry_roll(m, end)), -127, 127);
  trick_.exp_pitch = (int8_t)clamp((real)round_i(telemetry_pitch(m, end)), -127, 127);
  trick_.frames = frames_;
  trick_.stop_ticks = kStopTicks;
  trick_.guards = nullptr;
  trick_.n_guards = 0;
  trick_.roll_max_a16 = (int16_t)round_i(kRollMaxDeg * 16);
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    why_ = p;
    return false;
  }
  return true;
}

}  // namespace engine
}  // namespace kilo
