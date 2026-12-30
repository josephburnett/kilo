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
constexpr Servos kServos = Servos::Calibrated;
// The postures a way may go through, in the order they are tried.
const uint8_t kVia[kVias] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};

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

int span_ticks(const BodyModel& m, const Joints& a, const Joints& b, real tempo, real rate) {
  real span = 0;
  for (int k = 0; k < kJoints; k++) span = m_max(span, m_fabs(b.a[k] - a.a[k]));
  real t = m_max((real)m.change.stage_min_ticks, span / m_max(rate, (real)0.5));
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

// The trick of a way from `from` through at[0..n-1] at tempo and rate: each stage along the cosine ease,
// change.stage_hold_ticks apart, the last held change.end_hold_ticks; every joint, ending in `posture`, its attitude unset.
// What the player plays and what the predictor judges before the way is taken.
void way_trick(const BodyModel& m, const Joints& from, const Joints* at, int n, uint8_t posture, real tempo, real rate,
               tricks::Keyframe* frames, tricks::Trick* t) {
  Joints prev = from;
  for (int i = 0; i < n; i++) {
    tricks::Keyframe& f = frames[i];
    f.dur = (uint8_t)span_ticks(m, prev, at[i], tempo, rate);
    int hold = i == n - 1 ? m.change.end_hold_ticks : m.change.stage_hold_ticks;
    f.hold = (uint8_t)m_max((real)1, (real)round_i((real)hold / tempo));
    f.flags = tricks::kCosine;
    for (int k = 0; k < kJoints; k++) f.ang[k] = (int8_t)clamp((real)round_i(at[i].a[k]), -127, 127);
    prev = at[i];
  }
  *t = {};
  t->name = posture_move(posture);
  t->legacy = "";
  t->design = tricks::move_design(t->name);
  t->n_frames = (uint8_t)n;
  t->loop_start = 0;
  t->loop_end = 0;
  t->repeats = 0;
  t->joint_mask = 0;
  for (int k = 0; k < kJoints; k++) t->joint_mask = (uint16_t)(t->joint_mask | (1u << tricks::kCanonical[k]));
  t->flags = tricks::kTrickHeadFree;  // (the head is asked where it goes by itself: request/request.h head_rest)
  t->end_posture = posture;
  t->frames = frames;
  t->stop_ticks = m.change.stop_ticks;
}

}  // namespace

const char* posture_move(uint8_t posture) {
  switch (posture) {
    case KILO_POSTURE_STAND: return "be_standing";
    case KILO_POSTURE_SIT: return "be_sitting";
    case KILO_POSTURE_REST: return "be_resting";
    default: return nullptr;
  }
}

const char* posture_word(uint8_t posture) {
  return posture == KILO_POSTURE_SIT ? "sit" : posture == KILO_POSTURE_REST ? "rest"
                                           : posture == KILO_POSTURE_STAND ? "stand" : "?";
}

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

bool posture_moment(uint8_t posture, state::Moment* m) {
  Joints j;
  real pitch = 0, roll = 0;
  if (!posture_joints(posture == KILO_POSTURE_STANCE ? (uint8_t)KILO_POSTURE_STAND : posture, &j) ||
      !posture_attitude(posture, &pitch, &roll))
    return false;
  *m = state::Moment();
  set_joints(j, m);
  m->at[state::kPitch] = (int16_t)round_i(pitch * 16);
  m->at[state::kRoll] = (int16_t)round_i(roll * 16);
  m->support = (uint8_t)kFeet;
  return true;
}

uint8_t posture_of(const state::Moment& m) {
  uint8_t best = KILO_POSTURE_STAND;
  int least = INT32_MAX;
  static const uint8_t kOf[] = {KILO_POSTURE_STAND, KILO_POSTURE_SIT, KILO_POSTURE_REST};
  for (const uint8_t p : kOf) {
    state::Moment in;
    if (!posture_moment(p, &in)) continue;
    int off = 0;
    for (int k = 3; k < kJoints; k++) off += in.joint[k] > m.joint[k] ? in.joint[k] - m.joint[k] : m.joint[k] - in.joint[k];
    if (off < least) least = off, best = p;
  }
  return best;
}

bool same(const Start& a, const Start& b) {
  return a.posture == b.posture && a.known == b.known && same(a.joints(), b.joints());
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

bool board_change(const BodyModel& m, uint8_t posture, int ticks, tricks::Keyframe* f, tricks::Trick* t) {
  if (ticks <= 0) ticks = m.xfade_ticks;
  if (posture == KILO_POSTURE_STANCE) {
    const Joints j = stance_joints(m, m.stance_height(m.stance_h_256));
    posture_frame(KILO_POSTURE_STAND, ticks, f);
    for (int k = 3; k < kJoints; k++) f->ang[k] = (int8_t)round_i(j.a[k]);
  } else if (!posture_frame(posture, ticks, f)) {
    return false;
  }
  *t = {};
  t->name = tricks::kBoardChange;
  t->legacy = "";
  t->n_frames = 1;
  t->frames = f;
  t->end_posture = posture;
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
    if ((al_.contacts & ~allowed_) != 0 || al_.drop > m.change.drop_max_mm) {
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
// is largest, each stage it adds keeping change.tie_mm more, is the best (all at once, code 0, is followed first and
// in full: its margin is the body's own way's). When it does not keep change.margin_mm, each other posture is
// tried as a way through (the best straight to it, then the best straight on from it, followed as one), and
// taken when it keeps change.tie_mm more. A candidate is dropped as soon as its margin so far is below what it would
// need to win: the same choice as following every one to its end.
//
// The best way that keeps change.margin_mm is then judged by the predictor. Tipped, it is set aside (its
// staging, or the posture it goes through) and the search runs again from what it knows: each staging's
// margin, exact or a bound (a dropped one is followed again only if its bound could now win), and each
// posture's stagings to it and on from it. So the next best costs the ways through and its judging, not a
// whole search. The first best that does not keep change.margin_mm is judged too, and ends the search: it, or one set
// aside before it, is the least bad.

bool WaySearch::is_for(const Joints& from, const Joints& to) const {
  return job_ != Job::Idle && same(from, from_) && same(to, to_);
}

void WaySearch::begin(const Joints& from, uint8_t to_posture, const Joints& to) {
  from_ = from;
  to_ = to;
  to_posture_ = to_posture;
  steps_ = 0;
  for (int w = 0; w < kWays; w++) {
    tried_kind_[w] = kUnknown;
    out_[w] = false;
  }
  for (int v = 0; v < kVias; v++) via_known_[v] = via_out_[v] = false;
  way_ = PostureWay();
  least_is_ = kFine;
  search();
}

void WaySearch::search() {
  best_ = Plan();
  via_ = 0;
  best_vi_ = 0;
  vi_ = 0;
  job_ = Job::Direct;
  seg_begin(from_, to_);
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
  const bool direct = job_ == Job::Direct;  // (only straight there are ways set aside and margins kept)
  for (;;) {
    if (!judging_) {
      while (w_ < kWays && !canonical(w_)) w_++;
      if (w_ >= kWays) return true;
      cand_ = Plan();
      cand_.n = stages(seg_a_, seg_b_, w_, cand_.at);
      cand_.way[0] = (uint8_t)w_;
      // to win, its margin less change.tie_mm a stage past the first must beat the best so far
      real cut = w_ == 0 ? (real)-1e18 : seg_score_ + m.change.tie_mm * (real)(cand_.n - 1);
      if (direct && tried_kind_[w_] != kUnknown) {
        bool known = tried_kind_[w_] == kExact;
        if (known && w_ == 0) seg_direct_ = tried_[0];
        if (out_[w_] || (!known && tried_[w_] < cut)) {  // set aside, or it cannot win: dropped as it was
          w_++;
          continue;
        }
        if (known) {
          cand_.margin = tried_[w_];
          real score = cand_.margin - m.change.tie_mm * (real)(cand_.n - 1);
          if (score > seg_score_) {
            seg_best_ = cand_;
            seg_score_ = score;
          }
          w_++;
          continue;
        }
      }
      trace_.begin(seg_a_, cand_.at, cand_.n, cut);
      judging_ = true;
    }
    if (!trace_.step(m, b)) return false;
    judging_ = false;
    if (direct) {
      tried_[w_] = trace_.margin();
      tried_kind_[w_] = trace_.lost() ? kAtMost : kExact;
    }
    if (!trace_.lost()) {
      cand_.margin = trace_.margin();
      if (w_ == 0) seg_direct_ = cand_.margin;
      real score = cand_.margin - m.change.tie_mm * (real)(cand_.n - 1);
      if (score > seg_score_) {
        seg_best_ = cand_;
        seg_score_ = score;
      }
    }
    w_++;
  }
}

// The next posture to go through (none left: the best is judged, or there is none).
void WaySearch::next_via(const BodyModel& m) {
  for (; vi_ < kVias; vi_++) {
    uint8_t v = kVia[vi_];
    if (v == to_posture_ || via_out_[vi_] || !posture_joints(v, &mid_)) continue;
    if (via_known_[vi_]) {
      p0_ = via_p0_[vi_];
      whole_begin(m, via_p1_[vi_]);
      return;
    }
    job_ = Job::Seg0;
    seg_begin(from_, mid_);
    return;
  }
  finish(m);
}

// The way through mid_: p0_ to it, then p1 on from it, followed as one (the orientation carried through); it
// must keep change.tie_mm more than the best.
void WaySearch::whole_begin(const BodyModel& m, const Plan& p1) {
  if (p0_.n + p1.n > kMaxStages || p1.n == 0) {  // (none on from it is left)
    vi_++;
    next_via(m);
    return;
  }
  whole_ = Plan();
  for (int i = 0; i < p0_.n; i++) whole_.at[whole_.n++] = p0_.at[i];
  for (int i = 0; i < p1.n; i++) whole_.at[whole_.n++] = p1.at[i];
  whole_.way[0] = p0_.way[0];
  whole_.way[1] = p1.way[0];
  trace_.begin(from_, whole_.at, whole_.n, best_.margin + m.change.tie_mm);
  job_ = Job::Whole;
}

bool WaySearch::run(const BodyModel& m, const Budget& b) {
  uint32_t before = work().rest_steps;
  while (busy()) {
    if (job_ == Job::Judge) {
      if (!judge_asked_) {
        way_trick(m, from_, best_.at, best_.n, to_posture_, 1, m.change.rate_deg_per_tick, judge_frames_, &judge_trick_);
        state::Moment start;
        set_joints(from_, &start);
        judge_.ask(m, judge_trick_, false, &start, true, uncertain_mm_);
        judge_asked_ = true;
      }
      if (judge_.plan(b.remaining()) == PlanState::Planning) break;
      judged(m, judge_.state() == PlanState::Ready ? &judge_.result() : nullptr);
      continue;
    }
    if (job_ == Job::Whole) {
      if (!trace_.step(m, b)) break;
      if (!trace_.lost() && trace_.margin() > best_.margin + m.change.tie_mm) {
        best_ = whole_;
        best_.margin = trace_.margin();
        via_ = kVia[vi_];
        best_vi_ = vi_;
      }
      vi_++;
      next_via(m);
      continue;
    }
    if (!seg_run(m, b)) break;
    switch (job_) {
      case Job::Direct:
        best_ = direct_best_ = seg_best_;
        way_.direct = seg_direct_;
        if (best_.margin >= m.change.margin_mm) {
          finish(m);
        } else {
          vi_ = 0;
          next_via(m);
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
      case Job::Seg1:
        if (!same(mid_, from_)) {  // (from where he is, on is the straight way, which a set-aside changes)
          via_p0_[vi_] = p0_;
          via_p1_[vi_] = seg_best_;
          via_known_[vi_] = true;
        }
        whole_begin(m, seg_best_);
        break;
      default:
        break;
    }
  }
  steps_ += work().rest_steps - before;
  return done();
}

void WaySearch::take(const Plan& p, uint8_t via) {
  way_.n = p.n;
  for (int i = 0; i < p.n; i++) way_.at[i] = p.at[i];
  way_.margin = p.margin;
  way_.via = via;
  char a[84], b[84];
  way_text(p.way[0], a, sizeof a);
  if (via != 0) {
    way_text(p.way[1], b, sizeof b);
    format(way_.text, sizeof way_.text, "%s; %s; %s", a, posture_word(via), b);
  } else {
    format(way_.text, sizeof way_.text, "%s", a);
  }
  job_ = Job::Done;
}

void WaySearch::finish(const BodyModel& /*m*/) {
  if (best_.n == 0) {  // every one was set aside
    way_.least_bad = true;
    return take(least_, least_via_);
  }
  job_ = Job::Judge;  // the predictor's verdict before it is taken
  judge_asked_ = false;
}

void WaySearch::judged(const BodyModel& m, const Prediction* p) {
  const bool tips = p != nullptr && p->tips;  // (no prediction to be had: the player decides, as for any trick)
  const bool inside = best_.margin >= m.change.margin_mm;
  if (inside && !tips) return take(best_, via_);
  const uint8_t is = !tips ? kNear : p->tip.model != KILO_COM_SHIFT_NONE ? kTipsOff : kTips;
  if (least_is_ == kFine || is < least_is_) least_ = best_, least_via_ = via_, least_is_ = is;  // (they come the furthest inside first)
  if (tips) {
    if (way_.refused == 0) way_.tip = p->tip;
    way_.refused++;
  }
  if (!inside) {  // no other keeps more
    way_.least_bad = true;
    return take(least_, least_via_);
  }
  if (via_ == 0) out_[best_.way[0]] = true;
  else via_out_[best_vi_] = true;
  search();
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

PlanState PostureMove::ask_from(const BodyModel& m, const Start& from, const PostureGoal& g) {
  if (!from.known) {
    why_ = "not a posture to move from";
    return state_ = PlanState::Failed;
  }
  return ask(m, from.joints(), g);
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

namespace {
// Made ahead, the likeliest first: up from where he wakes, down again, sitting and back, lying from sitting and back.
constexpr uint8_t kPairs[6][2] = {{KILO_POSTURE_REST, KILO_POSTURE_STAND}, {KILO_POSTURE_STAND, KILO_POSTURE_REST},
                                  {KILO_POSTURE_STAND, KILO_POSTURE_SIT},  {KILO_POSTURE_SIT, KILO_POSTURE_STAND},
                                  {KILO_POSTURE_SIT, KILO_POSTURE_REST},   {KILO_POSTURE_REST, KILO_POSTURE_SIT}};
}  // namespace

bool PostureMove::has(const Joints& from, const Joints& to) const {
  for (const Kept& k : kept_)
    if (k.valid && same(k.from, from) && same(k.to, to)) return true;
  return false;
}

bool PostureMove::warmed() const {
  for (const auto& p : kPairs) {
    Joints from, to;
    posture_joints(p[0], &from);
    posture_joints(p[1], &to);
    if (!has(from, to)) return false;
  }
  return true;
}

bool PostureMove::warm(const BodyModel& m, uint32_t steps) {
  if (state_ == PlanState::Planning) return false;  // the search is the move asked for's
  Budget b(steps);
  for (const auto& p : kPairs) {
    Joints from, to;
    posture_joints(p[0], &from);
    posture_joints(p[1], &to);
    if (has(from, to)) continue;
    if (!search_.is_for(from, to) || search_.done()) search_.begin(from, p[1], to);
    if (!search_.run(m, b)) return false;
    keep(search_);
  }
  return true;
}

bool PostureMove::build(const BodyModel& m, const Joints& from, const PostureGoal& g) {
  return ask(m, from, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

bool PostureMove::build_from(const BodyModel& m, const Start& from, const PostureGoal& g) {
  return ask_from(m, from, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

bool PostureMove::build_to(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g) {
  return ask_to(m, from, to, g) == PlanState::Ready || plan(m, kAllSteps) == PlanState::Ready;
}

// The trick of way_ from `from` at the goal's tempo (way_trick), its attitude at the end the model's.
bool PostureMove::timed(const BodyModel& m, const Joints& from, const Joints& to, const PostureGoal& g) {
  real tempo = clamp(g.tempo, m.change.tempo_min, m.change.tempo_max);
  way_trick(m, from, way_.at, way_.n, g.posture, tempo, g.rate > 0 ? g.rate : m.change.rate_deg_per_tick, frames_, &trick_);
  Rest end = rest(m, kServos, to);
  trick_.exp_roll = (int8_t)clamp((real)round_i(telemetry_roll(m, end)), -127, 127);
  trick_.exp_pitch = (int8_t)clamp((real)round_i(telemetry_pitch(m, end)), -127, 127);
  const char* p = tricks::trick_problem(trick_);
  if (p != nullptr) {
    why_ = p;
    return false;
  }
  return true;
}

}  // namespace engine
}  // namespace kilo
