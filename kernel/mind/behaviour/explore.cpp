#include "behaviour/explore.h"
#include "map/footing.h"
#include "planner/fmath.h"
#include "util/angle.h"
#include "util/dmath.h"
#include "util/str.h"

namespace kilo {
namespace behaviour {

namespace {

using planner::real;
double off(double deg) { return wrap_deg<double>(deg); }  // an angle's shorter way
constexpr double kRadian = 3.14159265358979323846 / 180;
uint16_t u16(double v) { return (uint16_t)d_round(d_clamp(v, 0, 65535)); }

bool walks(uint8_t act) { return act == KILO_ACT_WALK || act == KILO_ACT_PASS; }

}  // namespace

void Explore::halt() {
  if (phase_ != Phase::Idle && body_ != nullptr) {
    if (ours_ && body_->walking()) body_->walk_stop();
    if (phase_ != Phase::After) ended_ = KILO_ACT_EVENT_STOPPED, reason_ = KILO_KEY_REASON_NONE;
    const kilo_rec_act_t r = {act_.serial, act_.act, ended_, reason_, u16((now_ - began_) * 100), u16(act_.gain * 10), known_before_, placed_before_,
                              known_before_, placed_before_, 0};
    body_->acted(r);
  }
  phase_ = Phase::Idle;
  ours_ = false;
  sweep_ = -1;
  waiting_since_ = -1;
  Node::halt();
}

void Explore::said(Context& ctx, uint8_t event, uint8_t reason, const state::Around* a) {
  const uint16_t known = a != nullptr ? a->grid.known : known_before_, placed = a != nullptr ? a->choice.placed : placed_before_;
  const double gave = (double)known - known_before_ + (double)placed - placed_before_;
  const kilo_rec_act_t r = {act_.serial, act_.act, event, reason, u16((ctx.now - began_) * 100), u16(act_.gain * 10), known_before_, placed_before_, known, placed,
                            (int16_t)(event == KILO_ACT_EVENT_DONE ? d_round(d_clamp((gave - act_.gain) * 10, -32768, 32767)) : 0)};
  ctx.body->acted(r);
}

// The act is over: what it gave is said at the first picture after it.
void Explore::end(Context& ctx, uint8_t event, uint8_t reason) {
  if (ours_ && ctx.body->walking()) ctx.body->walk_stop();
  ours_ = false;
  ended_ = event, reason_ = reason;
  phase_ = Phase::After, phase_at_ = ctx.now;
  const state::Around* a = ctx.body->around();
  done_frame_ = a != nullptr ? a->here.frame : done_frame_;
}

// Why an act that moves him may not begin or go on (enum act_event; 0: it may): where he is must have been told just now,
// he must know it, it must not have been moved under him since the act's legs began, and there must be floor he knows
// from where he stands.
uint8_t Explore::unfit(Context& ctx, const state::Around& a) const {
  if (!map::place_fresh(a, (uint64_t)(ctx.now * 1e6), num_)) return KILO_ACT_EVENT_STALE;
  if (a.here.lost) return KILO_ACT_EVENT_LOST;
  if (a.here.jumps != jumps_) return KILO_ACT_EVENT_JUMPED;
  if (!a.footing.any()) return KILO_ACT_EVENT_UNSAFE;
  return 0;
}

// The turn or the leg is asked of the request path, from where his steps have him now.
bool Explore::start_walk(Context& ctx, const state::Around& a, bool turn) {
  const state::Footing& f = a.footing;
  if (turn) {
    if (map::footing_turn(num_, f, turn_) < d_fabs(turn_)) {  // (the floor he knows does not hold his feet through it)
      end(ctx, KILO_ACT_EVENT_UNSAFE);
      return false;
    }
  } else {
    // as far as the floor he knows holds his feet, less what he goes before a stale place is seen to be one
    go_ = d_min((double)act_.leg_mm, map::footing_ahead(num_, f, n_.leg_most_mm) - n_.fresh_s * n_.walk_mm_s);
    if (go_ < n_.leg_least_mm) {
      end(ctx, KILO_ACT_EVENT_UNSAFE);
      return false;
    }
  }
  const uint8_t why = ctx.body->walk(turn, turn_ > 0, n_.walk_mm_s);
  if (why != KILO_KEY_REASON_NONE) {
    end(ctx, KILO_ACT_EVENT_REFUSED, why);
    return false;
  }
  ours_ = true;
  from_x_ = f.x, from_y_ = f.y, from_th_ = f.th;
  phase_ = turn ? Phase::Turn : Phase::Walk, phase_at_ = ctx.now;
  until_ = ctx.now + ((turn ? d_fabs(turn_) / n_.turn_dps : go_ / n_.walk_mm_s) + n_.settle_s) * n_.timeout_x;
  return true;
}

// What his legs do is stopped, and the act is over when he stands.
void Explore::stop(Context& ctx, uint8_t event) {
  ctx.body->walk_stop();
  ended_ = event, reason_ = KILO_KEY_REASON_NONE;
  phase_ = Phase::Stop, phase_at_ = ctx.now;
}

void Explore::begin(Context& ctx, const state::Around& a) {
  acts_++;
  began_ = ctx.now;
  known_before_ = a.grid.known, placed_before_ = a.choice.placed;
  turned_ = false, ours_ = false;
  said(ctx, KILO_ACT_EVENT_BEGAN, KILO_KEY_REASON_NONE, &a);
  if (act_.turn == 0 && !walks(act_.act)) {
    if (!ctx.body->look(act_.pan, act_.tilt)) {
      end(ctx, KILO_ACT_EVENT_REFUSED, KILO_KEY_REASON_OTHER);
      return;
    }
    ctx.data.has_head = true, ctx.data.head_pan = act_.pan, ctx.data.head_tilt = act_.tilt;
    phase_ = Phase::Look, phase_at_ = ctx.now;
    until_ = ctx.now + (act_.cost_s > 0 ? act_.cost_s : n_.look_dwell_s);
    return;
  }
  // his legs are asked for: the head ahead (the distance sensor is on it: the guard sees what he walks into), and standing
  const double away = d_max(d_fabs(ctx.data.has_head ? ctx.data.head_pan : 0), d_fabs(ctx.data.has_head ? ctx.data.head_tilt : 0));
  if (ctx.body->look(0, 0)) ctx.data.has_head = true, ctx.data.head_pan = ctx.data.head_tilt = 0;
  phase_ = Phase::Stand, phase_at_ = ctx.now, until_ = ctx.now + n_.stand_wait_s;
  ahead_at_ = ctx.now + away / (head_dps_ > 0 ? head_dps_ : 1) + n_.look_dwell_s;  // (the head is there, and the range is of what is ahead)
  if (ctx.body->standing()) return;
  Scratch& d = ctx.data;
  if (!ctx.body->posture("stand", -1)) {
    end(ctx, KILO_ACT_EVENT_REFUSED, KILO_KEY_REASON_OTHER);
    return;
  }
  d.has_posture = true, d.posture = "stand", d.posture_balance = -1;
}

void Explore::step(Context& ctx, const state::Around& a) {
  const state::Here& h = a.here;
  const state::Footing& f = a.footing;
  const double now = ctx.now;
  switch (phase_) {
    case Phase::Look:
      if (now >= until_) end(ctx, KILO_ACT_EVENT_DONE);
      return;
    case Phase::Stand: {
      if (!ctx.body->standing() || now < ahead_at_) {
        if (now >= until_) end(ctx, KILO_ACT_EVENT_TIMEOUT);
        return;
      }
      const bool turn = !walks(act_.act) || d_fabs(act_.turn) > n_.aim_deg;
      turn_ = act_.turn, jumps_ = h.jumps;
      turned_ = !turn;
      if (const uint8_t no = unfit(ctx, a)) end(ctx, no);  // (not begun)
      else start_walk(ctx, a, turn);
      return;
    }
    case Phase::Turn: {
      if (!ctx.body->walking()) {  // (another ended it: the guard, the watch)
        ours_ = false;
        end(ctx, KILO_ACT_EVENT_STOPPED);
        return;
      }
      if (const uint8_t no = unfit(ctx, a)) {
        stop(ctx, no);
        return;
      }
      // how far his own turn has him (the gyro's, as the floor he knows is carried by it)
      const double turned = off((f.th - from_th_) / kRadian);
      if (d_fabs(turned) >= d_fabs(turn_) - n_.turn_lead_deg || turned * turn_ < -n_.turn_lead_deg * d_fabs(turn_)) stop(ctx, KILO_ACT_EVENT_DONE);
      else if (now >= until_) stop(ctx, KILO_ACT_EVENT_TIMEOUT);
      return;
    }
    case Phase::Walk: {
      if (!ctx.body->walking()) {
        ours_ = false;
        end(ctx, KILO_ACT_EVENT_STOPPED);
        return;
      }
      if (const uint8_t no = unfit(ctx, a)) {
        stop(ctx, no);
        return;
      }
      // how far his own steps have him along the leg, and how far ahead the floor he knows still holds his feet
      const double gone = (f.x - from_x_) * (double)planner::m_cos((real)from_th_) + (f.y - from_y_) * (double)planner::m_sin((real)from_th_);
      if (gone >= go_ - n_.stop_short_mm) stop(ctx, KILO_ACT_EVENT_DONE);
      else if (map::footing_ahead(num_, f, n_.leg_most_mm) < n_.stop_short_mm) stop(ctx, KILO_ACT_EVENT_UNSAFE);
      else if (now >= until_) stop(ctx, KILO_ACT_EVENT_TIMEOUT);
      return;
    }
    case Phase::Stop:
      if ((ctx.body->walking() || !ctx.body->standing()) && now < phase_at_ + n_.stop_wait_s) return;
      ours_ = false;
      if (ended_ == KILO_ACT_EVENT_DONE && walks(act_.act) && !turned_) {  // the turn is done: now the leg
        turned_ = true;
        if (const uint8_t no = unfit(ctx, a)) end(ctx, no);
        else start_walk(ctx, a, false);
        return;
      }
      end(ctx, ended_, reason_);
      return;
    case Phase::After: {
      const bool next = h.any && h.frame > done_frame_;
      if (!next && now < phase_at_ + n_.said_wait_s) return;
      said(ctx, ended_, reason_, next ? &a : nullptr);
      if (ended_ != KILO_ACT_EVENT_DONE) failed_ = act_.serial;
      phase_ = Phase::Idle;
      done_frame_ = h.any ? h.frame : done_frame_;
      const bool moved = act_.turn != 0 || walks(act_.act);
      free_at_ = now + (ended_ == KILO_ACT_EVENT_STOPPED ? n_.after_guard_s : moved ? n_.settle_s : 0);
      return;
    }
    case Phase::Idle: return;
  }
}

Status Explore::do_tick(Context& ctx) {
  body_ = ctx.body, now_ = ctx.now;
  if (!ctx.exploring) {
    if (phase_ != Phase::Idle) halt();
    ctx.data.acting = false;
    return Status::Failure;
  }
  static const state::Around nothing;
  const state::Around* a = ctx.body->around();
  if (phase_ != Phase::Idle) {
    step(ctx, a != nullptr ? *a : nothing);
    ctx.data.acting = phase_ != Phase::Idle;
    return Status::Running;
  }
  ctx.data.acting = false;
  if (pause_at_ == 0) pause_at_ = ctx.now + n_.pause_every_s * ctx.rng->uniform(n_.pause_spread[0], n_.pause_spread[1]);
  if (ctx.now < free_at_ || !ctx.body->free()) return Status::Running;  // (he settles, pauses, or something else of his plays)
  if (ctx.now >= pause_at_) {
    free_at_ = ctx.now + n_.pause_s;
    pause_at_ = free_at_ + n_.pause_every_s * ctx.rng->uniform(n_.pause_spread[0], n_.pause_spread[1]);
    return Status::Running;
  }
  if (ctx.data.look_about) {  // C7 again: every pan in turn, level, whatever it is expected to give
    ctx.data.look_about = false;
    sweep_ = 0;
  }
  if (sweep_ >= 0) {
    act_ = state::Choice();
    act_.act = KILO_ACT_LOOK, act_.pan = (float)n_.look_pan_deg[sweep_], act_.tilt = (float)n_.look_tilt_deg[0];
    act_.cost_s = (float)(d_fabs(n_.look_pan_deg[1] - n_.look_pan_deg[0]) / (head_dps_ > 0 ? head_dps_ : 1) + n_.look_dwell_s);
    sweep_ = sweep_ + 1 < (int)(sizeof n_.look_pan_deg / sizeof n_.look_pan_deg[0]) ? sweep_ + 1 : -1;
    begin(ctx, a != nullptr ? *a : nothing);
    ctx.data.acting = true;
    return Status::Running;
  }
  // (a choice that did not go as meant is not taken again as it stands: what he then sees makes another of it)
  const bool fresh = a != nullptr && a->here.any && a->choice.serial != 0 && a->choice.act != KILO_ACT_NONE && a->choice.frame > done_frame_ &&
                     a->choice.serial != failed_;
  if (!fresh) {
    if (waiting_since_ < 0) waiting_since_ = ctx.now;
    return ctx.now - waiting_since_ >= n_.choice_wait_s ? Status::Failure : Status::Running;
  }
  waiting_since_ = -1;
  act_ = a->choice;
  begin(ctx, *a);
  ctx.data.acting = true;
  return Status::Running;
}

}  // namespace behaviour
}  // namespace kilo
