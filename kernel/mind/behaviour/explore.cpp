#include "behaviour/explore.h"
#include "map/footing.h"
#include "map/num.h"
#include "planner/fmath.h"
#include "util/angle.h"
#include "util/dmath.h"
#include "util/str.h"

namespace kilo {
namespace behaviour {

namespace {

using planner::real;
double off(double deg) { return wrap_deg<double>(deg); }  // an angle's shorter way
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
  ours_ = false, pausing_ = false;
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

// Why an act that moves him may not begin or go on (enum act_event; 0: it may): where he is and the floor about his feet
// must have been told just now, he must know where he is, it must not have been moved under him since the act's legs began, and there must be floor he knows
// from where he stands.
uint8_t Explore::unfit(Context& ctx, const state::Around& a) const {
  if (!map::around_fresh(a, (uint64_t)(ctx.now * 1e6), num_)) return KILO_ACT_EVENT_STALE;
  if (a.here.lost) return KILO_ACT_EVENT_LOST;
  if (a.here.jumps != jumps_) return KILO_ACT_EVENT_JUMPED;
  if (!a.footing.any()) return KILO_ACT_EVENT_UNSAFE;
  return 0;
}

// The head is asked to a pan and a tilt; when it should be there by the clock at the latest (until_).
bool Explore::look(Context& ctx, double pan, double tilt, double dwell_s) {
  double at_pan = 0, at_tilt = 0, dps = 0;
  if (!ctx.body->head(&at_pan, &at_tilt, &dps)) at_pan = ctx.data.has_head ? ctx.data.head_pan : 0, at_tilt = ctx.data.has_head ? ctx.data.head_tilt : 0, dps = head_dps_;
  if (!ctx.body->look(pan, tilt)) return false;
  ctx.data.has_head = true, ctx.data.head_pan = pan, ctx.data.head_tilt = tilt;
  head_pan_ = pan, head_tilt_ = tilt;
  was_pan_ = at_pan, was_tilt_ = at_tilt, was_at_ = ctx.now;
  const double takes = d_max(d_fabs(pan - at_pan), d_fabs(tilt - at_tilt)) / (dps > 0 ? dps : 1) + dwell_s;
  head_until_ = ctx.now + takes * n_.timeout_x + n_.said_wait_s;
  return true;
}

// The head is believed to be where the last look asked it, or to have stopped short of it for look_dwell_s (the joints'
// limits in the posture he is in hold it: it is as far as it goes). With nothing that says where it is: by the clock.
bool Explore::head_there(Context& ctx) {
  double pan = 0, tilt = 0, dps = 0;
  if (!ctx.body->head(&pan, &tilt, &dps)) return ctx.now >= head_until_;
  if (d_fabs(pan - head_pan_) <= n_.there_deg && d_fabs(tilt - head_tilt_) <= n_.there_deg) return true;
  if (d_fabs(pan - was_pan_) > n_.there_deg / 4 || d_fabs(tilt - was_tilt_) > n_.there_deg / 4) was_pan_ = pan, was_tilt_ = tilt, was_at_ = ctx.now;
  return ctx.now - was_at_ >= n_.look_dwell_s;
}

// A look from side to side: the head is asked to the next of its places, from as far the other side as it ends, by way of
// half way there, straight ahead and half way on, the tilt told for each as the choice has it.
bool Explore::sweep_to(Context& ctx) {
  const int k = sweep_at_, mid = (kSweepPlaces - 1) / 2;
  const double tilt = k == mid ? act_.tilt : k == 0 || k == kSweepPlaces - 1 ? act_.tilt_side : act_.tilt_mid;
  return look(ctx, act_.pan * (k - mid) / mid, tilt, k == kSweepPlaces - 1 ? n_.look_dwell_s : 0);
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
    // as far as the floor he knows holds his feet, less what he goes before a stale place is seen to be one; where the
    // floor answers the look he walks with (head_for), as far as was chosen: it is heard on the way, and the leg ends
    // where it stops answering ahead (step)
    // (straight back: as far as the floor he knows holds his feet behind him, and no further)
    // (and as fast as that floor holds a leg: slower where it is short, map/footing.h footing_leg)
    back_ = act_.leg_mm < 0;
    const map::Leg held = map::footing_leg(num_, f, n_.leg_most_mm, back_);
    const double leg = d_fabs((double)act_.leg_mm);
    go_ = !back_ && map::answers(num_, f, 0) ? leg : d_min(leg, held.mm);
    mm_s_ = map::leg_mm_s(num_, f, held, go_);
    if (!map::leg_worth(num_, {mm_s_, held.mm}, go_)) {
      end(ctx, KILO_ACT_EVENT_UNSAFE);
      return false;
    }
  }
  const uint8_t why = ctx.body->walk(turn, turn_ > 0, !turn && back_ ? -mm_s_ : mm_s_);
  if (why != KILO_KEY_REASON_NONE) {
    end(ctx, KILO_ACT_EVENT_REFUSED, why);
    return false;
  }
  ours_ = true;
  from_x_ = f.x, from_y_ = f.y, from_th_ = f.th;
  phase_ = turn ? Phase::Turn : Phase::Walk, phase_at_ = ctx.now;
  until_ = ctx.now + ((turn ? d_fabs(turn_) / n_.turn_dps : go_ / mm_s_) + n_.settle_s) * n_.timeout_x;
  return true;
}

// What his legs do is stopped, and the act is over when he stands.
void Explore::stop(Context& ctx, uint8_t event) {
  ctx.body->walk_stop();
  ended_ = event, reason_ = KILO_KEY_REASON_NONE;
  phase_ = Phase::Stop, phase_at_ = ctx.now;
}

// The head for what his legs do next: straight ahead, and level (the distance sensor is on it: the guard sees what he
// walks into). Where the floor answers the first look down he walks with his head held so: the floor is heard on the way,
// and the guard still sees what stands nearer than the floor's echo (state/view.h floor_echo: the one rule both go by).
void Explore::head_for(Context& ctx, const state::Around& a) {
  const bool hears = walks(act_.act) && !(act_.leg_mm < 0) && map::answers(num_, a.footing, 0);
  if (!look(ctx, 0, hears ? (double)act_.walk_tilt : n_.look_tilt_deg, n_.look_dwell_s)) head_until_ = ctx.now;
  ahead_at_ = -1;
  hears_ = hears, walk_pan_ = 0;
}

void Explore::begin(Context& ctx, const state::Around& a) {
  acts_++;
  began_ = ctx.now;
  known_before_ = a.grid.known, placed_before_ = a.choice.placed;
  turned_ = false, ours_ = false;
  said(ctx, KILO_ACT_EVENT_BEGAN, KILO_KEY_REASON_NONE, &a);
  // He explores on his feet: whatever sat him down (the guard, for something close), he is stood up for the next act.
  if (!ctx.body->standing()) {
    if (!ctx.body->posture("stand", -1)) {
      end(ctx, KILO_ACT_EVENT_REFUSED, KILO_KEY_REASON_OTHER);
      return;
    }
    ctx.data.has_posture = true, ctx.data.posture = "stand", ctx.data.posture_balance = -1;
  }
  if (act_.turn == 0 && !walks(act_.act)) {
    // a look, once he stands (his head does not go with his legs: the look begins when they are done)
    phase_ = Phase::Look, phase_at_ = ctx.now, ahead_at_ = -1;
    rising_ = !ctx.body->standing(), until_ = ctx.now + n_.stand_wait_s;
    if (!rising_) look_begins(ctx);
    return;
  }
  // his legs are asked for: standing, and the head where the turn or the leg wants it
  head_for(ctx, a);
  phase_ = Phase::Stand, phase_at_ = ctx.now, until_ = ctx.now + n_.stand_wait_s;
}

// A look begins; from side to side, at the side it does not end at (as far the other way).
void Explore::look_begins(Context& ctx) {
  sweeping_ = act_.sweep, sweep_at_ = 0;
  if (!(sweeping_ ? sweep_to(ctx) : look(ctx, act_.pan, act_.tilt, n_.look_dwell_s))) end(ctx, KILO_ACT_EVENT_REFUSED, KILO_KEY_REASON_OTHER);
}

// The head has been where it was asked for look_dwell_s: pictures and readings at rest there.
bool Explore::dwelt(Context& ctx) {
  if (ahead_at_ < 0) {
    if (!head_there(ctx)) return false;
    ahead_at_ = ctx.now + n_.look_dwell_s;
  }
  return ctx.now >= ahead_at_;
}

void Explore::step(Context& ctx, const state::Around& a) {
  const state::Here& h = a.here;
  const state::Footing& f = a.footing;
  const double now = ctx.now;
  switch (phase_) {
    case Phase::Look:
      if (rising_) {  // (he is stood up for it first)
        if (ctx.body->standing()) rising_ = false, look_begins(ctx);
        else if (now >= until_) end(ctx, KILO_ACT_EVENT_TIMEOUT);
        return;
      }
      // Something sat him or laid him down (the guard, a key's posture is the mode's end): the look is over, and what
      // it would have heard of the floor is heard from standing, at the next one.
      if (ctx.body->sat()) {
        end(ctx, KILO_ACT_EVENT_STOPPED);
        return;
      }
      // done when the head is believed there and has been for the dwell, not by the clock
      if (sweeping_ && head_there(ctx)) {
        // (the tilt told is the same all the way: straight across; else by way of half way and straight ahead)
        const bool level = d_fabs(act_.tilt_side - act_.tilt) < n_.there_deg && d_fabs(act_.tilt_mid - act_.tilt) < n_.there_deg;
        sweep_at_ = level ? kSweepPlaces - 1 : sweep_at_ + 1;
        sweeping_ = sweep_at_ < kSweepPlaces - 1;
        if (!sweep_to(ctx)) end(ctx, KILO_ACT_EVENT_REFUSED, KILO_KEY_REASON_OTHER);
        return;
      }
      if (!sweeping_ && dwelt(ctx)) end(ctx, KILO_ACT_EVENT_DONE);
      else if (now >= head_until_) end(ctx, KILO_ACT_EVENT_TIMEOUT);
      return;
    case Phase::Stand: {
      // (a leg waits for the head to be ahead and the range to be of what is there; a turn begins as he stands)
      const bool turn = !walks(act_.act) || d_fabs(act_.turn) > n_.aim_deg;
      if (!ctx.body->standing() || (!turn && !dwelt(ctx) && now < head_until_)) {
        if (now >= until_) end(ctx, KILO_ACT_EVENT_TIMEOUT);
        return;
      }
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
      const double turned = off((f.th - from_th_) / map::kRad);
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
      // Hearing the floor as he goes: his head, held down, goes from one side to the other and back (the pans next to
      // straight ahead), so that the floor is heard as wide as both front feet's ways and not along one line.
      if (hears_ && head_there(ctx)) {
        const int mid = (int)(sizeof n_.look_pan_deg / sizeof n_.look_pan_deg[0]) / 2;
        walk_pan_ = walk_pan_ > 0 ? n_.look_pan_deg[mid - 1] : n_.look_pan_deg[mid + 1];
        look(ctx, walk_pan_, act_.walk_tilt, 0);
      }
      // how far his own steps have him along the leg, and how far ahead the floor he knows still holds his feet: for the
      // stop's own way, and what he goes before a stale place is seen to be one
      const double gone = (back_ ? -1 : 1) * ((f.x - from_x_) * (double)planner::m_cos((real)from_th_) + (f.y - from_y_) * (double)planner::m_sin((real)from_th_));
      // (walked with the head down, the floor he knows goes on ahead of him as it is heard: the leg ends where it no
      // longer holds his feet, which is where the floor stopped answering)
      // (the stop's own way, the least leg and a step's length are as much shorter as he walks slower: map/footing.h)
      const double stop_short = map::at_speed(num_, n_.stop_short_mm, mm_s_);
      if (gone >= go_ - stop_short) stop(ctx, KILO_ACT_EVENT_DONE);
      else if (map::footing_ahead(num_, f, n_.leg_most_mm, back_, 0, mm_s_) < stop_short + n_.fresh_s * mm_s_)
        // (the leg is as long as the floor he knew or heard: ended as meant once it has come to the least leg's stop,
        // to within the step the floor about his feet is asked by, which is where a leg as long as that floor ends)
        stop(ctx, gone >= map::at_speed(num_, n_.leg_least_mm, mm_s_) - stop_short - num_.loops.footing.way_step_mm ? KILO_ACT_EVENT_DONE : KILO_ACT_EVENT_UNSAFE);
      else if (now >= until_) stop(ctx, KILO_ACT_EVENT_TIMEOUT);
      return;
    }
    case Phase::Stop:
      if ((ctx.body->walking() || !ctx.body->standing()) && now < phase_at_ + n_.stop_wait_s) return;
      ours_ = false;
      if (ended_ == KILO_ACT_EVENT_DONE && walks(act_.act) && !turned_) {  // the turn is done: now the leg, once the range is of what is ahead
        if (!dwelt(ctx) && now < head_until_) return;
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
  // Between two acts the alive layer waits as it does through one, so that its small moves do not take his head from the
  // next: they come in his pauses (and when there is no choice).
  if (pausing_ && ctx.now >= free_at_) pausing_ = false;
  ctx.data.acting = !pausing_;
  if (pause_at_ == 0) pause_at_ = ctx.now + n_.pause_every_s * ctx.rng->uniform(n_.pause_spread[0], n_.pause_spread[1]);
  if (ctx.now < free_at_ || !ctx.body->free()) return Status::Running;  // (he settles, pauses, or something else of his plays)
  if (ctx.now >= pause_at_) {
    free_at_ = ctx.now + n_.pause_s;
    pause_at_ = free_at_ + n_.pause_every_s * ctx.rng->uniform(n_.pause_spread[0], n_.pause_spread[1]);
    pausing_ = true, ctx.data.acting = false;
    return Status::Running;
  }
  if (ctx.data.look_about) {  // C7 again: every pan in turn, level, whatever it is expected to give
    ctx.data.look_about = false;
    sweep_ = 0;
  }
  if (sweep_ >= 0) {
    act_ = state::Choice();
    act_.act = KILO_ACT_LOOK, act_.pan = (float)n_.look_pan_deg[sweep_], act_.tilt = (float)n_.look_tilt_deg;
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
    if (ctx.now - waiting_since_ < n_.choice_wait_s) return Status::Running;
    // (the behaviour then looks about as in the random mode; the small moves still come only in his pauses)
    return Status::Failure;
  }
  waiting_since_ = -1;
  act_ = a->choice;
  begin(ctx, *a);
  ctx.data.acting = true;
  return Status::Running;
}

}  // namespace behaviour
}  // namespace kilo
