#include "engine/make.h"
#include "engine/move_records.h"
#include "proto/kilo_streams.h"
#include "record/events.h"
#include "state/kilo.h"
#include "stream/stage.h"

namespace kilo {
namespace engine {

void Making::take(const state::Body& m, const MakeAsk& a) {
  if (a.id == 0) return plan_ahead(m, a.steps);
  const uint32_t before = work().rest_steps;
  if (a.id != id_) {
    id_ = a.id;
    steps_ = passes_ = 0;
    trick_ = nullptr;
    mirror_ = false;
    why_ = NotMade();
    state_ = begin(m, a);
  } else if (state_ == PlanState::Planning) {
    state_ = plan(m, a);
  }
  steps_ += work().rest_steps - before;
  passes_++;
}

PlanState WayMaker::plan(const state::Body& m, const MakeAsk& a) { return said(way_.plan(m, a.steps)); }
void WayMaker::plan_ahead(const state::Body& m, uint32_t steps) { way_.warm(m, steps); }

PlanState WayMaker::begin(const state::Body& m, const MakeAsk& a) {
  PostureGoal g;
  g.posture = a.to;
  g.tempo = a.tempo;
  return said(way_.ask_from(m, a.from, g));
}

PlanState GetUpMaker::begin(const state::Body& m, const MakeAsk& a) {
  PopGoal g;
  g.left = a.left;
  g.windup = a.share;
  const bool ok = a.from.known ? pop_.build(m, g, (real)a.from.at.at[state::kPitch] / 16, (real)a.from.at.at[state::kRoll] / 16) : pop_.build(m, g);
  return ok ? made(pop_.trick(), pop_.mirror()) : failed(pop_.not_made());
}

void move_make(const state::Body& body, const MakeAsk& ask, Making* out) { out->take(body, ask); }

PlanState Makers::run(const MakeAsk& a, Making* m) {
  loop_.run<streams::MoveMake>(a.id, 0, m, a);
  const PlanState s = m->state();
  if (s != PlanState::Planning && events_ != nullptr)
    events_->made(made_record(a.id, *m), m->trick() != nullptr ? m->trick()->name : a.name, m->why(), m->not_made().where);
  return s;
}

PlanState Makers::begin(MakeAsk* a, Making* m) {
  a->id = ++ids_;
  if (events_ != nullptr) events_->make(make_record(*a), a->name);
  return run(*a, m);
}

PlanState Makers::go_on(MakeAsk* a, Making* m, uint32_t steps) {
  a->steps = steps;
  return run(*a, m);
}

void Makers::ahead(Making* m, uint32_t steps) {
  if (steps == 0 || !m->ahead(loop_.body())) return;
  MakeAsk none;
  none.steps = steps;
  loop_.run<streams::MoveMake>(0, 0, m, none);
}

}  // namespace engine
}  // namespace kilo
