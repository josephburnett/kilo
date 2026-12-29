// explore: the exploring mode's acts (the remote's C7): a leaf of the behaviour "explore" (behaviour/library.h) that, in
// the exploring setting (tree.h Context::exploring), carries out what is best to know more of what is around him, as the
// estimator's core chose it (state/around.h Choice, map/choose.h). It has no way of its own to move him: a look, a turn
// and a walk are asked of the body as every behaviour asks (behaviour/body.h; in the mind, the request path), so the
// arbiter, the battery, the watch and the distance guard apply as to a key.
//
// One act at a time, each begun only when nothing but a small move of his own has him:
//   LOOK, FIND  the head to the pan and tilt, held for as long as the choice said it takes.
//   TURN        standing (he is stood up first): a turn on the spot, stopped when where he is says he has turned that
//               far (lost: when it should have taken that long).
//   WALK, PASS  the turn to face the place first when it lies further off his heading than aim_deg, then ahead at
//               walk_mm_s, stopped stop_short_mm before the place. While he walks the ground ahead_mm before his front
//               feet must be floor he may walk on (state::Cell walkable) and he must know where he is, or the walk is
//               stopped (UNSAFE). A walk into something is the guard's to stop, as any walk.
// An act that is refused, or whose walk another ended, is over: the next choice is taken, and not that one again as it
// stands. He does not take a choice made
// of a picture older than the end of his last act.
//
// Every pause_every_s or so he pauses for pause_s: the alive layer's small moves and tricks come then
// (behaviour/alive.h); and after the guard has stopped him he stays as he is for after_guard_s. With no choice for
// choice_wait_s (no camera, or nothing worth doing) the leaf fails, and the behaviour looks about as it does in the
// random mode.
//
// What became of each act is an ACT record: what it was expected to give, and what the grid and the map had more at the
// first picture after it.
#ifndef KILO_MIND_BEHAVIOUR_EXPLORE_H
#define KILO_MIND_BEHAVIOUR_EXPLORE_H
#include <stdint.h>
#include "behaviour/body.h"
#include "proto/kilo_model.h"

namespace kilo {
namespace behaviour {

class Explore : public Node {
 public:
  explicit Explore(const ModelNumbers& n = kSpec) : Node("explore_acts"), n_(n.loops.explore), head_dps_(kSpec.head.speed_dps) {}
  void halt() override;
  uint32_t acts() const { return acts_; }

 protected:
  Status do_tick(Context& ctx) override;

 private:
  enum class Phase : uint8_t { Idle, Look, Stand, Turn, Walk, Stop, After };
  void begin(Context& ctx, const state::Around& a);
  void end(Context& ctx, uint8_t event, uint8_t reason = KILO_KEY_REASON_NONE);
  void said(Context& ctx, uint8_t event, uint8_t reason, const state::Around* a);
  bool start_walk(Context& ctx, bool turn);
  void step(Context& ctx, const state::Around& a);

  const ModelNumbers::Loops::Explore& n_;
  const double head_dps_;
  Phase phase_ = Phase::Idle;
  state::Choice act_;            // the one under way
  bool ours_ = false;            // the walk under way is the one this act began
  bool turned_ = false;          // a walk's turn is done
  double began_ = 0, until_ = 0, phase_at_ = 0, ahead_at_ = 0;
  double from_heading_ = 0, turn_ = 0;   // Turn: where he began, and how far to go
  uint16_t known_before_ = 0, placed_before_ = 0;
  uint8_t ended_ = KILO_ACT_EVENT_DONE, reason_ = KILO_KEY_REASON_NONE;
  uint32_t done_frame_ = 0;      // the picture his last act ended at: a choice is of a later one
  uint16_t failed_ = 0;          // the choice whose act did not end as meant (0: none): not taken again
  double free_at_ = 0;           // nothing is begun before
  double pause_at_ = 0;          // the next pause
  double waiting_since_ = -1;    // no choice since
  uint32_t acts_ = 0;
  int sweep_ = -1;               // the look about asked for (C7 again): the next pan of it; -1: none
  BodyIface* body_ = nullptr;    // as the last tick had them, for halt()
  double now_ = 0;
};

}  // namespace behaviour
}  // namespace kilo

#endif
