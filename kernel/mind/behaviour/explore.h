// explore: the exploring mode's acts (the remote's C7): a leaf of the behaviour "explore" (behaviour/library.h) that, in
// the exploring setting (tree.h Context::exploring), carries out what is best to know more of what is around him, as the
// estimator's core chose it (state/around.h Choice, map/choose.h). It has no way of its own to move him: a look, a turn
// and a walk are asked of the body as every behaviour asks (behaviour/body.h; in the mind, the request path), so the
// arbiter, the battery, the watch and the distance guard apply as to a key.
//
// One act at a time, each begun only when nothing but a small move of his own has him:
//   LOOK, FIND  standing (he is stood up first, and the look begins when he stands): the head to the pan and tilt, at the rate the body gives a look (while sight is in use: one at which the
//               points he follows live through it), over when the head is believed there and has been for look_dwell_s:
//               not by the clock. A look from side to side (the choice's sweep, down at the floor) goes to the one side,
//               then across to the other by way of half way and straight ahead, the tilt told at each as the choice has
//               it (the beam is held as far below level all the way): the floor's echo is taken on the way.
//   TURN        standing (he is stood up first), the head level and ahead: a turn on the spot, stopped when his own turn
//               (the gyro's) has him that far.
//   WALK, PASS  the turn to face the place first when it lies further off his heading than aim_deg, then ahead at
//               walk_mm_s for the leg the choice gave, stopped stop_short_mm before its end by his own steps. Where the
//               floor answers the shallow look his head is held so and goes from side to side: the floor is heard on the
//               way and the leg goes on while what he hears holds his feet; else the head is level and ahead, and the
//               leg is as long as the floor he knew as it began. A leg under 0 goes straight back, the head level, over
//               the floor he knows behind him. A walk into something is the guard's to stop, as any walk.
// What moves his feet goes by the floor he knows from where he stands, never by where the map has him (map/footing.h):
// a turn begins only when that floor holds all four feet through its whole swing, a leg goes no further than it holds
// them, and a leg under way is stopped when it no longer holds them for the stop's own way: there the leg ends
// (UNSAFE when that is before it was leg_least_mm long). And an act that
// moves him begins and goes on only while where he is was told no longer ago than fresh_s (STALE: pictures stopped, the
// estimator's core is behind), he knows where he is (LOST) and his place has not been moved under him since the
// act's legs began (JUMPED): otherwise it is stopped at once, by the same request path, and the record says which.
// Nothing is turned or walked by time alone.
// An act that is refused, or whose walk another ended, is over: the next choice is taken, and not that one again as it
// stands. He does not take a choice made
// of a picture older than the end of his last act.
//
// A look is over when something sits him or lays him down (STOPPED): what a look down hears is heard from standing.
//
// Every pause_every_s or so he pauses for pause_s: the alive layer's small moves and tricks come then, and only then
// (behaviour/alive.h: while an act is under way or due it begins nothing, and one of its moves that still plays when a
// pause ends plays to its end: an act begins only when nothing of his plays); and after the guard has stopped him he
// stays as he is for after_guard_s. With no choice for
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
  explicit Explore(const ModelNumbers& n = kSpec) : Node("explore_acts"), num_(n), n_(n.loops.explore), head_dps_(kSpec.head.speed_dps) {}
  void halt() override;
  uint32_t acts() const { return acts_; }

 protected:
  Status do_tick(Context& ctx) override;

 private:
  enum class Phase : uint8_t { Idle, Look, Stand, Turn, Walk, Stop, After };
  void begin(Context& ctx, const state::Around& a);
  void end(Context& ctx, uint8_t event, uint8_t reason = KILO_KEY_REASON_NONE);
  void said(Context& ctx, uint8_t event, uint8_t reason, const state::Around* a);
  bool start_walk(Context& ctx, const state::Around& a, bool turn);
  bool look(Context& ctx, double pan, double tilt, double dwell_s);
  void look_begins(Context& ctx);
  bool rising_ = false;    // Look: he is being stood up for it, and it has not begun
  bool head_there(Context& ctx);
  bool dwelt(Context& ctx);
  bool hears_ = false;     // the leg at hand is walked with the head down: the floor answers that look here
  double walk_pan_ = 0;    // ... and where his head was last asked to as he walks, from side to side
  void head_for(Context& ctx, const state::Around& a);
  void stop(Context& ctx, uint8_t event);
  uint8_t unfit(Context& ctx, const state::Around& a) const;
  void step(Context& ctx, const state::Around& a);

  const ModelNumbers& num_;
  const ModelNumbers::Loops::Explore& n_;
  const double head_dps_;
  Phase phase_ = Phase::Idle;
  state::Choice act_;            // the one under way
  bool ours_ = false;            // the walk under way is the one this act began
  bool turned_ = false;          // a walk's turn is done
  double began_ = 0, until_ = 0, phase_at_ = 0;
  double head_pan_ = 0, head_tilt_ = 0;  // where the last look asked the head
  double head_until_ = 0;        // ... and when it is there at the latest
  double was_pan_ = 0, was_tilt_ = 0, was_at_ = 0;  // where it was believed to be when it last moved, and when
  double ahead_at_ = -1;         // the head has dwelt there from then on; < 0: it is not believed there yet
  bool sweeping_ = false;        // Look: the head is on its way through a look from side to side, not yet to its last place
  static constexpr int kSweepPlaces = 5;
  int sweep_at_ = 0;             // ... the place of it the head was last asked to
  bool sweep_to(Context& ctx);

  double turn_ = 0;              // Turn: how far to go
  double go_ = 0;                // Walk: how far the leg goes
  double mm_s_ = 0;              // ... and how fast: as fast as the floor he knows holds a leg (map/footing.h footing_leg)
  bool back_ = false;            // ... straight back
  double from_x_ = 0, from_y_ = 0, from_th_ = 0;  // where the turn or the leg began, in the frame his steps carry him through (state::Footing)
  uint8_t jumps_ = 0;            // Here::jumps as the act's legs began
  uint16_t known_before_ = 0, placed_before_ = 0;
  uint8_t ended_ = KILO_ACT_EVENT_DONE, reason_ = KILO_KEY_REASON_NONE;
  uint32_t done_frame_ = 0;      // the picture his last act ended at: a choice is of a later one
  uint16_t failed_ = 0;          // the choice whose act did not end as meant (0: none): not taken again
  double free_at_ = 0;           // nothing is begun before
  double pause_at_ = 0;          // the next pause
  bool pausing_ = false;         // he pauses now, until free_at_: the alive layer's small moves and tricks come
  double waiting_since_ = -1;    // no choice since
  uint32_t acts_ = 0;
  int sweep_ = -1;               // the look about asked for (C7 again): the next pan of it; -1: none
  BodyIface* body_ = nullptr;    // as the last tick had them, for halt()
  double now_ = 0;
};

}  // namespace behaviour
}  // namespace kilo

#endif
