// library: the behaviours and the safety branches, built once from a
// personality.
//
// Behaviours: idle (sit; every look_every_s maybe glance around), explore
// (in the exploring setting, C7: the acts that are best to know more of what is
// around him, behaviour/explore.h; in the random mode, and when there is no such
// act to take: stand and look around N times), nap (rest, head down; a longer dwell), greet (when a
// face or petting is present: stand, look at it, play the greet trick;
// cooldown), startle (stand with balance, look toward the stimulus, hold).
// Safety, in priority order: fallen (while he is down, Kilo::now.sensed
// down(), and fallen_settle_s after: the get-up is the mind's righting, never
// a posture of the tree's), wind_down (the battery empty: the snapshot's level from
// the mind's one battery, Kilo::now.battery; or a shutdown request: sad
// beep, rest, wait wind_down_s, then ask for poweroff; latched),
// low_battery (rest, while the battery's level is TIRED: the
// eyes are orange then too). Posture goals are sent on change
// only (cached in ctx.data) and re-asserted after the runner forgets them.
#ifndef KILO_MIND_BEHAVIOUR_LIBRARY_H
#define KILO_MIND_BEHAVIOUR_LIBRARY_H
#include <stdint.h>
#include "behaviour/body.h"
#include "behaviour/explore.h"
#include "behaviour/selector.h"

namespace kilo {
namespace behaviour {


// ---- the actions ------------------------------------------------

class PostureAction : public Action {
 public:
  PostureAction(const char* posture, int8_t balance);
 protected:
  Status run(Context& ctx) override;
 private:
  const char* posture_;
  int8_t balance_;
  char name_[32];
};

class LookAction : public Action {
 public:
  LookAction(double pan, double tilt, const char* name) : Action(name), pan_(pan), tilt_(tilt) {}
 protected:
  Status run(Context& ctx) override;
 private:
  double pan_, tilt_;
};

class LookRandom : public Action {
 public:
  LookRandom(double pan, double tilt) : Action("look_around"), pan_(pan), tilt_(tilt) {}
 protected:
  Status run(Context& ctx) override;
 private:
  double pan_, tilt_;
};

class LookToward : public Action {
 public:
  LookToward() : Action("look_toward") {}
 protected:
  Status run(Context& ctx) override;
};

class PlayAction : public AsyncAction {
 public:
  explicit PlayAction(const char* trick);
 protected:
  bool start(Context& ctx) override;
  Status poll(Context& ctx) override;
  void cancel() override;
 private:
  const char* trick_;
  char name_[32];
  BodyIface* body_ = nullptr;
  uint32_t handle_ = 0;
};

class BeepAction : public Action {
 public:
  BeepAction(const uint16_t (*notes)[2], int n, const char* name) : Action(name), notes_(notes), n_(n) {}
 protected:
  Status run(Context& ctx) override;
 private:
  const uint16_t (*notes_)[2];
  int n_;
};

class PoweroffAction : public Action {
 public:
  PoweroffAction() : Action("poweroff") {}
 protected:
  Status run(Context& ctx) override;
};

class WaitRecover : public Action {
 public:
  WaitRecover() : Action("wait_recover") {}
 protected:
  Status run(Context&) override { return Status::Running; }
};

class HasCompany : public Condition {
 public:
  HasCompany() : Condition("company") {}
 protected:
  bool test(Context& ctx) override { return ctx.percepts.face || ctx.percepts.pet; }
};

// ---- the tree ------------------------------------------------------------------------------

class Library {
 public:
  explicit Library(const Personality& cfg);
  UtilitySelector& root() { return root_; }

  static bool battery_empty(const Context& ctx);

 private:
  static bool fallen_cond(Context& ctx, void* arg);
  static bool wind_down_cond(Context& ctx, void* arg);
  static bool low_battery_cond(Context& ctx, void* arg);

  const Personality& cfg_;
  char n_idle_wait_[24], n_chance_[24], n_explore_wait_[24], n_repeat_[24], n_cooldown_[24], n_startle_wait_[24];

  // idle
  PostureAction idle_posture_;
  LookRandom glance_look_;
  Wait glance_wait_;
  LookAction glance_center_;
  Node* glance_c_[3];
  Sequence glance_;
  Chance chance_;
  ForceSuccess force_;
  Wait beat_wait_;
  Node* beat_c_[2];
  Sequence beat_;
  Repeat idle_loop_;
  Node* idle_c_[2];
  Sequence idle_seq_;
  // explore
  PostureAction explore_posture_;
  LookRandom scan_look_;
  Wait scan_wait_;
  Node* scan_c_[2];
  Sequence scan_;
  Repeat scan_repeat_;
  LookAction explore_center_;
  Node* explore_c_[3];
  Sequence explore_seq_;
  Explore explore_acts_;
  Node* explore_way_c_[2];
  Selector explore_way_;
  // nap
  PostureAction nap_posture_;
  LookAction head_down_;
  Wait nap_hold_;
  Repeat nap_forever_;
  Node* nap_c_[3];
  Sequence nap_seq_;
  // greet
  HasCompany company_;
  PostureAction greet_stand_;
  LookToward greet_look_;
  PlayAction greet_play_;
  LookAction greet_center_;
  Node* greet_c_[4];
  Sequence greet_seq_;
  Cooldown greet_cooldown_;
  Node* gate_c_[2];
  Sequence greet_gate_;
  // startle
  PostureAction startle_stand_;
  LookToward startle_look_;
  Wait startle_wait_;
  Node* startle_c_[3];
  Sequence startle_seq_;
  // safety
  WaitRecover wait_recover_;
  BeepAction sad_beep_;
  ForceSuccess sad_force_;
  PostureAction wd_rest_;
  Wait wd_settle_;
  PoweroffAction poweroff_;
  Wait wd_hold_;
  Repeat wd_forever_;
  Node* wd_c_[5];
  Sequence wind_down_seq_;
  PostureAction lb_rest_;
  Wait lb_hold_;
  Repeat lb_forever_;
  Node* lb_c_[2];
  Sequence rest_low_battery_;

  BehaviourEntry behaviours_[kBehaviours];
  SafetyEntry safety_[3];
  UtilitySelector root_;
};

}  // namespace behaviour
}  // namespace kilo

#endif
