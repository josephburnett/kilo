#include "behaviour/personality.h"

#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace behaviour {

namespace {

constexpr Weight w(Term t, double weight) { return {1, {t}, weight}; }
constexpr Weight w(Term a, Term b, double weight) { return {2, {a, b}, weight}; }

}  // namespace

// The numbers: spec [loops.drives], [loops.choose], [loops.behave], [loops.alive] and [battery].
constexpr Personality made_of(const ModelNumbers& n) {
  return {
      .name = "kilo",

      .initial_energy = n.loops.drives.initial_energy,
      .initial_curiosity = n.loops.drives.initial_curiosity,
      .initial_sociability = n.loops.drives.initial_sociability,
      .initial_arousal = n.loops.drives.initial_arousal,

      .drain_active = n.loops.drives.drain_active,
      .drain_idle = n.loops.drives.drain_idle,
      .recover_rest = n.loops.drives.recover_rest,
      .battery_lively_mv = (double)n.battery.lively_mv,
      .battery_weary_mv = (double)n.battery.weary_mv,
      .curiosity_growth = n.loops.drives.curiosity_growth,
      .curiosity_satisfy = n.loops.drives.curiosity_satisfy,
      .sociability_growth = n.loops.drives.sociability_growth,
      .sociability_satisfy = n.loops.drives.sociability_satisfy,
      .arousal_startle = n.loops.drives.arousal_startle,
      .arousal_approach = n.loops.drives.arousal_approach,
      .arousal_half_life_s = n.loops.drives.arousal_half_life_s,

      // The utility of each behaviour (BehaviourId order): the sum of weight x term.
      .weights = {
          /* idle    */ {w(kBase, n.loops.choose.idle_base)},
          /* explore */ {w(kCuriosity, n.loops.choose.explore_curiosity), w(kEnergy, n.loops.choose.explore_energy),
                         w(kFatigue, n.loops.choose.explore_fatigue)},
          /* nap     */ {w(kFatigue, n.loops.choose.nap_fatigue), w(kCalm, n.loops.choose.nap_calm),
                         w(kBase, n.loops.choose.nap_base)},
          /* greet   */ {w(kFace, n.loops.choose.greet_face), w(kSociability, kFace, n.loops.choose.greet_lonely_face),
                         w(kPet, n.loops.choose.greet_pet)},
          /* startle */ {w(kArousal, n.loops.choose.startle_arousal), w(kBase, n.loops.choose.startle_base)},
      },

      .sel_noise = n.loops.choose.noise,
      .sel_noise_period_s = n.loops.choose.noise_period_s,
      .sel_margin = n.loops.choose.margin,
      .sel_min_dwell_s = n.loops.choose.min_dwell_s,
      .urgent = 1u << kStartle | 1u << kGreet,  // may preempt before the dwell (still need the margin)

      // The battery's marks are the mind's (protocol/model.toml [battery]): tired, he rests (balance off) until
      // it recovers, the eyes orange; empty, he winds down and the Pi shuts down.
      .wind_down_s = n.loops.behave.wind_down_s,
      .fallen_settle_s = n.loops.behave.fallen_settle_s,

      .idle_posture = "sit",
      .idle_look_every_s = n.loops.behave.idle_look_every_s,
      .idle_look_chance = n.loops.behave.idle_look_chance,
      .idle_look_pan_deg = (double)n.loops.behave.idle_look_pan_deg,
      .idle_look_tilt_deg = (double)n.loops.behave.idle_look_tilt_deg,
      .explore_posture = "stand",
      .explore_look_every_s = n.loops.behave.explore_look_every_s,
      .explore_looks = (uint32_t)n.loops.behave.explore_looks,
      .explore_look_pan_deg = (double)n.loops.behave.explore_look_pan_deg,
      .explore_look_tilt_deg = (double)n.loops.behave.explore_look_tilt_deg,
      .nap_posture = "rest",
      .nap_min_s = n.loops.behave.nap_min_s,
      .greet_trick = "hi",
      .greet_cooldown_s = n.loops.behave.greet_cooldown_s,
      .startle_hold_s = n.loops.behave.startle_hold_s,

      // The alive layer (behaviour/alive.h): the small moves while Kilo idles (sitting) or explores (standing)
      // in the random mode, the remote's A5. Now and then a trick instead: one of these, or one of the original
      // Nybble's that the model passes (engine/skill.h), each made by the movement engine from the posture he
      // holds and back to it (sitting, the face wash and the pee stand up first); A5 pressed while the random
      // mode runs plays one at once.
      .alive_trick_every_s = KILO_LOOP_ALIVE_TRICK_EVERY_S,
      .alive_trick_speed = KILO_LOOP_ALIVE_TRICK_SPEED,
      .n_alive_tricks = 5,
      .alive_tricks = {"stretch", "wash_face", "pee", "sniff", "check_around"},  // never the same twice in a row
  };
}

const Personality kPersonality = made_of(ModelNumbers());

}  // namespace behaviour
}  // namespace kilo
