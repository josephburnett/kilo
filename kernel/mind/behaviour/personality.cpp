#include "behaviour/personality.h"

namespace kilo {
namespace behaviour {

namespace {

constexpr Weight w(Term t, double weight) { return {1, {t}, weight}; }
constexpr Weight w(Term a, Term b, double weight) { return {2, {a, b}, weight}; }

}  // namespace

// Rates are per second; drives live in [0, 1].
const Personality kPersonality = {
    .name = "kilo",

    .initial_energy = 0.8,
    .initial_curiosity = 0.2,
    .initial_sociability = 0.3,
    .initial_arousal = 0.0,

    .drain_active = 0.004,       // while moving, exploring or greeting
    .drain_idle = 0.0008,        // while awake but still
    .recover_rest = 0.004,       // while napping or resting
    .battery_full_mv = 7750,     // the pack at rest at or above this: the battery does not cap energy
    .battery_empty_mv = 7150,    // ... at or below this: energy is capped at 0 (linear between)
    .curiosity_growth = 0.003,   // while not exploring
    .curiosity_satisfy = 0.02,   // while exploring
    .sociability_growth = 0.002,  // while alone
    .sociability_satisfy = 0.05,  // while a face is seen or Kilo is petted
    .arousal_startle = 0.9,      // the level a startle spikes to
    .arousal_approach = 0.6,     // the level a fast approach spikes to
    .arousal_half_life_s = 3.0,

    // The utility of each behaviour (BehaviourId order): the sum of weight x term.
    .weights = {
        /* idle    */ {w(kBase, 0.35)},
        /* explore */ {w(kCuriosity, 1.0), w(kEnergy, 0.2), w(kFatigue, -0.4)},
        /* nap     */ {w(kFatigue, 1.0), w(kCalm, 0.1), w(kBase, -0.2)},
        /* greet   */ {w(kFace, 0.5), w(kSociability, kFace, 0.6), w(kPet, 0.5)},  // lonely and a face
        /* startle */ {w(kArousal, 1.2), w(kBase, -0.3)},
    },

    .sel_noise = 0.04,          // amplitude of a per-behaviour uniform offset ...
    .sel_noise_period_s = 8.0,  // ... redrawn this often (keep the noise under half the margin)
    .sel_margin = 0.1,          // a challenger must beat the current score by this
    .sel_min_dwell_s = 6.0,     // in a behaviour before a switch that is not urgent
    .urgent = 1u << kStartle | 1u << kGreet,  // may preempt before the dwell (still need the margin)

    // The battery's marks are the mind's (protocol/spec.toml [battery]): tired, he rests (balance off) until
    // it recovers, the eyes orange; empty, he winds down and the Pi shuts down.
    .wind_down_s = 5.0,      // rest this long before asking for poweroff
    .fallen_settle_s = 2.0,  // after a fall clears, wait this long before standing

    .near_mm = 250,        // ultrasonic: something is near
    .approach_mm_s = 400,  // ultrasonic: a fast approach is a startle

    .idle_posture = "sit",
    .idle_look_every_s = 6.0,
    .idle_look_chance = 0.5,
    .idle_look_pan_deg = 40,
    .idle_look_tilt_deg = 20,
    .explore_posture = "stand",
    .explore_look_every_s = 1.5,
    .explore_looks = 12,
    .explore_look_pan_deg = 70,
    .explore_look_tilt_deg = 30,
    .nap_posture = "rest",
    .nap_min_s = 40.0,  // once asleep, stay at least this long (a longer dwell)
    .greet_trick = "hi",
    .greet_cooldown_s = 30.0,
    .startle_hold_s = 2.0,

    // The alive layer (behaviour/alive.h): the small moves while Kilo idles (sitting) or explores (standing)
    // in the random mode, the remote's A5. Now and then a trick instead: one of these, or one of the original
    // Nybble's that the model passes (engine/skill.h), each made by the movement engine from the posture he
    // holds and back to it (sitting, the face wash and the pee stand up first); A5 pressed while the random
    // mode runs plays one at once.
    .alive_trick_every_s = 40.0,  // the mean wait between two tricks (drawn from 0.5x to 1.5x of it each time)
    .alive_trick_speed = 0.75,    // the engine's moves at this tempo (1.0: their own pace)
    .n_alive_tricks = 5,
    .alive_tricks = {"stretch", "wash_face", "pee", "sniff", "check_around"},  // never the same twice in a row
};

}  // namespace behaviour
}  // namespace kilo
