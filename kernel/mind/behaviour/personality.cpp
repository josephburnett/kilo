#include "behaviour/personality.h"

#include "proto/kilo_protocol.h"

namespace kilo {
namespace behaviour {

namespace {

constexpr Weight w(Term t, double weight) { return {1, {t}, weight}; }
constexpr Weight w(Term a, Term b, double weight) { return {2, {a, b}, weight}; }

}  // namespace

// The numbers: spec [loops.drives], [loops.choose], [loops.behave], [loops.alive] and [battery].
const Personality kPersonality = {
    .name = "kilo",

    .initial_energy = KILO_LOOP_DRIVES_INITIAL_ENERGY,
    .initial_curiosity = KILO_LOOP_DRIVES_INITIAL_CURIOSITY,
    .initial_sociability = KILO_LOOP_DRIVES_INITIAL_SOCIABILITY,
    .initial_arousal = KILO_LOOP_DRIVES_INITIAL_AROUSAL,

    .drain_active = KILO_LOOP_DRIVES_DRAIN_ACTIVE,
    .drain_idle = KILO_LOOP_DRIVES_DRAIN_IDLE,
    .recover_rest = KILO_LOOP_DRIVES_RECOVER_REST,
    .battery_lively_mv = KILO_BATTERY_LIVELY_MV,
    .battery_weary_mv = KILO_BATTERY_WEARY_MV,
    .curiosity_growth = KILO_LOOP_DRIVES_CURIOSITY_GROWTH,
    .curiosity_satisfy = KILO_LOOP_DRIVES_CURIOSITY_SATISFY,
    .sociability_growth = KILO_LOOP_DRIVES_SOCIABILITY_GROWTH,
    .sociability_satisfy = KILO_LOOP_DRIVES_SOCIABILITY_SATISFY,
    .arousal_startle = KILO_LOOP_DRIVES_AROUSAL_STARTLE,
    .arousal_approach = KILO_LOOP_DRIVES_AROUSAL_APPROACH,
    .arousal_half_life_s = KILO_LOOP_DRIVES_AROUSAL_HALF_LIFE_S,

    // The utility of each behaviour (BehaviourId order): the sum of weight x term.
    .weights = {
        /* idle    */ {w(kBase, KILO_LOOP_CHOOSE_IDLE_BASE)},
        /* explore */ {w(kCuriosity, KILO_LOOP_CHOOSE_EXPLORE_CURIOSITY), w(kEnergy, KILO_LOOP_CHOOSE_EXPLORE_ENERGY),
                       w(kFatigue, KILO_LOOP_CHOOSE_EXPLORE_FATIGUE)},
        /* nap     */ {w(kFatigue, KILO_LOOP_CHOOSE_NAP_FATIGUE), w(kCalm, KILO_LOOP_CHOOSE_NAP_CALM),
                       w(kBase, KILO_LOOP_CHOOSE_NAP_BASE)},
        /* greet   */ {w(kFace, KILO_LOOP_CHOOSE_GREET_FACE), w(kSociability, kFace, KILO_LOOP_CHOOSE_GREET_LONELY_FACE),
                       w(kPet, KILO_LOOP_CHOOSE_GREET_PET)},
        /* startle */ {w(kArousal, KILO_LOOP_CHOOSE_STARTLE_AROUSAL), w(kBase, KILO_LOOP_CHOOSE_STARTLE_BASE)},
    },

    .sel_noise = KILO_LOOP_CHOOSE_NOISE,
    .sel_noise_period_s = KILO_LOOP_CHOOSE_NOISE_PERIOD_S,
    .sel_margin = KILO_LOOP_CHOOSE_MARGIN,
    .sel_min_dwell_s = KILO_LOOP_CHOOSE_MIN_DWELL_S,
    .urgent = 1u << kStartle | 1u << kGreet,  // may preempt before the dwell (still need the margin)

    // The battery's marks are the mind's (protocol/model.toml [battery]): tired, he rests (balance off) until
    // it recovers, the eyes orange; empty, he winds down and the Pi shuts down.
    .wind_down_s = KILO_LOOP_BEHAVE_WIND_DOWN_S,
    .fallen_settle_s = KILO_LOOP_BEHAVE_FALLEN_SETTLE_S,

    .idle_posture = "sit",
    .idle_look_every_s = KILO_LOOP_BEHAVE_IDLE_LOOK_EVERY_S,
    .idle_look_chance = KILO_LOOP_BEHAVE_IDLE_LOOK_CHANCE,
    .idle_look_pan_deg = KILO_LOOP_BEHAVE_IDLE_LOOK_PAN_DEG,
    .idle_look_tilt_deg = KILO_LOOP_BEHAVE_IDLE_LOOK_TILT_DEG,
    .explore_posture = "stand",
    .explore_look_every_s = KILO_LOOP_BEHAVE_EXPLORE_LOOK_EVERY_S,
    .explore_looks = KILO_LOOP_BEHAVE_EXPLORE_LOOKS,
    .explore_look_pan_deg = KILO_LOOP_BEHAVE_EXPLORE_LOOK_PAN_DEG,
    .explore_look_tilt_deg = KILO_LOOP_BEHAVE_EXPLORE_LOOK_TILT_DEG,
    .nap_posture = "rest",
    .nap_min_s = KILO_LOOP_BEHAVE_NAP_MIN_S,
    .greet_trick = "hi",
    .greet_cooldown_s = KILO_LOOP_BEHAVE_GREET_COOLDOWN_S,
    .startle_hold_s = KILO_LOOP_BEHAVE_STARTLE_HOLD_S,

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

}  // namespace behaviour
}  // namespace kilo
