// The path a play's keys had by today's predictor, as the mind makes it for the watch (asked.cpp).
#ifndef KILO_HOST_CORE_ASKED_H
#define KILO_HOST_CORE_ASKED_H
#include <memory>
#include <vector>
#include "engine/predict.h"
#include "record/plays.h"
#include "recording.h"
#include "tricks/model.h"
#include "watch/stages.h"

namespace kilo {
namespace recording {

// The posture he began a play in: by the joints it was foreseen from (FORESEE, engine/posture.h posture_of), as the check on Kilo
// has it; a recording from before them: the posture the mind had him in, else the one nearest his attitude.
uint8_t began_from(const Recording& r, const Play& play);
bool foreseen_as(const Recording& r, const Play& play, engine::Foresee* out);  // its FORESEE (without its trick); false: none

// own, o, frames: as kr_ask's (recording.h). tel: the play's TELEMETRY, up to a stop. Null: nothing to compare.
// sent: the frames his keys were, a loop played out (null: not wanted).
std::unique_ptr<watch::Path> asked_path(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap,
                                        std::vector<const Item*>* tel, std::vector<tricks::Keyframe>* sent = nullptr);
// The watch run again on the play's readings on that path (replay.h), up to a stop: each reading's t_us, expected, off,
// frame, and what was made of it (watched, action, rule, axis). Empty: nothing to compare.
std::vector<kr_watched> watched_again(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap);

// What the play's keys asked of his leg servos by today's predictor, up to the frame he was on the way to until_s into it. False:
// nothing to compare.
bool asked_load(const Recording& r, const Play& play, double until_s, engine::ServoLoad* out);

}  // namespace recording
}  // namespace kilo

#endif
