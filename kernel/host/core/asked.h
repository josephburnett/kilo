// The path a play's keys had by today's predictor, as the mind makes it for the watch (asked.cpp).
#ifndef KILO_HOST_CORE_ASKED_H
#define KILO_HOST_CORE_ASKED_H
#include <memory>
#include <vector>
#include "record/plays.h"
#include "recording.h"
#include "watch/stages.h"

namespace kilo {
namespace recording {

// own, o, frames: as kr_ask's (recording.h). tel: the play's TELEMETRY, up to a stop. Null: nothing to compare.
std::unique_ptr<watch::Path> asked_path(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap,
                                        std::vector<const Item*>* tel);
// The watch run again on the play's readings on that path (replay.h), up to a stop: each reading's t_us, expected, off,
// frame, and what was made of it (watched, action, rule, axis). Empty: nothing to compare.
std::vector<kr_watched> watched_again(const Recording& r, const Play& play, bool own, kr_asked* o, kr_asked_frame* frames, int cap);

}  // namespace recording
}  // namespace kilo

#endif
