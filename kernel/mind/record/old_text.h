// old_text: what the mind did and decided, from the words it wrote before it recorded that as data (host.walk_format
// under 13, and a saved log without its recording). The only code that reads a fact from Kilo's words, for those
// recordings only; what the words stand for is a typed record, and whoever reads the record does not know which it was.
#ifndef KILO_MIND_RECORD_OLD_TEXT_H
#define KILO_MIND_RECORD_OLD_TEXT_H
#include "record/plays.h"
#include "record/reader.h"

namespace kilo {
namespace recording {

// The records its LOG and MARK lines stand for, put beside what it has. Always: the runs' (PLAY_START, PLAY_FRAME,
// WALK_*, MEASURE_*), and SIGNAL, SOUND, GUARD, INTENT, INTENT_STEP, GET_UP, TRAVEL, FLASH, RESTART, and ACTIVITY's
// ASLEEP where no ACTIVITY is. In a recording without typed records also KEY, STATE, CHOICE, LOOP, BOOT, PI_POWER,
// and the board's HELLO and STATS where their frames are missing (a saved log). A LOOP's counts its line does not give are
// all ones; a BOOT's options its line does not give are 255, and what else the line says is in the marker, "; " between.
void make_typed_records(Recording* r);

// The plays its trick MARKs and the trick player's lines tell of.
std::vector<Play> plays_from_text(const Recording& r, int64_t lo, int64_t hi);

// A play's path as an older mind's MARKs give it, frame by frame ("path ...", "model ...", in tenths of a degree);
// PATH and WAY since host.walk_format 12.
struct PathFrame {
  int64_t t_us;                 // the MARKs'
  int32_t frame;
  int32_t own, modelled, bent;  // own: the move's own design of nose_up and roll; modelled: pitch to band; bent: the knot
  double nose_up, own_roll, own_band;
  double pitch, roll, wide, band;  // TELEMETRY's; the band's widening, the band
  double knot_u, knot_pitch, knot_roll;
};
std::vector<PathFrame> paths(const Recording& r, int64_t lo, int64_t hi);

// Whether a play of this name was the get-up, by the names it had before the engine made it (engine/pop.h kPopName).
bool old_get_up(std::string_view trick);

// What the first rear-ups' guard said of the servos in its words ("off the path in rear: nose up 20.1, the model
// 31.0", "short of ..."): 1 he sagged below the model, 0 he did not, -1 no such words.
int guard_sagged(std::string_view why);

// The mind's start on its clock (us), which its saved log counts from and the recording does not say: how much
// later the recording has the lines that both hold once. -1: none.
int64_t start_by_log(const Recording& r, const Recording& log);

}  // namespace recording
}  // namespace kilo

#endif
