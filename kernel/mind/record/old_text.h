// old_text: what the mind decided, from the sentences it wrote before it recorded decisions as data
// (host.walk_format 1 and 2, and a saved log without its recording). The only code that reads a fact from
// Kilo's words, for those recordings only; what each sentence stands for is a typed record, and whoever reads
// the record does not know which it was.
#ifndef KILO_MIND_RECORD_OLD_TEXT_H
#define KILO_MIND_RECORD_OLD_TEXT_H
#include "record/plays.h"
#include "record/reader.h"

namespace kilo {
namespace recording {

// The records its LOG and MARK lines stand for: KEY, STATE, CHOICE, LOOP, BOOT, PI_POWER; and the board's HELLO
// and STATS where their frames are missing (a saved log). A LOOP's counts its line does not give are all ones; a
// BOOT's options its line does not give are 255, and what else the line says is in the marker, "; " between.
void make_typed_records(Recording* r);

// The plays its trick MARKs and the trick player's lines tell of.
std::vector<Play> plays_from_text(const Recording& r, int64_t lo, int64_t hi);

// What the first rear-ups' guard said of the servos in its words ("off the path in rear: nose up 20.1, the model
// 31.0", "short of ..."): 1 he sagged below the model, 0 he did not, -1 no such words.
int guard_sagged(std::string_view why);

// The mind's start on its clock (us), which its saved log counts from and the recording does not say: how much
// later the recording has the lines that both hold once. -1: none.
int64_t start_by_log(const Recording& r, const Recording& log);

// Whether the last lines ask for a restart (an update, a reboot): the end of the recording was meant.
bool restart_asked(const Recording& r);

}  // namespace recording
}  // namespace kilo

#endif
